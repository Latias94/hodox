//! Safety masks and private work share the snapshot, never the query scratch.
use super::*;
use crate::carve::{CarveBudget, CarveFailure, DeferredCarve, StepCarveReport, carve_dirty_tile};
use alloc::collections::BTreeSet;
use transaction::advance;

// Test the actual plane against the slab, including boundary contact.
pub(crate) fn overlaps<V: SurfacePoint>(
    tile: &NavTile<V>,
    obstacle: &DynamicObstacle<V>,
    mut visit: impl FnMut(u32),
) -> bool {
    let (lo, hi) = obstacle.bounds(tile.profile());
    let mut found = false;
    tile.visit_candidates(V::from_xyz(lo), V::from_xyz(hi), |i| {
        if overlap::intersects(tile.points(i).map(V::xyz), lo, hi, false) {
            found = true;
            visit(i);
        }
    });
    found
}

// A carve may share a cut edge with the blocker. Reject positive-area overlap.
pub(crate) fn intrudes<V: SurfacePoint>(tile: &NavTile<V>, o: &DynamicObstacle<V>) -> bool {
    let (lo, hi) = o.bounds(tile.profile());
    if !matches!(o.shape, ObstacleShape::Aabb { .. }) {
        return tile.contacts_bounds(lo, hi)
            && crate::carve::shape_intrudes(tile, o).unwrap_or(true);
    }
    let mut blocked = false;
    tile.visit_candidates(V::from_xyz(lo), V::from_xyz(hi), |i| {
        blocked |= overlap::intersects(tile.points(i).map(V::xyz), lo, hi, true);
    });
    blocked
}

impl<V: SurfacePoint> NavSnapshot<V> {
    pub(super) fn refresh_group_count(&mut self) {
        self.dirty_group_count = self
            .dirty
            .values()
            .map(|w| w.group)
            .collect::<BTreeSet<_>>()
            .len();
    }
    fn discard_stages(&mut self, group: CoupledGroupId) {
        for (key, work) in self.dirty.clone().iter() {
            if work.group == group && work.staged.is_some() {
                self.dirty.get_mut(key).unwrap().staged = None;
            }
        }
    }
    fn cover(&mut self, coord: TileKey, obstacle: &DynamicObstacle<V>) -> bool {
        let tile = &self.tiles[&coord];
        let mut hits = Vec::new();
        if !overlaps(tile, obstacle, |i| hits.push(i)) {
            // A previous carve can already exclude the entire footprint. It still
            // needs rebuilding on removal, using its immutable parent.
            let m = &self.mounted[&coord];
            return m.overlay.is_some() && overlaps(m.selected(), obstacle, |_| {});
        }
        if let Some(old) = self.masks.get(&coord) {
            hits.extend_from_slice(old);
        }
        hits.sort_unstable();
        hits.dedup();
        self.masks.insert(coord, hits.into());
        true
    }

    // A group is an input revision. Fold intersecting groups together transitively.
    // Only unserved work inherits age. A serviced tile that becomes dirty again
    // must queue behind neighbors still waiting for their first unit.
    fn enqueue(&mut self, tick: u64, coords: &BTreeSet<TileKey>) -> Result<(), TransactionError> {
        if coords.is_empty() {
            return Ok(());
        }
        let group = CoupledGroupId(self.next_group);
        self.next_group = advance(self.next_group)?;
        let mut members = coords.clone();
        let superseded: BTreeSet<_> = coords
            .iter()
            .filter_map(|&c| self.dirty.get(&c).map(|p| p.group))
            .collect();
        if !superseded.is_empty() {
            for (&c, p) in self.dirty.iter() {
                if superseded.contains(&p.group) {
                    members.insert(c);
                }
            }
        }
        for key in members {
            // An independent edit can merge with pending work through one tile.
            // Unaffected siblings keep their validated progress, subject to final
            // joint seam validation. Workers holding the prior group are stale.
            if !coords.contains(&key) {
                self.dirty.get_mut(&key).unwrap().group = group;
                continue;
            }
            let first = self
                .dirty
                .get(&key)
                .filter(|p| p.staged.is_none())
                .map_or(tick, |p| tick.min(p.first_enqueued_tick));
            let (footprints, sheets) = self
                .dirty
                .get(&key)
                .map(|p| (p.footprints.clone(), p.sheets.clone()))
                .unwrap_or_default();
            self.dirty.insert(
                key,
                DirtyWork {
                    group,
                    deferral_count: 0,
                    first_enqueued_tick: first,
                    staged: None,
                    footprints,
                    sheets,
                },
            );
        }
        Ok(())
    }

    pub(super) fn update_masks(
        &mut self,
        tick: u64,
        edits: BTreeMap<ObstacleId, Option<DynamicObstacle<V>>>,
        products: &BTreeSet<TileKey>,
        retired_islands: &BTreeSet<IslandId>,
        changed: &mut BTreeSet<TileKey>,
    ) -> Result<(), TransactionError> {
        if edits.is_empty() && products.is_empty() {
            return Ok(());
        }
        if edits.values().flatten().any(|o| !self.valid_bounds(o))
            || (!products.is_empty()
                && self
                    .obstacles
                    .iter()
                    .any(|(id, o)| !edits.contains_key(id) && !self.valid_bounds(o)))
        {
            return Err(TransactionError::InvalidObstacle);
        }
        // Never reinterpret a mask's physical face indices on a new product.
        // A retired participant can leave an otherwise fully staged group.
        let mut retired_groups = BTreeSet::new();
        for &c in products {
            self.masks.remove(&c);
            if retired_islands.contains(&c.0) {
                if let Some(p) = self.dirty.remove(&c) {
                    retired_groups.insert(p.group);
                }
                continue;
            }
            if self.tiles.contains_key(&c)
                && let Some(work) = self.dirty.get(&c)
            {
                // Reproject even footprints no longer present in the live set.
                for footprint in work.footprints.clone() {
                    self.cover(c, &footprint);
                }
            }
            if !self.tiles.contains_key(&c)
                && let Some(p) = self.dirty.remove(&c)
            {
                retired_groups.insert(p.group);
            }
        }
        for group in retired_groups {
            let siblings = self
                .dirty
                .iter()
                .filter_map(|(&c, w)| (w.group == group).then_some(c))
                .collect();
            self.enqueue(tick, &siblings)?;
        }
        // An unchanged obstacle spanning a new selection and an existing neighbor
        // still requires one coupled rebuild, even on a fresh streaming mount.
        let mut inputs = edits;
        if !products.is_empty() {
            for (&id, o) in self.obstacles.iter() {
                if o.active
                    && products.iter().any(|c| {
                        c.0 == o.island && self.mounted.contains_key(c) && self.affected(*c, o)
                    })
                {
                    inputs.entry(id).or_insert_with(|| Some(o.clone()));
                }
            }
        }
        let tiles = self.tiles.clone();
        for (id, edit) in inputs {
            let prior = match &edit {
                Some(o) if self.obstacles.get(&id) == Some(o) => None,
                Some(o) => self.obstacles.insert(id, o.clone()),
                None => self.obstacles.remove(&id),
            };
            let mut coords = BTreeSet::new();
            let mut coverage = Vec::new();
            for o in [prior, edit].into_iter().flatten().filter(|o| o.active) {
                for &c in tiles.keys().filter(|k| k.0 == o.island) {
                    if self.cover(c, &o) || self.peer_contact(c, &o) {
                        coords.insert(c);
                        coverage.push((c, o.clone()));
                    }
                }
            }
            self.enqueue(tick, &coords)?;
            for (key, footprint) in coverage {
                let work = self.dirty.get_mut(&key).unwrap();
                if !work.footprints.contains(&footprint) {
                    work.footprints.push(footprint);
                }
            }
            changed.extend(coords);
        }
        for &c in products {
            if !changed.contains(&c) && self.dirty.contains_key(&c) {
                // A pending sibling may still depend on this tile. Invalidate the
                // old result even when the replacement no longer hits the box.
                self.enqueue(tick, &BTreeSet::from([c]))?;
            }
        }
        for &key in changed.union(products) {
            if let Some(p) = self.dirty.get_mut(&key) {
                let base = self.mounted[&key].selected();
                p.sheets.clear();
                for o in &p.footprints {
                    overlaps(base, o, |i| p.sheets.push(base.sheets()[i as usize]));
                }
                p.sheets.sort_unstable();
                p.sheets.dedup();
            }
        }
        self.merge_dependencies()?;
        self.refresh_group_count();
        Ok(())
    }

    pub(super) fn check_overlay(
        &self,
        coord: TileKey,
        replacement: &mut TileReplacement<V>,
    ) -> Result<bool, TransactionError> {
        let base = self.mounted[&coord].selected();
        let active = self.active_on(coord);
        let (tile, origins) = match replacement {
            TileReplacement::FullyBlocked => {
                return active
                    .then_some(true)
                    .ok_or(TransactionError::InvalidOverlay);
            }
            TileReplacement::Surface {
                tile,
                seams,
                origins,
            } => {
                seams.sort_unstable_by(|a, b| {
                    a.border
                        .cmp(&b.border)
                        .then_with(|| a.interval[0].total_cmp(&b.interval[0]))
                });
                self.check_fragments(coord, tile, seams, origins)
                    .map_err(TransactionError::Surface)?;
                (tile, origins)
            }
            TileReplacement::Inherited { tile, origins } => {
                self.check_inherited(coord, tile, origins)
                    .map_err(TransactionError::Surface)?;
                (tile, origins)
            }
        };
        if tile.triangles().is_empty()
            || tile.profile() != base.profile()
            || tile.wall_convention() != base.wall_convention()
            || !crate::carve::contained(base, tile, origins)
            || self
                .obstacles
                .values()
                .any(|o| o.island == coord.0 && o.active && intrudes(tile, o))
        {
            return Err(TransactionError::InvalidOverlay);
        }
        if active {
            validation::check_clearance(base, tile, origins, &self.seam_edges(coord))?;
        }
        Ok(active)
    }

    pub(super) fn publish_group(
        &mut self,
        group: CoupledGroupId,
        key: TileKey,
        tile: TileReplacement<V>,
        changed: &mut BTreeSet<TileKey>,
    ) -> Result<(), TransactionError> {
        self.dirty
            .get_mut(&key)
            .ok_or(TransactionError::Stale)?
            .staged = Some(tile);
        let queue = self.dirty.clone();
        for (&k, work) in queue.iter().filter(|(_, w)| w.group == group) {
            let mut replacement = work.staged.clone().ok_or(TransactionError::Stale)?;
            let active = self.check_overlay(k, &mut replacement)?;
            let m = self.mounted.get_mut(&k).ok_or(TransactionError::Stale)?;
            m.overlay = active.then_some(replacement);
            self.tiles.insert(k, m.product());
            changed.insert(k);
            self.masks.remove(&k);
            self.dirty.remove(&k);
        }
        self.dirty_group_count -= 1;
        Ok(())
    }
}

/// A single atomic publication and the tick on which it became visible.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DirtyPublication {
    /// Simulation tick spending the final unit.
    pub tick: u64,
    /// Changes covering every member.
    pub changes: NavChangeSet,
    /// Directed graph transition.
    pub delta: PortalDelta,
}
impl<V: SurfacePoint> NavWorld<V> {
    /// Least deferred tile, ties by age, island and coordinate. Staged results stay private.
    pub fn next_dirty_tile(&self) -> Option<DirtyTile<'_, V>> {
        self.next_eligible(&BTreeSet::new())
    }
    fn next_eligible(&self, deferred: &BTreeSet<CoupledGroupId>) -> Option<DirtyTile<'_, V>> {
        let (&key, p) = self
            .root
            .dirty
            .iter()
            .filter(|(_, p)| p.staged.is_none() && !deferred.contains(&p.group))
            .min_by_key(|(key, p)| (p.deferral_count, p.first_enqueued_tick, **key))?;
        Some(DirtyTile {
            key,
            first_enqueued_tick: p.first_enqueued_tick,
            group: p.group,
            base: self.root.mounted[&key].selected(),
            obstacles: &self.root.obstacles,
        })
    }
    /// Stage one producer-validated overlay. The producer owns parent provenance and
    /// clipping. Publication also checks coverage, profile, seams and link anchors.
    /// Returns changes only when all members publish together.
    pub fn stage_tile_replacement(
        &mut self,
        token: &PublicationToken,
        group: CoupledGroupId,
        key: TileKey,
        tile: impl Into<TileReplacement<V>>,
    ) -> Result<Option<NavPublication>, TransactionError> {
        if !self.validate_publication_token(token)
            || self
                .root
                .dirty
                .get(&key)
                .is_none_or(|w| w.group != group || w.staged.is_some())
        {
            return Err(TransactionError::Stale);
        }
        if self.root.provisional.is_some() {
            return Err(TransactionError::ProvisionalConflict);
        }
        let mut tile = tile.into();
        self.root.check_overlay(key, &mut tile)?;
        if self
            .root
            .dirty
            .iter()
            .any(|(&k, p)| k != key && p.group == group && p.staged.is_none())
        {
            // Private progress doesn't revoke workers on the same inputs.
            Arc::make_mut(&mut self.root)
                .dirty
                .get_mut(&key)
                .unwrap()
                .staged = Some(tile);
            return Ok(None);
        }
        let mut tx = self.begin_transaction();
        tx.completion = Some((group, key, tile));
        self.commit(tx).map(Some).inspect_err(|_| {
            // Joint validation cannot attribute the conflict to either peer.
            // Keep all masks, but let every participant provide a fresh result.
            Arc::make_mut(&mut self.root).discard_stages(group);
        })
    }
    /// Spend at most `budget` units. A builder returning `None` leaves the mask
    /// and unfinished work in place. Every builder sees the immutable selection.
    /// Validation errors roll back this call. A joint conflict also revokes
    /// earlier private stages of that group so every peer can be rebuilt.
    pub fn step_dirty_queue<R: Into<BuildStepResult<V>>>(
        &mut self,
        tick: u64,
        budget: usize,
        mut build: impl FnMut(DirtyTile<'_, V>) -> R,
    ) -> Result<Vec<DirtyPublication>, TransactionError> {
        self.step_queue(tick, budget, false, |_, input| Ok(build(input).into()))
            .map(|report| {
                report
                    .publications
                    .into_iter()
                    .map(|NavPublication { changes, delta }| DirtyPublication {
                        tick,
                        changes,
                        delta,
                    })
                    .collect()
            })
    }

    /// Rebuild up to `max_tiles` from their immutable selections using Tier 1 carving.
    /// Defaults to the next topology revision as the logical tick.
    pub fn step_tier1_carving(
        &mut self,
        max_tiles: usize,
        carve_budget: CarveBudget,
    ) -> Result<StepCarveReport, TransactionError> {
        self.step_tier1_carving_at(
            self.root.topology.0.saturating_add(1),
            max_tiles,
            carve_budget,
        )
    }

    /// Attempt at most `max_tiles` rebuilds at an explicit host tick. A failed
    /// attempt defers its group and consumes one unit of the step budget.
    pub fn step_tier1_carving_at(
        &mut self,
        tick: u64,
        max_tiles: usize,
        carve_budget: CarveBudget,
    ) -> Result<StepCarveReport, TransactionError> {
        self.step_queue(tick, max_tiles, true, |root, input| {
            let (island, coord) = input.key;
            let seams = root.seams.iter().filter_map(|(&(owner, _), binding)| {
                if owner != island {
                    return None;
                }
                let peer = if binding.tile_a == coord {
                    binding.tile_b
                } else if binding.tile_b == coord {
                    binding.tile_a
                } else {
                    return None;
                };
                Some((
                    binding,
                    root.mounted.get(&(island, peer))?.selected().as_ref(),
                ))
            });
            carve_dirty_tile(input, seams, carve_budget)
                .map(BuildStepResult::Ready)
                .map_err(CarveFailure::Construction)
        })
    }

    fn step_queue(
        &mut self,
        tick: u64,
        budget: usize,
        defer_invalid_geometry: bool,
        mut build: impl FnMut(
            &NavSnapshot<V>,
            DirtyTile<'_, V>,
        ) -> Result<BuildStepResult<V>, CarveFailure>,
    ) -> Result<StepCarveReport, TransactionError> {
        if self.root.provisional.is_some() && budget > 0 && !self.root.dirty.is_empty() {
            return Err(TransactionError::ProvisionalConflict);
        }
        // Never lose the output of an earlier group if a later validation fails.
        let mut batch = Self {
            root: self.capture(),
            authority: self.authority.clone(),
            decision: self.decision.clone(),
        };
        let mut published = Vec::new();
        let mut deferred = BTreeSet::new();
        let mut failures = Vec::new();
        let mut remaining = budget;
        while remaining > 0 {
            let Some(input) = batch.next_eligible(&deferred) else {
                break;
            };
            let (group, coord) = (input.group, input.key);
            // Tier 1 charges attempts. Custom builders retain completion-based budgets.
            if defer_invalid_geometry {
                remaining -= 1;
            }
            let tile = match build(&batch.root, input) {
                Err(reason) => {
                    deferred.insert(group);
                    failures.push(DeferredCarve {
                        group,
                        tile: coord,
                        reason,
                    });
                    continue;
                }
                Ok(BuildStepResult::Ready(t)) => t,
                Ok(BuildStepResult::Deferred) => {
                    deferred.insert(group);
                    continue;
                }
                Ok(BuildStepResult::BudgetExhausted) => break,
            };
            match batch.stage_tile_replacement(&batch.issue_publication_token(), group, coord, tile)
            {
                Ok(publication) => {
                    if !defer_invalid_geometry {
                        remaining -= 1;
                    }
                    published.extend(publication);
                }
                Err(
                    error @ (TransactionError::InvalidOverlay
                    | TransactionError::InvalidLink
                    | TransactionError::Surface(
                        SurfaceError::InvalidSeam | SurfaceError::DuplicateSeam,
                    )),
                ) if defer_invalid_geometry => {
                    deferred.insert(group);
                    failures.push(DeferredCarve {
                        group,
                        tile: coord,
                        reason: CarveFailure::Validation(error),
                    });
                }
                Err(error) => {
                    if !batch
                        .root
                        .dirty
                        .values()
                        .any(|w| w.group == group && w.staged.is_some())
                    {
                        Arc::make_mut(&mut self.root).discard_stages(group);
                    }
                    return Err(error);
                }
            }
        }
        if !deferred.is_empty() {
            let root = Arc::make_mut(&mut batch.root);
            for (key, work) in root.dirty.clone().iter() {
                if deferred.contains(&work.group) {
                    root.dirty.get_mut(key).unwrap().deferral_count =
                        work.deferral_count.saturating_add(1);
                }
            }
        }
        *self = batch;
        Ok(StepCarveReport {
            tick,
            publications: published,
            deferred: failures,
        })
    }
}
