//! Logical interchange for checkpoint adapters. Never export the snapshot's
//! physical page tree, publication authority or derived search indices.
use super::*;
use TransactionError::InvalidLogicalState;
use alloc::{boxed::Box, collections::BTreeSet};

/// One allocated slot with an optional structural binding.
#[derive(Clone, Debug, PartialEq)]
pub struct LogicalLink<V> {
    /// Current admission policy.
    pub policy: OffMeshLinkPolicy,
    /// Authored descriptor and most recent snapped endpoints.
    pub binding: Option<ResolvedLink<V>>,
}

/// Canonical directories with shared immutable geometry. A provisional state
/// contains only the candidate side. The outer state is the cancellation side.
#[derive(Clone, Debug, PartialEq)]
pub struct NavWorldLogicalState<V> {
    /// Absolute rebase origin.
    pub origin: V,
    /// Published surface revision.
    pub topology: TopologyRevision,
    /// Published transform revision.
    pub pose: PoseRevision,
    /// Published admission revision.
    pub admission: AdmissionRevision,
    /// First unallocated world-local link ID.
    pub next_link_id: u64,
    /// First unused coupled rebuild revision.
    pub next_group: u64,
    /// Whether missing connections prove disconnection.
    pub connectivity_complete: bool,
    /// Live island occupants and poses.
    pub islands: BTreeMap<IslandId, IslandRecord<V>>,
    /// Last retired incarnation of each vacant slot.
    pub retired_islands: BTreeMap<IslandId, IslandIncarnation>,
    /// Immutable packages, selections and published replacements.
    pub tiles: BTreeMap<TileKey, LogicalTile<V>>,
    /// Original source bindings, retained through carving.
    pub seams: BTreeMap<SeamKey, SeamBinding>,
    /// All allocated link slots including dormant bindings.
    pub links: BTreeMap<OffMeshLinkId, LogicalLink<V>>,
    /// Canonical sparse parent labels for each immutable selection.
    pub area_overrides: BTreeMap<TileProductKey, Arc<[(u32, NavAreaId)]>>,
    /// Current inputs including inactive obstacles.
    pub obstacles: BTreeMap<ObstacleId, DynamicObstacle<V>>,
    /// Sorted excluded faces on the visible products.
    pub face_masks: BTreeMap<TileKey, Arc<[u32]>>,
    /// Source border and zero-based fragment index in canonical order.
    pub seam_masks: BTreeSet<(SeamKey, u32)>,
    /// Work keyed by tile, scheduled by deferrals, waiting age and tile key.
    pub dirty_queue: BTreeMap<TileKey, DirtyWork<V>>,
    /// Optional validated successor pending a host decision.
    pub provisional: Option<Box<Self>>,
}
impl<V: SurfacePoint> NavWorldLogicalState<V> {
    /// Check island history across a provisional transition, independently of
    /// products and links. Retired slots retain their incarnation high-water mark.
    pub fn valid_island_successor(&self, after: &Self) -> bool {
        let changed = after.topology > self.topology;
        if after.topology < self.topology || after.pose < self.pose {
            return false;
        }
        let mut ids = self
            .islands
            .keys()
            .chain(self.retired_islands.keys())
            .chain(after.islands.keys())
            .chain(after.retired_islands.keys());
        ids.all(|id| {
            let before = (self.islands.get(id), self.retired_islands.get(id));
            let next = (after.islands.get(id), after.retired_islands.get(id));
            match (before, next) {
                ((Some(a), None), (Some(b), None)) if a.incarnation == b.incarnation => {
                    b.pose_revision >= a.pose_revision
                        && (a.pose == b.pose || b.pose_revision > a.pose_revision)
                        && (a == b || after.pose > self.pose)
                }
                ((Some(a), None), (Some(b), None)) => changed && b.incarnation > a.incarnation,
                ((Some(a), None), (None, Some(k))) => changed && *k >= a.incarnation,
                ((None, Some(k)), (Some(b), None)) => changed && b.incarnation > *k,
                ((None, Some(k)), (None, Some(n))) => n == k || (changed && n > k),
                ((None, None), (Some(_), None) | (None, Some(_))) => changed,
                _ => false,
            }
        })
    }
    fn valid_successor(&self, after: &Self) -> bool {
        if after.topology < self.topology
            || after.pose < self.pose
            || after.admission < self.admission
            || after.next_group < self.next_group
            || after.next_link_id < self.next_link_id
            || (after.area_overrides != self.area_overrides && after.admission == self.admission)
            || after
                .links
                .keys()
                .any(|id| id.0 < self.next_link_id && !self.links.contains_key(id))
        {
            return false;
        }
        if !self.valid_island_successor(after) {
            return false;
        }
        let mut structural = false;
        for id in self.links.keys().chain(after.links.keys()) {
            let a = self.links.get(id);
            let b = after.links.get(id);
            let policy =
                |l: Option<&LogicalLink<V>>| l.map_or(OffMeshLinkPolicy::Closed, |l| l.policy);
            if policy(a) != policy(b) && after.admission == self.admission {
                return false;
            }
            // Moving any island can change the nearest face for a world
            // anchor. Only edits to authored fields require topology here.
            let authored = |l: &LogicalLink<V>| l.binding.as_ref().map(|b| b.desc);
            structural |= a.and_then(authored) != b.and_then(authored);
        }
        // Obstacle inputs may change without touching a mounted product.
        // The masks and pending work below determine the topology impact.
        after.topology > self.topology
            || (!structural
                && self.retired_islands == after.retired_islands
                && self.connectivity_complete == after.connectivity_complete
                && self.tiles == after.tiles
                && self.seams == after.seams
                && self.face_masks == after.face_masks
                && self.seam_masks == after.seam_masks
                && self.dirty_queue == after.dirty_queue
                && self.next_group == after.next_group)
    }
}

fn export<K: Ord + Copy, T: Clone>(map: &PagedCowMap<K, T>) -> BTreeMap<K, T> {
    map.iter().map(|(&k, v)| (k, v.clone())).collect()
}
fn directory<K: Ord + Clone, T: Clone>(map: BTreeMap<K, T>) -> PagedCowMap<K, T> {
    let mut result = PagedCowMap::default();
    for (k, v) in map {
        result.insert(k, v);
    }
    result
}
impl<V: SurfacePoint> NavSnapshot<V> {
    fn logical(&self) -> NavWorldLogicalState<V> {
        let links = self
            .links
            .iter()
            .map(|(&id, &policy)| {
                (
                    id,
                    LogicalLink {
                        policy,
                        binding: self.resolved.get(&id).cloned(),
                    },
                )
            })
            .collect();
        NavWorldLogicalState {
            origin: self.origin,
            topology: self.topology,
            pose: self.pose,
            admission: self.admission,
            next_link_id: self.next_link,
            next_group: self.next_group,
            connectivity_complete: !self.incomplete,
            islands: export(&self.islands),
            retired_islands: export(&self.retired),
            tiles: export(&self.mounted),
            seams: export(&self.seams),
            links,
            area_overrides: export(&self.area_overrides),
            obstacles: export(&self.obstacles),
            face_masks: export(&self.masks),
            seam_masks: self.seam_masks.keys().copied().collect(),
            dirty_queue: export(&self.dirty),
            provisional: self
                .provisional
                .as_ref()
                .map(|gate| Box::new(gate.after.logical())),
        }
    }
    fn validate_work(&self) -> Result<(), TransactionError> {
        let mut waiting = BTreeSet::new();
        if self.masks.keys().any(|k| !self.dirty.contains_key(k)) {
            return Err(InvalidLogicalState);
        }
        for (&key, p) in self.dirty.iter() {
            let base = self
                .mounted
                .get(&key)
                .ok_or(InvalidLogicalState)?
                .selected();
            if p.group.0 >= self.next_group || p.footprints.is_empty() {
                return Err(InvalidLogicalState);
            }
            let mut faces = BTreeSet::new();
            let mut sheets = BTreeSet::new();
            for o in &p.footprints {
                if o.island != key.0 || !o.active || !self.valid_bounds(o) {
                    return Err(InvalidLogicalState);
                }
                rebuild::overlaps(base, o, |i| {
                    sheets.insert(base.sheets()[i as usize]);
                });
                rebuild::overlaps(&self.tiles[&key], o, |i| {
                    faces.insert(i);
                });
            }
            if !sheets.iter().eq(&p.sheets)
                || !faces
                    .iter()
                    .eq(self.masks.get(&key).map_or(&[][..], Arc::as_ref))
            {
                return Err(InvalidLogicalState);
            }
            if let Some(staged) = &p.staged {
                let mut checked = staged.clone();
                self.check_overlay(key, &mut checked)?;
                if &checked != staged {
                    return Err(InvalidLogicalState);
                }
            } else {
                waiting.insert(p.group);
            }
        }
        if self.dirty.values().any(|p| !waiting.contains(&p.group))
            || !self.split_groups().is_empty()
        {
            return Err(InvalidLogicalState);
        }
        for (&key, tile) in self.tiles.iter() {
            for o in self
                .obstacles
                .values()
                .filter(|o| o.island == key.0 && o.active)
            {
                if !self
                    .dirty
                    .get(&key)
                    .is_some_and(|p| p.footprints.contains(o))
                    && rebuild::intrudes(tile, o)
                {
                    return Err(InvalidLogicalState);
                }
            }
        }
        Ok(())
    }
    fn rebuild(state: NavWorldLogicalState<V>) -> Result<Arc<Self>, TransactionError> {
        if !state.origin.xyz().is_finite()
            || state.islands.get(&IslandId(0)) != Some(&IslandRecord::default())
            || state
                .retired_islands
                .keys()
                .any(|k| state.islands.contains_key(k))
            || state
                .islands
                .values()
                .any(|i| IslandPose::new(i.pose.translation, i.pose.yaw_rad) != Some(i.pose))
            || state
                .provisional
                .as_deref()
                .is_some_and(|after| !state.valid_successor(after))
        {
            return Err(InvalidLogicalState);
        }
        let mut root = Self {
            origin: state.origin,
            topology: state.topology,
            pose: state.pose,
            admission: state.admission,
            next_link: state.next_link_id,
            next_group: state.next_group,
            incomplete: !state.connectivity_complete,
            islands: directory(state.islands),
            retired: directory(state.retired_islands),
            mounted: directory(state.tiles),
            seams: directory(state.seams),
            area_overrides: directory(state.area_overrides),
            obstacles: directory(state.obstacles),
            masks: directory(state.face_masks),
            dirty: directory(state.dirty_queue),
            ..Self::default()
        };
        root.index_seams();
        for (&key, m) in root.mounted.iter() {
            if !root.islands.contains_key(&key.0)
                || !m.package.valid()
                || m.package.select(m.variant).is_none()
            {
                return Err(InvalidLogicalState);
            }
        }
        for (key, entries) in root.area_overrides.iter() {
            let tile = root
                .mounted
                .get(&key.tile_key())
                .and_then(|m| m.package.select(key.variant))
                .ok_or(InvalidLogicalState)?;
            if entries.is_empty()
                || entries.windows(2).any(|w| w[0].0 >= w[1].0)
                || entries
                    .iter()
                    .any(|&(i, a)| tile.areas().get(i as usize).is_none_or(|&base| base == a))
            {
                return Err(InvalidLogicalState);
            }
        }
        if root.obstacles.values().any(|o| !root.valid_bounds(o)) {
            return Err(InvalidLogicalState);
        }
        // Cross-tile checks below may resolve any participant's selection.
        for (&key, m) in root.mounted.iter() {
            let mut product = m.product();
            if let Some(overlay) = &m.overlay {
                root.overlay_bases.insert(key, m.selected().clone());
                if (!root.dirty.contains_key(&key) && !root.active_on(key))
                    || (product.triangles().is_empty()
                        != matches!(m.overlay, Some(TileReplacement::FullyBlocked)))
                    || product.profile() != m.selected().profile()
                    || product.wall_convention() != m.selected().wall_convention()
                {
                    return Err(InvalidLogicalState);
                }
                if let Some(TileReplacement::Surface { seams, origins, .. }) = &m.overlay {
                    root.check_fragments(key, &product, seams, origins)
                        .map_err(TransactionError::Surface)?;
                }
                if let TileReplacement::Inherited { origins, .. } = overlay {
                    root.check_inherited(key, &product, origins)
                        .map_err(TransactionError::Surface)?;
                }
                if let Some(origins) = overlay.origins() {
                    if !crate::carve::contained(m.selected(), &product, origins) {
                        return Err(InvalidLogicalState);
                    }
                    let prior = product.clone();
                    validation::check_clearance(
                        m.selected(),
                        &mut product,
                        origins,
                        &root.seam_edges(key),
                    )?;
                    if product != prior {
                        return Err(InvalidLogicalState);
                    }
                }
            }
            root.tiles.insert(key, product);
        }
        if root.seams.iter().any(|(id, b)| id.1 != b.seam.border) {
            return Err(InvalidLogicalState);
        }
        root.validate_work()?;
        root.index_queue();
        let empty = Self::default();
        root.validate_borders(&empty, &BTreeSet::new())
            .map_err(TransactionError::Surface)?;
        root.refresh_openings(&empty, &mut BTreeSet::new());
        if !root.seam_masks.keys().eq(state.seam_masks.iter()) {
            return Err(InvalidLogicalState);
        }
        for (id, l) in state.links {
            if id.0 >= root.next_link {
                return Err(InvalidLogicalState);
            }
            root.links.insert(id, l.policy);
            if let Some(link) = l.binding {
                if root.snap_link(link.desc).map_err(|_| InvalidLogicalState)? != link {
                    return Err(InvalidLogicalState);
                }
                root.resolved.insert(id, link);
            }
        }
        root.graph = Arc::new(RegionalGraph::build(&root)?);
        if let Some(after) = state.provisional {
            if after.provisional.is_some()
                || after.next_link_id < root.next_link
                || after.origin != root.origin
            {
                return Err(InvalidLogicalState);
            }
            root.provisional = Some(Arc::new(provisional::Candidate {
                prior: Arc::new(root.clone()),
                after: Self::rebuild(*after)?,
            }));
        }
        Ok(Arc::new(root))
    }
}
impl<V: SurfacePoint> NavWorld<V> {
    /// Export ordered simulation state without branch authority or derived indices.
    pub fn logical_state(&self) -> NavWorldLogicalState<V> {
        self.root.logical()
    }
    /// Restore producer-validated logical products, checking dependencies and
    /// rebuilding search indices. Issues fresh branch and decision authority.
    pub fn from_logical_state(state: NavWorldLogicalState<V>) -> Result<Self, TransactionError> {
        let root = NavSnapshot::rebuild(state)?;
        Ok(Self {
            decision: root.provisional.as_ref().map(|_| ProvisionalToken::fresh()),
            root,
            authority: Arc::new(()),
        })
    }
}
