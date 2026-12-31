use super::*;
use crate::math::canonicalize_f64;
use alloc::collections::BTreeSet;

/// A rejected transaction leaves the entire published root intact.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransactionError {
    /// Another root or rollback branch is now authoritative.
    Stale,
    /// The decision was issued for a different candidate or branch.
    StaleToken,
    /// Logical restore data violates a world invariant.
    InvalidLogicalState,
    /// Unknown, duplicate or reserved island identity.
    InvalidIsland,
    /// Non-finite translation or yaw.
    InvalidPose,
    /// Missing or incompatible variant product.
    InvalidVariant,
    /// The authored triangle index is outside the product.
    InvalidBaseFace,
    /// A surface no longer resolves to the same island occupant and product.
    InvalidSurface,
    /// Non-finite or inverted obstacle bounds or negative padding.
    InvalidObstacle,
    /// Replacement is incompatible with the selected product or leaves a blocked interior.
    InvalidOverlay,
    /// A streaming candidate is missing or conflicts with another edit.
    ProvisionalConflict,
    /// A staged link is absent from this world.
    UnknownLink,
    /// A link is malformed or an endpoint cannot be snapped.
    InvalidLink,
    /// A coupled surface dependency failed validation.
    Surface(SurfaceError),
    /// Advancing a revision would wrap its counter.
    RevisionExhausted,
}

/// Localized changes for corridor validation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NavChangeSet {
    /// Admission revision after this commit.
    pub admission: AdmissionRevision,
    /// Topology revision after this commit.
    pub topology: TopologyRevision,
    /// Pose version after publication.
    pub pose: PoseRevision,
    /// Islands with a changed rigid transform.
    pub moved: Vec<IslandId>,
    /// Affected island-scoped products and portal endpoints.
    pub tile_keys: Vec<TileKey>,
    /// Changed link identities in canonical order.
    pub links: Vec<OffMeshLinkId>,
}

impl NavChangeSet {
    /// Changed coordinates belonging to the static island, in canonical order.
    pub fn static_tiles(&self) -> impl Iterator<Item = TileCoord> + '_ {
        self.tile_keys
            .iter()
            .filter_map(|&(id, c)| (id.0 == 0).then_some(c))
    }
}

/// Policy and directed regional changes in logical order.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct PortalDelta {
    /// Final admission decisions for changed links.
    pub link_policies: Vec<(OffMeshLinkId, OffMeshLinkPolicy)>,
    /// Added, removed or repriced directed crossings.
    pub portals: Vec<PortalChange>,
}
impl PortalDelta {
    /// Whether neither policies nor directed crossings changed.
    pub fn is_empty(&self) -> bool {
        self.link_policies.is_empty() && self.portals.is_empty()
    }
}
/// Atomic world and regional changes from the same publication.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NavPublication {
    /// Local dependencies for route validation.
    pub changes: NavChangeSet,
    /// Regional graph changes.
    pub delta: PortalDelta,
}

/// Streaming identity of a mounted product.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TileOwner {
    /// Streaming region.
    pub region: u64,
    /// Region instance.
    pub instance: u64,
    /// Installation generation.
    pub generation: u64,
}

#[derive(Debug)]
enum TileEdit<V> {
    Mount(Arc<TilePackage<V>>),
    Retire(Option<TileOwner>),
}

/// Candidate edits bound to the root that authorized them.
#[derive(Debug)]
pub struct NavTransaction<V> {
    token: PublicationToken,
    pub(super) motion: motion::Motion<V>,
    pub(super) anchors: BTreeMap<OffMeshLinkId, [LinkAnchor<V>; 2]>,
    next_link: u64,
    pub(super) area_edits: Vec<areas::AreaEdit>,
    tick: u64,
    variants: BTreeMap<TileKey, TileVariantId>,
    obstacles: BTreeMap<ObstacleId, Option<DynamicObstacle<V>>>,
    pub(super) completion: Option<rebuild::Completion<V>>,
    tiles: BTreeMap<TileKey, TileEdit<V>>,
    seams: BTreeMap<SeamKey, SeamBinding>,
    removed_seams: BTreeSet<SeamKey>,
    duplicate: bool,
    incomplete: Option<bool>,
    links: BTreeMap<OffMeshLinkId, Option<OffMeshLinkDesc<V>>>,
    policies: BTreeMap<OffMeshLinkId, OffMeshLinkPolicy>,
}

impl<V> NavTransaction<V> {
    /// Mark connectivity incomplete during streaming. Static worlds default to complete.
    pub fn set_connectivity_complete(&mut self, complete: bool) {
        self.incomplete = Some(!complete);
    }
    /// Mount a static product or package. Replacing a product revokes incident seams.
    pub fn mount_tile(&mut self, coord: TileCoord, product: impl Into<TilePackage<V>>) {
        self.mount_tile_on_island(IslandId(0), coord, product);
    }
    /// Mount a [`NavTile`], a shared tile or a [`TilePackage`] on a specific island.
    /// Vertices use the island's local axes. Set its world transform with [`Self::mount_island`].
    pub fn mount_tile_on_island(
        &mut self,
        island: IslandId,
        coord: TileCoord,
        product: impl Into<TilePackage<V>>,
    ) {
        self.tiles
            .insert((island, coord), TileEdit::Mount(Arc::new(product.into())));
    }
    /// Select a prebaked product after mounts. The final selection wins.
    pub fn set_tile_variant(&mut self, coord: TileCoord, variant: TileVariantId) {
        self.set_tile_variant_on_island(IslandId(0), coord, variant);
    }
    /// Select an alternative in one island's mounted package.
    pub fn set_tile_variant_on_island(
        &mut self,
        island: IslandId,
        coord: TileCoord,
        variant: TileVariantId,
    ) {
        self.variants.insert((island, coord), variant);
    }
    /// Set a caller-keyed obstacle in its local island frame.
    pub fn upsert_obstacle(&mut self, id: ObstacleId, mut obstacle: DynamicObstacle<V>)
    where
        V: SurfacePoint,
    {
        obstacle.canonicalize();
        self.obstacles.insert(id, Some(obstacle));
    }
    /// Keep prior footprint coverage until rebuilding completes.
    pub fn remove_obstacle(&mut self, id: ObstacleId) {
        self.obstacles.insert(id, None);
    }
    /// Retire only the named occupant. Late retirements have no effect.
    pub fn retire_tile(&mut self, coord: TileCoord, expected_owner: TileOwner) {
        self.retire_tile_on_island(IslandId(0), coord, expected_owner);
    }
    /// Retire only a matching owner on the specified island.
    pub fn retire_tile_on_island(
        &mut self,
        island: IslandId,
        coord: TileCoord,
        expected_owner: TileOwner,
    ) {
        let coord = (island, coord);
        if let Some(edit) = self.tiles.get(&coord) {
            if matches!(edit, TileEdit::Mount(p) if p.owner == Some(expected_owner)) {
                self.tiles
                    .insert(coord, TileEdit::Retire(Some(expected_owner)));
            }
            return;
        }
        self.tiles
            .insert(coord, TileEdit::Retire(Some(expected_owner)));
    }
    /// Retire a product and its incident seams and resolved links.
    pub fn unmount_tile(&mut self, coord: TileCoord) {
        self.unmount_tile_on_island(IslandId(0), coord);
    }
    /// Remove a product from one island.
    pub fn unmount_tile_on_island(&mut self, island: IslandId, coord: TileCoord) {
        self.tiles.insert((island, coord), TileEdit::Retire(None));
    }
    /// Bind a border after tile replacements and explicit removals.
    pub fn register_seam(&mut self, binding: SeamBinding) {
        self.register_seam_on_island(IslandId(0), binding);
    }
    /// Register source connectivity within one island's local coordinates.
    pub fn register_seam_on_island(&mut self, island: IslandId, mut binding: SeamBinding) {
        binding.seam.interval = binding.seam.interval.map(canonicalize_f64);
        self.duplicate |= self
            .seams
            .insert((island, binding.seam.border), binding)
            .is_some();
    }
    /// Retire both references to a border.
    pub fn remove_seam(&mut self, border_id: u64) {
        self.remove_seam_on_island(IslandId(0), border_id);
    }
    /// Remove one island-local border.
    pub fn remove_seam_on_island(&mut self, island: IslandId, border: u64) {
        let border_id = (island, border);
        self.seams.remove(&border_id);
        self.removed_seams.insert(border_id);
    }
    /// Reserve a closed link slot in this candidate only.
    pub fn allocate_link_id(&mut self) -> Result<OffMeshLinkId, TransactionError> {
        let id = OffMeshLinkId(self.next_link);
        self.next_link = advance(self.next_link)?;
        Ok(id)
    }
    /// Reserve a slot and stage its authored endpoints and admission together.
    pub fn create_link(
        &mut self,
        desc: OffMeshLinkDesc<V>,
        policy: OffMeshLinkPolicy,
    ) -> Result<OffMeshLinkId, TransactionError> {
        let id = self.allocate_link_id()?;
        self.upsert_link(id, desc, policy);
        Ok(id)
    }
    /// Attach a typed description to an allocated link. A new link with
    /// a snapped departure and no surface in the world destination's snap box
    /// stays dormant until a subsequent mount or motion resolves both ends.
    /// Replacing an existing binding requires both endpoints to snap.
    pub fn upsert_link(
        &mut self,
        id: OffMeshLinkId,
        desc: OffMeshLinkDesc<V>,
        policy: OffMeshLinkPolicy,
    ) {
        self.anchors.remove(&id);
        self.links.insert(id, Some(desc));
        self.set_link_policy(id, policy);
    }
    /// Retire an allocated identity and its policy.
    pub fn remove_link(&mut self, id: OffMeshLinkId) {
        self.anchors.remove(&id);
        self.links.insert(id, None);
        self.policies.remove(&id);
    }
    /// Stage a policy replacement. Repeated edits retain the final selection.
    pub fn set_link_policy(&mut self, id: OffMeshLinkId, policy: OffMeshLinkPolicy) {
        self.policies.insert(id, policy);
    }
    /// Discard all staged changes.
    pub fn cancel(self) {}
}

pub(super) fn advance(revision: u64) -> Result<u64, TransactionError> {
    revision
        .checked_add(1)
        .ok_or(TransactionError::RevisionExhausted)
}

impl<V: SurfacePoint> NavWorld<V> {
    /// Stage edits against the visible world. Defaults to the next topology
    /// revision as the logical tick. Use `begin_transaction_at` for host ticks.
    pub fn begin_transaction(&self) -> NavTransaction<V> {
        self.begin_transaction_at(self.root.topology.0.saturating_add(1))
    }
    /// Bind dirty work to an explicit simulation tick for age-based scheduling.
    pub fn begin_transaction_at(&self, tick: u64) -> NavTransaction<V> {
        NavTransaction {
            tick,
            next_link: self.root.next_link,
            area_edits: Vec::new(),
            motion: motion::Motion::default(),
            anchors: BTreeMap::new(),
            variants: BTreeMap::new(),
            obstacles: BTreeMap::new(),
            completion: None,
            token: self.issue_publication_token(),
            tiles: BTreeMap::new(),
            seams: BTreeMap::new(),
            removed_seams: BTreeSet::new(),
            duplicate: false,
            incomplete: None,
            links: BTreeMap::new(),
            policies: BTreeMap::new(),
        }
    }
    /// Validate the final candidate before publishing any edit.
    pub fn commit(
        &mut self,
        mut tx: NavTransaction<V>,
    ) -> Result<NavPublication, TransactionError> {
        if !self.validate_publication_token(&tx.token) {
            return Err(TransactionError::Stale);
        }
        if tx.duplicate {
            return Err(TransactionError::Surface(SurfaceError::DuplicateSeam));
        }
        if self.root.provisional.is_some() {
            if !tx.motion.is_empty()
                || tx.next_link != self.root.next_link
                || !tx.area_edits.is_empty()
                || !tx.anchors.is_empty()
                || !tx.tiles.is_empty()
                || !tx.variants.is_empty()
                || !tx.links.is_empty()
                || !tx.policies.is_empty()
                || !tx.seams.is_empty()
                || !tx.removed_seams.is_empty()
                || tx.incomplete.is_some()
                || tx.completion.is_some()
            {
                return Err(TransactionError::ProvisionalConflict);
            }
            return self.commit_safety(tx.tick, tx.obstacles);
        }
        let old = &*self.root;
        tx.obstacles.retain(|id, edit| {
            old.obstacles.get(id) != edit.as_ref()
                || edit
                    .as_ref()
                    .is_some_and(|o| tx.motion.removals.contains(&o.island))
        });
        tx.tiles.retain(|coord, edit| match edit {
            TileEdit::Retire(Some(owner)) => {
                old.mounted.get(coord).and_then(|m| m.package.owner) == Some(*owner)
            }
            TileEdit::Retire(None) => old.tiles.contains_key(coord),
            // Geometry alone cannot prove that a new product owns the old source edges.
            TileEdit::Mount(package) => {
                tx.motion.removals.contains(&coord.0)
                    || old.mounted.get(coord).is_none_or(|m| {
                        m.package != *package || m.variant.0 != 0 || m.overlay.is_some()
                    })
                    || old.seams.iter().any(|(id, b)| {
                        id.0 == coord.0 && (b.tile_a == coord.1 || b.tile_b == coord.1)
                    })
            }
        });
        tx.variants.retain(|coord, id| {
            tx.tiles.contains_key(coord) || old.mounted.get(coord).is_none_or(|m| m.variant != *id)
        });
        if tx.motion.is_empty()
            && tx.next_link == old.next_link
            && tx.area_edits.is_empty()
            && tx.anchors.is_empty()
            && tx.tiles.is_empty()
            && tx.variants.is_empty()
            && tx.obstacles.is_empty()
            && tx.completion.is_none()
            && tx.seams.keys().all(|id| tx.removed_seams.contains(id))
            && tx
                .removed_seams
                .iter()
                .all(|id| old.seams.get(id) == tx.seams.get(id))
            && tx.incomplete.is_none_or(|v| v == old.incomplete)
            && tx.links.iter().all(|(id, edit)| {
                edit.as_ref()
                    .is_some_and(|d| old.resolved.get(id).is_some_and(|l| l.desc == *d))
            })
            && tx
                .policies
                .iter()
                .all(|(id, p)| old.links.get(id) == Some(p))
        {
            return Ok(NavPublication {
                changes: NavChangeSet {
                    pose: old.pose,
                    moved: Vec::new(),
                    tile_keys: Vec::new(),
                    admission: old.admission,
                    topology: old.topology,
                    links: Vec::new(),
                },
                delta: PortalDelta::default(),
            });
        }
        let mut next = old.clone();
        let mut tiles = BTreeSet::new();
        let moved = tx.motion.apply(&mut next, &mut tiles)?;
        for (coord, edit) in tx.tiles {
            tiles.insert(coord);
            if let TileEdit::Mount(package) = edit {
                if !next.islands.contains_key(&coord.0) {
                    return Err(TransactionError::InvalidIsland);
                }
                if !package.valid() {
                    return Err(TransactionError::InvalidVariant);
                }
                next.tiles.insert(coord, package.base.clone());
                next.mounted.insert(
                    coord,
                    LogicalTile {
                        package,
                        variant: TileVariantId(0),
                        overlay: None,
                    },
                );
            } else {
                next.tiles.remove(&coord);
                next.mounted.remove(&coord);
            }
        }
        let policy_tiles = next.apply_policy(old, &tiles, tx.area_edits, &tx.variants)?;
        for (coord, id) in tx.variants {
            let m = next
                .mounted
                .get_mut(&coord)
                .ok_or(TransactionError::InvalidVariant)?;
            let tile = m
                .package
                .select(id)
                .ok_or(TransactionError::InvalidVariant)?;
            m.variant = id;
            m.overlay = None;
            next.tiles.insert(coord, tile.clone());
            tiles.insert(coord);
        }
        if !tiles.is_empty() && !old.seams.is_empty() {
            for (&id, b) in old.seams.iter() {
                if tiles.contains(&(id.0, b.tile_a)) || tiles.contains(&(id.0, b.tile_b)) {
                    next.seams.remove(&id);
                }
            }
        }
        let completing = tx.completion.is_some();
        if let Some(completion) = tx.completion {
            next.publish_group(completion, &mut tiles)?;
        }
        for id in tx.removed_seams {
            next.seams.remove(&id);
        }
        for (id, binding) in tx.seams {
            if next.seams.insert(id, binding).is_some() {
                return Err(TransactionError::Surface(SurfaceError::DuplicateSeam));
            }
        }
        let mut masked = BTreeSet::new();
        let edited = !tx.obstacles.is_empty();
        let seams_changed = next.seams != old.seams;
        if seams_changed {
            next.index_seams();
            next.refresh_seam_products(old, &mut tiles)?;
        }
        if !completing {
            next.update_masks(
                tx.tick,
                tx.obstacles,
                &tiles,
                &tx.motion.removals,
                &mut masked,
            )?;
        }
        if completing {
            next.publish_borders(old, &tiles, &mut masked)
                .map_err(TransactionError::Surface)?;
        } else if !tiles.is_empty() && old.seams.is_empty() && next.seams.is_empty() {
            // With no borders to validate, only the slot limit and walk bound change.
            if next.tiles.len() > u32::MAX as usize {
                return Err(TransactionError::Surface(SurfaceError::InvalidCount));
            }
            let faces = |root: &NavSnapshot<V>| -> usize {
                tiles
                    .iter()
                    .filter_map(|k| root.tiles.get(k))
                    .map(|t| t.triangles().len())
                    .sum()
            };
            next.face_count = old.face_count - faces(old) + faces(&next);
        } else if !tiles.is_empty() || seams_changed {
            next.validate_borders(old, &tiles)
                .map_err(TransactionError::Surface)?;
        }
        if !completing && (!tiles.is_empty() || seams_changed || !masked.is_empty()) {
            next.refresh_openings(old, &mut masked);
        }
        for &key in &tiles {
            next.index_overlay(key);
        }
        next.incomplete = tx.incomplete.unwrap_or(old.incomplete);
        let structural = !tiles.is_empty()
            || next.incomplete != old.incomplete
            || !tx.motion.mounts.is_empty()
            || !tx.motion.removals.is_empty();
        for id in old.next_link..tx.next_link {
            next.links
                .insert(OffMeshLinkId(id), OffMeshLinkPolicy::Closed);
        }
        next.next_link = tx.next_link;
        let link_edits = super::anchors::LinkEdits {
            descriptions: tx.links,
            policies: tx.policies,
            anchors: tx.anchors,
        };
        // Rebinding reports endpoints even when their surface products are unchanged.
        let mut link_tiles = BTreeSet::new();
        let links = next.resolve_links(
            old,
            link_edits,
            (structural && !completing) || seams_changed,
            &mut link_tiles,
        )?;
        let topology = structural || links.topology || !masked.is_empty();
        let rebuild_surface = structural || !masked.is_empty() || !policy_tiles.is_empty();
        tiles.extend(&policy_tiles);
        tiles.extend(masked);
        let delta = links.policies;
        if topology {
            next.topology = TopologyRevision(advance(old.topology.0)?);
        }
        let admission = !delta.is_empty() || !policy_tiles.is_empty();
        if admission {
            next.admission = AdmissionRevision(advance(old.admission.0)?);
        }
        let mut portals = Vec::new();
        if topology || links.rebind || admission {
            next.graph = Arc::new(RegionalGraph::update(
                old,
                &next,
                rebuild_surface.then_some(&tiles),
            )?);
            portals = next.graph.diff(&old.graph);
        } else if !moved.is_empty() {
            portals = RegionalGraph::reprice(&mut next, &links.changed);
        }
        tiles.extend(link_tiles);
        PortalDelta::include_endpoints(&portals, &mut tiles);
        if edited || topology || !moved.is_empty() || admission || tx.next_link != old.next_link {
            self.root = Arc::new(next);
            self.authority = Arc::new(());
        }
        Ok(NavPublication {
            changes: NavChangeSet {
                admission: self.root.admission,
                topology: self.root.topology,
                links: links.changed,
                pose: self.root.pose,
                moved,
                tile_keys: tiles.into_iter().collect(),
            },
            delta: PortalDelta {
                link_policies: delta,
                portals,
            },
        })
    }
}

impl PortalDelta {
    pub(super) fn include_endpoints(portals: &[PortalChange], tiles: &mut BTreeSet<TileKey>) {
        let mut include = |p: &RegionalPortal| tiles.extend([p.from.tile_key(), p.to.tile_key()]);
        for change in portals {
            match change {
                PortalChange::Added(p) | PortalChange::Removed(p) => include(p),
                PortalChange::Updated(a, b) => {
                    include(a);
                    include(b);
                }
            }
        }
    }
}
