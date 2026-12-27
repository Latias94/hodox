use super::*;
use crate::{filter::NavTraversalKind, math::canonicalize_f64, seam::climb_span};
use alloc::collections::BTreeSet;

/// A rejected transaction leaves the entire published root intact.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransactionError {
    /// Another root or rollback branch is now authoritative.
    Stale,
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
    /// Changed tile and border endpoints in coordinate order.
    pub tiles: Vec<TileCoord>,
    /// Changed link identities in canonical order.
    pub links: Vec<OffMeshLinkId>,
}

/// Link policy changes (`.0`) and directed regional changes (`.1`), both in logical order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PortalDelta(
    pub Vec<(OffMeshLinkId, OffMeshLinkPolicy)>,
    pub Vec<PortalChange>,
);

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
    Mount(Arc<NavTile<V>>, Option<TileOwner>),
    Retire(Option<TileOwner>),
}

/// Candidate edits bound to the root that authorized them.
#[derive(Debug)]
pub struct NavTransaction<V> {
    token: PublicationToken,
    tiles: BTreeMap<TileCoord, TileEdit<V>>,
    seams: BTreeMap<u64, SeamBinding>,
    removed_seams: BTreeSet<u64>,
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
    /// Mount an unowned product. Replacing a product revokes incident seams
    /// unless this transaction supplies new source evidence.
    pub fn mount_tile(&mut self, coord: TileCoord, tile: Arc<NavTile<V>>) {
        self.tiles.insert(coord, TileEdit::Mount(tile, None));
    }
    /// Install a product with a streaming identity.
    pub fn mount_tile_owned(&mut self, coord: TileCoord, tile: Arc<NavTile<V>>, owner: TileOwner) {
        self.tiles.insert(coord, TileEdit::Mount(tile, Some(owner)));
    }
    /// Retire only the named occupant. Late retirements have no effect.
    pub fn retire_tile(&mut self, coord: TileCoord, expected_owner: TileOwner) {
        if let Some(edit) = self.tiles.get(&coord) {
            if matches!(edit, TileEdit::Mount(_, Some(owner)) if *owner == expected_owner) {
                self.unmount_tile(coord);
            }
            return;
        }
        self.tiles
            .insert(coord, TileEdit::Retire(Some(expected_owner)));
    }
    /// Retire a product and its incident seams and resolved links.
    pub fn unmount_tile(&mut self, coord: TileCoord) {
        self.tiles.insert(coord, TileEdit::Retire(None));
    }
    /// Bind a border after tile replacements and explicit removals.
    pub fn register_seam(&mut self, mut binding: SeamBinding) {
        binding.seam.interval = binding.seam.interval.map(canonicalize_f64);
        self.duplicate |= self.seams.insert(binding.seam.border, binding).is_some();
    }
    /// Retire both references to a border.
    pub fn remove_seam(&mut self, border_id: u64) {
        self.seams.remove(&border_id);
        self.removed_seams.insert(border_id);
    }
    /// Attach a typed description to a world-allocated link.
    pub fn upsert_link(
        &mut self,
        id: OffMeshLinkId,
        desc: OffMeshLinkDesc<V>,
        policy: OffMeshLinkPolicy,
    ) {
        self.links.insert(id, Some(desc));
        self.set_link_policy(id, policy);
    }
    /// Retire an allocated identity and its policy.
    pub fn remove_link(&mut self, id: OffMeshLinkId) {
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

fn advance(revision: u64) -> Result<u64, TransactionError> {
    revision
        .checked_add(1)
        .ok_or(TransactionError::RevisionExhausted)
}

impl<V: SurfacePoint> NavWorld<V> {
    /// Stage edits independently of the visible world.
    pub fn begin_transaction(&self) -> NavTransaction<V> {
        NavTransaction {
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
    /// Discard a transaction without publishing it.
    pub fn cancel(&self, tx: NavTransaction<V>) {
        tx.cancel();
    }
    /// Validate the final candidate before publishing any edit.
    pub fn commit(
        &mut self,
        mut tx: NavTransaction<V>,
    ) -> Result<(NavChangeSet, PortalDelta), TransactionError> {
        if !self.validate_publication_token(&tx.token) {
            return Err(TransactionError::Stale);
        }
        if tx.duplicate {
            return Err(TransactionError::Surface(SurfaceError::DuplicateSeam));
        }
        let old = &*self.root;
        tx.tiles.retain(|coord, edit| match edit {
            TileEdit::Retire(Some(owner)) => old.owners.get(coord) == Some(owner),
            TileEdit::Retire(None) => old.tiles.contains_key(coord),
            // Geometry alone cannot prove that a new product owns the old source edges.
            TileEdit::Mount(tile, owner) => {
                old.owners.get(coord) != owner.as_ref()
                    || old.tiles.get(coord) != Some(tile)
                    || old
                        .seams
                        .values()
                        .any(|b| b.tile_a == *coord || b.tile_b == *coord)
            }
        });
        if tx.tiles.is_empty()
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
            return Ok((
                NavChangeSet {
                    admission: old.admission,
                    topology: old.topology,
                    tiles: Vec::new(),
                    links: Vec::new(),
                },
                PortalDelta(Vec::new(), Vec::new()),
            ));
        }
        let mut next = old.clone();
        let mut tiles = BTreeSet::new();
        for (coord, edit) in tx.tiles {
            tiles.insert(coord);
            next.owners.remove(&coord);
            if let TileEdit::Mount(tile, owner) = edit {
                next.tiles.insert(coord, tile);
                if let Some(owner) = owner {
                    next.owners.insert(coord, owner);
                }
            } else {
                next.tiles.remove(&coord);
            }
        }
        next.seams
            .retain(|_, b| !tiles.contains(&b.tile_a) && !tiles.contains(&b.tile_b));
        for id in tx.removed_seams {
            next.seams.remove(&id);
        }
        for (id, binding) in tx.seams {
            if next.seams.insert(id, binding).is_some() {
                return Err(TransactionError::Surface(SurfaceError::DuplicateSeam));
            }
        }
        if !tiles.is_empty() || next.seams != old.seams {
            next.validate_borders().map_err(TransactionError::Surface)?;
            for (id, b) in old.seams.iter().chain(&next.seams) {
                let edge = (b.tile_a, b.edge_a);
                if old.seams.get(id) != next.seams.get(id)
                    || old.borders.get(&edge) != next.borders.get(&edge)
                {
                    tiles.extend([b.tile_a, b.tile_b]);
                }
            }
        }
        let mut changed = BTreeSet::new();
        let mut delta = Vec::new();
        next.incomplete = tx.incomplete.unwrap_or(old.incomplete);
        let mut topology = !tiles.is_empty() || next.incomplete != old.incomplete;
        for (&id, &before) in &old.links {
            let prior = old.resolved.get(&id);
            let edit = tx.links.get(&id);
            let retired =
                prior.is_some_and(|l| l.faces.iter().any(|k| !next.tiles.contains_key(&k.tile)));
            let remove = edit.is_some_and(Option::is_none) || (edit.is_none() && retired);
            if remove {
                next.links.remove(&id);
                next.resolved.remove(&id);
                changed.insert(id);
                topology = true;
                if before != OffMeshLinkPolicy::Closed {
                    delta.push((id, OffMeshLinkPolicy::Closed));
                }
                continue;
            }
            let desc = edit.copied().flatten().or_else(|| prior.map(|l| l.desc));
            if let Some(desc) = desc
                && (edit.is_some() || !tiles.is_empty())
            {
                let link = next.snap_link(desc).ok_or(TransactionError::InvalidLink)?;
                if Some(&link) != prior {
                    changed.insert(id);
                    topology = true;
                    next.resolved.insert(id, link);
                }
            }
            if let Some(&policy) = tx.policies.get(&id)
                && before != policy
            {
                next.links.insert(id, policy);
                changed.insert(id);
                delta.push((id, policy));
            }
        }
        if tx.links.keys().any(|id| !old.links.contains_key(id))
            || tx.policies.keys().any(|id| !next.links.contains_key(id))
        {
            return Err(TransactionError::UnknownLink);
        }
        for id in &changed {
            for link in old
                .resolved
                .get(id)
                .into_iter()
                .chain(next.resolved.get(id))
            {
                tiles.extend(link.faces.map(|key| key.tile));
            }
        }
        if topology {
            next.topology = TopologyRevision(advance(old.topology.0)?);
        }
        if !delta.is_empty() {
            next.admission = AdmissionRevision(advance(old.admission.0)?);
        }
        let mut portals = Vec::new();
        if topology || !delta.is_empty() {
            next.graph = Arc::new(RegionalGraph::build(&next));
            portals = next.graph.diff(&old.graph);
            self.root = Arc::new(next);
            self.authority = Arc::new(());
        }
        Ok((
            NavChangeSet {
                admission: self.root.admission,
                topology: self.root.topology,
                links: changed.into_iter().collect(),
                tiles: tiles.into_iter().collect(),
            },
            PortalDelta(delta, portals),
        ))
    }
}

impl<V: SurfacePoint> NavSnapshot<V> {
    fn validate_borders(&mut self) -> Result<(), SurfaceError> {
        if self.tiles.len() > u32::MAX as usize {
            return Err(SurfaceError::InvalidCount);
        }
        self.face_count = self.tiles.values().map(|t| t.triangles().len()).sum();
        self.borders.clear();
        for (&id, b) in &self.seams {
            let [lo, hi] = b.seam.interval;
            if b.tile_a == b.tile_b || lo == hi || ![lo, hi].iter().all(|v| (0.0..=1.).contains(v))
            {
                return Err(SurfaceError::InvalidSeam);
            }
            let edge = |coord, (face, side): (u32, u8)| {
                let t = self.tiles.get(&coord)?;
                if t.opposite()
                    .get(face as usize)?
                    .get(side as usize)?
                    .is_some()
                    || t.sheets()[face as usize] != b.seam.sheet
                {
                    return None;
                }
                let p = t.points(face);
                Some((t.profile(), p[side as usize], p[(side as usize + 1) % 3]))
            };
            let (a, p, q) = edge(b.tile_a, b.edge_a).ok_or(SurfaceError::InvalidSeam)?;
            let (c, s, r) = edge(b.tile_b, b.edge_b).ok_or(SurfaceError::InvalidSeam)?;
            if a != c {
                return Err(SurfaceError::InvalidProfile);
            }
            if p.plane() != r.plane() || q.plane() != s.plane() {
                return Err(SurfaceError::InvalidSeam);
            }
            // The authored functions may add constraints between vertices. A stale
            // profile must never authorize a jump between distant mounted floors.
            let start = r.xyz().y - p.xyz().y;
            let end = s.xyz().y - q.xyz().y;
            // Absolute climb is symmetric. Both references share one sorted
            // array in A's domain, clipped against the actual mounted floors.
            let mut spans = b.seam.admissible_intervals(a, false);
            if let Some([low, high]) = climb_span([0., 1.], [start, end], a.max_climb()) {
                spans.retain_mut(|[l, h]| {
                    *l = l.max(low);
                    *h = h.min(high);
                    *l < *h
                });
            } else {
                spans.clear();
            }
            let intervals: Arc<[[f64; 2]]> = spans.into();
            for key in [(b.tile_a, b.edge_a), (b.tile_b, b.edge_b)] {
                if self
                    .borders
                    .insert(
                        key,
                        BorderRef {
                            id,
                            reverse: key.0 == b.tile_b,
                            intervals: intervals.clone(),
                        },
                    )
                    .is_some()
                {
                    return Err(SurfaceError::DuplicateSeam);
                }
            }
        }
        Ok(())
    }
    fn snap_link(&self, mut desc: OffMeshLinkDesc<V>) -> Option<ResolvedLink<V>> {
        desc.start = canonical_point(desc.start);
        desc.end = canonical_point(desc.end);
        desc.max_snap_distance = canonicalize_f64(desc.max_snap_distance);
        let radius = desc.max_snap_distance;
        if !radius.is_finite()
            || radius < 0.
            || !desc.cost_multiplier.is_finite()
            || desc.cost_multiplier <= 0.
            || !matches!(desc.traversal, NavTraversalKind::OffMesh(_))
        {
            return None;
        }
        let snap = |p| {
            self.nearest(p, V::from_xyz(verim::DVec3::splat(radius)), None, false)
                .filter(|h| h.distance_squared <= radius * radius)
        };
        let a = snap(desc.start)?;
        let b = snap(desc.end)?;
        if self.tiles[&a.key.tile].profile() != self.tiles[&b.key.tile].profile() {
            return None;
        }
        Some(ResolvedLink {
            desc,
            faces: [a.key, b.key],
            points: [a.point, b.point].map(canonical_point),
        })
    }
}
