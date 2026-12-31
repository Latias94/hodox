use super::{PathRequest, QueryBudget, SearchOutcome, corridor::*, push};
use crate::{
    cow::PagedCowMap,
    dynamic::*,
    filter::{NavAreaId, NavAreaMask, NavQueryFilter, OffMeshLinkPolicy},
    identity::*,
    island::*,
    link::*,
    seam::SeamBinding,
    surface::*,
};
use alloc::{collections::BTreeMap, sync::Arc, vec::Vec};
use core::borrow::Borrow;
use verim::DVec3;

mod anchors;
mod areas;
pub use areas::ResolvedSurface;
mod dependencies;
mod digest;
mod funnel;
mod hierarchy;
mod local;
pub use local::*;
mod logical;
mod motion;
mod overlap;
mod projection;
mod provisional;
mod rebuild;
mod sampling;
mod scratch;
mod search;
mod surface_motion;
pub use surface_motion::*;
mod transaction;
mod validation;
mod walk;

pub use hierarchy::*;
pub use logical::*;
pub use projection::*;
pub use provisional::ProvisionalToken;
pub use rebuild::DirtyPublication;
pub(crate) use rebuild::{intrudes, overlaps};
pub use scratch::QueryScratch;
pub use transaction::*;
pub(crate) use validation::check_clearance;
pub use walk::*;

fn static_key(coord: TileCoord) -> TileKey {
    (IslandId(0), coord)
}

/// Canonical border identity scoped to one island.
pub type SeamKey = (IslandId, u64);
type HalfEdge = (TileKey, (u32, u8));

#[derive(Debug, Clone, PartialEq)]
struct BorderRef {
    id: SeamKey,
    other: HalfEdge,
    part: u32,
    span: [f64; 2],
    elevations: [f64; 2],
    masked: bool,
    reverse: bool,
    intervals: Arc<[[f64; 2]]>,
}

/// Immutable read of a published root.
#[derive(Debug, Clone)]
pub struct NavView<O> {
    root: Arc<NavSnapshot<O>>,
}
impl<O> NavView<O> {
    /// Published admission policy, or `None` for an unallocated link.
    pub fn policy(&self, id: OffMeshLinkId) -> Option<OffMeshLinkPolicy> {
        self.root.links.get(&id).copied()
    }

    /// Mounted product in the view's local coordinate frame.
    pub fn tile(&self, coord: TileCoord) -> Option<&NavTile<O>> {
        self.root.tiles.get(&static_key(coord)).map(Arc::as_ref)
    }
    /// Mounted geometry in the specified frame.
    pub fn tile_on_island(&self, island: IslandId, coord: TileCoord) -> Option<&NavTile<O>> {
        self.root.tiles.get(&(island, coord)).map(Arc::as_ref)
    }
    /// Published island metadata, including incarnation and absolute pose.
    pub fn island(&self, id: IslandId) -> Option<&IslandRecord<O>> {
        self.root.islands.get(&id)
    }
    /// Host rebase offset. World-space query inputs and outputs remain absolute.
    pub fn origin(&self) -> &O {
        &self.root.origin
    }
    /// Published admission version.
    pub fn admission_revision(&self) -> AdmissionRevision {
        self.root.admission
    }
    /// Global pose and origin version.
    pub fn pose_revision(&self) -> PoseRevision {
        self.root.pose
    }
    /// Streaming owner, if the product was mounted with ownership checks.
    pub fn tile_owner(&self, coord: TileCoord) -> Option<TileOwner> {
        self.tile_owner_on_island(IslandId(0), coord)
    }
    /// Streaming owner on a specific island.
    pub fn tile_owner_on_island(&self, island: IslandId, coord: TileCoord) -> Option<TileOwner> {
        self.root.mounted.get(&(island, coord))?.package.owner
    }
    /// Current immutable selection, independent of any overlay.
    pub fn tile_variant(&self, coord: TileCoord) -> Option<TileVariantId> {
        self.tile_variant_on_island(IslandId(0), coord)
    }
    /// Selected package product on an island.
    pub fn tile_variant_on_island(
        &self,
        island: IslandId,
        coord: TileCoord,
    ) -> Option<TileVariantId> {
        Some(self.root.mounted.get(&(island, coord))?.variant)
    }
    /// Whether the visible product is a validated replacement.
    pub fn has_overlay(&self, coord: TileCoord) -> bool {
        self.root
            .mounted
            .get(&static_key(coord))
            .is_some_and(|m| m.overlay.is_some())
    }
    /// Physical faces excluded by the pending safety mask in this view.
    pub fn masked_faces(&self, coord: TileCoord) -> &[u32] {
        self.root
            .masks
            .get(&static_key(coord))
            .map_or(&[], Arc::as_ref)
    }
    /// All products in logical tile order.
    pub fn tiles(&self) -> &PagedCowMap<TileKey, Arc<NavTile<O>>> {
        &self.root.tiles
    }
    /// Canonical seams, keyed by border identity.
    pub fn seams(&self) -> &PagedCowMap<SeamKey, SeamBinding> {
        &self.root.seams
    }
    /// Published spans in edge A's parameter domain, including mounted height limits.
    pub fn seam_intervals(&self, border: u64) -> Option<&[[f64; 2]]> {
        self.seam_intervals_on_island(IslandId(0), border)
    }
    /// Admitted spans on the named island.
    pub fn seam_intervals_on_island(&self, island: IslandId, border: u64) -> Option<&[[f64; 2]]> {
        self.root.openings.get(&(island, border)).map(Arc::as_ref)
    }
    /// Resolved traversal and its two surface anchors.
    pub fn link(&self, id: OffMeshLinkId) -> Option<&ResolvedLink<O>> {
        self.link_binding(id)
            .filter(|l| l.state == LinkBindingState::Active)
    }
    /// Inspect a structural binding even while its landing is unavailable.
    pub fn link_binding(&self, id: OffMeshLinkId) -> Option<&ResolvedLink<O>> {
        self.root.resolved.get(&id)
    }
    /// Rebind an ordered traversal by its structural pair or an open visible pair. A bidirectional link also accepts reversed
    /// endpoints after exact matches. The smallest ID breaks remaining ties.
    pub fn find_link_by_endpoints(
        &self,
        start: SurfaceKey,
        end: SurfaceKey,
        bidirectional: bool,
        tag: u32,
        area: NavAreaId,
    ) -> Option<OffMeshLinkId> {
        self.root
            .resolved
            .iter()
            .filter_map(|(&id, l)| {
                let d = &l.desc;
                if l.state != LinkBindingState::Active
                    || (d.bidirectional, d.tag, d.area) != (bidirectional, tag, area)
                {
                    return None;
                }
                let matches = |a, b| {
                    let crossing = LinkCrossingKey {
                        link: id,
                        reverse: false,
                        from: a,
                        to: b,
                    };
                    self.root
                        .graph
                        .portals()
                        .contains_key(&PortalId::Link(crossing))
                        || (l.incident_faces[0].contains(&a) && l.incident_faces[1].contains(&b))
                };
                let reverse = !matches(start, end);
                (!reverse || (bidirectional && matches(end, start))).then_some((reverse, id))
            })
            .min()
            .map(|(_, id)| id)
    }
    /// Metadata-only lookup for unambiguous endpoint pairs. For saved routes
    /// use [`Self::find_link_by_endpoints`].
    pub fn find_link(
        &self,
        bidirectional: bool,
        tag: u32,
        area: NavAreaId,
    ) -> Option<OffMeshLinkId> {
        let mut matches = self.root.resolved.iter().filter(|(_, l)| {
            let d = &l.desc;
            l.state == LinkBindingState::Active
                && (d.bidirectional, d.tag, d.area) == (bidirectional, tag, area)
        });
        let (&first, link) = matches.next()?;
        matches
            .all(|(_, l)| l.incident_faces == link.incident_faces)
            .then_some(first)
    }
    /// Published regional graph shared with search and portal changes.
    pub fn regional_graph(&self) -> &RegionalGraph {
        &self.root.graph
    }
    /// Whether a missing connection is conclusive.
    pub fn connectivity_complete(&self) -> bool {
        !self.root.incomplete
    }
    /// Published topology version.
    pub fn topology_revision(&self) -> TopologyRevision {
        self.root.topology
    }
    /// Query bound to this immutable view.
    pub fn query(&self) -> NavQuery<'_, O> {
        NavQuery(self)
    }
}

impl<V: SurfacePoint> NavSnapshot<V> {
    fn index_overlay(&mut self, key: TileKey) {
        if let Some(m) = self.mounted.get(&key).filter(|m| m.overlay.is_some()) {
            self.overlay_bases.insert(key, m.selected().clone());
        } else if self.overlay_bases.contains_key(&key) {
            self.overlay_bases.remove(&key);
        }
    }
    fn key(&self, coord: TileKey, face: u32) -> SurfaceKey {
        SurfaceKey {
            island: coord.0,
            incarnation: self.islands[&coord.0].incarnation,
            ..self.tiles[&coord].key(coord.1, face)
        }
    }
    fn frame(&self, id: IslandId) -> IslandPose<V> {
        self.islands[&id].pose
    }
    fn world(&self, id: IslandId, p: DVec3) -> DVec3 {
        self.frame(id).local_to_world(V::from_xyz(p)).xyz()
    }
}

/// Borrowed query context for a single surface view.
#[derive(Debug)]
pub struct NavQuery<'a, O>(pub &'a NavView<O>);

/// Retained logical state. Publication authority stays with the world.
#[derive(Debug, Clone, PartialEq)]
pub struct NavSnapshot<O> {
    origin: O,
    islands: PagedCowMap<IslandId, IslandRecord<O>>,
    retired: PagedCowMap<IslandId, IslandIncarnation>,
    tiles: crate::cow::TileDirectory<O>,
    // The visible bounds of an overlay may shrink or vanish. Index just the
    // hidden selections separately for structural endpoint projection.
    overlay_bases: crate::cow::TileDirectory<O>,
    mounted: PagedCowMap<TileKey, LogicalTile<O>>,
    area_overrides: PagedCowMap<TileProductKey, areas::AreaOverrides>,
    obstacles: PagedCowMap<ObstacleId, DynamicObstacle<O>>,
    masks: PagedCowMap<TileKey, Arc<[u32]>>,
    // Derived exclusively from the canonical queue and seam directory.
    groups: PagedCowMap<CoupledGroupId, rebuild::Group>,
    schedule: PagedCowMap<(u64, u64, TileKey), CoupledGroupId>,
    incident_seams: PagedCowMap<(TileKey, u64), ()>,
    seam_masks: PagedCowMap<(SeamKey, u32), ()>,
    dirty: PagedCowMap<TileKey, DirtyWork<O>>,
    next_group: u64,
    provisional: Option<Arc<provisional::Candidate<O>>>,
    seams: PagedCowMap<SeamKey, SeamBinding>,
    openings: PagedCowMap<SeamKey, Arc<[[f64; 2]]>>,
    borders: PagedCowMap<HalfEdge, BorderRef>,
    resolved: PagedCowMap<OffMeshLinkId, ResolvedLink<O>>,
    face_count: usize,
    graph: Arc<RegionalGraph>,
    incomplete: bool,
    next_link: u64,
    links: PagedCowMap<OffMeshLinkId, OffMeshLinkPolicy>,
    topology: TopologyRevision,
    pose: PoseRevision,
    admission: AdmissionRevision,
}

impl<O: Default + Clone> Default for NavSnapshot<O> {
    fn default() -> Self {
        let mut islands = PagedCowMap::default();
        islands.insert(IslandId(0), IslandRecord::default());
        Self {
            origin: Default::default(),
            islands,
            retired: Default::default(),
            tiles: Default::default(),
            overlay_bases: Default::default(),
            mounted: Default::default(),
            area_overrides: Default::default(),
            obstacles: Default::default(),
            masks: Default::default(),
            groups: Default::default(),
            schedule: Default::default(),
            incident_seams: Default::default(),
            seam_masks: Default::default(),
            dirty: Default::default(),
            next_group: Default::default(),
            provisional: Default::default(),
            seams: Default::default(),
            openings: Default::default(),
            borders: Default::default(),
            resolved: Default::default(),
            face_count: Default::default(),
            graph: Default::default(),
            incomplete: Default::default(),
            next_link: Default::default(),
            links: Default::default(),
            topology: Default::default(),
            pose: Default::default(),
            admission: Default::default(),
        }
    }
}
impl<O> NavSnapshot<O> {
    /// Published tile directory for sharing diagnostics and immutable inspection.
    pub fn tiles(&self) -> &PagedCowMap<TileKey, Arc<NavTile<O>>> {
        &self.tiles
    }
    /// Island directory, in logical order.
    pub fn islands(&self) -> &PagedCowMap<IslandId, IslandRecord<O>> {
        &self.islands
    }
    /// All island-scoped seam records.
    pub fn seams(&self) -> &PagedCowMap<SeamKey, SeamBinding> {
        &self.seams
    }
    fn masked(&self, coord: TileKey, face: u32) -> bool {
        self.masks
            .get(&coord)
            .is_some_and(|m| m.binary_search(&face).is_ok())
    }
}

/// World-local writer with copy-on-write state.
#[derive(Debug)]
pub struct NavWorld<O> {
    root: Arc<NavSnapshot<O>>,
    authority: Arc<()>,
    decision: Option<ProvisionalToken>,
}
impl<O: Default + Clone> Default for NavWorld<O> {
    fn default() -> Self {
        Self {
            root: Arc::default(),
            authority: Arc::new(()),
            decision: None,
        }
    }
}

impl<O: Default + Clone> NavWorld<O> {
    /// Create an empty world with the static island mounted.
    pub fn new() -> Self {
        Self::default()
    }
}
impl<O: Clone> NavWorld<O> {
    /// Create an immutable read epoch for the current root.
    pub fn view(&self) -> NavView<O> {
        NavView {
            root: self.root.clone(),
        }
    }

    /// Issue authority for staged work against this root.
    pub fn issue_publication_token(&self) -> PublicationToken {
        PublicationToken(self.authority.clone())
    }

    /// Validate ownership by allocation identity, including after restoration.
    pub fn validate_publication_token(&self, token: &PublicationToken) -> bool {
        Arc::ptr_eq(&self.authority, &token.0)
    }

    /// Retain the logical state by sharing the immutable root.
    pub fn capture(&self) -> Arc<NavSnapshot<O>> {
        self.root.clone()
    }

    /// Restore the retained state on a new branch.
    pub fn restore(&mut self, snapshot: &Arc<NavSnapshot<O>>) {
        self.root = snapshot.clone();
        self.decision = snapshot
            .provisional
            .as_ref()
            .map(|_| ProvisionalToken::fresh());
        self.authority = Arc::new(());
    }
    // Origin shifts must also apply to a pending successor.
    fn edit_metadata(&mut self, edit: impl Fn(&mut NavSnapshot<O>)) {
        self.authority = Arc::new(());
        let state = Arc::make_mut(&mut self.root);
        edit(state);
        if let Some(mut gate) = state.provisional.take() {
            let candidate = Arc::make_mut(&mut gate);
            candidate.prior = Arc::new(state.clone());
            edit(Arc::make_mut(&mut candidate.after));
            state.provisional = Some(gate);
        }
    }

    /// Reserve a closed slot immediately outside a provisional gate. Returns `None`
    /// while a decision is pending or on exhaustion. Prefer [`NavTransaction::create_link`].
    pub fn allocate_link_id(&mut self) -> Option<OffMeshLinkId> {
        if self.root.provisional.is_some() {
            return None;
        }
        let id = OffMeshLinkId(self.root.next_link);
        let next = id.0.checked_add(1)?;
        self.edit_metadata(|state| {
            state.next_link = next;
            state.links.insert(id, OffMeshLinkPolicy::Closed);
        });
        Some(id)
    }
}

macro_rules! dimension {
    ($feat:literal,$world:ident,$view:ident,$query:ident,$snapshot:ident,$vec:ty,$domain:literal) => {
        /// Mutable owner of dimension-specific surface state.
        #[cfg_attr(docsrs, doc(cfg(feature = $feat)))]
        pub type $world = NavWorld<$vec>;
        /// Immutable dimension-specific read epoch.
        #[cfg_attr(docsrs, doc(cfg(feature = $feat)))]
        pub type $view = NavView<$vec>;
        /// Query bound to a dimension-specific read epoch.
        #[cfg_attr(docsrs, doc(cfg(feature = $feat)))]
        pub type $query<'a> = NavQuery<'a, $vec>;
        /// Shared immutable copy-on-write snapshot root.
        #[cfg_attr(docsrs, doc(cfg(feature = $feat)))]
        pub type $snapshot = NavSnapshot<$vec>;
        #[cfg_attr(docsrs, doc(cfg(feature = $feat)))]
        impl NavWorld<$vec> {
            /// Set an absolute binary64 origin. Reject invalid or exhausted updates atomically.
            pub fn shift_origin(&mut self, origin: $vec) -> bool {
                if !origin.is_finite() {
                    return false;
                }
                if self.root.origin == origin {
                    return true;
                }
                if self.root.pose.0 == u64::MAX
                    || self
                        .root
                        .provisional
                        .as_ref()
                        .is_some_and(|c| c.after.pose.0 == u64::MAX)
                {
                    return false;
                };
                self.edit_metadata(|state| {
                    state.origin = canonical_point(origin);
                    state.pose.0 += 1;
                });
                true
            }
            /// Convert absolute coordinates before any precision reduction.
            pub fn to_local(&self, world: $vec) -> $vec {
                world - self.root.origin
            }
            /// Hash the same logical fields as `capture_with_digest`.
            pub fn digest(&self) -> [u8; 32] {
                self.root.digest($domain)
            }
            /// Capture and hash every future-affecting field in logical order.
            pub fn capture_with_digest(&self) -> (Arc<NavSnapshot<$vec>>, [u8; 32]) {
                (self.capture(), self.digest())
            }
        }
    };
}

#[cfg(feature = "2d")]
dimension!(
    "2d",
    NavWorld2d,
    NavView2d,
    NavQuery2d,
    NavSnapshot2d,
    verim::DVec2,
    "hodox.world.2d.v2"
);
#[cfg(feature = "3d")]
dimension!(
    "3d",
    NavWorld3d,
    NavView3d,
    NavQuery3d,
    NavSnapshot3d,
    verim::DVec3,
    "hodox.world.3d.v2"
);

#[cfg(all(test, feature = "2d"))]
mod tests;

#[cfg(test)]
mod query_tests;
