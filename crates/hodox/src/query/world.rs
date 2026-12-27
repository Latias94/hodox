use super::{PathRequest, QueryBudget, SearchOutcome, corridor::*, push};
use crate::{
    filter::{NavAreaId, NavAreaMask, NavQueryFilter, OffMeshLinkPolicy},
    identity::*,
    link::*,
    seam::SeamBinding,
    surface::*,
};
use alloc::{collections::BTreeMap, sync::Arc, vec::Vec};
use core::borrow::Borrow;
use verim::DVec3;

mod digest;
mod funnel;
mod hierarchy;
mod projection;
mod sampling;
mod scratch;
mod search;
mod transaction;
mod walk;

pub use hierarchy::*;
pub use projection::*;
pub use scratch::QueryScratch;
pub use transaction::*;
pub use walk::*;

type HalfEdge = (TileCoord, (u32, u8));

#[derive(Debug, Clone, PartialEq)]
struct BorderRef {
    id: u64,
    reverse: bool,
    intervals: Arc<[[f64; 2]]>,
}

/// The physical index and its unforgeable view binding travel together.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ViewPoly {
    epoch: ViewEpoch,
    handle: PolyHandle,
}

/// Immutable read of a published root. Clones share a view epoch.
#[derive(Debug, Clone)]
pub struct NavView<O> {
    epoch: ViewEpoch,
    root: Arc<NavSnapshot<O>>,
}
impl<O> NavView<O> {
    /// Bind physical indices to this view for later resolution.
    pub fn bind(&self, tile_slot: u32, poly_index: u32) -> ViewPoly {
        ViewPoly {
            epoch: self.epoch.clone(),
            handle: PolyHandle((u64::from(tile_slot) << 32) | u64::from(poly_index)),
        }
    }

    /// Recover indices only for a handle issued by this view.
    pub fn resolve(&self, bound: &ViewPoly) -> Option<(u32, u32)> {
        (self.epoch == bound.epoch)
            .then_some(((bound.handle.0 >> 32) as u32, bound.handle.0 as u32))
    }

    /// Published admission policy, or `None` for an unallocated link.
    pub fn policy(&self, id: OffMeshLinkId) -> Option<OffMeshLinkPolicy> {
        self.root.links.get(&id).copied()
    }

    /// Mounted product in the view's local coordinate frame.
    pub fn tile(&self, coord: TileCoord) -> Option<&NavTile<O>> {
        self.root.tiles.get(&coord).map(Arc::as_ref)
    }
    /// Streaming owner, if the product was mounted with ownership checks.
    pub fn tile_owner(&self, coord: TileCoord) -> Option<TileOwner> {
        self.root.owners.get(&coord).copied()
    }
    /// All products in logical tile order.
    pub fn tiles(&self) -> &BTreeMap<TileCoord, Arc<NavTile<O>>> {
        &self.root.tiles
    }
    /// Canonical seams, keyed by border identity.
    pub fn seams(&self) -> &BTreeMap<u64, SeamBinding> {
        &self.root.seams
    }
    /// Published spans in edge A's parameter domain, including mounted height limits.
    pub fn seam_intervals(&self, border: u64) -> Option<&[[f64; 2]]> {
        let b = self.root.seams.get(&border)?;
        Some(&self.root.borders[&(b.tile_a, b.edge_a)].intervals)
    }
    /// Resolved traversal and its two surface anchors.
    pub fn link(&self, id: OffMeshLinkId) -> Option<&ResolvedLink<O>> {
        self.root.resolved.get(&id)
    }
    /// Rebind an ordered traversal. A bidirectional link also accepts reversed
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
                if (d.bidirectional, d.tag, d.area) != (bidirectional, tag, area) {
                    return None;
                }
                let reverse = l.faces != [start, end];
                (!reverse || (bidirectional && l.faces == [end, start])).then_some((reverse, id))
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
            (d.bidirectional, d.tag, d.area) == (bidirectional, tag, area)
        });
        let (&first, link) = matches.next()?;
        matches.all(|(_, l)| l.faces == link.faces).then_some(first)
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

/// Borrowed query context for a single surface view.
#[derive(Debug)]
pub struct NavQuery<'a, O>(pub &'a NavView<O>);

/// Retained logical state. Publication authority stays with the world.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct NavSnapshot<O> {
    origin: O,
    tiles: BTreeMap<TileCoord, Arc<NavTile<O>>>,
    owners: BTreeMap<TileCoord, TileOwner>,
    seams: BTreeMap<u64, SeamBinding>,
    borders: BTreeMap<HalfEdge, BorderRef>,
    resolved: BTreeMap<OffMeshLinkId, ResolvedLink<O>>,
    face_count: usize,
    graph: Arc<RegionalGraph>,
    incomplete: bool,
    next_link: u64,
    links: BTreeMap<OffMeshLinkId, OffMeshLinkPolicy>,
    topology: TopologyRevision,
    pose: PoseRevision,
    admission: AdmissionRevision,
}

/// World-local writer with copy-on-write state.
#[derive(Debug)]
pub struct NavWorld<O> {
    root: Arc<NavSnapshot<O>>,
    authority: Arc<()>,
}
impl<O: Default> Default for NavWorld<O> {
    fn default() -> Self {
        Self {
            root: Arc::default(),
            authority: Arc::new(()),
        }
    }
}

impl<O: Clone> NavWorld<O> {
    /// Create an immutable read epoch for the current root.
    pub fn view(&self) -> NavView<O> {
        NavView {
            epoch: ViewEpoch::default(),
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
        self.authority = Arc::new(());
    }
    fn edit(&mut self) -> &mut NavSnapshot<O> {
        self.authority = Arc::new(());
        Arc::make_mut(&mut self.root)
    }

    /// Allocate an initially closed link. Exhaustion leaves state unchanged.
    pub fn allocate_link_id(&mut self) -> Option<OffMeshLinkId> {
        let id = OffMeshLinkId(self.root.next_link);
        let next = id.0.checked_add(1)?;
        let state = self.edit();
        state.next_link = next;
        state.links.insert(id, OffMeshLinkPolicy::Closed);
        Some(id)
    }
}

macro_rules! dimension {
    ($world:ident,$view:ident,$query:ident,$vec:ty,$domain:literal) => {
        /// Mutable owner of dimension-specific surface state.
        pub type $world = NavWorld<$vec>;
        /// Immutable dimension-specific read epoch.
        pub type $view = NavView<$vec>;
        /// Query bound to a dimension-specific read epoch.
        pub type $query<'a> = NavQuery<'a, $vec>;
        impl NavWorld<$vec> {
            /// Set an absolute binary64 origin. Reject invalid or exhausted updates atomically.
            pub fn shift_origin(&mut self, origin: $vec) -> bool {
                if !origin.is_finite() {
                    return false;
                }
                if self.root.origin == origin {
                    return true;
                }
                let Some(next) = self.root.pose.0.checked_add(1) else {
                    return false;
                };
                let state = self.edit();
                state.origin = canonical_point(origin);
                state.pose = PoseRevision(next);
                true
            }
            /// Convert absolute coordinates before any precision reduction.
            pub fn to_local(&self, world: $vec) -> $vec {
                world - self.root.origin
            }
            /// Capture and hash every future-affecting field in logical order.
            pub fn capture_with_digest(&self) -> (Arc<NavSnapshot<$vec>>, [u8; 32]) {
                (self.capture(), self.root.digest($domain))
            }
        }
    };
}

#[cfg(feature = "2d")]
dimension!(
    NavWorld2d,
    NavView2d,
    NavQuery2d,
    verim::DVec2,
    "hodox.world.2d.v1"
);
#[cfg(feature = "3d")]
dimension!(
    NavWorld3d,
    NavView3d,
    NavQuery3d,
    verim::DVec3,
    "hodox.world.3d.v1"
);
