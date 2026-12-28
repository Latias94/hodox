//! Typed off-mesh link descriptions.
//!
//! Pass plain world points to [`crate::NavTransaction::upsert_link`] or use
//! [`LinkAnchor`] with [`crate::NavTransaction::upsert_anchored_link`].
//! Navigation checks admission. The host owns a crossing from departure through
//! landing and then calls [`crate::PathCorridor::complete_next_link`].

use crate::{
    filter::{NavAreaId, NavTraversalKind},
    identity::{IslandId, SurfaceKey},
};

/// A typed endpoint pair. Plain coordinates use the world frame. Use
/// `OffMeshLinkDesc<LinkAnchor<V>>` to pin either endpoint to a local frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OffMeshLinkDesc<V> {
    /// Start endpoint in its authored frame.
    pub start: V,
    /// End endpoint in its authored frame.
    pub end: V,
    /// Whether the host may traverse in both directions.
    pub bidirectional: bool,
    /// Multiplier applied to the host's link cost.
    pub cost_multiplier: f64,
    /// Area assigned to the traversal.
    pub area: NavAreaId,
    /// Stable application tag.
    pub tag: u32,
    /// Host traversal implementation.
    pub traversal: NavTraversalKind,
    /// Maximum snap distance and permitted world displacement of a remaining cross-island anchor.
    pub max_snap_distance: f64,
}
impl<V> OffMeshLinkDesc<V> {
    /// Bidirectional unit-cost traversal on the default area with a 0.25 snap radius.
    pub const fn new(start: V, end: V) -> Self {
        Self {
            start,
            end,
            bidirectional: true,
            cost_multiplier: 1.,
            area: NavAreaId::DEFAULT,
            tag: 0,
            traversal: NavTraversalKind::OffMesh(0),
            max_snap_distance: 0.25,
        }
    }
    /// Enable or disable reverse traversal.
    #[must_use]
    pub const fn bidirectional(mut self, bidirectional: bool) -> Self {
        self.bidirectional = bidirectional;
        self
    }
    /// Set the positive traversal cost multiplier.
    #[must_use]
    pub const fn cost_multiplier(mut self, cost_multiplier: f64) -> Self {
        self.cost_multiplier = cost_multiplier;
        self
    }
    /// Select the traversal area.
    #[must_use]
    pub const fn area(mut self, area: NavAreaId) -> Self {
        self.area = area;
        self
    }
    /// Assign the host tag.
    #[must_use]
    pub const fn tag(mut self, tag: u32) -> Self {
        self.tag = tag;
        self
    }
    /// Set the host traversal implementation.
    #[must_use]
    pub const fn traversal(mut self, traversal: NavTraversalKind) -> Self {
        self.traversal = traversal;
        self
    }
    /// Set the maximum allowed endpoint displacement.
    #[must_use]
    pub const fn max_snap_distance(mut self, max_snap_distance: f64) -> Self {
        self.max_snap_distance = max_snap_distance;
        self
    }
}

/// Mounted endpoint pair with logical identities for save rebinding.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ResolvedLink<V> {
    /// Original authored values.
    pub desc: OffMeshLinkDesc<V>,
    /// Snapped start and end faces.
    pub faces: [SurfaceKey; 2],
    /// Authoring frames, retained to re-evaluate world anchors after motion.
    pub anchors: [LinkAnchor<V>; 2],
    /// Snapped positions in the respective island-local frames.
    pub local_points: [V; 2],
    /// Snapped start and end positions in absolute world coordinates.
    pub points: [V; 2],
}

/// Planar traversal description.
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type OffMeshLinkDesc2d = OffMeshLinkDesc<verim::DVec2>;
/// Spatial traversal description.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type OffMeshLinkDesc3d = OffMeshLinkDesc<verim::DVec3>;

/// Endpoint authoring frame. Only a world anchor can change its island on motion.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LinkAnchor<V> {
    /// Absolute position resolved against all mounted products.
    World(V),
    /// Position pinned to a single local frame.
    IslandLocal {
        /// Owning island.
        island: IslandId,
        /// Position relative to the island origin.
        point: V,
    },
}
impl<V: Copy> LinkAnchor<V> {
    pub(crate) fn parts(self) -> (Option<IslandId>, V) {
        match self {
            Self::World(p) => (None, p),
            Self::IslandLocal { island, point } => (Some(island), point),
        }
    }
}
/// Planar anchor.
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type LinkAnchor2d = LinkAnchor<verim::DVec2>;
/// Spatial anchor.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type LinkAnchor3d = LinkAnchor<verim::DVec3>;

impl<V: crate::SurfacePoint> ResolvedLink<V> {
    /// Current absolute crossing length.
    pub fn distance(&self) -> f64 {
        (self.points[1].xyz() - self.points[0].xyz()).length()
    }
}
