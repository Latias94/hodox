//! Typed off-mesh link descriptions.
//!
//! Pass world points or island-local anchors to [`OffMeshLinkDesc::new`].
//! Navigation checks admission. The host owns a crossing from departure through
//! landing and then calls [`crate::PathCorridor::complete_next_link`].

pub use crate::filter::OffMeshKind;
use crate::{
    filter::NavAreaId,
    identity::{AgentProfile, IslandId, SurfaceKey},
};
use alloc::sync::Arc;

/// A typed endpoint pair with independently authored frames.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OffMeshLinkDesc<V> {
    /// Start endpoint in its authored frame.
    pub start: LinkAnchor<V>,
    /// End endpoint in its authored frame.
    pub end: LinkAnchor<V>,
    /// Whether the host may traverse in both directions.
    pub bidirectional: bool,
    /// Multiplier applied to the host's link cost.
    pub cost_multiplier: f64,
    /// Area assigned to the traversal.
    pub area: NavAreaId,
    /// Stable application tag.
    pub tag: u32,
    /// Host traversal implementation.
    pub traversal: OffMeshKind,
    /// Maximum snap distance and permitted world displacement of a remaining cross-island anchor.
    pub max_snap_distance: f64,
}
impl<V> OffMeshLinkDesc<V> {
    /// Bidirectional unit-cost traversal on the default area with a 0.25 snap radius.
    pub fn new(start: impl Into<LinkAnchor<V>>, end: impl Into<LinkAnchor<V>>) -> Self {
        Self {
            start: start.into(),
            end: end.into(),
            bidirectional: true,
            cost_multiplier: 1.,
            area: NavAreaId::DEFAULT,
            tag: 0,
            traversal: OffMeshKind(0),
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
    pub const fn traversal(mut self, traversal: OffMeshKind) -> Self {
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

/// Maximum number of coincident connected faces at one structural endpoint.
pub const MAX_ENDPOINT_INCIDENT_FACES: usize = 8;
/// Maximum number of ordered pairs in one direction.
pub const MAX_LINK_CROSSINGS: usize = MAX_ENDPOINT_INCIDENT_FACES * MAX_ENDPOINT_INCIDENT_FACES;

/// Structural availability before masks, carving and admission policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkBindingState {
    /// Both endpoints snapped onto compatible products.
    Active,
    /// A world-space landing has no mounted destination yet.
    WaitingForDestination,
    /// A previously registered traversal cannot currently bind.
    Suspended,
}

/// Structural endpoint binding. Visible crossings are derived from this record.
#[derive(Debug, Clone, PartialEq)]
pub struct ResolvedLink<V> {
    /// Original authored values.
    pub desc: OffMeshLinkDesc<V>,
    /// Binding availability, independent of the current carve.
    pub state: LinkBindingState,
    /// Sorted connected faces on the selected immutable products per endpoint.
    pub incident_faces: [Arc<[SurfaceKey]>; 2],
    /// Immutable product profile at each bound endpoint. Active profiles match.
    pub profiles: [Option<AgentProfile>; 2],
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
impl<V> From<V> for LinkAnchor<V> {
    fn from(point: V) -> Self {
        Self::World(point)
    }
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
