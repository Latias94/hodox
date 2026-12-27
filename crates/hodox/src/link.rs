//! Typed off-mesh link descriptions.

use crate::{
    filter::{NavAreaId, NavTraversalKind},
    identity::SurfaceKey,
};

/// A typed endpoint pair in the same local frame as the tiles.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OffMeshLinkDesc<V> {
    /// Start endpoint in local coordinates.
    pub start: V,
    /// End endpoint in local coordinates.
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
    /// Maximum endpoint snapping distance.
    pub max_snap_distance: f64,
}

/// Mounted endpoint pair with logical identities for save rebinding.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ResolvedLink<V> {
    /// Original authored values.
    pub desc: OffMeshLinkDesc<V>,
    /// Snapped start and end faces.
    pub faces: [SurfaceKey; 2],
    /// Snapped start and end positions in local coordinates.
    pub points: [V; 2],
}

/// Planar traversal description.
#[cfg(feature = "2d")]
pub type OffMeshLinkDesc2d = OffMeshLinkDesc<verim::DVec2>;
/// Spatial traversal description.
#[cfg(feature = "3d")]
pub type OffMeshLinkDesc3d = OffMeshLinkDesc<verim::DVec3>;
