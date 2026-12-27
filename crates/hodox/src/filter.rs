//! Area visibility and traversal admission.

use crate::identity::AgentProfile;

/// Number of addressable navigation areas.
pub const AREA_COUNT: usize = 64;
/// Index of one bit in an area mask.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavAreaId(u8);
impl NavAreaId {
    /// Validate the index before shifting the mask.
    pub fn new(index: u8) -> Option<Self> {
        (usize::from(index) < AREA_COUNT).then_some(Self(index))
    }
}

/// Allowed area bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavAreaMask(pub u64);
impl NavAreaMask {
    /// Include every defined area.
    pub const ALL: Self = Self(u64::MAX);
    /// Test one validated area index.
    pub fn contains(self, id: NavAreaId) -> bool {
        self.0 & (1 << id.0) != 0
    }
}

/// Filter applied after conservative masks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavQueryFilter {
    /// Compatible tile product.
    pub profile: AgentProfile,
    /// Traversable areas.
    pub areas: NavAreaMask,
}

/// Admission state for a typed off-mesh traversal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum OffMeshLinkPolicy {
    /// Admit new and active traversals.
    Open = 0,
    /// Allow previously committed traversals to finish.
    DrainOnly = 1,
    /// Deny admission to all traversals.
    Closed = 2,
}

impl OffMeshLinkPolicy {
    /// Check admission with commitment supplied by the host.
    pub fn permits(self, active_commitment: bool) -> bool {
        self == Self::Open || (self == Self::DrainOnly && active_commitment)
    }
}

/// How the host advances along a route segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavTraversalKind {
    /// Continuous motion over a surface.
    Surface,
    /// Host-defined link type tag.
    OffMesh(u32),
}
