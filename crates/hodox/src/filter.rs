//! Area visibility and traversal admission.
//!
//! Start with [`NavQueryFilter::all`] for the exact profile of the cooked product.
//! Use [`NavAreaMask`] to exclude areas and [`NavQueryFilter::with_area_cost`]
//! to prefer one permitted route over another. A host changing the filter should
//! reconsider cached routes even if no world transaction ran.

use crate::identity::AgentProfile;

/// Number of addressable navigation areas.
pub const AREA_COUNT: usize = 64;
/// Index of one bit in an area mask.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavAreaId(u8);
impl NavAreaId {
    /// Default walkable area at index zero.
    pub const DEFAULT: Self = Self(0);
    /// Stable zero-based table index.
    pub const fn index(self) -> usize {
        self.0 as usize
    }

    /// Validate the index before shifting the mask.
    pub fn new(index: u8) -> Option<Self> {
        (usize::from(index) < AREA_COUNT).then_some(Self(index))
    }
}

/// Allowed area bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavAreaMask(pub u64);
impl NavAreaMask {
    /// Exclude all areas.
    pub const EMPTY: Self = Self(0);
    /// Include only the given area.
    pub const fn single(id: NavAreaId) -> Self {
        Self(1 << id.0)
    }
    /// Include all areas selected by either mask.
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
    /// Clear one area, preserving every other bit.
    pub const fn without(self, id: NavAreaId) -> Self {
        Self(self.0 & !Self::single(id).0)
    }
    /// Include every defined area.
    pub const ALL: Self = Self(u64::MAX);
    /// Test one validated area index.
    pub const fn contains(self, id: NavAreaId) -> bool {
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
    /// Restrict off-mesh traversal to one host implementation, or admit all kinds.
    pub off_mesh_kind: Option<OffMeshKind>,
    /// Optional per-area multipliers. `None` uses the cooked cost.
    overrides: [Option<f64>; AREA_COUNT],
}

impl NavQueryFilter {
    /// Admit every area with its cooked cost for this profile.
    pub const fn all(profile: AgentProfile) -> Self {
        Self::new(profile, NavAreaMask::ALL)
    }
    /// Construct a filter with the cooked costs of every selected area.
    pub const fn new(profile: AgentProfile, areas: NavAreaMask) -> Self {
        Self {
            profile,
            areas,
            off_mesh_kind: None,
            overrides: [None; AREA_COUNT],
        }
    }

    /// Require this traversal implementation for off-mesh crossings.
    #[must_use]
    pub const fn with_off_mesh_kind(mut self, kind: OffMeshKind) -> Self {
        self.off_mesh_kind = Some(kind);
        self
    }
    /// Check the authored traversal area and host implementation together.
    pub fn admits_link(&self, area: NavAreaId, kind: OffMeshKind) -> bool {
        self.areas.contains(area) && self.off_mesh_kind.is_none_or(|required| required == kind)
    }
    /// Return a copy with one valid override installed.
    pub fn with_area_cost(mut self, area: NavAreaId, cost: f64) -> Option<Self> {
        self.set_area_cost(area, cost).then_some(self)
    }

    /// Install a finite, strictly positive override.
    pub fn set_area_cost(&mut self, area: NavAreaId, cost: f64) -> bool {
        if !cost.is_finite() || cost <= 0.0 {
            return false;
        }
        self.overrides[usize::from(area.0)] = Some(cost);
        true
    }

    /// Select the override or the cooked cost for an area.
    pub fn effective_cost(&self, area: NavAreaId, cooked: &[f64; AREA_COUNT]) -> f64 {
        self.overrides[usize::from(area.0)].unwrap_or(cooked[usize::from(area.0)])
    }

    /// Find the least finite cost among selected areas.
    pub fn min_area_cost(&self, cooked: &[f64; AREA_COUNT]) -> Option<f64> {
        (0..AREA_COUNT as u8)
            .map(NavAreaId)
            .filter(|&id| self.areas.contains(id))
            .map(|id| self.effective_cost(id, cooked))
            .filter(|&cost| cost.is_finite() && cost > 0.0)
            .min_by(f64::total_cmp)
    }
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

/// Host-defined off-mesh traversal implementation.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct OffMeshKind(pub u32);
