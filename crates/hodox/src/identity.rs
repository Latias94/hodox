//! Logical names, physical handles and branch-local publication authority.
//!
//! Persist [`SurfaceKey`] for rebinding. Resolve a [`PolyHandle`] only in the
//! view that issued it. Keep [`PublicationToken`] with its work item and reject
//! late results after restore, even when all logical keys still match.

use alloc::sync::Arc;

macro_rules! id {
    ($name:ident, $ty:ty, $doc:literal) => {
        #[doc=$doc]
        #[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub $ty);
    };
}
id!(IslandId, u64, "Stable source island identifier.");
id!(
    IslandIncarnation,
    u64,
    "Distinguishes successive occupants of an island identity."
);
id!(TileEpoch, u64, "Revision of an individual tile's contents.");
id!(SurfaceSheetId, u32, "Walkable sheet within a tile.");
id!(
    LogicalFaceId,
    u64,
    "Source face identity independent of physical placement."
);
id!(OffMeshLinkId, u64, "World-local link identity.");
id!(TopologyRevision, u64, "Revision of the surface topology.");
id!(PoseRevision, u64, "Revision of spatial transforms.");
id!(AdmissionRevision, u64, "Revision of traversal rules.");
id!(
    TileVariantId,
    u16,
    "Package-local selection; zero denotes the mounted base."
);
id!(ObstacleId, u64, "Caller-assigned stable obstacle identity.");
id!(CoupledGroupId, u64, "Coupled rebuild input revision.");

/// Signed tile grid coordinates in canonical axis order.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TileCoord(pub i32, pub i32);

/// Canonical product key identifying one immutable tile variant on an island.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TileProductKey {
    /// Source island.
    pub island: IslandId,
    /// Local tile coordinates.
    pub coord: TileCoord,
    /// Package-local variant selection.
    pub variant: TileVariantId,
}

impl TileProductKey {
    /// Island-scoped tile address without variant selection.
    pub const fn tile_key(self) -> (IslandId, TileCoord) {
        (self.island, self.coord)
    }
}

/// Stable reference to one authored triangle inside an immutable tile product.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BaseFaceRef {
    /// Owning immutable tile product.
    pub product: TileProductKey,
    /// Zero-based authored triangle index inside the product.
    pub face: u32,
}

/// Unambiguous identity for one directed off-mesh link crossing between surfaces.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct LinkCrossingKey {
    /// Owning world-local off-mesh link identity.
    pub link: OffMeshLinkId,
    /// True when traversing from `end` to `start`.
    pub reverse: bool,
    /// Departure surface for this crossing direction.
    pub from: SurfaceKey,
    /// Arrival surface for this crossing direction.
    pub to: SurfaceKey,
}

/// Lexicographic key for save rebinding and deterministic search ties.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SurfaceKey {
    /// Source island.
    pub island: IslandId,
    /// Occupant identity.
    pub incarnation: IslandIncarnation,
    /// Local tile coordinates.
    pub tile: TileCoord,
    /// Connected surface layer.
    pub sheet: SurfaceSheetId,
    /// Logical face within the layer.
    pub face: LogicalFaceId,
}

impl SurfaceKey {
    /// Island-scoped directory key.
    pub fn tile_key(self) -> (IslandId, TileCoord) {
        (self.island, self.tile)
    }
}

/// Opaque allocation identity retained for as long as a view handle exists.
#[derive(Debug, Clone, Default)]
pub struct ViewEpoch(pub(crate) Arc<()>);

/// Compact physical index. Only the view can pair it with an epoch and resolve it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct PolyHandle(pub(crate) u64);

/// Branch-local authorization, deliberately excluded from logical state hashes.
#[derive(Debug, Clone)]
pub struct PublicationToken(pub(crate) Arc<()>);

/// Validated dimensions for one tile product.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AgentProfile {
    radius: f64,
    height: f64,
    max_climb: f64,
    max_slope_rad: f64,
}

impl AgentProfile {
    /// A 1.8 m humanoid with a 0.35 m radius, 0.45 m step and 45 degree slope limit.
    pub const fn humanoid_default() -> Self {
        Self {
            radius: 0.35,
            height: 1.8,
            max_climb: 0.45,
            max_slope_rad: core::f64::consts::FRAC_PI_4,
        }
    }
    /// Accept finite dimensions (`radius > 0`, `height > 0`, `max_climb >= 0`, `max_slope_rad > 0`).
    /// Canonicalizes `-0.0` climb to `+0.0`.
    pub fn new(radius: f64, height: f64, max_climb: f64, max_slope_rad: f64) -> Option<Self> {
        let valid = radius.is_finite()
            && radius > 0.0
            && height.is_finite()
            && height > 0.0
            && max_climb.is_finite()
            && max_climb >= 0.0
            && max_slope_rad.is_finite()
            && max_slope_rad > 0.0;
        valid.then(|| Self {
            radius,
            height,
            max_climb: crate::math::canonicalize_f64(max_climb),
            max_slope_rad,
        })
    }

    /// Footprint radius.
    pub fn radius(self) -> f64 {
        self.radius
    }

    /// Required vertical clearance.
    pub fn height(self) -> f64 {
        self.height
    }

    /// Maximum step height.
    pub fn max_climb(self) -> f64 {
        self.max_climb
    }

    /// Maximum slope angle in radians.
    pub fn max_slope_rad(self) -> f64 {
        self.max_slope_rad
    }
}

/// Interpretation of wall coordinates supplied to local avoidance.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WallClearanceConvention {
    /// Physical wall, requiring radius inflation.
    SolidBoundary,
    /// Agent-center boundary with radius already accounted for.
    ErodedAgentCenter,
}

impl PartialEq for ViewEpoch {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl Eq for ViewEpoch {}
impl PartialEq for PublicationToken {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl Eq for PublicationToken {}
