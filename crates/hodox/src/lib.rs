//! Deterministic pathfinding on 2D and 3D walkable surfaces, with moving islands,
//! incremental carving and copy-on-write rollback.
//!
//! [Website](https://frankorz.com/hodox/) · [Interactive sandbox](https://frankorz.com/hodox/sandbox/) ·
//! [Source](https://github.com/Latias94/hodox) · [Host integration](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md)
//!
//! Enable `2d`, `3d` or both. The runtime uses `no_std` with `alloc`. The host owns
//! the clock, motion and history ring. Each simulation worker enters a
//! [`DeterministicFpGuard`](prelude::DeterministicFpGuard) for its part of each tick.
//!
//! ```text
//! hodox-bake  ->  hodox-cook  ->  hodox                       ->  hodox-avoid
//! offline         HODXBN v1       NavWorld2d / NavWorld3d         ORCA
//! contours        tilemaps        + NavSnapshot (CoW)             agent / scene
//! voxelization    seams           + Tier 0/1 edits + NavIsland    / batch
//!                                 view -> corridor -> walls
//!
//! hodox-grid (standalone discrete square/hex A*, JPS, ranges, FOV, FlowField)
//! ```
//!
//! Submit edits through a `NavTransaction`, then plan and trace against one
//! immutable `NavView`. A path includes pulled corners and explicit off-mesh
//! link actions. Keep the `PathCorridor` to validate the remaining suffix on
//! later ticks—inspect endpoints on hot ticks with `first_surface`,
//! `last_surface`, `local_goal`, `layer` and `remaining_len` without cloning,
//! and call `reserve_for` after cloning from a checkpoint. Rebase wall
//! fragments via `NavWallSegment::try_rebase_f32` before local avoidance, then
//! verify proposed motion with `move_along_surface`.
//!
//! # Feature flags and edit tiers
//!
//! All features are additive and disabled by default (`default = []`):
//!
//! | Feature | Enables |
//! | --- | --- |
//! | `2d` | Planar XY navigation (`hodox::d2::prelude::*`, `NavWorld2d`). |
//! | `3d` | Walkable XZ + elevation Y navigation (`hodox::d3::prelude::*`, `NavWorld3d`). |
//! | `std` | Forwards `verim/std` runtime SIMD detection. |
//!
//! Prefer the lightest mutation tier that models a change: Tier 0 prebaked
//! variants (`set_tile_variant`) for doors/breaches, sparse CoW `area_overrides`
//! (`set_face_area` / `set_surface_area`) for cost or permission changes, and
//! clean-slate exact-rational Tier 1 carving (`upsert_obstacle` +
//! `step_tier1_carving_at`) for dynamic geometry.
//!
//! # Coordinate conventions
//!
//! | Feature | Position | Positive yaw in radians |
//! | --- | --- | --- |
//! | `2d` | XY plane, `DVec2` | Counterclockwise about +Z, +X turns toward +Y |
//! | `3d` | XZ ground with +Y up, `DVec3` | Right-handed about +Y, +X turns toward −Z |
//!
//! Convert engine axes once at the import boundary. Screen coordinates often grow
//! downward. A 3D probe needs the intended floor's Y even when two floors share XZ.
//! World positions stay in `f64` until the host subtracts a nearby batch origin.
//!
//! # Walk across a room (`2d`)
//!
//! ```
//! # #[cfg(feature = "2d")]
//! # {
//! use hodox::d2::prelude::*;
//!
//! let _guard = DeterministicFpGuard::enter();
//! let profile = AgentProfile::humanoid_default();
//! let tile = NavTile2d::from_triangles(
//!     [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y].map(|p| p * 4.),
//!     [[0, 1, 2], [0, 2, 3]], profile, WallClearanceConvention::SolidBoundary,
//! ).unwrap();
//! let mut world = NavWorld2d::new();
//! let mut tx = world.begin_transaction();
//! tx.mount_tile(TileCoord(0, 0), tile);
//! world.commit(tx).unwrap();
//!
//! let view = world.view();
//! let mut scratch = QueryScratch::with_capacity(32, 8);
//! let mut path = PathOutput2d::with_capacity(8);
//! let status = view.query().find_path(
//!     DVec2::new(1., 3.), DVec2::new(3., 1.), NavQueryFilter::all(profile),
//!     QueryBudget(512), &mut scratch, &mut path,
//! );
//! assert_eq!(status, SearchOutcome::Complete);
//! assert_eq!(path.corridor.remaining_len(), 2);
//! assert!(path.corridor.first_surface().is_some());
//! assert_eq!(path.corridor.local_goal(), verim::DVec3::new(3., 0., 1.));
//! path.clear(); // Cancel the route and reuse the same buffers next tick.
//! assert!(path.corridor.is_empty() && path.steps.capacity() >= 8);
//! # }
//! ```
//!
//! # Project onto a ramp (`3d`)
//!
//! ```
//! # #[cfg(feature = "3d")]
//! # {
//! use hodox::d3::prelude::*;
//!
//! let _guard = DeterministicFpGuard::enter();
//! let profile = AgentProfile::humanoid_default();
//! let ramp = NavTile3d::from_triangles(
//!     [DVec3::ZERO, DVec3::new(4., 2., 0.), DVec3::Z * 4.],
//!     [[0, 1, 2]], profile, WallClearanceConvention::SolidBoundary,
//! ).unwrap();
//! let mut world = NavWorld3d::new();
//! let mut tx = world.begin_transaction();
//! tx.mount_tile(TileCoord(0, 0), ramp);
//! world.commit(tx).unwrap();
//!
//! let view = world.view();
//! let filter = NavQueryFilter::all(profile);
//! let hit = view.query().nearest_surface(
//!     DVec3::new(1., 0.6, 1.), DVec3::Y * 0.25, filter,
//! ).unwrap();
//! assert_eq!(hit.point.y, 0.5);
//! let trace = view.query().nav_raycast(hit.point, DVec3::new(2., 0., 1.), filter);
//! assert_eq!(trace.outcome, NavRaycastOutcome::Clear);
//! assert_eq!(trace.position.y, 1.);
//! # }
//! ```
//!
//! # Module guide
//!
//! | Module | Start here to… |
//! | --- | --- |
//! | [`prelude`] | Import shared types and every enabled facade. |
//! | [`query`] | Publish transactions, capture snapshots, find paths and trace steps. |
//! | [`cow`] | Inspect page sharing and diff persistent maps. |
//! | [`seam`] | Prove border connectivity and test climb intervals. |
//! | [`filter`] | Set areas, costs and traversal policy. |
//! | [`identity`] | Separate persistent keys from publication rights. |
//! | [`wire`] | Bound HODX frames and cumulative decoding work. |
//! | [`hash`] | Frame canonical fields for domain-separated BLAKE3 digests. |
//! | [`math`] | Canonicalize scalars and evaluate orientation. |
#![cfg_attr(feature = "2d", doc = "| [`d2`] | Work in XY with `d2::prelude::*`. |")]
#![cfg_attr(
    feature = "3d",
    doc = "| [`d3`] | Work on elevated sheets with `d3::prelude::*`. |"
)]
#![cfg_attr(
    any(feature = "2d", feature = "3d"),
    doc = "| [`surface`] | Validate indexed triangles and choose wall clearance. |
| [`dynamic`] | Select prebaked variants or queue obstacle changes. |
| [`carve`] | Limit Tier 1 construction and inspect deferred groups. |
| [`island`] | Transform points and directions on a moving deck. |
| [`link`] | Pin traversal endpoints to world or island coordinates. |
| [`spatial`] | Understand the bounds index behind local queries. |"
)]
#![forbid(unsafe_code)]
#![no_std]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![doc(
    html_logo_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark-512.png",
    html_favicon_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark.svg"
)]

extern crate alloc;

#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub mod carve;
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub use carve::*;
pub mod cow;
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub mod dynamic;
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub use dynamic::*;
pub mod filter;
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub mod geometry;
pub mod hash;
pub mod identity;
pub mod math;
pub mod query;
pub mod seam;
pub mod spatial;
pub mod wire;

pub use query::*;

#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub mod island;
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub mod link;
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub mod surface;
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub use {island::*, link::*, surface::*};

/// Math types and floating-point controls used by this build.
pub use verim;

/// Common host types and all enabled surface facades.
pub mod prelude {
    #[cfg(any(feature = "2d", feature = "3d"))]
    pub use crate::{
        CarveBudget, CarveFailure, CorridorEntry, CorridorMoveOutcome, CorridorState,
        CorridorStatus, CorridorVisitState, DeferredCarve, LinkBindingState, LocalQueryOutcome,
        MultiGoalSearchResult, NavPathStep, NavPublication, PathCorridor, QueryCapacityError,
        QueryScratch, ReachableSampleResult, RebasedWall, ReplacementFaceOrigins, SurfaceCrossing,
        SurfaceLocation, SurfaceMotionMode, SurfaceMotionOutcome, SurfaceMotionRequest,
        SurfaceMotionResult, SurfaceVisit, TileKey, WallDistanceResult,
    };
    #[cfg(feature = "2d")]
    pub use crate::{
        DynamicObstacle2d, IslandPose2d, LinkAnchor2d, NavRaycastResult2d, NavSnapshot2d,
        NavTile2d, NavWallSegment2d, NavWorld2d, OffMeshLinkDesc2d, PathOutput2d,
        SurfaceLocation2d, SurfaceMotionRequest2d, SurfaceProjection2d, TilePackage2d,
    };
    #[cfg(feature = "3d")]
    pub use crate::{
        DynamicObstacle3d, IslandPose3d, LinkAnchor3d, NavRaycastResult3d, NavSnapshot3d,
        NavTile3d, NavWallSegment3d, NavWorld3d, OffMeshLinkDesc3d, PathOutput3d,
        SurfaceLocation3d, SurfaceMotionRequest3d, SurfaceProjection3d, TilePackage3d,
    };
    pub use crate::{
        NavRaycastOutcome, PathRequest, QueryBudget, SearchOutcome,
        filter::{NavAreaId, NavAreaMask, NavQueryFilter, OffMeshKind, OffMeshLinkPolicy},
        identity::{
            AgentProfile, BaseFaceRef, IslandId, LinkCrossingKey, ObstacleId, OffMeshLinkId,
            SurfaceKey, TileCoord, TileProductKey, TileVariantId, WallClearanceConvention,
        },
    };
    pub use verim::fp_guard::DeterministicFpGuard;
}

/// Planar navigation in XY. Import [`d2::prelude`] for [`NavWorld2d`] and
/// `DVec2`. Positive yaw carries the X axis toward Y.
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub mod d2 {
    /// Host types for XY surfaces.
    pub mod prelude {
        pub use crate::prelude::*;
        pub use verim::DVec2;
    }
}

/// Walkable sheets in XZ with elevation along +Y. Import [`d3::prelude`]
/// for [`NavWorld3d`] and `DVec3`. Bound vertical searches to the intended floor.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub mod d3 {
    /// Host types for XZ surfaces with Y elevation.
    pub mod prelude {
        pub use crate::prelude::*;
        pub use verim::DVec3;
    }
}
