//! Deterministic navigation on 2D and 3D walkable surfaces.

#![forbid(unsafe_code)]
#![no_std]

extern crate alloc;

#[cfg(any(feature = "2d", feature = "3d"))]
pub mod carve;
#[cfg(any(feature = "2d", feature = "3d"))]
pub use carve::*;
pub mod cow;
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod dynamic;
#[cfg(any(feature = "2d", feature = "3d"))]
pub use dynamic::*;
pub mod filter;
pub mod hash;
pub mod identity;
pub mod math;
pub mod query;
pub mod seam;
pub mod wire;

pub use query::*;

#[cfg(any(feature = "2d", feature = "3d"))]
pub mod island;
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod link;
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod spatial;
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod surface;
#[cfg(any(feature = "2d", feature = "3d"))]
pub use {island::*, link::*, surface::*};

/// Math types and floating-point controls used by this build.
pub use verim;

/// Common host types and all enabled surface facades.
pub mod prelude {
    #[cfg(any(feature = "2d", feature = "3d"))]
    pub use crate::{CarveBudget, NavPathStep, PathCorridor, QueryScratch};
    #[cfg(feature = "2d")]
    pub use crate::{
        DynamicObstacle2d, IslandPose2d, LinkAnchor2d, NavRaycastResult2d, NavTile2d,
        NavWallSegment2d, NavWorld2d, OffMeshLinkDesc2d, PathOutput2d, SurfaceProjection2d,
        TilePackage2d,
    };
    #[cfg(feature = "3d")]
    pub use crate::{
        DynamicObstacle3d, IslandPose3d, LinkAnchor3d, NavRaycastResult3d, NavTile3d,
        NavWallSegment3d, NavWorld3d, OffMeshLinkDesc3d, PathOutput3d, SurfaceProjection3d,
        TilePackage3d,
    };
    pub use crate::{
        NavRaycastOutcome, PathRequest, QueryBudget, SearchOutcome,
        filter::{NavAreaId, NavAreaMask, NavQueryFilter, NavTraversalKind, OffMeshLinkPolicy},
        identity::{
            AgentProfile, IslandId, ObstacleId, OffMeshLinkId, SurfaceKey, TileCoord,
            TileVariantId, WallClearanceConvention,
        },
    };
    pub use verim::fp_guard::DeterministicFpGuard;
}

/// Planar navigation.
#[cfg(feature = "2d")]
pub mod d2 {
    /// Host types for XY surfaces.
    pub mod prelude {
        pub use crate::prelude::*;
        pub use verim::DVec2;
    }
}

/// Navigation on spatial sheets.
#[cfg(feature = "3d")]
pub mod d3 {
    /// Host types for XZ surfaces with Y elevation.
    pub mod prelude {
        pub use crate::prelude::*;
        pub use verim::DVec3;
    }
}
