//! Query storage, result contracts and dimension-specific world facades.

use crate::identity::SurfaceKey;
use alloc::vec::Vec;

/// Evidence produced by a bounded search.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SearchOutcome {
    /// Validated arrival including the final segment.
    Complete,
    /// A verified prefix ending at an intermediate goal.
    Partial,
    /// Disconnection was proved.
    Unreachable,
    /// Required connectivity is unknown.
    Unknown,
    /// The work allowance ran out.
    BudgetExhausted,
    /// Working storage was insufficient.
    ScratchTooSmall,
    /// A required dependency changed.
    Invalidated,
}

/// Result of tracing only continuous surface connections.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavRaycastOutcome {
    /// The segment stays on the surface.
    Clear,
    /// A boundary blocked the ray.
    Hit,
    /// A starting surface could not be established.
    NoSurface,
}

/// Deterministic work units available to a query.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueryBudget(pub u32);
/// Reusable caller-owned frontier storage.
#[derive(Debug, Default)]
pub struct QueryScratch(pub Vec<SurfaceKey>);
/// Logical route suffix remaining after movement.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PathCorridor(pub Vec<SurfaceKey>);

#[cfg(any(feature = "2d", feature = "3d"))]
mod world;
#[cfg(any(feature = "2d", feature = "3d"))]
pub use world::{
    NavChangeSet, NavSnapshot, NavTransaction, PortalDelta, TransactionError, ViewPoly,
};
#[cfg(feature = "2d")]
pub use world::{NavQuery2d, NavView2d, NavWorld2d};
#[cfg(feature = "3d")]
pub use world::{NavQuery3d, NavView3d, NavWorld3d};
