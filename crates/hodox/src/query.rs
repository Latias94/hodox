//! Query storage, result contracts and dimension-specific world facades.
//!
//! With either dimension enabled, commit edits through `NavWorld`, retain a
//! `NavView` for the whole planning pass and reuse one `QueryScratch` per worker.
//! Treat [`SearchOutcome::Unknown`] as missing evidence. Only
//! [`SearchOutcome::Unreachable`] proves that a route does not exist.
//!
//! A continuous trace cannot board a link. On [`NavRaycastOutcome::Hit`] commit
//! at most the returned segment and let the host decide whether to slide or replan.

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
/// Search policy for a single path request.
#[derive(Debug, Clone, Copy)]
pub struct PathRequest {
    /// Shared allowance for regional planning, refinement and string pulling.
    pub budget: QueryBudget,
    /// Return the nearest proven reachable point after exhaustion.
    pub partial: bool,
}
impl From<QueryBudget> for PathRequest {
    fn from(budget: QueryBudget) -> Self {
        Self {
            budget,
            partial: false,
        }
    }
}
impl QueryBudget {
    /// Opt into partial paths on proven disconnection.
    pub fn with_partial(self) -> PathRequest {
        PathRequest {
            budget: self,
            partial: true,
        }
    }
    #[cfg(any(feature = "2d", feature = "3d"))]
    fn charge(&mut self) -> Result<(), SearchOutcome> {
        self.0 = self
            .0
            .checked_sub(1)
            .ok_or(SearchOutcome::BudgetExhausted)?;
        Ok(())
    }
}
#[cfg(any(feature = "2d", feature = "3d"))]
fn push<T>(buf: &mut alloc::vec::Vec<T>, v: T) -> Result<(), SearchOutcome> {
    if buf.len() == buf.capacity() {
        return Err(SearchOutcome::ScratchTooSmall);
    }
    buf.push(v);
    Ok(())
}
#[cfg(any(feature = "2d", feature = "3d"))]
mod corridor;
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub use corridor::*;
#[cfg(any(feature = "2d", feature = "3d"))]
mod world;
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub use world::*;

#[cfg(any(feature = "2d", feature = "3d"))]
/// Result of a single multi-destination search. Ties favor the lowest input index.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MultiGoalSearchResult<V> {
    /// Evidence for the entire request.
    pub outcome: SearchOutcome,
    /// Index in the original (unfiltered) goal slice, only on success.
    pub selected_goal: Option<usize>,
    /// Lifted destination in world coordinates.
    pub goal_location: Option<SurfaceLocation<V>>,
}
