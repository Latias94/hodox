//! Stateless deterministic local velocity coordination.
#![forbid(unsafe_code)]
#![no_std]
extern crate alloc;

mod frame;
mod lp;
mod orca;
mod spatial_hash;

use alloc::vec::Vec;
pub use frame::{platform_local_velocity, platform_world_velocity};
use lp::Line;
pub use verim;
use verim::Vec2;

/// Radius convention inherited from the wall producer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WallClearanceConvention {
    /// Offset by one agent radius.
    SolidBoundary,
    /// Already eroded for the selected agent.
    ErodedAgentCenter,
}
/// Stable identity used to disambiguate neighbors.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct AvoidAgentId(pub u64);
/// One disc in a common batch frame.
#[derive(Debug, Clone, Copy)]
pub struct AvoidAgentInput {
    /// Unique batch identity.
    pub id: AvoidAgentId,
    /// Planar center.
    pub position: Vec2,
    /// Current velocity.
    pub velocity: Vec2,
    /// Requested velocity.
    pub preferred_velocity: Vec2,
    /// Positive disc radius.
    pub radius: f32,
    /// Nonnegative speed limit.
    pub max_speed: f32,
    /// Closed vertical span, bottom first.
    pub height_span: [f32; 2],
}
/// Disc that maintains its velocity without reciprocal steering.
#[derive(Debug, Clone, Copy)]
pub struct PassiveObstacle {
    /// Planar center.
    pub position: Vec2,
    /// Prescribed velocity.
    pub velocity: Vec2,
    /// Positive obstacle radius.
    pub radius: f32,
    /// Closed vertical span.
    pub height_span: [f32; 2],
}
/// Stationary boundary in the batch frame.
#[derive(Debug, Clone, Copy)]
pub struct WallSegment {
    /// Distinct directed endpoints. The wall is two-sided, with the left
    /// normal used when an agent center lies exactly on the segment.
    pub ends: [Vec2; 2],
    /// Radius accounting at this boundary.
    pub clearance: WallClearanceConvention,
    /// Closed vertical span.
    pub height_span: [f32; 2],
}
/// Batch-wide velocity prediction parameters.
#[derive(Debug, Clone, Copy)]
pub struct AvoidParams {
    /// Positive prediction window in seconds.
    pub horizon: f32,
}
impl AvoidParams {
    /// Predict collisions over the given number of seconds.
    pub const fn new(horizon: f32) -> Self {
        Self { horizon }
    }
}
impl AvoidAgentInput {
    /// A stationary disc spanning heights 0 through 1.8, with no requested motion.
    pub const fn new(id: AvoidAgentId, position: Vec2, radius: f32, max_speed: f32) -> Self {
        Self {
            id,
            position,
            radius,
            max_speed,
            velocity: Vec2::ZERO,
            preferred_velocity: Vec2::ZERO,
            height_span: [0., 1.8],
        }
    }
    /// Set the current velocity.
    #[must_use]
    pub const fn velocity(mut self, velocity: Vec2) -> Self {
        self.velocity = velocity;
        self
    }
    /// Set the desired velocity.
    #[must_use]
    pub const fn preferred_velocity(mut self, preferred_velocity: Vec2) -> Self {
        self.preferred_velocity = preferred_velocity;
        self
    }
    /// Set the closed vertical interval.
    #[must_use]
    pub const fn height_span(mut self, height_span: [f32; 2]) -> Self {
        self.height_span = height_span;
        self
    }
}
impl PassiveObstacle {
    /// A stationary obstacle spanning heights 0 through 1.8.
    pub const fn new(position: Vec2, radius: f32) -> Self {
        Self {
            position,
            radius,
            velocity: Vec2::ZERO,
            height_span: [0., 1.8],
        }
    }
    /// Set the current velocity.
    #[must_use]
    pub const fn velocity(mut self, velocity: Vec2) -> Self {
        self.velocity = velocity;
        self
    }
    /// Set the closed vertical interval.
    #[must_use]
    pub const fn height_span(mut self, height_span: [f32; 2]) -> Self {
        self.height_span = height_span;
        self
    }
}
impl WallSegment {
    /// A directed boundary spanning heights 0 through 1.8.
    pub const fn new(ends: [Vec2; 2], clearance: WallClearanceConvention) -> Self {
        Self {
            ends,
            clearance,
            height_span: [0., 1.8],
        }
    }
    /// Set the closed vertical interval.
    #[must_use]
    pub const fn height_span(mut self, height_span: [f32; 2]) -> Self {
        self.height_span = height_span;
        self
    }
}
/// Optional ORCA controls. The legacy API uses these defaults.
#[derive(Debug, Clone, Copy)]
pub struct AvoidOptions {
    /// Emergency separation interval in seconds.
    pub time_step: f32,
    /// Share of the signed ORCA correction assigned to the lower agent ID,
    /// in `0.0..=1.0`. The higher ID takes the complementary share. Passive
    /// obstacles always leave the entire correction to the agent.
    pub responsibility: f32,
    /// Optional shorter horizon for an imminent waypoint.
    pub waypoint_horizon: f32,
}
impl Default for AvoidOptions {
    fn default() -> Self {
        Self {
            time_step: 1.0 / 60.0,
            responsibility: 0.5,
            waypoint_horizon: 0.0,
        }
    }
}
/// Caller-provisioned working storage for a batch.
#[derive(Debug, Default)]
pub struct AvoidScratch {
    pub(crate) candidates: Vec<Vec2>,
    pub(crate) neighbors: Vec<usize>,
    pub(crate) lines: Vec<Line>,
    pub(crate) projected: Vec<Line>,
    pub(crate) grid: spatial_hash::Grid,
    pub(crate) obstacle_order: Vec<usize>,
    pub(crate) wall_order: Vec<usize>,
}
impl AvoidScratch {
    /// Allocate storage for a typical agent-only batch.
    ///
    /// Batches containing walls or passive obstacles should use
    /// [`Self::with_batch_capacities`] so every fixed buffer is sized explicitly.
    pub fn with_capacity(agents: usize) -> Self {
        let line_capacity = agents.max(16);
        Self {
            candidates: Vec::with_capacity(agents),
            neighbors: Vec::with_capacity(agents),
            lines: Vec::with_capacity(line_capacity),
            projected: Vec::with_capacity(line_capacity.saturating_mul(2)),
            grid: spatial_hash::Grid::new(agents.max(1)),
            obstacle_order: Vec::with_capacity(agents.max(16)),
            wall_order: Vec::with_capacity(agents.max(16)),
        }
    }
    /// Allocate explicit line and temporary LP capacity.
    pub fn with_capacities(agents: usize, constraints: usize) -> Self {
        let mut scratch = Self::with_capacity(agents);
        scratch.lines = Vec::with_capacity(constraints);
        scratch.projected = Vec::with_capacity(constraints);
        scratch.obstacle_order = Vec::with_capacity(constraints);
        scratch.wall_order = Vec::with_capacity(constraints);
        scratch
    }
    /// Allocate enough ordered and LP storage for one complete batch shape.
    pub fn with_batch_capacities(agents: usize, obstacles: usize, walls: usize) -> Self {
        let constraints = agents.saturating_add(obstacles).saturating_add(walls);
        let mut scratch = Self::with_capacities(agents, constraints);
        scratch.obstacle_order = Vec::with_capacity(obstacles);
        scratch.wall_order = Vec::with_capacity(walls);
        scratch
    }
    /// Maximum supported batch size without growth.
    pub fn capacity(&self) -> usize {
        self.candidates.capacity()
    }
}
/// Result for the velocity selected by the deterministic LP.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AvoidOutcome {
    /// Candidate satisfies every generated half-plane and the speed disc.
    Feasible(Vec2),
    /// No verified binary32 velocity was found within the speed disc.
    Infeasible {
        /// Best effort velocity.
        fallback: Vec2,
        /// Maximum positive constraint deficit in distance units, saturated
        /// to the finite positive normal range of `f32` for nonzero deficits.
        violation: f32,
    },
}
/// Rejected batches leave caller output untouched.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AvoidError {
    /// Non-finite input, invalid dimensions or duplicate identity.
    InvalidInput,
    /// Insufficient candidate or output slots.
    ScratchTooSmall,
}

pub(crate) fn overlaps(a: [f32; 2], b: [f32; 2]) -> bool {
    a[0] <= b[1] && b[0] <= a[1]
}
fn valid_span([lo, hi]: [f32; 2]) -> bool {
    lo.is_finite() && hi.is_finite() && lo <= hi
}
fn positive(x: f32) -> bool {
    x.is_finite() && x > 0.0
}
pub(crate) fn positive_loss(loss: f64) -> f32 {
    if loss <= 0.0 {
        0.0
    } else {
        loss.clamp(f64::from(f32::MIN_POSITIVE), f64::from(f32::MAX)) as f32
    }
}

fn validate(
    a: &[AvoidAgentInput],
    o: &[PassiveObstacle],
    w: &[WallSegment],
    p: AvoidParams,
    x: AvoidOptions,
) -> bool {
    positive(p.horizon)
        && positive(x.time_step)
        && x.responsibility.is_finite()
        && (0.0..=1.0).contains(&x.responsibility)
        && x.waypoint_horizon.is_finite()
        && a.iter().enumerate().all(|(i, v)| {
            v.position.is_finite()
                && v.velocity.is_finite()
                && v.preferred_velocity.is_finite()
                && positive(v.radius)
                && v.max_speed.is_finite()
                && v.max_speed >= 0.0
                && valid_span(v.height_span)
                && !a[..i].iter().any(|q| q.id == v.id)
        })
        && o.iter().all(|v| {
            v.position.is_finite()
                && v.velocity.is_finite()
                && positive(v.radius)
                && valid_span(v.height_span)
        })
        && w.iter().all(|v| {
            valid_span(v.height_span)
                && v.ends[0] != v.ends[1]
                && v.ends.iter().all(|p| p.is_finite())
        })
}
fn horizon(p: AvoidParams, x: AvoidOptions) -> f32 {
    if x.waypoint_horizon > 0.0 && x.waypoint_horizon < p.horizon {
        x.waypoint_horizon
    } else {
        p.horizon
    }
}

fn capacity_precheck(
    agents: &[AvoidAgentInput],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    scratch: &AvoidScratch,
    out: &[AvoidOutcome],
) -> bool {
    agents.len() <= scratch.candidates.capacity()
        && agents.len() <= scratch.neighbors.capacity()
        && agents.len() <= scratch.grid.capacity()
        && agents.len() <= out.len()
        && obstacles.len() <= scratch.obstacle_order.capacity()
        && walls.len() <= scratch.wall_order.capacity()
}

fn line_capacity_precheck(
    agents: &[AvoidAgentInput],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    scratch: &spatial_hash::Grid,
    line_capacity: usize,
    projected_capacity: usize,
) -> bool {
    agents.iter().enumerate().all(|(i, agent)| {
        let wall_count = walls
            .iter()
            .filter(|wall| overlaps(agent.height_span, wall.height_span))
            .count();
        let obstacle_count = obstacles
            .iter()
            .filter(|obstacle| overlaps(agent.height_span, obstacle.height_span))
            .count();
        let needed = wall_count + obstacle_count + scratch.neighbor_count(agents, i);
        needed <= line_capacity && needed <= projected_capacity
    })
}

/// Solve one stateless batch with reciprocal ORCA and hard wall/obstacle constraints.
pub fn solve_orca_batch(
    a: &[AvoidAgentInput],
    o: &[PassiveObstacle],
    w: &[WallSegment],
    p: AvoidParams,
    s: &mut AvoidScratch,
    out: &mut [AvoidOutcome],
) -> Result<(), AvoidError> {
    solve_orca_batch_with_options(a, o, w, p, AvoidOptions::default(), s, out)
}

/// Solve a batch with explicit emergency, reciprocal and waypoint settings.
pub fn solve_orca_batch_with_options(
    a: &[AvoidAgentInput],
    o: &[PassiveObstacle],
    w: &[WallSegment],
    p: AvoidParams,
    x: AvoidOptions,
    s: &mut AvoidScratch,
    out: &mut [AvoidOutcome],
) -> Result<(), AvoidError> {
    if !capacity_precheck(a, o, w, s, out) {
        return Err(AvoidError::ScratchTooSmall);
    }
    if !validate(a, o, w, p, x) {
        return Err(AvoidError::InvalidInput);
    }

    let h = horizon(p, x);
    s.grid.build(a, f64::from(h));
    if !line_capacity_precheck(a, o, w, &s.grid, s.lines.capacity(), s.projected.capacity()) {
        return Err(AvoidError::ScratchTooSmall);
    }

    s.obstacle_order.clear();
    s.obstacle_order.extend(0..o.len());
    s.obstacle_order
        .sort_unstable_by_key(|&index| spatial_hash::obstacle_order(&o[index]));
    s.wall_order.clear();
    s.wall_order.extend(0..w.len());
    s.wall_order
        .sort_unstable_by_key(|&index| spatial_hash::wall_order(&w[index]));

    s.candidates.clear();
    s.candidates.resize(a.len(), Vec2::ZERO);
    for (i, agent) in a.iter().enumerate() {
        s.candidates[i] = lp::narrow(
            lp::clip(agent.preferred_velocity.into(), f64::from(agent.max_speed)),
            f64::from(agent.max_speed),
        );
    }

    for (i, output) in out.iter_mut().enumerate().take(a.len()) {
        s.grid.neighbors(a, i, &mut s.neighbors);
        *output = orca::solve_agent(i, a, o, w, h, x, s);
    }
    Ok(())
}
