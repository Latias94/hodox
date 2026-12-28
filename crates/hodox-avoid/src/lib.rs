//! Stateless ORCA velocity coordination for crowds in one planar frame.
//!
//! [Website](https://frankorz.com/hodox/) · [Interactive sandbox](https://frankorz.com/hodox/sandbox/) ·
//! [Source](https://github.com/Latias94/hodox) · [Host integration](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md)
//!
//! Supply discs, prescribed obstacles and two-sided walls to [`solve_orca_batch`].
//! The solver uses `no_std` with `alloc` and depends only on [`verim`]. It needs
//! no navigation world. The host traces the resulting displacement against its
//! geometry and feeds back the velocity it actually applied.
//!
//! # One batch per tick
//!
//! ```
//! use hodox_avoid::{AvoidAgentId, AvoidAgentInput, AvoidOutcome, AvoidParams,
//!     AvoidScratch, WallClearanceConvention, WallSegment, solve_orca_batch, verim::Vec2};
//!
//! let agents = [AvoidAgentInput::new(AvoidAgentId(7), Vec2::ZERO, 0.25, 2.)
//!     .preferred_velocity(Vec2::X)];
//! let walls = [WallSegment::new(
//!     [Vec2::new(1., -2.), Vec2::new(1., 2.)],
//!     WallClearanceConvention::SolidBoundary,
//! )];
//! let mut scratch = AvoidScratch::with_batch_capacities(agents.len(), 0, walls.len());
//! let mut out = [AvoidOutcome::Feasible(Vec2::ZERO)];
//! solve_orca_batch(&agents, &[], &walls, AvoidParams::new(1.), &mut scratch, &mut out).unwrap();
//! let AvoidOutcome::Feasible(v) = out[0] else { panic!("expected a safe velocity") };
//! assert_eq!(v.x, 0.75); // Stop one radius short over the one-second horizon.
//! ```
//!
//! Reuse [`AvoidScratch::with_batch_capacities`] and the output slice. A correctly
//! sized solve allocates nothing. [`AvoidError::ScratchTooSmall`] leaves output
//! untouched. Discard those old values and retry the complete batch.
//!
//! # Which constraints win?
//!
//! The linear program respects the speed disc and processes three tiers in order.
//! If a tier fails, the solver balances violations there while preserving earlier
//! feasible tiers. Inspect [`AvoidOutcome::Infeasible`] even for a small deficit.
//!
//! 1. **Walls** apply the radius once. [`WallClearanceConvention::SolidBoundary`]
//!    takes one disc radius. [`WallClearanceConvention::ErodedAgentCenter`] already
//!    describes the center limit and takes zero extra clearance. An initial
//!    wall penetration makes continuous clearance impossible. The solver
//!    reports `Infeasible` and uses the emergency interval for recovery.
//! 2. **Passive obstacles** follow prescribed velocities. The agent takes the full
//!    correction for a [`PassiveObstacle`].
//! 3. **Reciprocal agents** split corrections equally by default. Use stable unique
//!    IDs and [`AvoidOptions`] for a different split or emergency time step.
//!
//! # Moving platforms
//!
//! Use one origin, basis and height datum across the batch. In a world-frame solve,
//! [`platform_world_velocity`] computes `v_island + omega × r + R * v_local` with
//! positive Y yaw and a world-space lever arm `r`. Use [`platform_local_velocity`]
//! before writing the result to a deck-local controller. A deck-only solve can
//! keep the walls stationary in deck axes throughout.

#![forbid(unsafe_code)]
#![no_std]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![doc(
    html_logo_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark-512.png",
    html_favicon_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark.svg"
)]
extern crate alloc;

mod frame;
mod geometry;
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
/// Optional ORCA controls. [`solve_orca_batch`] uses these defaults.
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
    pub(crate) agent_order: Vec<usize>,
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
        let lines = agents.max(16);
        Self::alloc_scratch(agents, lines, lines, lines)
    }
    /// Allocate explicit line and temporary LP capacity.
    pub fn with_capacities(agents: usize, constraints: usize) -> Self {
        Self::alloc_scratch(agents, constraints, constraints, constraints)
    }
    /// Allocate enough ordered and LP storage for one complete batch shape.
    pub fn with_batch_capacities(agents: usize, obstacles: usize, walls: usize) -> Self {
        let lines = agents.saturating_add(obstacles).saturating_add(walls);
        Self::alloc_scratch(agents, lines, obstacles, walls)
    }
    fn alloc_scratch(agents: usize, lines: usize, obstacles: usize, walls: usize) -> Self {
        Self {
            agent_order: Vec::with_capacity(agents),
            neighbors: Vec::with_capacity(agents),
            lines: Vec::with_capacity(lines),
            projected: Vec::with_capacity(lines),
            grid: spatial_hash::Grid::new(agents),
            obstacle_order: Vec::with_capacity(obstacles),
            wall_order: Vec::with_capacity(walls),
        }
    }
    /// Maximum supported batch size without growth.
    pub fn capacity(&self) -> usize {
        self.neighbors.capacity()
    }
}
/// Result for the velocity selected by the deterministic LP.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AvoidOutcome {
    /// Candidate satisfies all half-planes, the speed disc and continuous wall clearance.
    Feasible(Vec2),
    /// No verified binary32 velocity was found within the speed disc.
    Infeasible {
        /// Best effort velocity.
        fallback: Vec2,
        /// Maximum constraint deficit or initial wall penetration in distance units, saturated
        /// to the finite positive normal range of `f32` for nonzero deficits.
        violation: f32,
    },
}
/// Rejected batches leave caller output untouched.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AvoidError {
    /// Non-finite input, invalid dimensions or duplicate identity.
    InvalidInput,
    /// Insufficient scratch or output slots.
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
    agent_order: &mut Vec<usize>,
) -> bool {
    positive(p.horizon)
        && positive(x.time_step)
        && x.responsibility.is_finite()
        && (0.0..=1.0).contains(&x.responsibility)
        && x.waypoint_horizon.is_finite()
        && a.iter().all(|v| {
            v.position.is_finite()
                && v.velocity.is_finite()
                && v.preferred_velocity.is_finite()
                && positive(v.radius)
                && v.max_speed.is_finite()
                && v.max_speed >= 0.0
                && valid_span(v.height_span)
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
        && {
            agent_order.clear();
            agent_order.extend(0..a.len());
            agent_order.sort_unstable_by_key(|&i| a[i].id);
            agent_order.windows(2).all(|w| a[w[0]].id != a[w[1]].id)
        }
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
    agents.len() <= scratch.agent_order.capacity()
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

/// Solve one stateless batch using the defaults in [`AvoidOptions`].
///
/// Read the first `agents.len()` outcomes in input order after success. A successful
/// call may still contain [`AvoidOutcome::Infeasible`]. Errors leave `out` unchanged.
/// Use [`solve_orca_batch_with_options`] for a different simulation time step.
#[doc(alias = "ORCA")]
pub fn solve_orca_batch(
    agents: &[AvoidAgentInput],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    params: AvoidParams,
    scratch: &mut AvoidScratch,
    out: &mut [AvoidOutcome],
) -> Result<(), AvoidError> {
    solve_orca_batch_with_options(
        agents,
        obstacles,
        walls,
        params,
        AvoidOptions::default(),
        scratch,
        out,
    )
}

/// Solve a batch with explicit emergency, reciprocal and waypoint settings.
pub fn solve_orca_batch_with_options(
    agents: &[AvoidAgentInput],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    params: AvoidParams,
    options: AvoidOptions,
    scratch: &mut AvoidScratch,
    out: &mut [AvoidOutcome],
) -> Result<(), AvoidError> {
    if !capacity_precheck(agents, obstacles, walls, scratch, out) {
        return Err(AvoidError::ScratchTooSmall);
    }
    if !validate(
        agents,
        obstacles,
        walls,
        params,
        options,
        &mut scratch.agent_order,
    ) {
        return Err(AvoidError::InvalidInput);
    }

    let h = horizon(params, options);
    scratch.grid.build(agents, f64::from(h));
    if !line_capacity_precheck(
        agents,
        obstacles,
        walls,
        &scratch.grid,
        scratch.lines.capacity(),
        scratch.projected.capacity(),
    ) {
        return Err(AvoidError::ScratchTooSmall);
    }

    scratch.obstacle_order.clear();
    scratch.obstacle_order.extend(0..obstacles.len());
    scratch
        .obstacle_order
        .sort_unstable_by_key(|&index| spatial_hash::obstacle_order(&obstacles[index]));
    scratch.wall_order.clear();
    scratch.wall_order.extend(0..walls.len());
    scratch
        .wall_order
        .sort_unstable_by_key(|&index| spatial_hash::wall_order(&walls[index]));

    for (i, output) in out.iter_mut().enumerate().take(agents.len()) {
        scratch.grid.neighbors(agents, i, &mut scratch.neighbors);
        *output = orca::solve_agent(i, agents, obstacles, walls, h, options, scratch);
    }
    Ok(())
}
