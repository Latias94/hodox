//! Stateless ORCA velocity coordination for crowds in one planar frame.
//!
//! [Website](https://frankorz.com/hodox/) · [Interactive sandbox](https://frankorz.com/hodox/sandbox/) ·
//! [Source](https://github.com/Latias94/hodox) · [Host integration](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md)
//!
//! Use [`solve_orca_agent`] with a host-provided neighborhood or [`solve_orca_batch`]
//! to build a spatial hash and solve a whole crowd in one frame.
//! For repeated single-agent solves with shared walls and prescribed discs,
//! build a [`PreparedAvoidScene`] and call [`PreparedAvoidScene::solve_orca_agent`].
//! The solver uses `no_std` with `alloc` and depends only on [`verim`]. It needs
//! no navigation world. The host traces the resulting displacement against its
//! geometry and feeds back the velocity it actually applied.
//!
//! # Choose a solver entry point
//!
//! | Entry point | Best fit | Steady-state behavior |
//! | --- | --- | --- |
//! | [`solve_orca_agent`] | Per-agent local origin rebase (e.g. large worlds at `2^24`) or custom host neighbor filtering. | Reuses one [`AvoidScratch`] per worker. |
//! | [`PreparedAvoidScene`] | Multiple agents sharing **one** coordinate frame with common walls and passive discs. | [`PreparedAvoidScene::rebuild`] validates walls/discs once; [`PreparedAvoidScene::reserve_scratch`] sizes each worker for 0-byte solves. |
//! | [`solve_orca_batch`] | Simultaneous solve over a whole crowd in one frame with built-in canonical spatial hashing. | Reuses one [`AvoidBatchScratch`] and matches [`solve_orca_agent`] bit for bit. |
//!
//! # One batch or single-agent solve per tick
//!
//! ```
//! use hodox_avoid::{AvoidAgentId, AvoidAgentInput, AvoidOutcome, AvoidBatchScratch,
//!     AvoidScratch, PreparedAvoidScene, WallClearanceConvention, WallSegment,
//!     solve_orca_agent, solve_orca_batch,
//!     verim::{Vec2, fp_guard::DeterministicFpGuard}};
//!
//! let _guard = DeterministicFpGuard::enter();
//! let agents = [AvoidAgentInput::new(AvoidAgentId(7), Vec2::ZERO, 0.25, 2., 1.)
//!     .preferred_velocity(Vec2::X)];
//! let walls = [WallSegment::new(
//!     [Vec2::new(1., -2.), Vec2::new(1., 2.)],
//!     WallClearanceConvention::SolidBoundary,
//! )];
//! let mut scratch = AvoidBatchScratch::with_capacity(agents.len(), 0, walls.len());
//! let mut out = [AvoidOutcome::Feasible(Vec2::ZERO)];
//! solve_orca_batch(&agents, &[], &walls, 1. / 60., &mut scratch, &mut out).unwrap();
//! let AvoidOutcome::Feasible(v) = out[0] else { panic!("expected a safe velocity") };
//! assert_eq!(v.x, 0.75); // Stop one radius short over the one-second horizon.
//!
//! // Retry one owner with a lower speed limit and the same motion capability.
//! let mut single = AvoidScratch::with_capacity(0, 0, walls.len());
//! let owner = agents[0].speed_limit(0.5);
//! let result = solve_orca_agent(&owner, &[], &[], &walls, 1. / 60., &mut single).unwrap();
//! assert_eq!(result, AvoidOutcome::Feasible(Vec2::X * 0.5));
//!
//! // Or prepare shared walls once and solve multiple owners against the scene.
//! let mut scene = PreparedAvoidScene::default();
//! scene.rebuild(&[], &walls).unwrap();
//! scene.reserve_scratch(&mut single, 0);
//! assert_eq!(scene.solve_orca_agent(&owner, &[], 1. / 60., &mut single).unwrap(), result);
//! ```
//!
//! Reuse the scratch buffers and the batch output slice. A correctly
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
//!    reports `Infeasible` and uses `time_step` for recovery.
//! 2. **Passive obstacles** follow prescribed velocities. The agent takes the full
//!    correction for a [`PassiveObstacle`] and for any peer it avoids one-way.
//!    Both use the owner's horizon. A one-way constraint assumes the peer
//!    maintains its current velocity.
//! 3. **Reciprocal agents** share corrections over the shorter prediction window.
//!    The owner takes `(peer_priority + 1) / (own_priority + peer_priority + 2)`
//!    of the correction. Equal priorities split evenly.
//!
//! A disc avoids peers whose group intersects its mask and whose height span
//! overlaps its own. Supply stable unique IDs even for peers outside that filter.
//!
//! # Moving platforms
//!
//! Use one origin, basis and height datum across the batch. In a world-frame solve,
//! [`platform_world_velocity`] computes `v_island + omega × r + R * v_local` with
//! positive Y yaw and a world-space lever arm `r`. Use [`platform_local_velocity`]
//! before writing the result to a deck-local controller. A deck-only solve can
//! keep the walls stationary in deck axes throughout. For positive Z yaw use
//! [`platform_world_velocity_2d`] and [`platform_local_velocity_2d`].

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
mod scene;
mod spatial_hash;

use alloc::vec::Vec;
pub use frame::{
    platform_local_velocity, platform_local_velocity_2d, platform_world_velocity,
    platform_world_velocity_2d,
};
use lp::Line;
pub use scene::PreparedAvoidScene;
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

/// Disc state visible to other agents in the common planar frame.
#[derive(Debug, Clone, Copy)]
pub struct AvoidNeighbor {
    /// Stable identity unique within the solve.
    pub id: AvoidAgentId,
    /// Planar center.
    pub position: Vec2,
    /// Current velocity, which may exceed the motion capability.
    pub velocity: Vec2,
    /// Positive disc radius.
    pub radius: f32,
    /// Closed vertical interval, bottom first.
    pub height_span: [f32; 2],
    /// Nonnegative motion capability used for broad-phase reach.
    pub max_speed: f32,
    /// Prediction window in seconds, at least one simulation step.
    pub horizon: f32,
    /// Higher priorities take less of a reciprocal correction.
    pub priority: u8,
    /// Group bits visible to other agents.
    pub avoidance_group: u32,
    /// Group bits this agent avoids.
    pub avoidance_mask: u32,
}

/// A disc and the local steering intent for its own solve.
#[derive(Debug, Clone, Copy)]
pub struct AvoidAgentInput {
    /// State shared with other agents.
    pub agent: AvoidNeighbor,
    /// Desired velocity before avoidance and speed clipping.
    pub preferred_velocity: Vec2,
    /// Speed disc radius for this solve, in `0..=agent.max_speed`.
    pub speed_limit: f32,
    /// Wall prediction and sweep interval in seconds, at least one simulation step.
    pub wall_horizon: f32,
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

/// Stationary boundary in the common planar frame.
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

impl AvoidNeighbor {
    /// A stationary disc spanning 0 through 1.8, in group 1, avoiding all groups
    /// with priority zero.
    pub const fn new(
        id: AvoidAgentId,
        position: Vec2,
        radius: f32,
        max_speed: f32,
        horizon: f32,
    ) -> Self {
        Self {
            id,
            position,
            radius,
            max_speed,
            horizon,
            velocity: Vec2::ZERO,
            height_span: [0., 1.8],
            priority: 0,
            avoidance_group: 1,
            avoidance_mask: u32::MAX,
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

    /// Set the reciprocal priority.
    #[must_use]
    pub const fn priority(mut self, priority: u8) -> Self {
        self.priority = priority;
        self
    }

    /// Set group membership and the mask of groups to avoid.
    #[must_use]
    pub const fn avoidance_layers(self, group: u32, mask: u32) -> Self {
        self.avoidance_group(group).avoidance_mask(mask)
    }

    /// Set group membership.
    #[must_use]
    pub const fn avoidance_group(mut self, group: u32) -> Self {
        self.avoidance_group = group;
        self
    }

    /// Set the mask of groups to avoid.
    #[must_use]
    pub const fn avoidance_mask(mut self, mask: u32) -> Self {
        self.avoidance_mask = mask;
        self
    }
}

impl AvoidAgentInput {
    /// A stationary disc with the defaults of [`AvoidNeighbor::new`].
    pub const fn new(
        id: AvoidAgentId,
        position: Vec2,
        radius: f32,
        max_speed: f32,
        horizon: f32,
    ) -> Self {
        Self::from_neighbor(AvoidNeighbor::new(id, position, radius, max_speed, horizon))
    }

    /// Request zero velocity with the disc's full speed and prediction window.
    pub const fn from_neighbor(agent: AvoidNeighbor) -> Self {
        Self {
            agent,
            preferred_velocity: Vec2::ZERO,
            speed_limit: agent.max_speed,
            wall_horizon: agent.horizon,
        }
    }

    /// Set the current velocity.
    #[must_use]
    pub const fn velocity(mut self, velocity: Vec2) -> Self {
        self.agent.velocity = velocity;
        self
    }

    /// Set the desired velocity.
    #[must_use]
    pub const fn preferred_velocity(mut self, preferred_velocity: Vec2) -> Self {
        self.preferred_velocity = preferred_velocity;
        self
    }

    /// Limit this solve's speed while retaining the disc's broad-phase reach.
    #[must_use]
    pub const fn speed_limit(mut self, speed_limit: f32) -> Self {
        self.speed_limit = speed_limit;
        self
    }

    /// Set the wall prediction and sweep interval in seconds.
    #[must_use]
    pub const fn wall_horizon(mut self, wall_horizon: f32) -> Self {
        self.wall_horizon = wall_horizon;
        self
    }

    /// Set the closed vertical interval.
    #[must_use]
    pub const fn height_span(mut self, height_span: [f32; 2]) -> Self {
        self.agent.height_span = height_span;
        self
    }

    /// Set the reciprocal priority.
    #[must_use]
    pub const fn priority(mut self, priority: u8) -> Self {
        self.agent.priority = priority;
        self
    }

    /// Set group membership.
    #[must_use]
    pub const fn avoidance_group(mut self, group: u32) -> Self {
        self.agent.avoidance_group = group;
        self
    }

    /// Set the mask of groups to avoid.
    #[must_use]
    pub const fn avoidance_mask(mut self, mask: u32) -> Self {
        self.agent.avoidance_mask = mask;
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

/// Caller-owned storage for [`solve_orca_agent`]. Counts include all supplied
/// entries, even if masks, height or distance exclude them from the solve.
#[derive(Debug, Default)]
pub struct AvoidScratch {
    scene: PreparedAvoidScene,
    work: SolveScratch,
}

#[derive(Debug, Default)]
struct SolveScratch {
    neighbor_order: Vec<usize>,
    one_way_order: Vec<usize>,
    sweep_walls: Vec<usize>,
    height_mask: Vec<u64>,
    lines: Vec<Line>,
    projected: Vec<Line>,
}

fn reserve<T>(buffer: &mut Vec<T>, count: usize) {
    buffer.reserve_exact(count.saturating_sub(buffer.len()));
}

fn line_count(neighbors: usize, obstacles: usize, walls: usize) -> usize {
    neighbors.saturating_add(obstacles).saturating_add(walls)
}

impl AvoidScratch {
    /// Allocate enough storage for the specified input lengths.
    pub fn with_capacity(neighbors: usize, obstacles: usize, walls: usize) -> Self {
        let mut scratch = Self::default();
        scratch.reserve_for(neighbors, obstacles, walls);
        scratch
    }

    /// Grow buffers as needed for a future solve with these input lengths.
    pub fn reserve_for(&mut self, neighbors: usize, obstacles: usize, walls: usize) {
        self.scene.reserve_for(obstacles, walls);
        self.work.reserve_for(neighbors, obstacles, walls);
    }

    /// Check all ordering and LP buffers without allocating.
    pub fn can_fit(&self, neighbors: usize, obstacles: usize, walls: usize) -> bool {
        self.scene.can_fit(obstacles, walls) && self.work.can_fit(neighbors, obstacles, walls)
    }
}

impl SolveScratch {
    fn reserve_for(&mut self, neighbors: usize, obstacles: usize, walls: usize) {
        let lines = line_count(neighbors, obstacles, walls);
        reserve(&mut self.neighbor_order, neighbors);
        reserve(&mut self.one_way_order, neighbors);
        reserve(&mut self.sweep_walls, walls);
        reserve(&mut self.height_mask, walls.max(obstacles).div_ceil(64));
        reserve(&mut self.lines, lines);
        reserve(&mut self.projected, lines);
    }

    fn can_fit(&self, neighbors: usize, obstacles: usize, walls: usize) -> bool {
        let lines = line_count(neighbors, obstacles, walls);
        neighbors <= self.neighbor_order.capacity()
            && neighbors <= self.one_way_order.capacity()
            && walls <= self.sweep_walls.capacity()
            && walls.max(obstacles).div_ceil(64) <= self.height_mask.capacity()
            && lines <= self.lines.capacity()
            && lines <= self.projected.capacity()
    }
}

/// Caller-owned storage for [`solve_orca_batch`], including the spatial hash.
#[derive(Debug, Default)]
pub struct AvoidBatchScratch {
    single: AvoidScratch,
    agent_order: Vec<usize>,
    effective_speeds: Vec<f64>,
    grid: spatial_hash::Grid,
}

impl AvoidBatchScratch {
    /// Allocate enough storage for the specified batch lengths.
    pub fn with_capacity(agents: usize, obstacles: usize, walls: usize) -> Self {
        let mut scratch = Self::default();
        scratch.reserve_for(agents, obstacles, walls);
        scratch
    }

    /// Grow buffers as needed for a future batch with these input lengths.
    pub fn reserve_for(&mut self, agents: usize, obstacles: usize, walls: usize) {
        reserve(&mut self.agent_order, agents);
        reserve(&mut self.effective_speeds, agents);
        self.grid.reserve_for(agents);
        self.single
            .reserve_for(agents.saturating_sub(1), obstacles, walls);
    }

    /// Check the spatial hash, ordering and LP buffers without allocating.
    pub fn can_fit(&self, agents: usize, obstacles: usize, walls: usize) -> bool {
        agents <= self.agent_order.capacity()
            && agents <= self.effective_speeds.capacity()
            && agents <= self.grid.capacity()
            && self
                .single
                .can_fit(agents.saturating_sub(1), obstacles, walls)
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

/// A rejected solve. Batch errors leave the entire output slice untouched.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AvoidError {
    /// Non-finite value, invalid dimension, speed, time interval or duplicate ID.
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

impl AvoidNeighbor {
    fn valid(&self, time_step: f32) -> bool {
        self.position.is_finite()
            && self.velocity.is_finite()
            && positive(self.radius)
            && self.max_speed.is_finite()
            && self.max_speed >= 0.0
            && self.horizon.is_finite()
            && self.horizon >= time_step
            && valid_span(self.height_span)
    }
}

impl AvoidAgentInput {
    fn valid(&self, time_step: f32) -> bool {
        self.agent.valid(time_step)
            && self.preferred_velocity.is_finite()
            && (0.0..=self.agent.max_speed).contains(&self.speed_limit)
            && self.wall_horizon.is_finite()
            && self.wall_horizon >= time_step
    }
}

fn order_unique(order: &mut Vec<usize>, count: usize, id: impl Fn(usize) -> AvoidAgentId) -> bool {
    order.clear();
    order.extend(0..count);
    order.sort_unstable_by_key(|&i| id(i));
    order.windows(2).all(|pair| id(pair[0]) != id(pair[1]))
}

impl SolveScratch {
    fn prepare_neighbors(
        &mut self,
        agent: &AvoidAgentInput,
        neighbors: &[AvoidNeighbor],
        time_step: f32,
    ) -> Result<(), AvoidError> {
        if !positive(time_step)
            || !agent.valid(time_step)
            || !neighbors
                .iter()
                .all(|n| n.id != agent.agent.id && n.valid(time_step))
            || !order_unique(&mut self.neighbor_order, neighbors.len(), |i| {
                neighbors[i].id
            })
        {
            return Err(AvoidError::InvalidInput);
        }
        let a = &agent.agent;
        let speed = spatial_hash::effective_speed(a);
        self.one_way_order.clear();
        self.neighbor_order.retain(|&i| {
            let b = &neighbors[i];
            match orca::neighbor_tier(a, b, speed, || spatial_hash::effective_speed(b)) {
                Some(orca::Tier::Reciprocal) => true,
                Some(orca::Tier::OneWay) => {
                    self.one_way_order.push(i);
                    false
                }
                None => false,
            }
        });
        Ok(())
    }
}

/// Solve one agent against a host-provided neighborhood in any order.
///
/// Supply all relevant neighbors in the owner's frame. Their IDs must be unique
/// and exclude the owner's ID. The positive finite `time_step` in seconds sets
/// the contact recovery interval and the minimum for every prediction window.
/// Provision [`AvoidScratch`] for the complete input slices before solving.
#[doc(alias = "ORCA")]
pub fn solve_orca_agent(
    agent: &AvoidAgentInput,
    neighbors: &[AvoidNeighbor],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    time_step: f32,
    scratch: &mut AvoidScratch,
) -> Result<AvoidOutcome, AvoidError> {
    if !scratch.can_fit(neighbors.len(), obstacles.len(), walls.len()) {
        return Err(AvoidError::ScratchTooSmall);
    }
    scratch
        .work
        .prepare_neighbors(agent, neighbors, time_step)?;
    scratch.scene.prepare(obstacles, walls)?;
    Ok(orca::solve_prepared(
        agent,
        |i| &neighbors[i],
        &scratch.scene,
        time_step,
        &mut scratch.work,
    ))
}

/// Solve a shared scene with unique agent IDs and a positive finite step in seconds.
///
/// Each result matches [`solve_orca_agent`] with all other discs as neighbors.
/// On success the first `agents.len()` slots of `out` hold results in input
/// order, including any [`AvoidOutcome::Infeasible`] decisions. Any error leaves
/// the entire output slice untouched. Provision [`AvoidBatchScratch`] for the
/// complete input slices before solving.
#[doc(alias = "ORCA")]
pub fn solve_orca_batch(
    agents: &[AvoidAgentInput],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    time_step: f32,
    scratch: &mut AvoidBatchScratch,
    out: &mut [AvoidOutcome],
) -> Result<(), AvoidError> {
    if agents.len() > out.len() || !scratch.can_fit(agents.len(), obstacles.len(), walls.len()) {
        return Err(AvoidError::ScratchTooSmall);
    }
    if !positive(time_step)
        || !agents.iter().all(|a| a.valid(time_step))
        || !order_unique(&mut scratch.agent_order, agents.len(), |i| {
            agents[i].agent.id
        })
    {
        return Err(AvoidError::InvalidInput);
    }
    let AvoidScratch { scene, work } = &mut scratch.single;
    scene.prepare(obstacles, walls)?;
    let speeds = &mut scratch.effective_speeds;
    speeds.clear();
    speeds.extend(
        agents
            .iter()
            .map(|a| spatial_hash::effective_speed(&a.agent)),
    );
    scratch.grid.build(agents, &scratch.agent_order, speeds);
    for (i, (agent, output)) in agents.iter().zip(out).enumerate() {
        work.neighbor_order.clear();
        work.one_way_order.clear();
        if agent.agent.avoidance_mask != 0 {
            scratch.grid.candidates(i, &scratch.agent_order, |j| {
                match orca::neighbor_tier(&agent.agent, &agents[j].agent, speeds[i], || speeds[j]) {
                    Some(orca::Tier::Reciprocal) => work.neighbor_order.push(j),
                    Some(orca::Tier::OneWay) => work.one_way_order.push(j),
                    None => (),
                }
            });
            // Each bucket (or full outlier scan) is already in ID order. Only
            // surviving constraints from multiple buckets may need reordering.
            for tier in [&mut work.neighbor_order, &mut work.one_way_order] {
                let id = |&j: &usize| agents[j].agent.id;
                if !tier.is_sorted_by_key(id) {
                    tier.sort_unstable_by_key(id);
                }
            }
        }
        *output = orca::solve_prepared(agent, |j| &agents[j].agent, scene, time_step, work);
    }
    Ok(())
}
