//! Stateless deterministic local velocity coordination.

#![forbid(unsafe_code)]
#![no_std]

extern crate alloc;

use alloc::vec::Vec;
use verim::{DVec2, Vec2, Vec3};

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
    /// Distinct segment endpoints.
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

/// Caller-provisioned candidate velocities, one per agent.
#[derive(Debug, Default)]
pub struct AvoidScratch(Vec<Vec2>);
impl AvoidScratch {
    /// Allocate once before entering the simulation loop.
    pub fn with_capacity(agents: usize) -> Self {
        Self(Vec::with_capacity(agents))
    }

    /// Maximum supported batch size without growth.
    pub fn capacity(&self) -> usize {
        self.0.capacity()
    }
}

/// Result for the candidate evaluated by the M0 feasibility pass.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AvoidOutcome {
    /// Candidate satisfies the conservative separation constraints.
    Feasible(Vec2),
    /// Candidate violates a constraint. The host chooses how to handle the fallback.
    Infeasible {
        /// Current velocity, without a safety guarantee.
        fallback: Vec2,
        /// Maximum projected clearance deficit in distance units.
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

/// Compose translation, angular motion and rotated local velocity about positive Y.
pub fn platform_world_velocity(
    v_island: Vec3,
    omega_y: f32,
    lever_arm: Vec3,
    yaw_rad: f32,
    v_local: Vec3,
) -> Vec3 {
    let (sin, cos) = verim::sin_cos(yaw_rad);
    v_island
        + Vec3::new(omega_y * lever_arm.z, 0.0, -omega_y * lever_arm.x)
        + Vec3::new(
            cos * v_local.x + sin * v_local.z,
            v_local.y,
            cos * v_local.z - sin * v_local.x,
        )
}

fn valid_span([lo, hi]: [f32; 2]) -> bool {
    lo.is_finite() && hi.is_finite() && lo <= hi
}

fn overlaps(a: [f32; 2], b: [f32; 2]) -> bool {
    a[0] <= b[1] && b[0] <= a[1]
}

fn positive(x: f32) -> bool {
    x.is_finite() && x > 0.0
}

fn wide(v: Vec2) -> DVec2 {
    DVec2::new(f64::from(v.x), f64::from(v.y))
}

fn candidate(a: &AvoidAgentInput) -> Vec2 {
    let v = wide(a.preferred_velocity);
    let n = v.length();
    if n <= f64::from(a.max_speed) {
        return a.preferred_velocity;
    }
    let clipped = v * (f64::from(a.max_speed) / n);
    Vec2::new(clipped.x as f32, clipped.y as f32)
}

// Keep the initial separating plane for the entire linear prediction window.
fn deficit(offset: DVec2, motion: DVec2, radius: f64) -> f64 {
    let distance = offset.length();
    if distance == 0.0 {
        return radius.max(motion.length());
    }
    radius - distance + (offset.dot(motion) / distance).max(0.0)
}

/// Validate a whole batch and test speed-limited preferences against all neighbors.
/// M0 checks conservative half-planes, leaving optimization of failed candidates
/// to a later solver. Output follows input order. Neither path grows scratch.
pub fn solve_orca_batch(
    agents: &[AvoidAgentInput],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    params: AvoidParams,
    scratch: &mut AvoidScratch,
    out: &mut [AvoidOutcome],
) -> Result<(), AvoidError> {
    if agents.len() > scratch.capacity() || agents.len() > out.len() {
        return Err(AvoidError::ScratchTooSmall);
    }
    if !positive(params.horizon)
        || agents.iter().enumerate().any(|(i, a)| {
            !a.position.is_finite()
                || !a.velocity.is_finite()
                || !a.preferred_velocity.is_finite()
                || !positive(a.radius)
                || !a.max_speed.is_finite()
                || a.max_speed < 0.0
                || !valid_span(a.height_span)
                || agents[..i].iter().any(|b| a.id == b.id)
        })
        || obstacles.iter().any(|o| {
            !o.position.is_finite()
                || !o.velocity.is_finite()
                || !positive(o.radius)
                || !valid_span(o.height_span)
        })
        || walls.iter().any(|w| {
            !valid_span(w.height_span)
                || w.ends[0] == w.ends[1]
                || !w.ends.iter().all(|v| v.is_finite())
        })
    {
        return Err(AvoidError::InvalidInput);
    }
    scratch.0.clear();
    scratch.0.extend(agents.iter().map(candidate));
    let horizon = f64::from(params.horizon);
    for (i, a) in agents.iter().enumerate() {
        let p = wide(a.position);
        let v = wide(scratch.0[i]);
        let r = f64::from(a.radius);
        let mut loss = 0.0_f64;
        for (j, b) in agents.iter().enumerate() {
            if i != j && overlaps(a.height_span, b.height_span) {
                loss = loss.max(deficit(
                    wide(b.position) - p,
                    (v - wide(scratch.0[j])) * horizon,
                    r + f64::from(b.radius),
                ));
            }
        }
        for o in obstacles
            .iter()
            .filter(|o| overlaps(a.height_span, o.height_span))
        {
            loss = loss.max(deficit(
                wide(o.position) - p,
                (v - wide(o.velocity)) * horizon,
                r + f64::from(o.radius),
            ));
        }
        for w in walls
            .iter()
            .filter(|w| overlaps(a.height_span, w.height_span))
        {
            let start = wide(w.ends[0]);
            let d = wide(w.ends[1]) - start;
            let closest = start + d * ((p - start).dot(d) / d.dot(d)).clamp(0.0, 1.0);
            let clearance = match w.clearance {
                WallClearanceConvention::SolidBoundary => r,
                WallClearanceConvention::ErodedAgentCenter => 0.0,
            };
            loss = loss.max(deficit(closest - p, v * horizon, clearance));
        }
        out[i] = if loss > 0.0 {
            AvoidOutcome::Infeasible {
                fallback: a.velocity,
                violation: loss.clamp(f64::from(f32::from_bits(1)), f64::from(f32::MAX)) as f32,
            }
        } else {
            AvoidOutcome::Feasible(scratch.0[i])
        };
    }
    Ok(())
}
