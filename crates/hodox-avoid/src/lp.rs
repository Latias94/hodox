//! Incremental convex programs in velocity space.
use crate::{AvoidAgentInput, AvoidOutcome};
use alloc::vec::Vec;
use verim::{DVec2, Vec2, sqrt_f64};

/// The permitted side is `normal.dot(v - reference) >= bound`, with unit normal.
#[derive(Debug, Clone, Copy)]
pub(super) struct Line {
    pub normal: DVec2,
    pub reference: DVec2,
    pub bound: f64,
    /// Converts a velocity shortfall to distance for the reported violation.
    pub time_scale: f64,
}

impl Line {
    fn violated<const STRICT: bool>(self, v: DVec2, speed: f64) -> bool {
        let relative = v - self.reference;
        let gap = self.bound - self.normal.dot(relative);
        gap > 0.0
            && (STRICT
                || gap
                    > 64.0 * f64::EPSILON * (1.0 + self.bound.abs() + relative.length().min(speed)))
    }

    fn deficit(self, v: DVec2) -> f64 {
        self.bound - self.normal.dot(v - self.reference)
    }
}

#[derive(Clone, Copy)]
enum Objective {
    Closest(DVec2),
    Maximize(DVec2),
}

fn clip(v: DVec2, speed: f64) -> DVec2 {
    let squared = v.dot(v);
    if squared > speed * speed {
        // Preserve verim's scaled fallback for exceptional magnitudes.
        let length = if squared.is_normal() {
            sqrt_f64(squared)
        } else {
            v.length()
        };
        v * (speed / length)
    } else {
        v
    }
}

fn linear_program1<const STRICT: bool>(
    lines: &[Line],
    i: usize,
    speed: f64,
    goal: Objective,
) -> Option<DVec2> {
    let line = lines[i];
    // Only the intersection with the origin-centered speed disc needs an
    // absolute offset. Never use this rounded offset to certify a velocity.
    let offset = line.deficit(DVec2::ZERO);
    if offset.abs() > speed {
        return None;
    }
    let origin = line.normal * offset;
    let tangent = DVec2::new(-line.normal.y, line.normal.x);
    let half = sqrt_f64(((speed - offset) * (speed + offset)).max(0.0));
    let (mut lo, mut hi) = (-half, half);
    for prior in &lines[..i] {
        let slope = prior.normal.dot(tangent);
        if slope == 0.0 || (!STRICT && slope.abs() <= 16.0 * f64::EPSILON) {
            if prior.violated::<STRICT>(origin, speed) {
                return None;
            }
        } else if slope > 0.0 {
            lo = lo.max(prior.deficit(origin) / slope);
        } else {
            hi = hi.min(prior.deficit(origin) / slope);
        }
        if lo > hi && (STRICT || lo - hi > 64.0 * f64::EPSILON * (1.0 + lo.abs() + hi.abs())) {
            return None;
        }
    }
    let t = match goal {
        Objective::Closest(v) => tangent.dot(v).max(lo).min(hi),
        Objective::Maximize(n) => {
            if n.dot(tangent) >= 0.0 {
                hi
            } else {
                lo
            }
        }
    };
    Some(origin + tangent * t)
}

fn linear_program2<const STRICT: bool>(
    lines: &[Line],
    speed: f64,
    goal: Objective,
) -> (DVec2, usize) {
    let mut v = match goal {
        Objective::Closest(p) => clip(p, speed),
        Objective::Maximize(n) => n * speed,
    };
    for (i, line) in lines.iter().enumerate() {
        if line.violated::<STRICT>(v, speed) {
            let Some(next) = linear_program1::<STRICT>(lines, i, speed, goal) else {
                return (v, i);
            };
            v = next;
        }
    }
    (v, lines.len())
}

fn linear_program3<const STRICT: bool>(
    lines: &[Line],
    hard: usize,
    failed: usize,
    speed: f64,
    mut v: DVec2,
    projected: &mut Vec<Line>,
) -> DVec2 {
    projected.clear();
    projected.extend_from_slice(&lines[..hard]);
    let mut worst = 0.0;
    for (i, &active) in lines.iter().enumerate().skip(failed) {
        let deficit = active.deficit(v);
        if deficit <= worst {
            continue;
        }
        projected.truncate(hard);
        // Constrain each earlier soft deficit to be <= the active deficit.
        // Maximizing the active normal then minimizes the worst deficit.
        for prior in &lines[hard..i] {
            let delta = prior.normal - active.normal;
            let len = delta.length();
            if len > 16.0 * f64::EPSILON {
                projected.push(Line {
                    normal: delta / len,
                    reference: active.reference,
                    bound: (prior.deficit(active.reference) - active.bound) / len,
                    time_scale: active.time_scale,
                });
            }
        }
        let (next, k) =
            linear_program2::<STRICT>(projected, speed, Objective::Maximize(active.normal));
        if k == projected.len() {
            v = next;
            worst = active.deficit(v);
        } else {
            worst = deficit;
        }
    }
    v
}

// All three binary32 squares are exact in binary64. Only a tie in the
// rounded sum needs the residual to decide which side of the circle wins.
fn within_speed(v: Vec2, speed: f64) -> bool {
    let v = DVec2::from(v);
    let (sum, error) = crate::geometry::two_sum(v.x * v.x, v.y * v.y);
    let limit = speed * speed;
    sum < limit || (sum == limit && error <= 0.0)
}

// Nearest binary32 rounding can put the velocity just outside the speed disc.
fn narrow(v: DVec2, speed: f64) -> Vec2 {
    let v = clip(v, speed);
    let mut result = Vec2::new(v.x as f32, v.y as f32);
    if !within_speed(result, speed) {
        let largest = if result.x.abs() >= result.y.abs() {
            &mut result.x
        } else {
            &mut result.y
        };
        let magnitude = largest.to_bits() & 0x7FFF_FFFF;
        if magnitude > 0 {
            *largest = f32::from_bits(largest.to_bits() - 1);
        }
    }
    result
}

// Rounding at a corner may require moving both components. Probe the nearest
// binary32 neighbors in a fixed order, with no tolerance on the returned value.
fn verified_velocity(
    lines: &[Line],
    speed: f64,
    rounded: Vec2,
    clears_walls: &impl Fn(DVec2) -> bool,
) -> Option<Vec2> {
    let valid = |candidate: Vec2| {
        let v = DVec2::from(candidate);
        within_speed(candidate, speed)
            && lines.iter().all(|line| line.deficit(v) <= 0.0)
            && clears_walls(v)
    };
    if valid(rounded) {
        return Some(rounded);
    }
    let nearby = |x: f32| {
        let (lo, hi) = (x.next_down(), x.next_up());
        [x, lo, hi, lo.next_down(), hi.next_up()]
    };
    let ys = nearby(rounded.y);
    for x in nearby(rounded.x) {
        for y in ys {
            let candidate = Vec2::new(x, y);
            if candidate != rounded && valid(candidate) {
                return Some(candidate);
            }
        }
    }
    None
}

// LP2 solves the feasible prefix. LP3 balances the first failing tier,
// holding earlier tiers hard and excluding later ones.
fn solve_prefix<const STRICT: bool>(
    lines: &[Line],
    wall_count: usize,
    hard_count: usize,
    speed: f64,
    goal: DVec2,
    projected: &mut Vec<Line>,
) -> (DVec2, usize) {
    let (v, failed) = linear_program2::<STRICT>(lines, speed, Objective::Closest(goal));
    if failed == lines.len() {
        return (v, failed);
    }
    let (start, end) = if failed < wall_count {
        (0, wall_count)
    } else if failed < hard_count {
        (wall_count, hard_count)
    } else {
        (hard_count, lines.len())
    };
    let balanced = linear_program3::<STRICT>(&lines[..end], start, failed, speed, v, projected);
    (balanced, start)
}

pub(super) fn solve(
    lines: &[Line],
    wall_count: usize,
    hard_count: usize,
    agent: &AvoidAgentInput,
    projected: &mut Vec<Line>,
    clears_walls: impl Fn(DVec2) -> bool,
) -> AvoidOutcome {
    let speed = f64::from(agent.speed_limit);
    // An in-disc binary32 goal survives both clips and narrowing unchanged.
    // With no lines there are no sweep candidates or deficits to verify.
    if lines.is_empty() && within_speed(agent.preferred_velocity, speed) {
        return AvoidOutcome::Feasible(agent.preferred_velocity);
    }
    let (mut v, mut required) = solve_prefix::<false>(
        lines,
        wall_count,
        hard_count,
        speed,
        agent.preferred_velocity.into(),
        projected,
    );
    // An initial penetration cannot be cleared over the *closed* interval.
    // Keep the emergency separation velocity and report the initial depth.
    let penetration = lines[..wall_count]
        .iter()
        .map(|line| line.bound * line.time_scale)
        .fold(0.0, f64::max);
    let check =
        |prefix: &[Line], candidate| verified_velocity(prefix, speed, candidate, &clears_walls);
    let mut verified = if required == lines.len() {
        check(lines, narrow(v, speed))
    } else {
        None
    };
    // A tolerance-sized deficit can be many binary32 ulps near zero. Project
    // the LP result (including any LP3 balance) onto each retained prefix
    // with strict inequalities before dropping another tier.
    while verified.is_none() && required > 0 {
        let prefix = &lines[..required];
        let (retry, retained) =
            solve_prefix::<true>(prefix, wall_count, hard_count, speed, v, projected);
        verified = check(prefix, narrow(retry, speed));
        if verified.is_some() {
            break;
        }
        v = retry;
        if retained < required {
            required = retained;
        } else if required > hard_count {
            required = hard_count;
        } else if required > wall_count {
            required = wall_count;
        } else {
            break;
        }
    }
    // Zero belongs to every initially clear stationary wall. It also covers
    // narrow corners with no representable nearby direction.
    if verified.is_none() && wall_count > 0 && penetration == 0.0 {
        required = wall_count;
        verified = check(&lines[..wall_count], Vec2::ZERO);
    }
    if required == lines.len()
        && penetration == 0.0
        && let Some(candidate) = verified
    {
        return AvoidOutcome::Feasible(candidate);
    }
    let fallback = verified.unwrap_or_else(|| narrow(v, speed));
    let loss = lines
        .iter()
        .map(|line| line.deficit(fallback.into()) * line.time_scale)
        .fold(penetration, f64::max);
    AvoidOutcome::Infeasible {
        fallback,
        violation: crate::positive_loss(loss),
    }
}
