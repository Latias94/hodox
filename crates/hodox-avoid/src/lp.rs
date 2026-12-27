//! Incremental convex programs in velocity space.
use crate::AvoidOutcome;
use alloc::vec::Vec;
use verim::{DVec2, Vec2, sqrt_f64};

/// The permitted side is `normal.dot(v) >= bound`, with unit normal.
#[derive(Debug, Clone, Copy)]
pub(super) struct Line {
    pub normal: DVec2,
    pub bound: f64,
    /// Converts a velocity shortfall to distance for the reported violation.
    pub time_scale: f64,
}

impl Line {
    fn tolerance(self, v: DVec2, speed: f64) -> f64 {
        64.0 * f64::EPSILON * (1.0 + self.bound.abs() + v.length().min(speed))
    }

    fn deficit(self, v: DVec2) -> f64 {
        self.bound - self.normal.dot(v)
    }
}

#[derive(Clone, Copy)]
enum Objective {
    Closest(DVec2),
    Maximize(DVec2),
}

pub(super) fn clip(v: DVec2, speed: f64) -> DVec2 {
    if v.dot(v) > speed * speed {
        v * (speed / v.length())
    } else {
        v
    }
}

fn linear_program1(lines: &[Line], i: usize, speed: f64, goal: Objective) -> Option<DVec2> {
    let line = lines[i];
    if line.bound.abs() > speed {
        return None;
    }
    let origin = line.normal * line.bound;
    let tangent = DVec2::new(-line.normal.y, line.normal.x);
    let half = sqrt_f64(((speed - line.bound) * (speed + line.bound)).max(0.0));
    let (mut lo, mut hi) = (-half, half);
    for prior in &lines[..i] {
        let slope = prior.normal.dot(tangent);
        let gap = prior.deficit(origin);
        if slope.abs() <= 16.0 * f64::EPSILON {
            if gap > prior.tolerance(origin, speed) {
                return None;
            }
        } else if slope > 0.0 {
            lo = lo.max(gap / slope);
        } else {
            hi = hi.min(gap / slope);
        }
        if lo > hi && lo - hi > 64.0 * f64::EPSILON * (1.0 + lo.abs() + hi.abs()) {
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

fn linear_program2(lines: &[Line], speed: f64, goal: Objective) -> (DVec2, usize) {
    let mut v = match goal {
        Objective::Closest(p) => clip(p, speed),
        Objective::Maximize(n) => n * speed,
    };
    for (i, line) in lines.iter().enumerate() {
        let gap = line.deficit(v);
        if gap > 0.0 && gap > line.tolerance(v, speed) {
            let Some(next) = linear_program1(lines, i, speed, goal) else {
                return (v, i);
            };
            v = next;
        }
    }
    (v, lines.len())
}

fn linear_program3(
    lines: &[Line],
    hard: usize,
    failed: usize,
    speed: f64,
    mut v: DVec2,
    projected: &mut Vec<Line>,
) -> DVec2 {
    let mut worst = 0.0;
    for (i, &active) in lines.iter().enumerate().skip(failed) {
        if active.deficit(v) <= worst {
            continue;
        }
        projected.clear();
        projected.extend_from_slice(&lines[..hard]);
        // Constrain each earlier soft deficit to be <= the active deficit.
        // Maximizing the active normal then minimizes the worst deficit.
        for prior in &lines[hard..i] {
            let delta = prior.normal - active.normal;
            let len = delta.length();
            if len > 16.0 * f64::EPSILON {
                projected.push(Line {
                    normal: delta / len,
                    bound: (prior.bound - active.bound) / len,
                    time_scale: active.time_scale,
                });
            }
        }
        let (next, k) = linear_program2(projected, speed, Objective::Maximize(active.normal));
        if k == projected.len() {
            v = next;
        }
        worst = active.deficit(v);
    }
    v
}

// Nearest binary32 rounding can put the velocity just outside the speed disc.
pub(super) fn narrow(v: DVec2, speed: f64) -> Vec2 {
    let v = clip(v, speed);
    let mut result = Vec2::new(v.x as f32, v.y as f32);
    if DVec2::from(result).length_squared() > speed * speed {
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
fn verified_velocity(lines: &[Line], speed: f64, rounded: Vec2) -> Option<Vec2> {
    let valid = |candidate: Vec2| {
        let v = DVec2::from(candidate);
        v.length_squared() <= speed * speed && lines.iter().all(|line| line.deficit(v) <= 0.0)
    };
    if valid(rounded) {
        return Some(rounded);
    }
    let nearby = |x: f32| {
        let (lo, hi) = (x.next_down(), x.next_up());
        [x, lo, hi, lo.next_down(), hi.next_up()]
    };
    for x in nearby(rounded.x) {
        for y in nearby(rounded.y) {
            let candidate = Vec2::new(x, y);
            if candidate != rounded && valid(candidate) {
                return Some(candidate);
            }
        }
    }
    None
}

pub(super) fn solve(
    lines: &[Line],
    wall_count: usize,
    hard_count: usize,
    preferred: Vec2,
    speed: f32,
    projected: &mut Vec<Line>,
) -> AvoidOutcome {
    let speed = f64::from(speed);
    let (mut v, failed) = linear_program2(lines, speed, Objective::Closest(preferred.into()));
    // LP2 has already solved the feasible prefix. LP3 balances every line of
    // the first failing tier, holding earlier tiers hard and excluding later ones.
    let mut required = lines.len();
    for (start, end) in [
        (0, wall_count),
        (wall_count, hard_count),
        (hard_count, lines.len()),
    ] {
        if failed < end {
            v = linear_program3(&lines[..end], start, failed, speed, v, projected);
            required = start;
            break;
        }
    }

    // Even a feasible real intersection can have no binary32 point. Keep the
    // same priorities when deciding which constraints to retain after rounding.
    let rounded = narrow(v, speed);
    let fallback = loop {
        if let Some(candidate) = verified_velocity(&lines[..required], speed, rounded) {
            if required == lines.len() {
                return AvoidOutcome::Feasible(candidate);
            }
            break candidate;
        }
        if required > hard_count {
            required = hard_count;
        } else if required > wall_count {
            required = wall_count;
        } else {
            break rounded;
        }
    };
    let loss = lines
        .iter()
        .map(|line| line.deficit(fallback.into()) * line.time_scale)
        .fold(0.0, f64::max);
    AvoidOutcome::Infeasible {
        fallback,
        violation: crate::positive_loss(loss),
    }
}
