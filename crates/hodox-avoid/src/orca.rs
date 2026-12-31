use crate::geometry::{Offset, clear_sweep};
use crate::lp::{self, Line};
use crate::{
    AvoidAgentInput, AvoidNeighbor, AvoidOutcome, PreparedAvoidScene, SolveScratch,
    WallClearanceConvention, overlaps, scene::PreparedWall, spatial_hash::reach,
};
use verim::DVec2;

fn radial(delta: DVec2, fallback: DVec2) -> (DVec2, f64) {
    let distance = delta.length();
    let normal = if distance > 0.0 {
        delta / distance
    } else {
        fallback
    };
    (normal, distance)
}

fn axis(a: u64, b: u64) -> DVec2 {
    if a <= b { DVec2::X } else { -DVec2::X }
}

struct DiscContext {
    horizon: f64,
    step: f64,
    responsibility: f64,
    other_id: u64,
}

fn disc(
    a: &AvoidNeighbor,
    other_position: DVec2,
    other_v: DVec2,
    other_r: f64,
    context: DiscContext,
) -> Line {
    let position = DVec2::from(a.position);
    let velocity = DVec2::from(a.velocity);
    let relative_position = other_position - position;
    let relative_velocity = velocity - other_v;
    let radius = f64::from(a.radius) + other_r;
    let distance_squared = relative_position.dot(relative_position);
    let radius_squared = radius * radius;
    // Construct the support plane n · (v - other_v) >= relative_bound directly.
    let (normal, relative_bound, time_scale) = if distance_squared <= radius_squared {
        // Contact forbids closing. Overlap requires separation on the same side,
        // even if the current velocity would cross the center within one step.
        let (normal, distance) = radial(-relative_position, axis(a.id.0, context.other_id));
        let depth = radius - distance;
        (normal, depth / context.step, context.step)
    } else {
        let w = relative_velocity - relative_position / context.horizon;
        let dot = w.dot(relative_position);
        if dot < 0.0 && dot * dot > radius_squared * w.dot(w) {
            // Outward support of the cutoff circle centered at p / horizon.
            let normal = w / w.length();
            let bound = (normal.dot(relative_position) + radius) / context.horizon;
            (normal, bound, context.horizon)
        } else {
            // Both tangent lines pass through the origin. Their outward unit
            // normals satisfy n · p = -radius, with the transverse component
            // pointing toward the side of the ray containing w.
            let leg = verim::sqrt_f64(distance_squared - radius_squared);
            let left = DVec2::new(-relative_position.y, relative_position.x);
            let side = if relative_position.perp_dot(w) > 0.0 {
                left
            } else {
                -left
            };
            let normal = (side * leg - relative_position * radius) / distance_squared;
            (normal, 0.0, context.horizon)
        }
    };
    // Interpolate the signed normal correction, including when the current
    // relative velocity is safe and the correction grants room to approach.
    let share = context.responsibility;
    let bound = (1.0 - share) * normal.dot(relative_velocity) + share * relative_bound;
    Line {
        normal,
        reference: other_v,
        bound,
        time_scale,
    }
}

fn clearance(a: &AvoidNeighbor, w: &PreparedWall) -> f64 {
    match w.clearance {
        WallClearanceConvention::SolidBoundary => f64::from(a.radius),
        WallClearanceConvention::ErodedAgentCenter => 0.0,
    }
}

fn wall(a: &AvoidNeighbor, w: &PreparedWall, horizon: f64, step: f64) -> Line {
    let p = DVec2::from(a.position);
    let [start, end] = w.ends;
    let edge = w.edge;
    let left = w.left;
    let from_start = Offset::between(p, start);
    let from_end = Offset::between(p, end);
    // Comparing a projection from one end against the rounded length can
    // discard the entire region near the other end of a very long wall.
    let (normal, d) = if edge.dot(from_start) <= 0.0 {
        radial(p - start, left)
    } else if edge.dot(from_end) >= 0.0 {
        radial(p - end, left)
    } else {
        let nearer = if (p - start).length_squared() <= (p - end).length_squared() {
            from_start
        } else {
            from_end
        };
        let perp = edge.left().dot(nearer) / w.length;
        (if perp < 0.0 { -left } else { left }, perp.abs())
    };
    let r = clearance(a, w);
    let time_scale = if d < r { step } else { horizon };
    Line {
        normal,
        reference: DVec2::ZERO,
        bound: (r - d) / time_scale,
        time_scale,
    }
}

fn responsibility(own: u8, other: u8) -> f64 {
    let a = u16::from(own) + 1;
    let b = u16::from(other) + 1;
    // The larger share lies in [0.5, 1), so Sterbenz's lemma makes the
    // subtraction exact. Both owners round the same division.
    let larger = f64::from(a.max(b)) / f64::from(a + b);
    if b >= a { larger } else { 1.0 - larger }
}

fn pair_horizon(a: &AvoidNeighbor, b: &AvoidNeighbor, reciprocal: bool) -> f64 {
    f64::from(if reciprocal {
        a.horizon.min(b.horizon)
    } else {
        a.horizon
    })
}

pub(super) enum Tier {
    OneWay,
    Reciprocal,
}

// Keep the exact directed pair predicate common to both paths. A host
// neighborhood can defer the peer's square root until after cheap filters.
#[inline]
pub(super) fn neighbor_tier(
    a: &AvoidNeighbor,
    b: &AvoidNeighbor,
    speed: f64,
    peer_speed: impl FnOnce() -> f64,
) -> Option<Tier> {
    if a.avoidance_mask & b.avoidance_group == 0 || !overlaps(a.height_span, b.height_span) {
        return None;
    }
    let reciprocal = b.avoidance_mask & a.avoidance_group != 0;
    let horizon = pair_horizon(a, b, reciprocal);
    let limit = reach(a, horizon, speed) + reach(b, horizon, peer_speed());
    let delta = DVec2::from(b.position) - DVec2::from(a.position);
    if delta.length_squared() > limit * limit {
        return None;
    }
    Some(if reciprocal {
        Tier::Reciprocal
    } else {
        Tier::OneWay
    })
}

pub(super) fn solve_prepared<'a>(
    owner: &AvoidAgentInput,
    peer: impl Fn(usize) -> &'a AvoidNeighbor,
    scene: &PreparedAvoidScene,
    time_step: f32,
    scratch: &mut SolveScratch,
) -> AvoidOutcome {
    let a = &owner.agent;
    let wall_horizon = f64::from(owner.wall_horizon);
    let step = f64::from(time_step);
    scratch.lines.clear();
    scratch.sweep_walls.clear();
    let travel = f64::from(owner.speed_limit) * wall_horizon;
    scene.visit_walls(a.height_span, &mut scratch.height_mask, |i| {
        let w = &scene.walls[i];
        let line = wall(a, w, wall_horizon, step);
        // Initial penetration already forces Infeasible. Keep the emergency
        // recovery plane, as well as every distant wall for LP3.
        if line.bound <= 0.0 && w.may_hit(a.position.into(), travel, clearance(a, w)) {
            scratch.sweep_walls.push(i);
        }
        scratch.lines.push(line);
    });
    let wall_count = scratch.lines.len();

    // Even a distant prescribed disc can restrict off-axis preferred motion.
    scene.visit_obstacles(a.height_span, &mut scratch.height_mask, |obstacle| {
        scratch.lines.push(disc(
            a,
            obstacle.position,
            obstacle.velocity,
            obstacle.radius,
            DiscContext {
                horizon: f64::from(a.horizon),
                step,
                responsibility: 1.0,
                other_id: 0,
            },
        ));
    });
    let hard_count = scratch.lines.len() + scratch.one_way_order.len();
    for (order, reciprocal) in [
        (&scratch.one_way_order, false),
        (&scratch.neighbor_order, true),
    ] {
        for &i in order {
            let b = peer(i);
            scratch.lines.push(disc(
                a,
                b.position.into(),
                b.velocity.into(),
                f64::from(b.radius),
                DiscContext {
                    horizon: pair_horizon(a, b, reciprocal),
                    step,
                    responsibility: if reciprocal {
                        responsibility(a.priority, b.priority)
                    } else {
                        1.0
                    },
                    other_id: b.id.0,
                },
            ));
        }
    }

    lp::solve(
        &scratch.lines,
        wall_count,
        hard_count,
        owner,
        &mut scratch.projected,
        |velocity| {
            scratch.sweep_walls.iter().all(|&i| {
                let w = &scene.walls[i];
                clear_sweep(
                    a.position.into(),
                    velocity,
                    wall_horizon,
                    w.ends,
                    clearance(a, w),
                )
            })
        },
    )
}

#[cfg(test)]
mod tests {
    use super::responsibility;

    #[test]
    fn priority_shares_are_exact_complements_for_every_pair() {
        // The larger share has denominator 2^53. Scaling by that power of two
        // is exact. Check both numerators are integers before adding as u64,
        // so a binary64 sum rounded to 1 cannot hide any rational error.
        const DENOMINATOR: u64 = 1 << 53;
        let numerator = |share: f64| {
            let scaled = share * DENOMINATOR as f64;
            assert_eq!(scaled, (scaled as u64) as f64);
            scaled as u64
        };
        for a in 0..=u8::MAX {
            for b in 0..=u8::MAX {
                let ab = responsibility(a, b);
                let ba = responsibility(b, a);
                assert_eq!(ab + ba, 1.0);
                assert_eq!((1.0 - ab).to_bits(), ba.to_bits());
                assert_eq!(numerator(ab) + numerator(ba), DENOMINATOR);
                assert_eq!(
                    ab.max(ba),
                    (f64::from(a.max(b)) + 1.0) / (f64::from(a) + f64::from(b) + 2.0)
                );
                assert_eq!(ab < ba, a > b);
            }
        }
    }
}
