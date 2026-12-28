use crate::geometry::{Offset, clear_sweep};
use crate::lp::{self, Line};
use crate::{
    AvoidAgentInput, AvoidOptions, AvoidOutcome, PassiveObstacle, WallClearanceConvention,
    WallSegment,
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
    a: &AvoidAgentInput,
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
    let bound =
        (1.0 - share) * normal.dot(velocity) + share * (normal.dot(other_v) + relative_bound);
    Line {
        normal,
        bound,
        time_scale,
    }
}

fn clearance(a: &AvoidAgentInput, w: &WallSegment) -> f64 {
    match w.clearance {
        WallClearanceConvention::SolidBoundary => f64::from(a.radius),
        WallClearanceConvention::ErodedAgentCenter => 0.0,
    }
}

fn wall(a: &AvoidAgentInput, w: &WallSegment, horizon: f64, step: f64) -> Line {
    let p = DVec2::from(a.position);
    let [start, end] = w.ends.map(DVec2::from);
    let edge = Offset::between(end, start);
    let length = (end - start).length();
    let dir = (end - start) / length;
    let left = DVec2::new(-dir.y, dir.x);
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
        let perp = edge.left().dot(nearer) / length;
        (if perp < 0.0 { -left } else { left }, perp.abs())
    };
    let r = clearance(a, w);
    let time_scale = if d < r { step } else { horizon };
    Line {
        normal,
        bound: (r - d) / time_scale,
        time_scale,
    }
}

pub(crate) fn solve_agent(
    index: usize,
    agents: &[AvoidAgentInput],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    horizon: f32,
    options: AvoidOptions,
    scratch: &mut crate::AvoidScratch,
) -> AvoidOutcome {
    let a = agents[index];
    let h = f64::from(horizon);
    let step = f64::from(options.time_step);
    scratch.lines.clear();

    let active_walls = scratch
        .wall_order
        .iter()
        .map(|&i| &walls[i])
        .filter(|w| crate::overlaps(a.height_span, w.height_span));
    scratch
        .lines
        .extend(active_walls.clone().map(|w| wall(&a, w, h, step)));
    let wall_count = scratch.lines.len();

    for order_index in 0..scratch.obstacle_order.len() {
        let obstacle_index = scratch.obstacle_order[order_index];
        let obstacle = obstacles[obstacle_index];
        if crate::overlaps(a.height_span, obstacle.height_span) {
            scratch.lines.push(disc(
                &a,
                DVec2::from(obstacle.position),
                DVec2::from(obstacle.velocity),
                f64::from(obstacle.radius),
                DiscContext {
                    horizon: h,
                    step,
                    responsibility: 1.0,
                    other_id: 0,
                },
            ));
        }
    }
    let hard_count = scratch.lines.len();

    let share = f64::from(options.responsibility);
    for &neighbor_index in &scratch.neighbors {
        let neighbor = agents[neighbor_index];
        scratch.lines.push(disc(
            &a,
            DVec2::from(neighbor.position),
            DVec2::from(neighbor.velocity),
            f64::from(neighbor.radius),
            DiscContext {
                horizon: h,
                step,
                responsibility: if a.id < neighbor.id {
                    share
                } else {
                    1.0 - share
                },
                other_id: neighbor.id.0,
            },
        ));
    }

    lp::solve(
        &scratch.lines,
        wall_count,
        hard_count,
        &a,
        &mut scratch.projected,
        |velocity| {
            active_walls
                .clone()
                .zip(&scratch.lines[..wall_count])
                .all(|(w, line)| {
                    // Initial overlap already forces Infeasible. Keep its emergency
                    // half-plane for recovery while checking every other wall.
                    line.bound > 0.0
                        || clear_sweep(
                            a.position.into(),
                            velocity,
                            line.time_scale,
                            w.ends.map(DVec2::from),
                            clearance(&a, w),
                        )
                })
        },
    )
}
