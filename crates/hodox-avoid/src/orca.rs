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

fn wall(a: AvoidAgentInput, w: &WallSegment, horizon: f64, step: f64) -> Line {
    let p = DVec2::from(a.position);
    let start = DVec2::from(w.ends[0]);
    let end = DVec2::from(w.ends[1]);
    let edge = end - start;
    let length = edge.length();
    let dir = edge / length;
    let left = DVec2::new(-dir.y, dir.x);
    let along = (p - start).dot(dir);
    let (normal, d) = if along <= 0.0 || along >= length {
        let endpoint = if along <= 0.0 { start } else { end };
        radial(p - endpoint, left)
    } else {
        // Take the cross product before normalization to preserve collinearity.
        let perp = edge.perp_dot(p - start) / length;
        (if perp < 0.0 { -left } else { left }, perp.abs())
    };
    let r = match w.clearance {
        WallClearanceConvention::SolidBoundary => f64::from(a.radius),
        WallClearanceConvention::ErodedAgentCenter => 0.0,
    };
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

    for order_index in 0..scratch.wall_order.len() {
        let wall_index = scratch.wall_order[order_index];
        let wall_segment = &walls[wall_index];
        if crate::overlaps(a.height_span, wall_segment.height_span) {
            scratch.lines.push(wall(a, wall_segment, h, step));
        }
    }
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
        a.preferred_velocity,
        a.max_speed,
        &mut scratch.projected,
    )
}
