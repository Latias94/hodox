use crate::lp::{self, Line};
use crate::{
    AvoidAgentInput, AvoidOptions, AvoidOutcome, PassiveObstacle, WallClearanceConvention,
    WallSegment,
};
use verim::DVec2;

fn unit(d: DVec2, fallback: DVec2) -> DVec2 {
    let n = d.length();
    if n > 0.0 { d / n } else { fallback }
}

fn axis(a: u64, b: u64) -> DVec2 {
    if a <= b { DVec2::X } else { -DVec2::X }
}

struct DiscContext {
    horizon: f64,
    step: f64,
    reciprocal: bool,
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
    let (direction, correction) = if distance_squared > radius_squared {
        let inverse_horizon = 1.0 / context.horizon;
        let w = relative_velocity - relative_position * inverse_horizon;
        let w_squared = w.dot(w);
        let dot = w.dot(relative_position);
        if dot < 0.0 && dot * dot > radius_squared * w_squared {
            let length = w.length();
            let unit_w = unit(w, axis(a.id.0, context.other_id));
            (
                DVec2::new(-unit_w.y, unit_w.x),
                unit_w * (radius * inverse_horizon - length),
            )
        } else {
            let leg = verim::sqrt_f64((distance_squared - radius_squared).max(0.0));
            let perpendicular = DVec2::new(-relative_position.y, relative_position.x);
            let direction = if relative_position.perp_dot(w) > 0.0 {
                (relative_position * leg - perpendicular * radius) / distance_squared
            } else {
                -(relative_position * leg + perpendicular * radius) / distance_squared
            };
            (
                direction,
                direction * relative_velocity.dot(direction) - relative_velocity,
            )
        }
    } else {
        let inverse_step = 1.0 / context.step;
        let w = relative_velocity - relative_position * inverse_step;
        let length = w.length();
        let unit_w = unit(w, axis(a.id.0, context.other_id));
        (
            DVec2::new(-unit_w.y, unit_w.x),
            unit_w * (radius * inverse_step - length),
        )
    };
    let responsibility = if context.reciprocal {
        context.responsibility
    } else {
        1.0
    };
    let point = velocity + correction * responsibility;
    let normal = DVec2::new(direction.y, -direction.x);
    Line {
        normal,
        bound: normal.dot(point),
    }
}

fn wall(a: AvoidAgentInput, w: &WallSegment, horizon: f64, step: f64) -> Line {
    let p = DVec2::from(a.position);
    let start = DVec2::from(w.ends[0]);
    let end = DVec2::from(w.ends[1]);
    let edge = end - start;
    let t = ((p - start).dot(edge) / edge.dot(edge)).clamp(0.0, 1.0);
    let nearest = start + edge * t;
    let delta = p - nearest;
    let d = delta.length();
    let fallback = unit(DVec2::new(-edge.y, edge.x), DVec2::X);
    let n = unit(delta, fallback);
    let r = match w.clearance {
        WallClearanceConvention::SolidBoundary => f64::from(a.radius),
        WallClearanceConvention::ErodedAgentCenter => 0.0,
    };
    let bound = if d < r {
        (r - d) / step
    } else {
        (r - d) / horizon
    };
    Line { normal: n, bound }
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
                    reciprocal: false,
                    responsibility: 1.0,
                    other_id: 0,
                },
            ));
        }
    }
    let hard_count = scratch.lines.len();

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
                reciprocal: true,
                responsibility: f64::from(options.responsibility),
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
