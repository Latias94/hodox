//! ORCA/RVO behavioral contracts.

use hodox_avoid::*;
use verim::{Vec2, Vec3};

fn agent(id: u64, x: f32, y: f32, preferred: Vec2) -> AvoidAgentInput {
    AvoidAgentInput {
        id: AvoidAgentId(id),
        position: Vec2::new(x, y),
        velocity: Vec2::ZERO,
        preferred_velocity: preferred,
        radius: 0.3,
        max_speed: 2.0,
        height_span: [0.0, 2.0],
    }
}
fn solve(a: &[AvoidAgentInput], o: &[PassiveObstacle], w: &[WallSegment]) -> Vec<AvoidOutcome> {
    let mut scratch = AvoidScratch::with_capacity(a.len());
    let mut out = vec![AvoidOutcome::Feasible(Vec2::ZERO); a.len()];
    solve_orca_batch_with_options(
        a,
        o,
        w,
        AvoidParams { horizon: 2.0 },
        AvoidOptions::default(),
        &mut scratch,
        &mut out,
    )
    .unwrap();
    out
}

#[test]
fn platform_velocity_round_trip() {
    let island = Vec3::new(1.0, 2.0, 3.0);
    let arm = Vec3::new(4.0, 0.0, 5.0);
    let local = Vec3::new(0.5, 2.0, -1.0);
    let world = platform_world_velocity(island, 0.75, arm, 0.4, local);
    let back = platform_local_velocity(island, 0.75, arm, 0.4, world);
    assert!((back - local).length() < 1e-5);
}

#[test]
fn zero_distance_is_finite_and_id_stable() {
    let a = [agent(9, 0.0, 0.0, Vec2::X), agent(2, 0.0, 0.0, -Vec2::X)];
    let out = solve(&a, &[], &[]);
    for item in out {
        match item {
            AvoidOutcome::Feasible(v) => assert!(v.is_finite()),
            AvoidOutcome::Infeasible {
                fallback,
                violation,
            } => {
                assert!(fallback.is_finite());
                assert!(violation.is_finite());
            }
        }
    }
}

#[test]
fn permutation_preserves_results_by_id() {
    let a = [
        agent(1, -1.0, 0.0, Vec2::X),
        agent(2, 1.0, 0.0, -Vec2::X),
        agent(3, 0.0, 2.0, Vec2::new(0.0, -1.0)),
    ];
    let b = [a[2], a[0], a[1]];
    let left = solve(&a, &[], &[]);
    let right = solve(&b, &[], &[]);
    for (i, item) in a.iter().enumerate() {
        let j = b.iter().position(|v| v.id == item.id).unwrap();
        assert_eq!(left[i], right[j]);
    }
}

#[test]
fn height_spans_isolate_obstacles_and_walls() {
    let a = agent(1, 0.0, 0.0, Vec2::X);
    let obstacle = PassiveObstacle {
        position: Vec2::new(0.5, 0.0),
        velocity: Vec2::ZERO,
        radius: 0.5,
        height_span: [3.0, 4.0],
    };
    let wall = WallSegment {
        ends: [Vec2::new(0.5, -2.0), Vec2::new(0.5, 2.0)],
        clearance: WallClearanceConvention::SolidBoundary,
        height_span: [3.0, 4.0],
    };
    assert!(matches!(
        solve(&[a], &[obstacle], &[wall])[0],
        AvoidOutcome::Feasible(_)
    ));
}

#[test]
fn clearance_convention_is_distinct() {
    let a = agent(1, 0.0, 0.0, Vec2::X);
    let ends = [Vec2::new(1.0, -2.0), Vec2::new(1.0, 2.0)];
    let solid = WallSegment {
        ends,
        clearance: WallClearanceConvention::SolidBoundary,
        height_span: [0.0, 2.0],
    };
    let eroded = WallSegment {
        ends,
        clearance: WallClearanceConvention::ErodedAgentCenter,
        height_span: [0.0, 2.0],
    };
    let one = solve(&[a], &[], &[solid]);
    let two = solve(&[a], &[], &[eroded]);
    assert_ne!(one, two);
}

#[test]
fn zero_speed_overlap_reports_infeasible() {
    let mut a = agent(1, 0.0, 0.0, Vec2::X);
    let mut b = agent(2, 0.0, 0.0, -Vec2::X);
    a.max_speed = 0.0;
    b.max_speed = 0.0;
    let out = solve(&[a, b], &[], &[]);
    assert!(
        out.iter()
            .any(|v| matches!(v, AvoidOutcome::Infeasible { .. }))
    );
}

#[test]
fn stationary_wall_does_not_move_with_current_agent_velocity() {
    let mut a = agent(1, 0.0, 0.0, Vec2::ZERO);
    a.velocity = Vec2::new(5.0, 0.0);
    let wall = WallSegment {
        ends: [Vec2::new(1.0, -2.0), Vec2::new(1.0, 2.0)],
        clearance: WallClearanceConvention::SolidBoundary,
        height_span: [0.0, 2.0],
    };
    let out = solve(&[a], &[], &[wall]);
    assert_eq!(out, [AvoidOutcome::Feasible(Vec2::ZERO)]);
}

#[test]
fn perpendicular_corner_constraints_are_solved_jointly() {
    let a = agent(1, 0.0, 0.0, Vec2::new(2.0, 2.0));
    let walls = [
        WallSegment {
            ends: [Vec2::new(1.0, -2.0), Vec2::new(1.0, 1.0)],
            clearance: WallClearanceConvention::SolidBoundary,
            height_span: [0.0, 2.0],
        },
        WallSegment {
            ends: [Vec2::new(-2.0, 1.0), Vec2::new(1.0, 1.0)],
            clearance: WallClearanceConvention::SolidBoundary,
            height_span: [0.0, 2.0],
        },
    ];
    let out = solve(&[a], &[], &walls);
    let AvoidOutcome::Feasible(v) = out[0] else {
        panic!("corner constraints must be jointly feasible")
    };
    assert!(v.x <= 0.7);
    assert!(v.y <= 0.7);
}

#[test]
fn sixteen_agent_circle_swap_stays_collision_free() {
    let count = 16;
    let circle_radius = 5.0;
    let agent_radius = 0.2;
    let step = 0.1;
    let mut agents = [agent(0, 0.0, 0.0, Vec2::ZERO); 16];
    for (i, slot) in agents.iter_mut().enumerate() {
        let angle = core::f32::consts::TAU * i as f32 / count as f32;
        let position = Vec2::new(angle.cos() * circle_radius, angle.sin() * circle_radius);
        let goal = -position;
        *slot = AvoidAgentInput {
            id: AvoidAgentId(i as u64),
            position,
            velocity: Vec2::ZERO,
            preferred_velocity: goal.normalize_or_zero() * 1.5,
            radius: agent_radius,
            max_speed: 1.5,
            height_span: [0.0, 2.0],
        };
    }
    let mut scratch = AvoidScratch::with_capacity(count);
    let mut out = [AvoidOutcome::Feasible(Vec2::ZERO); 16];
    for _ in 0..120 {
        solve_orca_batch_with_options(
            &agents,
            &[],
            &[],
            AvoidParams { horizon: 2.0 },
            AvoidOptions::default(),
            &mut scratch,
            &mut out,
        )
        .unwrap();
        for (agent, outcome) in agents.iter_mut().zip(out) {
            let velocity = match outcome {
                AvoidOutcome::Feasible(v) => v,
                AvoidOutcome::Infeasible { fallback, .. } => fallback,
            };
            agent.velocity = velocity;
            agent.position += velocity * step;
        }
        for i in 0..count {
            for j in (i + 1)..count {
                let distance = (agents[i].position - agents[j].position).length();
                assert!(distance + 1.0e-3 >= agent_radius * 2.0);
            }
        }
    }
}

#[test]
fn insufficient_order_or_line_capacity_leaves_output_untouched() {
    let a = [agent(1, 0.0, 0.0, Vec2::X)];
    let walls = [
        WallSegment {
            ends: [Vec2::new(1.0, -1.0), Vec2::new(1.0, 1.0)],
            clearance: WallClearanceConvention::SolidBoundary,
            height_span: [0.0, 2.0],
        },
        WallSegment {
            ends: [Vec2::new(-1.0, 1.0), Vec2::new(1.0, 1.0)],
            clearance: WallClearanceConvention::SolidBoundary,
            height_span: [0.0, 2.0],
        },
    ];
    let sentinel = AvoidOutcome::Infeasible {
        fallback: Vec2::new(7.0, 8.0),
        violation: 9.0,
    };
    let mut out = [sentinel];
    let mut scratch = AvoidScratch::with_capacities(1, 1);
    assert_eq!(
        solve_orca_batch_with_options(
            &a,
            &[],
            &walls,
            AvoidParams { horizon: 1.0 },
            AvoidOptions::default(),
            &mut scratch,
            &mut out,
        ),
        Err(AvoidError::ScratchTooSmall)
    );
    assert_eq!(out, [sentinel]);

    let obstacle = PassiveObstacle {
        position: Vec2::new(1.0, 0.0),
        velocity: Vec2::ZERO,
        radius: 0.3,
        height_span: [0.0, 2.0],
    };
    let mut out = [sentinel];
    let mut scratch = AvoidScratch::with_capacities(1, 1);
    assert_eq!(
        solve_orca_batch_with_options(
            &a,
            &[obstacle],
            &[walls[0]],
            AvoidParams { horizon: 1.0 },
            AvoidOptions::default(),
            &mut scratch,
            &mut out,
        ),
        Err(AvoidError::ScratchTooSmall)
    );
    assert_eq!(out, [sentinel]);
}
