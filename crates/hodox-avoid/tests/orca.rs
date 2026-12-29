//! ORCA/RVO behavioral contracts.

use hodox_avoid::*;
use verim::{Vec2, Vec3};

fn agent(id: u64, x: f32, y: f32, preferred: Vec2) -> AvoidAgentInput {
    AvoidAgentInput::new(AvoidAgentId(id), Vec2::new(x, y), 0.3, 2.0, 2.0)
        .height_span([0.0, 2.0])
        .preferred_velocity(preferred)
}

fn solve(a: &[AvoidAgentInput], o: &[PassiveObstacle], w: &[WallSegment]) -> Vec<AvoidOutcome> {
    solve_with(a, o, w, 1.0 / 60.0)
}

fn solve_with(
    a: &[AvoidAgentInput],
    o: &[PassiveObstacle],
    w: &[WallSegment],
    time_step: f32,
) -> Vec<AvoidOutcome> {
    let mut scratch = AvoidBatchScratch::with_capacity(a.len(), o.len(), w.len());
    let mut out = vec![AvoidOutcome::Feasible(Vec2::ZERO); a.len()];
    solve_orca_batch(a, o, w, time_step, &mut scratch, &mut out).unwrap();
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
        let j = b.iter().position(|v| v.agent.id == item.agent.id).unwrap();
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
    a.speed_limit = 0.0;
    b.speed_limit = 0.0;
    let out = solve(&[a, b], &[], &[]);
    assert!(
        out.iter()
            .any(|v| matches!(v, AvoidOutcome::Infeasible { .. }))
    );
}

#[test]
fn stationary_wall_does_not_move_with_current_agent_velocity() {
    let mut a = agent(1, 0.0, 0.0, Vec2::ZERO);
    a.agent.velocity = Vec2::new(5.0, 0.0);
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
        *slot = AvoidAgentInput::new(AvoidAgentId(i as u64), position, agent_radius, 1.5, 2.0)
            .preferred_velocity(goal.normalize_or_zero() * 1.5);
    }
    let mut scratch = AvoidBatchScratch::with_capacity(count, 0, 0);
    let mut out = [AvoidOutcome::Feasible(Vec2::ZERO); 16];
    for _ in 0..120 {
        let _guard = verim::fp_guard::DeterministicFpGuard::enter();
        solve_orca_batch(&agents, &[], &[], step, &mut scratch, &mut out).unwrap();
        for (input, outcome) in agents.iter_mut().zip(out) {
            let velocity = match outcome {
                AvoidOutcome::Feasible(v) => v,
                AvoidOutcome::Infeasible { fallback, .. } => fallback,
            };
            input.agent.velocity = velocity;
            input.agent.position += velocity * step;
        }
        for i in 0..count {
            for j in (i + 1)..count {
                let distance = (agents[i].agent.position - agents[j].agent.position).length();
                assert!(distance + 1.0e-3 >= agent_radius * 2.0);
            }
        }
    }
}

fn half_disc(id: u64, x: f32, preferred: Vec2) -> AvoidAgentInput {
    AvoidAgentInput::new(AvoidAgentId(id), Vec2::new(x, 0.0), 0.5, 2.0, 1.0)
        .height_span([0.0, 2.0])
        .preferred_velocity(preferred)
}

fn obstacle(x: f32, velocity: Vec2) -> PassiveObstacle {
    PassiveObstacle {
        position: Vec2::new(x, 0.0),
        velocity,
        radius: 0.5,
        height_span: [0.0, 2.0],
    }
}

fn solid_wall(x: f32) -> WallSegment {
    WallSegment {
        ends: [Vec2::new(x, -1.0), Vec2::new(x, 1.0)],
        clearance: WallClearanceConvention::SolidBoundary,
        height_span: [0.0, 2.0],
    }
}

fn feasible(outcome: AvoidOutcome) -> Vec2 {
    let AvoidOutcome::Feasible(velocity) = outcome else {
        panic!("expected a feasible velocity, got {outcome:?}")
    };
    velocity
}

fn infeasible(outcome: AvoidOutcome) -> (Vec2, f32) {
    let AvoidOutcome::Infeasible {
        fallback,
        violation,
    } = outcome
    else {
        panic!("expected an infeasible result, got {outcome:?}")
    };
    (fallback, violation)
}

// Minimize squared center distance over the entire interval independently of ORCA.
fn assert_clear(offset: Vec2, first: Vec2, second: Vec2, horizon: f64) {
    let (x, y) = (f64::from(offset.x), f64::from(offset.y));
    let dx = f64::from(second.x) - f64::from(first.x);
    let dy = f64::from(second.y) - f64::from(first.y);
    let speed_squared = dx * dx + dy * dy;
    let t = if speed_squared == 0.0 {
        0.0
    } else {
        (-(x * dx + y * dy) / speed_squared).clamp(0.0, horizon)
    };
    let distance_squared = (x + t * dx).powi(2) + (y + t * dy).powi(2);
    assert!(
        distance_squared >= 1.0,
        "{first:?} vs {second:?} at t={t}: d²={distance_squared}"
    );
}

#[test]
fn tangent_legs_preserve_safe_motion_and_deflect_incoming_obstacles() {
    let a = half_disc(1, 0.0, Vec2::ZERO);
    for side in [-1.0, 1.0] {
        for vx in [-2.0, 2.0] {
            let o = obstacle(2.0, Vec2::new(vx, 2.0 * side));
            assert_clear(o.position, Vec2::ZERO, o.velocity, 1.0);
            let v = feasible(solve_with(&[a], &[o], &[], 1.0)[0]);
            assert_eq!(v, Vec2::ZERO);
        }
        let o = obstacle(2.0, Vec2::new(-2.0, 0.25 * side));
        let v = feasible(solve_with(&[a], &[o], &[], 1.0)[0]);
        assert!(v.y * side < 0.0);
        assert_clear(o.position, v, o.velocity, 1.0);
    }
}

#[test]
fn reciprocal_shares_follow_priority_independently_of_id() {
    for moving in [false, true] {
        let velocity = if moving { Vec2::X } else { Vec2::ZERO };
        for (pa, pb, share) in [(2, 0, 0.25), (0, 0, 0.5), (0, 2, 0.75)] {
            let a = half_disc(1, 0.0, Vec2::X).velocity(velocity).priority(pa);
            let b = half_disc(2, 2.0, -Vec2::X).velocity(-velocity).priority(pb);
            let out = solve_with(&[a, b], &[], &[], 1.0);
            let reversed = solve_with(&[b, a], &[], &[], 1.0);
            assert_eq!(reversed, [out[1], out[0]]);
            let (va, vb) = (feasible(out[0]), feasible(out[1]));
            assert_clear(b.agent.position - a.agent.position, va, vb, 1.0);
            if !moving {
                assert_eq!(va.x, share);
                assert_eq!(vb.x, share - 1.0);
            }
        }
    }
}

#[test]
fn touching_and_overlapping_discs_cannot_tunnel_through_the_center() {
    let a = AvoidAgentInput::new(AvoidAgentId(1), Vec2::ZERO, 0.5, 3.0, 8.0)
        .velocity(Vec2::new(3.0, 0.0))
        .preferred_velocity(Vec2::new(3.0, 0.0));
    for seconds in [1.0, 8.0] {
        let o = obstacle(1.0, Vec2::ZERO);
        let v = feasible(solve_with(&[a], &[o], &[], seconds)[0]);
        assert!(v.x <= 0.0);
        assert_clear(o.position, v, o.velocity, f64::from(seconds));
        let overlapping = obstacle(0.5, Vec2::ZERO);
        let v = feasible(solve_with(&[a], &[overlapping], &[], seconds)[0]);
        assert!(v.x * seconds <= -0.5);
    }
}

#[test]
fn collinear_interior_uses_the_directed_wall_normal() {
    let a = agent(1, 0.0, 1.0, Vec2::X);
    let wall = WallSegment {
        ends: [Vec2::ZERO, Vec2::new(0.0, 49.0)],
        clearance: WallClearanceConvention::ErodedAgentCenter,
        ..solid_wall(0.0)
    };
    assert_eq!(feasible(solve(&[a], &[], &[wall])[0]), Vec2::ZERO);
}

#[test]
fn rounded_velocity_stays_inside_wall_and_speed_disc() {
    let a = half_disc(1, 0.0, Vec2::X);
    let v = feasible(solve_with(&[a.wall_horizon(3.0)], &[], &[solid_wall(1.5)], 1.0)[0]);
    assert!(v.x > 0.33333 && f64::from(v.x) * 3.0 <= 1.0);
    let diagonal = a.speed_limit(1.0).preferred_velocity(Vec2::new(3.0, 4.0));
    let v = feasible(solve(&[diagonal], &[], &[])[0]);
    assert!(f64::from(v.x).powi(2) + f64::from(v.y).powi(2) <= 1.0);
}

#[test]
fn huge_speed_limit_does_not_relax_local_wall_constraint() {
    let a = AvoidAgentInput::new(AvoidAgentId(1), Vec2::ZERO, 0.5, 1e15, 1.0)
        .preferred_velocity(Vec2::X);
    assert_eq!(
        feasible(solve(&[a], &[], &[solid_wall(0.5)])[0]),
        Vec2::ZERO
    );
}

#[test]
fn unrepresentable_wall_intersection_is_not_reported_feasible() {
    // Both bounds are exactly 1/3 in real arithmetic, with no binary32 solution.
    let a = half_disc(1, 0.0, Vec2::X);
    let walls = [solid_wall(-0.25), solid_wall(1.5)];
    let (_, loss) = infeasible(solve_with(&[a.wall_horizon(3.0)], &[], &walls, 0.75)[0]);
    assert!(loss > 0.0 && loss.is_finite());
}

#[test]
fn reversed_coincident_walls_have_bit_identical_fallback_in_either_order() {
    let a = half_disc(1, 0.0, Vec2::ZERO).speed_limit(1.0);
    let up = solid_wall(0.0);
    let mut down = solid_wall(-0.0);
    down.ends.reverse();
    let bits = |walls: [WallSegment; 2]| {
        let (v, loss) = infeasible(solve_with(&[a], &[], &walls, 1.0)[0]);
        [v.x.to_bits(), v.y.to_bits(), loss.to_bits()]
    };
    assert_eq!(bits([up, down]), bits([down, up]));
}

#[test]
fn failed_tier_minimizes_its_own_worst_deficit() {
    let a = half_disc(1, 0.0, Vec2::ZERO).speed_limit(1.0);
    let o = obstacle(0.25, Vec2::ZERO);
    let dt = 0.125;
    let (v, loss) = infeasible(solve_with(&[a], &[o], &[solid_wall(-0.25)], dt)[0]);
    assert_eq!(v, Vec2::X);
    assert_eq!(loss, 0.875); // All tiers contribute to the diagnostic.
    // An impossible obstacle cannot degrade a feasible wall.
    let (v, _) = infeasible(solve_with(&[a], &[o], &[solid_wall(-0.5)], dt)[0]);
    assert_eq!(v.x, 0.0);
    // An impossible agent constraint cannot degrade a feasible obstacle.
    let b = half_disc(2, 0.25, Vec2::ZERO);
    let (v, _) = infeasible(solve_with(&[a, b], &[obstacle(-1.0, Vec2::ZERO)], &[], dt)[0]);
    assert_eq!(v.x, 0.0);
}

#[test]
fn violation_is_finite_distance_at_normal_and_tiny_steps() {
    for (radius, seconds) in [(0.5, 0.125), (16.0, 2.0_f32.powi(-125))] {
        let a = AvoidAgentInput::new(AvoidAgentId(1), Vec2::ZERO, radius, 0.0, 1.0);
        let (v, loss) = infeasible(solve_with(&[a], &[], &[solid_wall(0.0)], seconds)[0]);
        assert_eq!(v, Vec2::ZERO);
        assert_eq!(loss, radius);
    }
}

#[test]
fn fallback_balances_conflicting_obstacles_before_reciprocal_agents() {
    let a = half_disc(1, 0.0, Vec2::ZERO);
    let b = half_disc(2, 0.25, Vec2::ZERO);
    let obstacles = [obstacle(-0.75, Vec2::ZERO), obstacle(0.75, Vec2::ZERO)];
    let walls = [solid_wall(-0.625)];
    let (v, _) = infeasible(solve_with(&[a, b], &obstacles, &walls, 1.0)[0]);
    assert_eq!(v.x, 0.0);
}

#[test]
fn rounding_conflict_preserves_the_higher_priority_wall() {
    let a = half_disc(1, 0.0, Vec2::X);
    let o = obstacle(-0.75, Vec2::ZERO);
    // The wall requires vx <= 1/3 and the overlapping obstacle requires vx >= 1/3.
    let (v, loss) =
        infeasible(solve_with(&[a.wall_horizon(3.0)], &[o], &[solid_wall(1.5)], 0.75)[0]);
    assert!(f64::from(v.x) * 3.0 <= 1.0);
    assert!(loss > 0.0);
}

#[test]
fn passive_violation_uses_the_prediction_window_and_saturates_on_overflow() {
    let mut a = AvoidAgentInput::new(AvoidAgentId(1), Vec2::ZERO, 0.5, 0.0, 4.0);
    let incoming = obstacle(2.0, Vec2::new(-0.375, 0.0));
    let (_, loss) = infeasible(solve_with(&[a], &[incoming], &[], 0.125)[0]);
    assert_eq!(loss, 0.5);

    a.agent.radius = f32::MAX;
    let huge = PassiveObstacle {
        radius: f32::MAX,
        ..obstacle(0.0, Vec2::ZERO)
    };
    let (_, loss) = infeasible(solve_with(&[a], &[huge], &[], 1.0)[0]);
    assert_eq!(loss, f32::MAX);
}

#[test]
fn mixed_exponent_wall_keeps_interior_centers_on_the_correct_side() {
    let far = Vec2::new(-2.0_f32.powi(60), 0.0);
    for ends in [[far, Vec2::X], [Vec2::X, far]] {
        let wall = WallSegment::new(ends, WallClearanceConvention::ErodedAgentCenter);
        let left = if ends[0] == far { Vec2::Y } else { -Vec2::Y };
        for p in [Vec2::Y * 0.25, Vec2::ZERO] {
            let preferred = if p == Vec2::ZERO { -left } else { -Vec2::Y };
            let a = AvoidAgentInput::new(AvoidAgentId(1), p, 0.5, 1.0, 1.0)
                .preferred_velocity(preferred);
            let v = feasible(solve_with(&[a], &[], &[wall], 1.0)[0]);
            assert_eq!(v, -p);
        }
    }
}

#[test]
fn strict_retry_preserves_wall_against_sub_tolerance_preference_and_obstacle() {
    let tiny = 2.0_f32.powi(-50);
    let a = half_disc(1, 0.0, -Vec2::Y * tiny);
    let wall = WallSegment::new(
        [-Vec2::X, Vec2::X],
        WallClearanceConvention::ErodedAgentCenter,
    );
    let v = feasible(solve_with(&[a], &[], &[wall], 1.0)[0]);
    assert_eq!(v, Vec2::ZERO);
    let obstacle = PassiveObstacle::new(Vec2::Y, 0.5).velocity(-Vec2::Y * tiny);
    let (v, loss) = infeasible(solve_with(&[a], &[obstacle], &[wall], 1.0)[0]);
    assert!(v.y >= 0.0);
    assert_eq!(loss, tiny);
}

#[test]
fn platform_cancels_overflowing_angular_velocity_before_narrowing() {
    let island = Vec3::new(-f32::MAX, 0.0, 0.0);
    let arm = Vec3::new(0.0, 0.0, f32::MAX);
    let world = platform_world_velocity(island, 2.0, arm, 0.0, Vec3::ZERO);
    assert_eq!(world, -island);
    assert_eq!(
        platform_local_velocity(island, 2.0, arm, 0.0, world),
        Vec3::ZERO
    );
    assert_eq!(
        platform_local_velocity(island, 2.0, arm, 0.0, Vec3::ZERO),
        island
    );
}

#[test]
fn sweep_rejects_clearance_lost_in_a_rounded_plane_bound() {
    // Both the wall ordinate and the radius disappear in 2^60 - 0.25 - r.
    // The rounded plane accepts the preferred velocity, which ends below the wall.
    let height = 2.0_f32.powi(60);
    let a = AvoidAgentInput::new(AvoidAgentId(1), Vec2::Y * height, 0.5, height, 0.5)
        .wall_horizon(2.0)
        .preferred_velocity(-Vec2::Y * (height / 2.0));
    for (clearance, min_y) in [
        (WallClearanceConvention::SolidBoundary, 0.75),
        (WallClearanceConvention::ErodedAgentCenter, 0.25),
    ] {
        let wall = WallSegment::new([Vec2::new(-1.0, 0.25), Vec2::new(1.0, 0.25)], clearance);
        let v = feasible(solve_with(&[a], &[], &[wall], 0.25)[0]);
        assert!(f64::from(height) + 2.0 * f64::from(v.y) >= min_y);
        assert_eq!(v.y, (-height / 2.0).next_up());
    }
}

#[test]
fn initial_wall_penetration_reports_recovery_even_if_the_step_clears_it() {
    let a = half_disc(1, 0.0, Vec2::ZERO);
    let (v, loss) = infeasible(solve_with(&[a], &[], &[solid_wall(-0.25)], 0.5)[0]);
    assert_eq!(v, Vec2::X * 0.5);
    assert_eq!(loss, 0.25);
}

#[test]
fn strict_retry_preserves_passive_obstacle_before_reciprocal_neighbor() {
    let tiny = 2.0_f32.powi(-50);
    let a = half_disc(1, 0.0, -Vec2::Y * tiny);
    let b = AvoidAgentInput::new(AvoidAgentId(2), Vec2::Y, 0.5, 1.0, 1.0)
        .velocity(-Vec2::Y * (2.0 * tiny));
    let passive = PassiveObstacle::new(-Vec2::Y, 0.5);
    let (v, loss) = infeasible(solve_with(&[a, b], &[passive], &[], 1.0)[0]);
    assert!(v.y >= 0.0);
    assert_eq!(loss, tiny);
}
