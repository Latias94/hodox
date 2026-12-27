use hodox_avoid::*;
use verim::{Vec2, Vec3};

const PARAMS: AvoidParams = AvoidParams { horizon: 1.0 };
const ZERO: AvoidOutcome = AvoidOutcome::Feasible(Vec2::ZERO);
fn agent(id: u64, x: f32) -> AvoidAgentInput {
    AvoidAgentInput {
        id: AvoidAgentId(id),
        position: Vec2::new(x, 0.),
        velocity: Vec2::ZERO,
        preferred_velocity: Vec2::new(1., 0.),
        radius: 0.5,
        max_speed: 2.,
        height_span: [0., 2.],
    }
}

fn wall() -> WallSegment {
    WallSegment {
        ends: [Vec2::new(1.25, -2.), Vec2::new(1.25, 2.)],
        height_span: [0., 1.],
        clearance: WallClearanceConvention::SolidBoundary,
    }
}

#[test]
fn p0_8_platform_composes_translation_rotation_and_lever_arm_once() {
    let v = Vec3::new(1., 2., 3.);
    let r = Vec3::new(4., 0., 5.);
    let local = Vec3::new(1., 2., 0.);
    assert_eq!(
        platform_world_velocity(v, 2., r, 0., local),
        Vec3::new(12., 4., -5.)
    );
    let rotated = platform_world_velocity(v, 2., r, core::f32::consts::FRAC_PI_2, local);
    assert!((rotated - Vec3::new(11., 4., -6.)).length() < 1e-5);
}

#[test]
fn success_and_capacity_errors_allocate_nothing() {
    let control = allocation_counter::measure(|| {
        core::hint::black_box(AvoidScratch::with_capacity(2));
    });
    assert!(control.count_total > 0);
    let agents = [agent(1, 0.), agent(2, 5.)];
    let mut out = [ZERO; 2];
    let mut full = AvoidScratch::with_capacity(2);
    let mut short = AvoidScratch::with_capacity(1);
    let success = allocation_counter::measure(|| {
        assert_eq!(
            solve_orca_batch(&agents, &[], &[], PARAMS, &mut full, &mut out),
            Ok(())
        );
    });
    assert_eq!(success.count_total, 0);
    assert_eq!(out, [AvoidOutcome::Feasible(Vec2::new(1., 0.)); 2]);
    let previous = out;
    let failure = allocation_counter::measure(|| {
        assert_eq!(
            solve_orca_batch(&agents, &[], &[], PARAMS, &mut short, &mut out),
            Err(AvoidError::ScratchTooSmall)
        );
        assert_eq!(
            solve_orca_batch(&agents, &[], &[], PARAMS, &mut full, &mut out[..1]),
            Err(AvoidError::ScratchTooSmall)
        );
    });
    assert_eq!(failure.count_total, 0);
    assert_eq!(out, previous);
}

#[test]
fn avoid_inflates_walls_once_and_checks_height_spans() {
    let mut scratch = AvoidScratch::with_capacity(1);
    let mut out = [ZERO];
    let mut w = wall();
    let mut check = |w| {
        solve_orca_batch(&[agent(1, 0.)], &[], &[w], PARAMS, &mut scratch, &mut out).unwrap();
        out[0]
    };
    assert!(matches!(check(w), AvoidOutcome::Infeasible { violation, .. } if violation == 0.25));
    w.clearance = WallClearanceConvention::ErodedAgentCenter;
    assert!(matches!(check(w), AvoidOutcome::Feasible(_)));
    w.clearance = WallClearanceConvention::SolidBoundary;
    w.height_span = [3., 4.];
    assert!(matches!(check(w), AvoidOutcome::Feasible(_)));
}

#[test]
fn invalid_input_fails_before_output_and_neighbors_are_never_truncated() {
    let mut scratch = AvoidScratch::with_capacity(2);
    let mut out = [ZERO; 2];
    let a = agent(1, 0.);
    for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut b = agent(2, 5.);
        b.velocity.y = value;
        assert_eq!(
            solve_orca_batch(&[a, b], &[], &[], PARAMS, &mut scratch, &mut out),
            Err(AvoidError::InvalidInput)
        );
        let mut bad = wall();
        bad.ends[1].x = value;
        assert_eq!(
            solve_orca_batch(&[a], &[], &[bad], PARAMS, &mut scratch, &mut out),
            Err(AvoidError::InvalidInput)
        );
    }
    assert_eq!(
        solve_orca_batch(&[a, a], &[], &[], PARAMS, &mut scratch, &mut out),
        Err(AvoidError::InvalidInput)
    );
    assert_eq!(out, [ZERO; 2]);
    let mut obstacles = [PassiveObstacle {
        position: Vec2::new(20., 0.),
        velocity: Vec2::ZERO,
        radius: 0.5,
        height_span: [0., 2.],
    }; 129];
    obstacles[128].velocity.x = -20.;
    solve_orca_batch(&[a], &obstacles, &[], PARAMS, &mut scratch, &mut out).unwrap();
    assert!(matches!(out[0], AvoidOutcome::Infeasible { .. }));
}

#[test]
fn candidate_checks_are_independent_of_batch_order() {
    let a = agent(1, 0.0);
    let mut b = agent(2, 2.0);
    b.preferred_velocity.x = -1.0;
    let mut c = agent(3, 0.0);
    c.height_span = [3., 5.];
    c.max_speed = 0.25;
    let mut scratch = AvoidScratch::with_capacity(3);
    let mut out = [ZERO; 3];
    let counts = allocation_counter::measure(|| {
        solve_orca_batch(&[a, b, c], &[], &[], PARAMS, &mut scratch, &mut out).unwrap();
    });
    assert_eq!(counts.count_total, 0);
    assert!(matches!(out[0], AvoidOutcome::Infeasible { .. }));
    assert!(matches!(out[1], AvoidOutcome::Infeasible { .. }));
    assert_eq!(out[2], AvoidOutcome::Feasible(Vec2::new(0.25, 0.0)));
    let expected = [out[2], out[1], out[0]];
    solve_orca_batch(&[c, b, a], &[], &[], PARAMS, &mut scratch, &mut out).unwrap();
    assert_eq!(out, expected);
}
