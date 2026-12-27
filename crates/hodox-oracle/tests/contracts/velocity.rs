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
    let mut scratch = AvoidScratch::with_batch_capacities(1, 0, 1);
    let mut out = [ZERO];
    let mut w = wall();
    let mut check = |w| {
        solve_orca_batch(&[agent(1, 0.)], &[], &[w], PARAMS, &mut scratch, &mut out).unwrap();
        out[0]
    };
    // SolidBoundary applies radius 0.5 once: distance to wall at x=1.25 is 1.25, leaving 0.75 clearance over horizon 1.0.
    match check(w) {
        AvoidOutcome::Feasible(v) => {
            assert!(
                (v.x - 0.75).abs() <= 1e-5,
                "expected clamped x=0.75, got {v:?}"
            );
            assert!(v.y.abs() <= 1e-5, "expected y=0, got {v:?}");
        }
        other => panic!("expected feasible wall-clamped velocity, got {other:?}"),
    }
    // ErodedAgentCenter applies zero extra radius: preferred x=1.0 stays strictly feasible.
    w.clearance = WallClearanceConvention::ErodedAgentCenter;
    assert_eq!(check(w), AvoidOutcome::Feasible(Vec2::new(1.0, 0.0)));
    // Non-overlapping height span ignores the wall completely.
    w.clearance = WallClearanceConvention::SolidBoundary;
    w.height_span = [3., 4.];
    assert_eq!(check(w), AvoidOutcome::Feasible(Vec2::new(1.0, 0.0)));
}

#[test]
fn invalid_input_fails_before_output_and_neighbors_are_never_truncated() {
    let mut scratch = AvoidScratch::with_batch_capacities(2, 129, 1);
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
    let counts = allocation_counter::measure(|| {
        solve_orca_batch(&[a], &obstacles, &[], PARAMS, &mut scratch, &mut out).unwrap();
    });
    assert_eq!(counts.count_total, 0);
    // The 129th fast incoming obstacle must not be truncated: agent must steer away from preferred (1, 0).
    match out[0] {
        AvoidOutcome::Feasible(v) => assert!(
            (v - Vec2::new(1.0, 0.0)).length() > 0.5,
            "expected evasion from 129th obstacle, got {v:?}"
        ),
        AvoidOutcome::Infeasible { .. } => {}
    }
}

#[test]
fn candidate_checks_are_independent_of_batch_order() {
    let a = agent(1, 0.0);
    let mut b = agent(2, 2.0);
    b.preferred_velocity.x = -1.0;
    let mut c = agent(3, 0.0);
    c.height_span = [3., 5.];
    c.max_speed = 0.25;
    let mut scratch = AvoidScratch::with_batch_capacities(3, 0, 1);
    let mut out = [ZERO; 3];
    let counts = allocation_counter::measure(|| {
        solve_orca_batch(&[a, b, c], &[], &[], PARAMS, &mut scratch, &mut out).unwrap();
    });
    assert_eq!(counts.count_total, 0);
    // Head-on reciprocal agents steer apart feasibly (not stuck on preferred collision course).
    assert!(matches!(out[0], AvoidOutcome::Feasible(v) if v.x < 1.0 || v.y.abs() > 1e-4));
    assert!(matches!(out[1], AvoidOutcome::Feasible(v) if v.x > -1.0 || v.y.abs() > 1e-4));
    assert_eq!(out[2], AvoidOutcome::Feasible(Vec2::new(0.25, 0.0)));
    let expected = [out[2], out[1], out[0]];
    let counts_rev = allocation_counter::measure(|| {
        solve_orca_batch(&[c, b, a], &[], &[], PARAMS, &mut scratch, &mut out).unwrap();
    });
    assert_eq!(counts_rev.count_total, 0);
    assert_eq!(out, expected);
}
