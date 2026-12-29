use hodox_avoid::*;
use verim::{Vec2, Vec3};

const DT: f32 = 1. / 60.;
const ZERO: AvoidOutcome = AvoidOutcome::Feasible(Vec2::ZERO);
fn agent(id: u64, x: f32) -> AvoidAgentInput {
    AvoidAgentInput::new(AvoidAgentId(id), Vec2::new(x, 0.), 0.5, 2., 1.)
        .preferred_velocity(Vec2::X)
        .height_span([0., 2.])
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
        core::hint::black_box(AvoidBatchScratch::with_capacity(2, 0, 0));
    });
    assert!(control.count_total > 0);
    let agents = [agent(1, 0.), agent(2, 5.)];
    let mut out = [ZERO; 2];
    let mut full = AvoidBatchScratch::with_capacity(2, 0, 0);
    let mut short = AvoidBatchScratch::with_capacity(1, 0, 0);
    let success = allocation_counter::measure(|| {
        assert_eq!(
            solve_orca_batch(&agents, &[], &[], DT, &mut full, &mut out),
            Ok(())
        );
    });
    assert_eq!(success.count_total, 0);
    assert_eq!(out, [AvoidOutcome::Feasible(Vec2::new(1., 0.)); 2]);
    let previous = out;
    let failure = allocation_counter::measure(|| {
        assert_eq!(
            solve_orca_batch(&agents, &[], &[], DT, &mut short, &mut out),
            Err(AvoidError::ScratchTooSmall)
        );
        assert_eq!(
            solve_orca_batch(&agents, &[], &[], DT, &mut full, &mut out[..1]),
            Err(AvoidError::ScratchTooSmall)
        );
    });
    assert_eq!(failure.count_total, 0);
    assert_eq!(out, previous);
}

#[test]
fn avoid_inflates_walls_once_and_checks_height_spans() {
    let mut scratch = AvoidBatchScratch::with_capacity(1, 0, 1);
    let mut out = [ZERO];
    let mut w = wall();
    let mut check = |w| {
        solve_orca_batch(&[agent(1, 0.)], &[], &[w], DT, &mut scratch, &mut out).unwrap();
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

fn min_distance_over_horizon(p_a: Vec2, v_a: Vec2, p_b: Vec2, v_b: Vec2, horizon: f64) -> f64 {
    let dp = verim::DVec2::from(p_b) - verim::DVec2::from(p_a);
    let dv = verim::DVec2::from(v_b) - verim::DVec2::from(v_a);
    let dv_sq = dv.dot(dv);
    let t = if dv_sq > 0.0 {
        (-dp.dot(dv) / dv_sq).clamp(0.0, horizon)
    } else {
        0.0
    };
    let sep = dp + dv * t;
    verim::sqrt_f64(sep.dot(sep))
}

#[test]
fn invalid_input_fails_before_output_and_neighbors_are_never_truncated() {
    let mut scratch = AvoidBatchScratch::with_capacity(2, 129, 1);
    let mut out = [ZERO; 2];
    let a = agent(1, 0.);
    for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let mut b = agent(2, 5.);
        b.agent.velocity.y = value;
        assert_eq!(
            solve_orca_batch(&[a, b], &[], &[], DT, &mut scratch, &mut out),
            Err(AvoidError::InvalidInput)
        );
        let mut bad = wall();
        bad.ends[1].x = value;
        assert_eq!(
            solve_orca_batch(&[a], &[], &[bad], DT, &mut scratch, &mut out),
            Err(AvoidError::InvalidInput)
        );
    }
    assert_eq!(
        solve_orca_batch(&[a, a], &[], &[], DT, &mut scratch, &mut out),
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
        solve_orca_batch(&[a], &obstacles, &[], DT, &mut scratch, &mut out).unwrap();
    });
    assert_eq!(counts.count_total, 0);
    // The 129th fast incoming obstacle has a feasible evasion within max_speed=2 and must not collide.
    let AvoidOutcome::Feasible(vel) = out[0] else {
        panic!(
            "expected feasible evasion for 129th obstacle, got {:?}",
            out[0]
        );
    };
    assert!(
        verim::DVec2::from(vel).length_squared()
            <= f64::from(a.agent.max_speed) * f64::from(a.agent.max_speed)
    );
    let min_sep = min_distance_over_horizon(
        a.agent.position,
        vel,
        obstacles[128].position,
        obstacles[128].velocity,
        f64::from(a.agent.horizon),
    );
    assert!(
        min_sep >= f64::from(a.agent.radius + obstacles[128].radius),
        "expected collision-free clearance >= 1.0, got {min_sep} for vel {vel:?}"
    );
}

#[test]
fn candidate_checks_are_independent_of_batch_order() {
    let a = agent(1, 0.0);
    let mut b = agent(2, 2.0);
    b.preferred_velocity.x = -1.0;
    let mut c = agent(3, 0.0);
    c.agent.height_span = [3., 5.];
    c.agent.max_speed = 0.25;
    c.speed_limit = 0.25;
    let mut scratch = AvoidBatchScratch::with_capacity(3, 0, 1);
    let mut out = [ZERO; 3];
    let counts = allocation_counter::measure(|| {
        solve_orca_batch(&[a, b, c], &[], &[], DT, &mut scratch, &mut out).unwrap();
    });
    assert_eq!(counts.count_total, 0);
    let (AvoidOutcome::Feasible(va), AvoidOutcome::Feasible(vb)) = (out[0], out[1]) else {
        panic!("expected feasible reciprocal pair, got {:?}", &out[..2]);
    };
    assert!(
        verim::DVec2::from(va).length_squared()
            <= f64::from(a.agent.max_speed) * f64::from(a.agent.max_speed)
    );
    assert!(
        verim::DVec2::from(vb).length_squared()
            <= f64::from(b.agent.max_speed) * f64::from(b.agent.max_speed)
    );
    let pair_sep = min_distance_over_horizon(
        a.agent.position,
        va,
        b.agent.position,
        vb,
        f64::from(a.agent.horizon),
    );
    assert!(
        pair_sep >= f64::from(a.agent.radius + b.agent.radius),
        "reciprocal pair collided over horizon: min_sep={pair_sep}, va={va:?}, vb={vb:?}"
    );
    assert_eq!(out[2], AvoidOutcome::Feasible(Vec2::new(0.25, 0.0)));
    let expected = [out[2], out[1], out[0]];
    let counts_rev = allocation_counter::measure(|| {
        solve_orca_batch(&[c, b, a], &[], &[], DT, &mut scratch, &mut out).unwrap();
    });
    assert_eq!(counts_rev.count_total, 0);
    assert_eq!(out, expected);
}
