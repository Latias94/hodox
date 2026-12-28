use super::{
    A, DVec3, DeterministicFpGuard, FILTER, IslandId, IslandPose3d, NavWallSegment3d, NavWorld3d,
    SOLID, floors,
};
use hodox::verim::DVec2;
use hodox_avoid::{WallClearanceConvention::*, verim::Vec2, *};

const R: f32 = 0.35;
const STILL: AvoidOutcome = AvoidOutcome::Feasible(Vec2::ZERO);
fn agent(id: u64, p: Vec2, v: Vec2) -> AvoidAgentInput {
    AvoidAgentInput::new(AvoidAgentId(id), p, R, 1.)
        .velocity(v)
        .preferred_velocity(v)
}
fn batch<const N: usize>(
    agents: &[AvoidAgentInput; N],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    horizon: f32,
) -> [AvoidOutcome; N] {
    let mut scratch = AvoidScratch::with_batch_capacities(N, obstacles.len(), walls.len());
    let mut out = [STILL; N];
    solve_orca_batch(
        agents,
        obstacles,
        walls,
        AvoidParams::new(horizon),
        &mut scratch,
        &mut out,
    )
    .unwrap();
    out
}
fn feasible(outcome: AvoidOutcome) -> Vec2 {
    let AvoidOutcome::Feasible(v) = outcome else {
        panic!("unexpected {outcome:?}")
    };
    assert!(v.is_finite());
    v
}
fn advance(a: &mut AvoidAgentInput, position: &mut DVec2, outcome: AvoidOutcome, dt: f32) {
    let v = feasible(outcome);
    assert!(v.dot(a.preferred_velocity) > 0., "stalled {a:?}");
    a.velocity = v;
    *position += DVec2::from(v) * f64::from(dt);
    a.position = Vec2::new(position.x as f32, position.y as f32);
    // Enclose the actual binary64 host disc in the next binary32 batch.
    // Tangent velocities leave no slack for rounding the center inward.
    let required = f64::from(R) + (*position - DVec2::from(a.position)).length();
    a.radius = required as f32;
    if f64::from(a.radius) < required {
        a.radius = a.radius.next_up();
    }
}
fn clear_segment(before: DVec2, after: DVec2, radius: f32) {
    // The minimum distance over the entire tick can occur between samples.
    let a = before;
    let d = after - a;
    let t = (-a.dot(d) / d.dot(d)).clamp(0., 1.);
    assert!(
        (a + d * t).length() >= f64::from(radius),
        "{before:?} to {after:?}"
    );
}

#[test]
fn recast_826_astar_extreme_hash_cells_and_coincident_centers_are_finite() {
    let _guard = DeterministicFpGuard::enter();
    for x in [0., 1e6, 1e20, -1e20] {
        let p = Vec2::splat(x);
        let a = agent(1, p, Vec2::X);
        let b = agent(2, p, -Vec2::X);
        let result = batch(&[a, b], &[], &[], 1.);
        let [v, u] = batch(&[b, a], &[], &[], 1.);
        assert_eq!(result, [u, v]);
        for outcome in result {
            let AvoidOutcome::Infeasible {
                fallback,
                violation,
            } = outcome
            else {
                panic!("missed overlap")
            };
            assert!(fallback.is_finite() && violation.is_finite() && violation > 0.);
        }
        let wall = WallSegment::new([p, p], SolidBoundary);
        let mut out = result;
        assert_eq!(
            solve_orca_batch(
                &[a, b],
                &[],
                &[wall],
                AvoidParams::new(1.),
                &mut AvoidScratch::with_capacity(2),
                &mut out
            ),
            Err(AvoidError::InvalidInput)
        );
        assert_eq!(out, result);
    }
}

#[test]
fn astar_moving_ship_subtracts_binary64_origin_before_wall_conversion() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld3d::new();
    let mut tx = w.begin_transaction();
    let ship = IslandId(44);
    tx.mount_island(ship, IslandPose3d::default());
    tx.mount_tile_on_island(ship, A, floors(0., &[0.]));
    w.commit(tx).unwrap();
    let origin = DVec3::splat(16_777_216.);
    let pose = IslandPose3d::new(DVec3::splat(16_777_216.25), 0.).unwrap();
    w.set_island_pose(ship, pose).unwrap();
    let mut walls = [NavWallSegment3d::default(); 4];
    assert_eq!(
        w.view().query().collect_wall_segments(
            origin,
            origin + DVec3::splat(2.),
            FILTER,
            &mut walls
        ),
        Ok(4)
    );
    let walls = walls.map(|wall| {
        assert_eq!(wall.clearance, SOLID);
        let ends = wall.rebased_ends_f32(origin);
        assert_eq!((ends[1] - ends[0]).length(), 1.);
        let span = wall.rebased_height_span_f32(origin.y);
        assert_eq!(span, [0.25; 2]);
        WallSegment::new(ends, SolidBoundary).height_span(span)
    });
    assert_eq!(walls[0].ends, [Vec2::splat(0.25), Vec2::new(1.25, 0.25)]);
    let a = agent(1, Vec2::splat(0.75), Vec2::X).height_span([0.25, 2.]);
    let velocity = feasible(batch(&[a], &[], &walls, 1.)[0]);
    assert_eq!(velocity, Vec2::X * (0.5 - R));
}

#[test]
fn rvo2_dodgy_symmetric_head_on_pass_is_deterministic_for_sixty_ticks() {
    let mut pair = [
        agent(1, Vec2::ZERO, Vec2::X),
        agent(2, Vec2::X * 4., -Vec2::X),
    ];
    let mut positions = pair.map(|a| DVec2::from(a.position));
    let mut scratch = AvoidScratch::with_capacity(2);
    let options = AvoidOptions {
        time_step: 0.05,
        ..AvoidOptions::default()
    };
    for _ in 0..60 {
        let _guard = DeterministicFpGuard::enter();
        let old = positions[0] - positions[1];
        let mut solve = |input: &[AvoidAgentInput]| {
            let mut out = [STILL; 2];
            solve_orca_batch_with_options(
                input,
                &[],
                &[],
                AvoidParams::new(3.),
                options,
                &mut scratch,
                &mut out,
            )
            .unwrap();
            out
        };
        let out = solve(&pair);
        let [b, a] = solve(&[pair[1], pair[0]]);
        assert_eq!(out, [a, b]);
        for ((agent, p), v) in pair.iter_mut().zip(&mut positions).zip(out) {
            advance(agent, p, v, options.time_step);
        }
        clear_segment(old, positions[0] - positions[1], 2. * R);
    }
    assert!(pair[0].position.x > pair[1].position.x + 2. * R);
}

#[test]
fn godot_60354_64220_passive_disc_never_shares_responsibility() {
    let fixed = PassiveObstacle::new(Vec2::ZERO, R)
        .velocity(Vec2::ZERO)
        .height_span([0., 1.8]);
    let mut a = agent(1, Vec2::X * (-2.), Vec2::X);
    let mut position = DVec2::from(a.position);
    for _ in 0..240 {
        let _guard = DeterministicFpGuard::enter();
        let before = position;
        let out = batch(&[a], &[fixed], &[], 3.);
        advance(&mut a, &mut position, out[0], 1. / 60.);
        clear_segment(before, position, 2. * R);
    }
    assert!(a.position.x > 1.);
}

#[test]
fn recast_429_doorway_charges_the_radius_once_under_both_conventions() {
    let width = 2. * R + 0.02;
    for clearance in [SolidBoundary, ErodedAgentCenter] {
        let half = width * 0.5 - if clearance == SolidBoundary { 0. } else { R };
        let walls = [-1., 1.].map(|sign| {
            WallSegment::new([Vec2::Y * (sign * half), Vec2::Y * (sign * 4.)], clearance)
        });
        let mut a = agent(1, -Vec2::X, Vec2::X);
        let mut position = DVec2::from(a.position);
        for _ in 0..180 {
            let _guard = DeterministicFpGuard::enter();
            let out = batch(&[a], &[], &walls, 0.1);
            advance(&mut a, &mut position, out[0], 1. / 60.);
            assert!(a.position.y.abs() + R <= width * 0.5);
        }
        assert!(a.position.x > 1.);
    }
}

#[test]
fn godot_82598_overcrowded_box_reports_positive_wall_violation() {
    let _guard = DeterministicFpGuard::enter();
    let corners = [
        Vec2::new(-1., -1.),
        Vec2::new(1., -1.),
        Vec2::splat(1.),
        Vec2::new(-1., 1.),
    ]
    .map(|p| p * (R - 0.005));
    let walls =
        [0, 1, 2, 3].map(|i| WallSegment::new([corners[i], corners[(i + 1) % 4]], SolidBoundary));
    let a = agent(1, Vec2::ZERO, Vec2::X);
    let out = batch(&[a], &[], &walls, 1.);
    assert!(
        matches!(out[0],AvoidOutcome::Infeasible{fallback,violation} if violation > 0. && violation.is_finite() && fallback.is_finite())
    );
}

#[test]
fn large_batch_checks_ids_and_swept_walls_without_allocating() {
    let _guard = DeterministicFpGuard::enter();
    const N: usize = 4096;
    let mut agents: Vec<_> = (0..N)
        .map(|i| {
            agent(
                ((i * 709) % N) as u64,
                Vec2::new(i as f32 * 8., 0.25),
                -Vec2::Y,
            )
        })
        .collect();
    let wall = WallSegment::new(
        [
            Vec2::new(-2.0_f32.powi(60), 0.),
            Vec2::new(8. * N as f32, 0.),
        ],
        ErodedAgentCenter,
    );
    let mut scratch = AvoidScratch::with_batch_capacities(N, 0, 1);
    assert_eq!(scratch.capacity(), N);
    let mut out = vec![STILL; N];
    let stats = allocation_counter::measure(|| {
        solve_orca_batch(
            &agents,
            &[],
            &[wall],
            AvoidParams::new(1.),
            &mut scratch,
            &mut out,
        )
        .unwrap();
    });
    assert_eq!((stats.count_total, stats.bytes_total), (0, 0));
    assert!(out.iter().all(|&v| feasible(v) == -Vec2::Y * 0.25));
    agents[N - 1].id = agents[0].id;
    out.fill(STILL);
    let stats = allocation_counter::measure(|| {
        assert_eq!(
            solve_orca_batch(
                &agents,
                &[],
                &[wall],
                AvoidParams::new(1.),
                &mut scratch,
                &mut out
            ),
            Err(AvoidError::InvalidInput)
        );
    });
    assert_eq!((stats.count_total, stats.bytes_total), (0, 0));
    assert!(out.iter().all(|&v| v == STILL));
}
