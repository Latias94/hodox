#![forbid(unsafe_code)]

use hodox_avoid::*;
use verim::{Vec2, fp_guard::DeterministicFpGuard};

fn assert_no_allocations(run: impl FnOnce()) {
    let counts = allocation_counter::measure(run);
    assert_eq!((counts.count_total, counts.bytes_total), (0, 0));
}

#[test]
fn provisioned_solves_and_capacity_errors_allocate_nothing() {
    let _guard = DeterministicFpGuard::enter();
    const N: usize = 64;
    let agents: [_; N] = core::array::from_fn(|i| {
        let id = ((i * 23) % N) as u64;
        AvoidAgentInput::new(
            AvoidAgentId(id),
            Vec2::X * (i as f32 * 0.125),
            0.25,
            2.0,
            2.0,
        )
        .avoidance_mask((i % 3 != 1) as u32)
        .preferred_velocity(Vec2::X)
    });
    let peers = agents.map(|a| a.agent);
    let obstacles = [PassiveObstacle::new(-Vec2::X * 0.5, 0.25)];
    let walls = [WallSegment::new(
        [-Vec2::X + Vec2::Y, Vec2::X + Vec2::Y],
        WallClearanceConvention::SolidBoundary,
    )];
    let mut out = [AvoidOutcome::Feasible(Vec2::ZERO); N];
    let mut single = AvoidScratch::default();
    let mut batch = AvoidBatchScratch::default();
    let solve_one = |scratch: &mut AvoidScratch| {
        solve_orca_agent(&agents[0], &peers[1..], &obstacles, &walls, 0.125, scratch)
    };
    let solve_all = |scratch: &mut AvoidBatchScratch, out: &mut [AvoidOutcome]| {
        solve_orca_batch(&agents, &obstacles, &walls, 0.125, scratch, out)
    };
    assert_no_allocations(|| {
        assert_eq!(solve_one(&mut single), Err(AvoidError::ScratchTooSmall));
        assert_eq!(
            solve_all(&mut batch, &mut out),
            Err(AvoidError::ScratchTooSmall)
        );
    });
    single.reserve_for(N - 1, obstacles.len(), walls.len());
    batch.reserve_for(N, obstacles.len(), walls.len());
    for _ in 0..2 {
        assert_no_allocations(|| solve_all(&mut batch, &mut out).unwrap());
        assert!(matches!(out[0], AvoidOutcome::Infeasible { .. }));
        assert_no_allocations(|| assert_eq!(solve_one(&mut single), Ok(out[0])));
    }
}

#[test]
fn v20_planar_queries_and_steering() {
    provisioned_navigation::<verim::DVec2>();
}

#[test]
fn v20_spatial_queries_and_steering() {
    provisioned_navigation::<verim::DVec3>();
}

fn provisioned_navigation<V: hodox::SurfacePoint>() {
    use core::ops::ControlFlow;
    use hodox::{
        filter::NavQueryFilter,
        identity::{AgentProfile, TileCoord},
        *,
    };
    let _guard = DeterministicFpGuard::enter();
    let point = |x, z| V::from_xyz(verim::DVec3::new(x, 0., z));
    let filter = NavQueryFilter::all(AgentProfile::humanoid_default());
    let mut world = NavWorld::<V>::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(
        TileCoord(0, 0),
        NavTile::from_triangles(
            [point(0., 0.), point(4., 0.), point(4., 4.), point(0., 4.)],
            [[0, 1, 2], [0, 2, 3]],
            filter.profile,
            hodox::identity::WallClearanceConvention::SolidBoundary,
        )
        .unwrap(),
    );
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let hit = |p| q.nearest_surface(p, V::default(), filter).unwrap();
    let start = hit(point(1., 2.)).location();
    let goals = [hit(point(3., 1.)).location(), hit(point(1., 3.)).location()];
    let mut incident = [hit(start.point); 4];
    let mut samples = [start; 8];
    let mut visits = [SurfaceVisit::default(); 8];
    let mut scratch = QueryScratch::with_capacity(128, 32);
    let mut out = PathOutput::with_capacity(32);
    let mut steps = Vec::with_capacity(32);
    let mut rebound = PathCorridor::default();
    rebound.reserve_for(32, 32);
    let work = QueryBudget(10000);
    // Both facades use the same planar solver in their local steering frame.
    let agents = [start, goals[0]].map(|s| {
        let p = s.point.plane();
        AvoidAgentInput::new(
            AvoidAgentId(s.key.face.0),
            Vec2::new(p.x as f32, p.y as f32),
            0.25,
            2.,
            2.,
        )
        .preferred_velocity(Vec2::X)
    });
    let peers = [agents[1].agent];
    let mut single = AvoidScratch::default();
    let mut batch = AvoidBatchScratch::default();
    let mut result = [AvoidOutcome::Feasible(Vec2::ZERO); 2];
    let one = |s: &mut AvoidScratch| solve_orca_agent(&agents[0], &peers, &[], &[], 0.125, s);
    let all = |s: &mut AvoidBatchScratch, r: &mut [AvoidOutcome]| {
        solve_orca_batch(&agents, &[], &[], 0.125, s, r)
    };
    assert_no_allocations(|| {
        assert_eq!(one(&mut single), Err(AvoidError::ScratchTooSmall));
        assert_eq!(
            all(&mut batch, &mut result),
            Err(AvoidError::ScratchTooSmall)
        );
    });
    single.reserve_for(1, 0, 0);
    batch.reserve_for(2, 0, 0);
    for _ in 0..2 {
        assert_no_allocations(|| {
            all(&mut batch, &mut result).unwrap();
            assert_eq!(one(&mut single), Ok(result[0]));
        });
        assert_no_allocations(|| {
            core::hint::black_box(world.view());
        });
        assert_no_allocations(|| {
            assert_eq!(
                q.collect_incident_surfaces(point(2., 2.), V::default(), filter, &mut incident),
                Ok(2)
            );
            assert_ne!(incident[0].key, incident[1].key);
            let wall = q.distance_to_wall(start, 5., filter, work, &mut scratch);
            assert_eq!(wall.outcome, LocalQueryOutcome::Complete);
            assert_eq!(wall.distance, Some(1.));
            let mut count = 0;
            assert_eq!(
                q.visit_reachable_in_radius(start, 5., filter, work, &mut scratch, |_, _| {
                    count += 1;
                    ControlFlow::Continue(())
                }),
                LocalQueryOutcome::Complete
            );
            assert_eq!(count, 2);
            let r = q.sample_reachable_in_radius(
                start,
                3.,
                filter,
                work,
                &mut scratch,
                37,
                &mut samples,
            );
            assert_eq!(
                (r.outcome, r.count),
                (LocalQueryOutcome::Complete, samples.len())
            );
        });
        assert_no_allocations(|| {
            assert_eq!(
                q.find_path(
                    start.point,
                    goals[0].point,
                    filter,
                    work,
                    &mut scratch,
                    &mut out
                ),
                SearchOutcome::Complete
            );
            assert_eq!(out.corridor.len(), 2);
        });
        let saved = out.corridor.export_state();
        assert_no_allocations(|| {
            assert_eq!(
                rebound.rebind_into(&saved, &view, filter),
                CorridorStatus::Valid
            );
        });
        assert_eq!(rebound, out.corridor);
        assert_no_allocations(|| {
            let r = q.find_path_to_any(start.point, &goals, filter, work, &mut scratch, &mut out);
            assert_eq!(
                (r.outcome, r.selected_goal),
                (SearchOutcome::Complete, Some(1))
            );
            let stop = q.move_along_surface(
                SurfaceMotionRequest::stop(start, point(4., 0.5), work),
                filter,
                &mut scratch,
                &mut visits,
            );
            assert_eq!(stop.outcome, SurfaceMotionOutcome::StoppedAtWall);
            let slide = q.move_along_surface(
                SurfaceMotionRequest::slide(start, point(4., 0.5), work),
                filter,
                &mut scratch,
                &mut visits,
            );
            assert_eq!(slide.outcome, SurfaceMotionOutcome::SlidToStop);
            assert_ne!(stop.location.point, slide.location.point);
            assert_eq!(
                out.corridor.move_position(
                    slide.location,
                    &visits[..slide.visited_count],
                    &view,
                    filter
                ),
                CorridorMoveOutcome::Spliced
            );
            assert_eq!(
                q.pull_funnel_from(
                    slide.location,
                    &out.corridor,
                    32,
                    work,
                    &mut scratch,
                    &mut steps
                ),
                SearchOutcome::Complete
            );
            assert_eq!(steps.last(), Some(&NavPathStep::Surface(goals[1].point)));
        });
    }
}

#[test]
fn v20_masked_seam_digest_and_dirty_group_count_allocate_nothing() {
    use hodox::{
        DynamicObstacle2d,
        identity::{AgentProfile, ObstacleId},
    };
    use hodox_cook::{RawMesh2d, TileGridSpec, mount_bundle_2d};
    use verim::DVec2;
    let _guard = DeterministicFpGuard::enter();
    let bundle = RawMesh2d::new(
        vec![[0., 0.], [2., 0.], [2., 1.], [0., 1.]],
        vec![[0, 1, 2], [0, 2, 3]],
        AgentProfile::humanoid_default(),
    )
    .compile(TileGridSpec::origin_zero(1.))
    .unwrap();
    let mut world = mount_bundle_2d(&bundle).unwrap();
    let mut tx = world.begin_transaction();
    tx.upsert_obstacle(
        ObstacleId(1),
        DynamicObstacle2d::aabb(DVec2::new(0.9, 0.4), DVec2::new(1.1, 0.6)),
    );
    world.commit(tx).unwrap();
    assert!(!world.logical_state().seam_masks.is_empty());
    let view = world.view();
    assert_no_allocations(|| {
        core::hint::black_box(world.digest());
    });
    assert_no_allocations(|| assert_eq!(view.dirty_group_count(), 1));
}

#[test]
fn prepared_scene_rebuilds_and_solves_without_allocations() {
    let _guard = DeterministicFpGuard::enter();
    let owner =
        AvoidAgentInput::new(AvoidAgentId(0), Vec2::ZERO, 0.25, 1., 1.).preferred_velocity(Vec2::X);
    let peers = [AvoidAgentInput::new(AvoidAgentId(1), -Vec2::X, 0.25, 1., 1.).agent];
    let mut discs = [PassiveObstacle::new(Vec2::Y, 0.25); 8];
    let walls = [WallSegment::new(
        [Vec2::Y, Vec2::Y + Vec2::X],
        WallClearanceConvention::SolidBoundary,
    ); 8];
    let mut scene = PreparedAvoidScene::new(&discs, &walls).unwrap();
    let mut scratch = AvoidScratch::default();
    assert!(!scene.can_fit_scratch(&scratch, peers.len()));
    scene.reserve_scratch(&mut scratch, peers.len());
    let mut raw = AvoidScratch::with_capacity(peers.len(), discs.len(), walls.len());
    assert_no_allocations(|| {
        for tick in 1..=8 {
            let n = if tick % 2 == 0 { 8 } else { 3 };
            discs[0].position = Vec2::X * (0.5 + tick as f32 * 0.125);
            scene.rebuild(&discs[..n], &walls[..n]).unwrap();
            assert!(scene.can_fit_scratch(&scratch, peers.len()));
            scene.reserve_scratch(&mut scratch, peers.len());
            let outcome = scene
                .solve_orca_agent(&owner, &peers, 0.125, &mut scratch)
                .unwrap();
            let expected =
                solve_orca_agent(&owner, &peers, &discs[..n], &walls[..n], 0.125, &mut raw)
                    .unwrap();
            assert_eq!(outcome, expected);
        }
    });
    let previous = scene
        .solve_orca_agent(&owner, &peers, 0.125, &mut scratch)
        .unwrap();
    discs[0].radius = 0.;
    assert_eq!(scene.rebuild(&discs, &walls), Err(AvoidError::InvalidInput));
    assert_eq!(
        scene.solve_orca_agent(&owner, &peers, 0.125, &mut scratch),
        Ok(previous)
    );
}
