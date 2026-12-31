#![forbid(unsafe_code)]

use hodox::{filter::*, identity::*, *};
use hodox_avoid as avoid;
use hodox_cook::{
    BinaryBudget, CaptureScope, CookedBundle2d, PortableCheckpoint, RawMesh2d, RootProductSource,
    SparseDelta, TileGridSpec, apply_delta, apply_delta_owned, capture_portable_2d, compute_delta,
    export_checkpoint_2d, mount_bundle_2d, restore_checkpoint_2d, restore_portable_2d,
};
use std::{hint::black_box, sync::Arc, time::Instant};
use verim::{DVec2 as P, DVec3 as Q, Vec2, fp_guard::DeterministicFpGuard};

const CAPTURES: usize = 128;
const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const QUAD: [[u32; 3]; 2] = [[0, 1, 2], [0, 2, 3]];
const BASE: Q = Q::new(16_777_216., 0., 16_777_216.);
const SHIP: IslandId = IslandId(1);

// One warm-up. Keep preparation and destruction of the returned value off the clock.
fn measure<I, O>(
    name: &str,
    samples: usize,
    prepare: impl FnMut(usize) -> I,
    run: impl FnMut(I) -> O,
) {
    measure_batch(name, samples, 1, prepare, run);
}

fn measure_batch<I, O>(
    name: &str,
    samples: usize,
    operations: usize,
    mut prepare: impl FnMut(usize) -> I,
    mut run: impl FnMut(I) -> O,
) {
    let mut times = Vec::with_capacity(samples);
    for i in 0..=samples {
        let _fp = DeterministicFpGuard::enter();
        let input = black_box(prepare(i));
        let start = Instant::now();
        let output = black_box(run(input));
        let elapsed = start.elapsed();
        if i != 0 {
            times.push(elapsed);
        }
        drop(output);
    }
    times.sort_unstable();
    let us = |pct: usize| {
        times[(samples * pct).div_ceil(100) - 1].as_secs_f64() * 1e6 / operations as f64
    };
    println!(
        "| {name} | {samples} | {:.3} | {:.3} | {:.3} | {:.3} |",
        us(50),
        us(95),
        us(99),
        us(100)
    );
}

fn profile() -> AgentProfile {
    AgentProfile::new(0.125, 0.5, 0.5, 1.).unwrap()
}

fn area() -> NavAreaId {
    NavAreaId::new(0).unwrap()
}

fn tile<V: SurfacePoint>(vertices: Vec<V>, tris: Vec<[u32; 3]>) -> Arc<NavTile<V>> {
    let areas = vec![area(); tris.len()];
    Arc::new(
        NavTile::new(
            vertices,
            tris,
            areas,
            profile(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap(),
    )
}

fn rectangle(w: f64, h: f64) -> RawMesh2d {
    RawMesh2d::new(
        vec![[0., 0.], [w, 0.], [w, h], [0., h]],
        QUAD.to_vec(),
        profile(),
    )
}

fn strip(width: u32) -> NavWorld2d {
    let asset = rectangle(f64::from(width), 1.)
        .compile(TileGridSpec::origin_zero(1.))
        .unwrap();
    let world = mount_bundle_2d(&asset).unwrap();
    assert_eq!(world.view().tiles().len(), width as usize);
    world
}

fn ramp() -> NavWorld3d {
    // Stacked landings and a 1:2 ramp, with the barrel centered on the slope.
    let mut vertices = Vec::new();
    for (x, y, z) in [(4., 0., 0.), (4., 3., 0.), (6., 3., 4.)] {
        let start = if z == 0. { y } else { 0. };
        vertices.extend([
            Q::new(0., start, z),
            Q::new(x, y, z),
            Q::new(x, y, z + 2.),
            Q::new(0., start, z + 2.),
        ]);
    }
    let tris = (0..3)
        .flat_map(|n| QUAD.map(|t| t.map(|i| i + 4 * n)))
        .collect();
    let mut w = NavWorld3d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, tile(vertices, tris));
    w.commit(tx).unwrap();
    w
}

fn carve<V: SurfacePoint>(
    name: &str,
    n: usize,
    world: NavWorld<V>,
    obstacle: DynamicObstacle<V>,
    expected: &[TileCoord],
) {
    let base = world.capture();
    measure(
        name,
        n,
        |_| {
            let mut w = NavWorld::new();
            w.restore(&base);
            w
        },
        |mut w| {
            let mut tx = w.begin_transaction_at(1);
            tx.upsert_obstacle(ObstacleId(1), obstacle.clone());
            w.commit(tx).unwrap();
            let report = w
                .step_tier1_carving_at(2, 2, CarveBudget::default())
                .unwrap();
            assert_eq!(report.publications.len(), 1, "{report:?}");
            assert!(
                report.publications[0]
                    .changes
                    .static_tiles()
                    .eq(expected.iter().copied())
            );
            (w, report)
        },
    );
}

fn sparse_arena(n: usize) {
    // A 16 x 8 floor of 8 m squares with the northeast corner removed.
    let vertices = (0..152)
        .map(|i| P::new(f64::from(i % 17), f64::from(i / 17)) * 8.)
        .collect();
    let triangles: Vec<_> = (0..127)
        .flat_map(|i| {
            let v = i + i / 16;
            [[v, v + 1, v + 18], [v, v + 18, v + 17]]
        })
        .collect();
    assert_eq!(triangles.len(), 254);
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, tile(vertices, triangles));
    world.commit(tx).unwrap();
    let barge = DynamicObstacle2d::obb(P::new(68., 36.), P::new(2., 0.5), 0.35);
    let base = world.capture();
    let mut tx = world.begin_transaction();
    tx.upsert_obstacle(ObstacleId(1), barge.clone());
    world.commit(tx).unwrap();
    assert_eq!(world.view().masked_faces(A), [144, 145]);
    world.restore(&base);
    carve("tier1_carve_2d_sparse_obb_254", n, world, barge, &[A]);
}

fn variants(count: i32) -> NavWorld2d {
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    for x in 0..count {
        let p = P::X * f64::from(x);
        let rect = |height| {
            tile(
                vec![p, p + P::X, p + P::new(1., height), p + P::Y * height],
                QUAD.to_vec(),
            )
        };
        let mut pkg = TilePackage::new(rect(1.));
        if x == 0 {
            pkg.variants.insert(TileVariantId(1), rect(0.75));
        }
        tx.mount_tile(TileCoord(x, 0), pkg);
    }
    w.commit(tx).unwrap();
    assert_eq!(w.view().tiles().len(), count as usize);
    w
}

fn switch(w: &mut NavWorld2d, id: TileVariantId) -> NavPublication {
    let mut tx = w.begin_transaction();
    tx.set_tile_variant(A, id);
    let result = w.commit(tx).unwrap();
    assert!(result.changes.static_tiles().eq([A]));
    result
}

fn cow(n: usize) {
    let mut w = variants(1);
    measure(
        "tier0_variant_switch",
        n,
        |i| TileVariantId(((i + 1) % 2) as u16),
        |id| switch(&mut w, id),
    );
    let world = variants(2048);
    let saved = world.capture();
    let branch = || {
        let mut w = NavWorld2d::new();
        w.restore(&saved);
        w
    };
    // A single Arc clone can fall below the resolution of Instant. Retain
    // the whole batch so the timed interval never includes a release.
    measure_batch(
        "cow_snapshot_capture",
        n,
        CAPTURES,
        |_| Vec::with_capacity(CAPTURES),
        |mut roots| {
            for _ in 0..CAPTURES {
                roots.push(black_box(world.capture()));
            }
            roots
        },
    );
    measure(
        "cow_first_write_retained",
        n,
        |_| branch(),
        |mut w| {
            let result = switch(&mut w, TileVariantId(1));
            (w, result)
        },
    );
    let changed = |_| {
        let mut w = branch();
        switch(&mut w, TileVariantId(1));
        w
    };
    measure("cow_snapshot_restore", n, changed, |mut w| {
        w.restore(&saved);
        w
    });
    // Last reference to a divergent root. Its unchanged pages remain shared.
    measure("cow_snapshot_drop", n, |i| changed(i).capture(), drop);
}

fn dock() -> NavWorld3d {
    let deck = |p| tile(vec![p, p + Q::X, p + Q::X + Q::Z, p + Q::Z], QUAD.to_vec());
    let mut w = NavWorld3d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, deck(BASE));
    tx.mount_island(SHIP, IslandPose3d::new(BASE + Q::X * 2., 0.).unwrap());
    tx.mount_tile_on_island(SHIP, A, deck(Q::ZERO));
    tx.create_link(
        OffMeshLinkDesc {
            start: LinkAnchor::IslandLocal {
                island: IslandId(0),
                point: BASE + Q::new(0.875, 0., 0.5),
            },
            end: LinkAnchor::IslandLocal {
                island: SHIP,
                point: Q::new(0.125, 0., 0.5),
            },
            bidirectional: true,
            area: area(),
            tag: 1,
            traversal: OffMeshKind(1),
            max_snap_distance: 0.05,
            cost_multiplier: 1.,
        },
        OffMeshLinkPolicy::Open,
    )
    .unwrap();
    w.commit(tx).unwrap();
    w
}

fn paths<V: SurfacePoint>(name: &str, n: usize, prepare: impl FnMut(usize) -> (NavView<V>, V, V)) {
    let mut scratch = QueryScratch::with_capacity(512, 256);
    let mut out = PathOutput::with_capacity(256);
    let filter = NavQueryFilter::new(profile(), NavAreaMask::ALL);
    measure(name, n, prepare, |(view, start, end)| {
        let result = view.query().find_path(
            start,
            end,
            filter,
            QueryBudget(100_000),
            &mut scratch,
            &mut out,
        );
        assert_eq!(result, SearchOutcome::Complete);
        black_box(&out.steps);
        view
    });
}

fn queries(n: usize) {
    let w = strip(8);
    let a = P::new(0.25, 0.25);
    let b = P::new(7.75, 0.75);
    paths("find_path_funnel_2d", n, |_| (w.view(), a, b));
    let mut policy = strip(8);
    let topology = policy.view().topology_revision();
    let mut admission = policy.view().admission_revision();
    measure(
        "set_face_area_commit",
        n,
        |i| NavAreaId::new(1 + (i % 2) as u8).unwrap(),
        |label| {
            let mut tx = policy.begin_transaction();
            tx.set_face_area(BaseFaceRef::default(), label);
            let publication = policy.commit(tx).unwrap();
            assert_eq!(publication.changes.topology, topology);
            assert_eq!(publication.changes.admission.0, admission.0 + 1);
            admission = publication.changes.admission;
            publication
        },
    );
    let mut ship = dock();
    paths("find_path_funnel_moving_ship", n, |i| {
        let pose = IslandPose3d::new(BASE + Q::X * 2., 0.2 + i as f64 * 0.002).unwrap();
        ship.set_island_pose(SHIP, pose).unwrap();
        (
            ship.view(),
            BASE + Q::new(0.125, 0., 0.25),
            pose.local_to_world(Q::new(0.875, 0., 0.75)),
        )
    });
    let view = w.view();
    let q = view.query();
    let filter = NavQueryFilter::new(profile(), NavAreaMask::ALL);
    let location = |p| q.nearest_surface(p, P::ZERO, filter).unwrap().location();
    let start = location(a);
    let goals = [b, P::new(4.5, 0.25), P::new(6.75, 0.5)].map(location);
    let mut scratch = QueryScratch::with_capacity(512, 256);
    let mut out = PathOutput2d::with_capacity(256);
    let budget = QueryBudget(100_000);
    measure(
        "find_path_to_any_3_goals",
        n,
        |_| &goals,
        |goals| {
            let result = q.find_path_to_any(a, goals, filter, budget, &mut scratch, &mut out);
            assert_eq!(result.outcome, SearchOutcome::Complete);
            assert_eq!(result.selected_goal, Some(1));
            black_box(&out);
            result
        },
    );
    let displacement = P::new(5., 1.5);
    let mut visits = [SurfaceVisit::default(); 64];
    for (name, request, expected) in [
        (
            "move_along_surface_stop",
            SurfaceMotionRequest::stop(start, displacement, budget),
            SurfaceMotionOutcome::StoppedAtWall,
        ),
        (
            "move_along_surface_slide",
            SurfaceMotionRequest::slide(start, displacement, budget),
            SurfaceMotionOutcome::SlidToStop,
        ),
    ] {
        measure(
            name,
            n,
            |_| request,
            |request| {
                let result = q.move_along_surface(request, filter, &mut scratch, &mut visits);
                assert_eq!(result.outcome, expected);
                black_box(&visits[..result.visited_count]);
                result
            },
        );
    }
    let mut walls = [NavWallSegment2d::default(); 128];
    measure(
        "nav_raycast_and_walls",
        n,
        |_| (a, b),
        |(a, b)| {
            let hit = q.nav_raycast(a, b, filter);
            assert_eq!(hit.outcome, NavRaycastOutcome::Clear);
            let count = q
                .collect_wall_segments(P::ZERO, P::new(8., 1.), filter, &mut walls)
                .unwrap();
            assert!(count > 0);
            black_box(&walls[..count]);
            hit
        },
    );
}

fn large_world(n: usize, heavy: usize) {
    let asset = rectangle(64., 32.)
        .compile(TileGridSpec::origin_zero(1.))
        .unwrap();
    let world = mount_bundle_2d(&asset).unwrap();
    let view = world.view();
    assert_eq!(view.tiles().len(), 2048);
    let q = view.query();
    let filter = NavQueryFilter::new(profile(), NavAreaMask::ALL);
    measure(
        "nearest_surface_2048_tiles",
        n,
        |i| P::new((i % 64) as f64 + 0.25, (i % 32) as f64 + 0.75),
        |p| q.nearest_surface(p, P::splat(0.5), filter).unwrap(),
    );

    measure(
        "nearest_surface_unbounded_2048",
        n,
        |i| P::new((i % 64) as f64 + 0.25, (i % 32) as f64 + 0.75),
        |p| {
            q.nearest_surface(p, P::splat(f64::from(f32::MAX)), filter)
                .unwrap()
        },
    );

    let budget = QueryBudget(2_000_000);
    let mut scratch = QueryScratch::with_capacity(32768, 8192);
    let mut out = PathOutput2d::with_capacity(1024);
    let mut steps = Vec::with_capacity(1024);
    measure(
        "find_path_funnel_2048_tiles",
        heavy,
        |_| (P::new(0.25, 16.25), P::new(63.75, 16.75)),
        |(a, b)| {
            assert_eq!(
                q.find_path(a, b, filter, budget, &mut scratch, &mut out),
                SearchOutcome::Complete
            );
            assert_eq!(
                q.pull_funnel(&out.corridor, budget, &mut scratch, &mut steps),
                SearchOutcome::Complete
            );
            black_box(&steps);
        },
    );
    assert!(out.corridor.tile_keys().count() >= 64);
    assert_eq!(steps, out.steps);

    // A 4x4 box just inside the southern edge contains real wall fragments.
    let mut walls = [NavWallSegment2d::default(); 32];
    measure(
        "collect_wall_segments_2048_tiles",
        n,
        |_| (P::new(30., 0.), P::new(34., 4.)),
        |(min, max)| {
            let count = q
                .collect_wall_segments(min, max, filter, &mut walls)
                .unwrap();
            assert!(count > 0);
            black_box(&walls[..count]);
        },
    );
}

fn wire(n: usize) {
    let grid = TileGridSpec::origin_zero(1.);
    let mesh = rectangle(8., 4.);
    measure(
        "cook_slice_and_encode_hodxbn",
        n,
        |_| mesh.clone(),
        |source| {
            let bundle = source.compile(grid).unwrap();
            let bytes = bundle.encode().unwrap();
            let decoded = CookedBundle2d::decode(&bytes).unwrap();
            assert_eq!(decoded.tiles.len(), 32);
            (bundle, bytes, decoded)
        },
    );

    let asset = mesh.compile(grid).unwrap();
    let mut world = mount_bundle_2d(&asset).unwrap();
    let base = export_checkpoint_2d(&world, &asset).unwrap();
    let mut edited = mount_bundle_2d(&asset).unwrap();
    let mut tx = edited.begin_transaction();
    tx.set_face_area(BaseFaceRef::default(), NavAreaId::new(1).unwrap());
    edited.commit(tx).unwrap();
    let capture = |w: &NavWorld2d| {
        capture_portable_2d(
            w,
            RootProductSource::Installed(&asset),
            None,
            CaptureScope::Full,
        )
        .unwrap()
    };
    let saved = capture(&edited);
    let patch = compute_delta(&base, &saved.checkpoint);
    assert_eq!(patch.area_overrides.len(), 1);
    assert_eq!(
        patch.area_overrides[&(TileProductKey::default(), 0)],
        NavAreaId::new(1)
    );
    assert!(patch.tiles.is_empty());
    let bytes = patch.encode().unwrap();
    let decoded = SparseDelta::decode(&bytes).unwrap();
    let applied = apply_delta(&base, &decoded).unwrap();
    assert_eq!(applied, saved.checkpoint);
    let restore = |cp: &PortableCheckpoint| {
        restore_portable_2d(cp, &saved.bundles, &mut BinaryBudget::default()).unwrap()
    };
    assert_eq!(restore(&applied).digest(), edited.digest());
    measure(
        "hodxdl_v2_one_face_encode",
        n,
        |_| &patch,
        |d| d.encode().unwrap(),
    );
    measure(
        "hodxdl_v2_one_face_decode",
        n,
        |_| &bytes,
        |b| SparseDelta::decode(b).unwrap(),
    );
    measure(
        "hodxdl_v2_one_face_apply",
        n,
        |_| &decoded,
        |d| apply_delta(&base, d).unwrap(),
    );
    assert_eq!(apply_delta_owned(base.clone(), &decoded).unwrap(), applied);
    measure(
        "hodxdl_v2_one_face_apply_owned",
        n,
        |_| base.clone(),
        |owned| apply_delta_owned(owned, &decoded).unwrap(),
    );
    measure("capture_portable_2d", n, |_| &edited, capture);
    measure("restore_portable_2d", n, |_| &applied, restore);

    // Retain the original end-to-end workload with a pending cross-seam carve.
    let mut tx = world.begin_transaction_at(1);
    tx.upsert_obstacle(
        ObstacleId(1),
        DynamicObstacle::aabb(P::new(3.875, 1.25), P::new(4.125, 1.75)),
    );
    world.commit(tx).unwrap();
    let round_trip = |world: &NavWorld2d| {
        let target = export_checkpoint_2d(world, &asset).unwrap();
        let patch = compute_delta(&base, &target);
        let cp = base.encode().unwrap();
        let dl = patch.encode().unwrap();
        let decoded = PortableCheckpoint::decode(&cp).unwrap();
        let delta = SparseDelta::decode(&dl).unwrap();
        let applied = apply_delta(&decoded, &delta).unwrap();
        restore_checkpoint_2d(&applied, &asset).unwrap()
    };
    assert_eq!(round_trip(&world).digest(), world.digest());
    measure("checkpoint_export_delta_restore", n, |_| &world, round_trip);
}

fn orca(n: usize, count: usize) {
    use avoid::*;
    let agents: Vec<_> = (0..count)
        .map(|i| {
            let side = if i % 2 == 0 { 1. } else { -1. };
            // Center the owner in the doorway and keep all 32 peers inside
            // reciprocal reach. Preserve the wider rows for the scaling runs.
            let position = if matches!(count, 32 | 33) {
                let row = [0., 1., -1., 2., -2.][(i / 2) % 5];
                Vec2::new(side * (0.375 + (i / 10) as f32 * 0.42), row * 0.42)
            } else {
                Vec2::new(
                    side * (0.6 + (i / 20) as f32 * 0.55),
                    ((i / 2) % 10) as f32 * 0.55 - 2.475,
                )
            };
            AvoidAgentInput::new(AvoidAgentId(i as u64), position, 0.2, 1., 1.)
                .height_span([0., 1.])
                .preferred_velocity(Vec2::X * (-side))
        })
        .collect();
    let walls = [-1., 1.].map(|s| WallSegment {
        ends: [Vec2::Y * (0.7 * s), Vec2::Y * (5. * s)],
        clearance: avoid::WallClearanceConvention::SolidBoundary,
        height_span: [0., 2.],
    });
    let mut scratch = AvoidBatchScratch::with_capacity(count, 0, walls.len());
    const DT: f32 = 1. / 30.;
    let mut out = vec![AvoidOutcome::Feasible(Vec2::ZERO); count];
    // 33 owners give the exact same frame as one owner plus 32 peers.
    if count == 33 {
        let peers: Vec<_> = agents[1..].iter().map(|input| input.agent).collect();
        let owner = agents[0].agent;
        let reach = 2. * (owner.radius + owner.max_speed * owner.horizon);
        assert!(
            peers
                .iter()
                .all(|p| (p.position - owner.position).length() <= reach)
        );
        let mut single = AvoidScratch::with_capacity(peers.len(), 0, walls.len());
        let mut solve = |owner: &AvoidAgentInput| {
            solve_orca_agent(owner, &peers, &[], &walls, DT, &mut single).unwrap()
        };
        solve_orca_batch(&agents, &[], &walls, DT, &mut scratch, &mut out).unwrap();
        let bits = |outcome| match outcome {
            AvoidOutcome::Feasible(v) => ([v.x.to_bits(), v.y.to_bits()], None),
            AvoidOutcome::Infeasible {
                fallback,
                violation,
            } => (
                [fallback.x.to_bits(), fallback.y.to_bits()],
                Some(violation.to_bits()),
            ),
        };
        assert_eq!(bits(solve(&agents[0])), bits(out[0]));
        measure("orca_agent_32_peers", n, |_| &agents[0], solve);

        let mut barriers = Vec::new();
        let mut discs = Vec::new();
        for i in 0..64 {
            let x = (i % 16) as f32 - 8.;
            let y = [-4., -2., 2., 4.][i / 16];
            let p = Vec2::new(x, y);
            barriers.push(WallSegment::new(
                [p, p + Vec2::X],
                WallClearanceConvention::SolidBoundary,
            ));
            discs.push(PassiveObstacle::new(p + Vec2::Y * 0.25, 0.2));
        }
        let scene = PreparedAvoidScene::new(&discs, &barriers).unwrap();
        let mut worker = scene.scratch_with_capacity(peers.len());
        single.reserve_for(peers.len(), discs.len(), barriers.len());
        let mut prepared = |owner: &AvoidAgentInput| {
            scene
                .solve_orca_agent(owner, &peers, DT, &mut worker)
                .unwrap()
        };
        assert_eq!(
            bits(prepared(&agents[0])),
            bits(solve_orca_agent(&agents[0], &peers, &discs, &barriers, DT, &mut single).unwrap())
        );
        measure("orca_prepared_scene_agent", n, |_| &agents[0], prepared);
    }
    measure(
        &format!("orca_batch_{count}"),
        n,
        |_| &agents,
        |input| {
            solve_orca_batch(input, &[], &walls, DT, &mut scratch, &mut out).unwrap();
            black_box(&out);
        },
    );
}

fn grid(n: usize) {
    use hodox_grid::{
        AreaMaskRule, CellData, ChunkedGrid, CornerCutting, GridCell, GridScratch, GridTopology,
        SearchOptions,
    };
    let topology = GridTopology::Square8 {
        corner_cutting: CornerCutting::Never,
    };
    let mut grid = ChunkedGrid::from_dimensions(topology, 64, 64, 64).unwrap();
    for (x, lo, hi) in [(16, 0, 42), (32, 21, 63), (48, 0, 42)] {
        grid.set_rect_blocked(GridCell::new(x, lo), GridCell::new(x, hi), true)
            .unwrap();
    }
    let mut scratch = GridScratch::with_capacity(4096);
    let mut path = Vec::with_capacity(4096);
    let rule = AreaMaskRule::default();
    measure(
        "grid_astar_square8_64x64",
        n,
        |_| (GridCell::new(0, 0), GridCell::new(63, 63)),
        |(start, goal)| {
            let result = grid
                .find_path_astar_into(
                    start,
                    goal,
                    &rule,
                    SearchOptions::default(),
                    &mut scratch,
                    &mut path,
                )
                .unwrap()
                .unwrap();
            black_box(&path);
            result
        },
    );
    measure(
        "grid_edit_batch_256",
        n,
        |i| {
            let data = CellData {
                blocked: i % 2 == 0,
                ..Default::default()
            };
            core::array::from_fn::<_, 256, _>(|j| {
                (GridCell::new((j % 16) as i32, (j / 16) as i32), data)
            })
        },
        |edits| {
            grid.edit_batch(edits).unwrap();
            black_box(&grid);
        },
    );
}

fn main() {
    let (n, heavy) = if std::env::args().any(|s| s == "--quick") {
        (8, 3)
    } else {
        (250, 50)
    };
    println!(
        "**Measured** · {} {} ({} logical CPUs) · verim {:?} · {} · one worker, one warm-up, nearest rank",
        std::env::consts::OS,
        std::env::consts::ARCH,
        std::thread::available_parallelism().map_or(1, usize::from),
        verim::simd::SimdLevel::detect(),
        if cfg!(debug_assertions) {
            "debug"
        } else {
            "release"
        }
    );
    println!(
        "\nCOW 2,048 tiles · 2D queries 8 and 2,048 tiles · wire 32 tiles · ship at 2²⁴ · ORCA doorway with two walls, prepared scene with 64 walls and 64 discs"
    );
    println!(
        "ORCA comparison uses a supplied 32-peer neighborhood vs full batches of 32 and 33 agents (33 includes the same owner and peers)."
    );
    println!(
        "\nSnapshot capture reports µs per operation over batches of {CAPTURES}. Other samples time one operation.\n"
    );
    println!(
        "| operation | samples | p50_us | p95_us | p99_us | max_us |\n|:--|--:|--:|--:|--:|--:|"
    );
    cow(n);
    carve(
        "tier1_carve_2d_cross_seam",
        heavy,
        strip(2),
        DynamicObstacle::aabb(P::new(0.9375, 0.4375), P::new(1.0625, 0.5625)),
        &[A, B],
    );
    carve(
        "tier1_carve_3d_sloped_ramp",
        heavy,
        ramp(),
        DynamicObstacle::aabb(Q::new(2.75, 1.25, 4.75), Q::new(3.25, 2.5, 5.25)),
        &[A],
    );
    sparse_arena(heavy);
    queries(n);
    large_world(n, heavy);
    grid(n);
    wire(heavy);
    for count in [30, 32, 33, 200, 1000] {
        orca(if count == 1000 { heavy } else { n }, count);
    }
}
