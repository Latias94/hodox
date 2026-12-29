//! Cross-crate qualification of the v0.2 host workflows.
use hodox::{filter::*, identity::*, spatial::Aabb, *};
use hodox_avoid as avoid;
use hodox_bake::{self as bake, VoxelObstacle3d, WalkableDomain2d};
use hodox_cook::{
    self as cook, BinaryBudget, CaptureScope, PortableCheckpoint, ProductBinding,
    RootProductSource, TileGridSpec,
};
use verim::{DVec2 as P, DVec3 as Q, Vec2, fp_guard::DeterministicFpGuard};

const WORK: QueryBudget = QueryBudget(100_000);
const CELL: TileCoord = TileCoord(0, 0);
fn area(n: u8) -> NavAreaId {
    NavAreaId::new(n).unwrap()
}
fn rect(x: f64, z: f64, r: f64, t: f64) -> Vec<[f64; 2]> {
    vec![[x, z], [r, z], [r, t], [x, t]]
}
fn checkpoint(cp: &PortableCheckpoint) -> PortableCheckpoint {
    let bytes = cp.encode().unwrap();
    assert_eq!(&bytes[..8], b"HODXCP\x02\0");
    let result = PortableCheckpoint::decode(&bytes).unwrap();
    assert_eq!(result, *cp);
    result
}
fn capture(world: &NavWorld2d, bundle: &cook::CookedBundle2d) -> cook::PortableCapture<2> {
    let capture = cook::capture_portable_2d(
        world,
        RootProductSource::Installed(bundle),
        None,
        CaptureScope::Full,
    )
    .unwrap();
    assert_eq!(
        capture.checkpoint.meta.binding,
        ProductBinding::Bundle {
            digest: bundle.digest().unwrap()
        }
    );
    assert_eq!(capture.bundles.len(), 1);
    capture
}

// The last representable step can leave a positive sub-ULP distance.
// A real wall contact or a larger shortfall is never a successful walk.
fn check_planar_motion(motion: &SurfaceMotionResult<P>, target: P) {
    assert_eq!(motion.hit_wall, None);
    let tolerance = 8. * f64::EPSILON * target.x.abs().max(target.y.abs());
    assert!((motion.location.point - target).length() < tolerance);
    assert!((0. ..tolerance).contains(&motion.remaining_distance));
    assert_eq!(
        motion.outcome,
        if motion.remaining_distance == 0. {
            SurfaceMotionOutcome::Complete
        } else {
            SurfaceMotionOutcome::StoppedAtWall
        }
    );
}

#[test]
fn planar_arrangement_through_sparse_delta_and_steering() {
    let _guard = DeterministicFpGuard::enter();
    let mut source = bake::RawSurface2d::from_domains(vec![
        WalkableDomain2d::new(rect(0., 0., 16., 16.)).with_holes(vec![rect(4., 4., 12., 12.)]),
        WalkableDomain2d::new(rect(6., 6., 10., 10.)),
        WalkableDomain2d::new(rect(16., 16., 18., 18.)),
    ]);
    source.obstacles = vec![rect(1., 6., 2.5, 9.), rect(2., 8., 3., 11.)];
    source.regions = vec![
        bake::AreaRegion2d {
            contour: rect(1., 1., 5., 3.),
            area: area(3),
            priority: 10,
        },
        bake::AreaRegion2d {
            contour: rect(2., 0., 9., 4.),
            area: area(4),
            priority: 2,
        },
    ];
    let filter = NavQueryFilter::all(source.profile);
    let bytes = bake::bake_surface_2d_to_bundle(&source, TileGridSpec::origin_zero(8.))
        .unwrap()
        .encode()
        .unwrap();
    assert_eq!(&bytes[..8], b"HODXBN\x01\0");
    let bundle = cook::CookedBundle2d::decode(&bytes).unwrap();
    assert_eq!(bundle.encode().unwrap(), bytes);
    let mut world = cook::mount_bundle_2d(&bundle).unwrap();
    let view = world.view();
    let q = view.query();
    let hit = |x, y| q.nearest_surface(P::new(x, y), P::ZERO, filter);
    for (x, y) in [(5., 5.), (1.5, 7.), (2.25, 8.5), (2.75, 10.)] {
        assert!(hit(x, y).is_none());
    }
    let start = hit(3., 2.).unwrap();
    assert_eq!(start.area, area(3));
    assert_eq!(hit(7., 2.).unwrap().area, area(4));
    let mut scratch = QueryScratch::with_capacity(1024, 256);
    let mut route = PathOutput2d::with_capacity(256);
    for isolated in [hit(7., 7.).unwrap(), hit(17., 17.).unwrap()] {
        assert_eq!(
            q.find_path(
                start.point,
                isolated.point,
                filter,
                WORK,
                &mut scratch,
                &mut route
            ),
            SearchOutcome::Unreachable
        );
    }
    let base = capture(&world, &bundle);
    let parent = view.base_face(start.key).unwrap();
    let mut tx = world.begin_transaction();
    tx.set_face_area(parent, area(6));
    world.commit(tx).unwrap();
    let updated = capture(&world, &bundle);
    let wire = cook::compute_delta(&base.checkpoint, &updated.checkpoint)
        .encode()
        .unwrap();
    assert_eq!(&wire[..8], b"HODXDL\x02\0");
    let delta = cook::SparseDelta::decode(&wire).unwrap();
    assert_eq!(delta.area_overrides.len(), 1);
    assert_eq!(
        delta.area_overrides[&(parent.product, parent.face)],
        Some(area(6))
    );
    assert!(delta.tiles.is_empty());
    let applied = cook::apply_delta(&checkpoint(&base.checkpoint), &delta).unwrap();
    assert_eq!(applied, updated.checkpoint);
    let restored =
        cook::restore_portable_2d(&applied, &base.bundles, &mut BinaryBudget::default()).unwrap();
    assert_eq!(world.digest(), restored.digest());
    let view = restored.view();
    assert_eq!(view.effective_area(start.key), Some(area(6)));
    let q = view.query();
    let end = P::new(14., 2.);
    assert_eq!(
        q.find_path(start.point, end, filter, WORK, &mut scratch, &mut route),
        SearchOutcome::Complete
    );
    let mut visits = [SurfaceVisit::default(); 64];
    let motion = q.move_along_surface(
        SurfaceMotionRequest::stop(start.location(), P::X * 6., WORK),
        filter,
        &mut scratch,
        &mut visits,
    );
    check_planar_motion(&motion, P::new(9., 2.));
    assert!(motion.visited_count > 1);
    assert_eq!(
        route.corridor.move_position(
            motion.location,
            &visits[..motion.visited_count],
            &view,
            filter
        ),
        CorridorMoveOutcome::Valid
    );
    let mut steps = Vec::with_capacity(64);
    assert_eq!(
        q.pull_funnel_from(
            motion.location,
            &route.corridor,
            64,
            WORK,
            &mut scratch,
            &mut steps
        ),
        SearchOutcome::Complete
    );
    let NavPathStep::Surface(next) = steps[1] else {
        panic!()
    };
    let desired = next.sub_to_f32(motion.location.point).normalize_or_zero();
    let owner = avoid::AvoidAgentInput::new(
        avoid::AvoidAgentId(2),
        Vec2::ZERO,
        source.profile.radius() as f32,
        1.,
        1.,
    )
    .preferred_velocity(desired);
    assert_eq!(
        avoid::solve_orca_agent(
            &owner,
            &[],
            &[],
            &[],
            0.1,
            &mut avoid::AvoidScratch::default()
        )
        .unwrap(),
        avoid::AvoidOutcome::Feasible(Vec2::X)
    );
}

#[test]
fn original_indices_and_orca_splice_survive_portable_rebind() {
    let _guard = DeterministicFpGuard::enter();
    let profile = AgentProfile::new(0.25, 1.8, 0.5, 1.).unwrap();
    let filter = NavQueryFilter::all(profile);
    // Deliberately start with the upper triangle and non-monotone vertex indices.
    let raw = cook::RawMesh2d::new(
        vec![[4., 4.], [0., 4.], [0., 0.], [4., 0.]],
        vec![[2, 0, 1], [2, 3, 0]],
        profile,
    )
    .with_areas(vec![area(3), area(1)]);
    let bundle = raw
        .compile_single_tile(
            CELL,
            TileGridSpec::origin_zero(4.),
            IslandId(0),
            TileVariantId(0),
        )
        .unwrap();
    let (&product, tile) = bundle.tiles.first_key_value().unwrap();
    assert_eq!(tile.triangles, raw.triangles);
    assert_eq!(tile.vertices, raw.vertices);
    let mut world = cook::mount_bundle_2d(&bundle).unwrap();
    let original = world.view();
    assert_eq!(original.tile(CELL).unwrap().triangles(), raw.triangles);
    let mut tx = world.begin_transaction();
    for face in 0..2 {
        let base = BaseFaceRef { product, face };
        assert_eq!(
            original.base_face_area(base),
            Some(raw.areas[face as usize])
        );
        tx.set_face_area(base, area(7 + face as u8));
    }
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let start = q
        .nearest_surface(P::new(2.0625, 1.9375), P::ZERO, filter)
        .unwrap();
    assert_eq!(start.area, area(8));
    let end = P::new(3.5, start.point.y);
    let mut route = PathOutput2d::with_capacity(16);
    let mut scratch = QueryScratch::with_capacity(64, 16);
    assert_eq!(
        q.find_path(start.point, end, filter, WORK, &mut scratch, &mut route),
        SearchOutcome::Complete
    );
    assert_eq!(route.corridor.len(), 1);
    // A diagonal barrier in the agent frame deflects the preferred +X velocity
    // across the face boundary. The unobstructed velocity stays on face 1.
    let owner = avoid::AvoidAgentInput::new(avoid::AvoidAgentId(9), Vec2::ZERO, 0.25, 1., 1.)
        .preferred_velocity(Vec2::X);
    let barrier = avoid::WallSegment::new(
        [Vec2::new(-0.7, -2.), Vec2::new(1.3, 2.)],
        avoid::WallClearanceConvention::SolidBoundary,
    );
    let avoid::AvoidOutcome::Feasible(v) = avoid::solve_orca_agent(
        &owner,
        &[],
        &[],
        &[barrier],
        1.,
        &mut avoid::AvoidScratch::with_capacity(0, 0, 1),
    )
    .unwrap() else {
        panic!()
    };
    assert!(v.y > v.x && v.x > 0.);
    let mut visits = [SurfaceVisit::default(); 4];
    let motion = q.move_along_surface(
        SurfaceMotionRequest::stop(start.location(), P::from(v), WORK),
        filter,
        &mut scratch,
        &mut visits,
    );
    check_planar_motion(&motion, start.point + P::from(v));
    assert_eq!(motion.visited_count, 2);
    assert_eq!(view.effective_area(motion.location.key), Some(area(7)));
    assert_eq!(
        route
            .corridor
            .move_position(motion.location, &visits[..2], &view, filter),
        CorridorMoveOutcome::Spliced
    );
    let state: CorridorState = route.corridor.export_state();
    let saved = capture(&world, &bundle);
    assert_eq!(
        saved.checkpoint.area_overrides[&product],
        [(0, area(7)), (1, area(8))]
    );
    let restored = cook::restore_portable_2d(
        &checkpoint(&saved.checkpoint),
        &saved.bundles,
        &mut BinaryBudget::default(),
    )
    .unwrap();
    assert_eq!(restored.digest(), world.digest());
    let view = restored.view();
    let rebound = PathCorridor::rebind(&state, &view, filter).unwrap();
    assert_eq!(rebound.export_state(), state);
    assert_eq!(rebound.revalidate(&view, filter), CorridorStatus::Valid);
    assert!(rebound.surfaces().eq([motion.location.key, start.key]));
    let mut steps = Vec::with_capacity(16);
    assert_eq!(
        view.query().pull_funnel_from(
            motion.location,
            &rebound,
            16,
            WORK,
            &mut scratch,
            &mut steps
        ),
        SearchOutcome::Complete
    );
    assert_eq!(steps.last(), Some(&NavPathStep::Surface(end)));
}

struct CrateObstacle(Aabb<3>);
impl VoxelObstacle3d for CrateObstacle {
    fn bounds(&self) -> Aabb<3> {
        self.0
    }
    fn intersects_box(&self, b: Aabb<3>) -> bool {
        self.0.overlaps(b.min, b.max)
    }
}

#[test]
fn incremental_voxel_rebake_and_portable_multi_goal_search() {
    let _guard = DeterministicFpGuard::enter();
    let profile = AgentProfile::new(0.25, 1.75, 0.5, 0.75).unwrap();
    let mut settings = bake::Bake3dSettings {
        profile,
        cell_size: 0.125,
        cell_height: 0.0625,
        min_region_area: 4,
        merge_region_area: 64,
        area_volumes: vec![bake::AreaVolume3d {
            vertices: rect(7., 1., 10., 5.),
            min_y: -1.,
            max_y: 1.,
            modifier: bake::AreaModifier3d::Area(area(5)),
        }],
        ..Default::default()
    };
    settings.area_costs[5] = 3.;
    let source = bake::IndexedSurface3d {
        vertices: vec![[0., 0., 0.], [18., 0., 0.], [18., 0., 6.], [0., 0., 6.]],
        triangles: vec![[0, 2, 1], [0, 3, 2]],
        areas: None,
    };
    let baker = bake::TiledBaker3d::new(source, settings, TileGridSpec::origin_zero(6.)).unwrap();
    let mut cache = baker.bake_all().unwrap();
    let before = cache.compile().unwrap().unwrap();
    let object = CrateObstacle(Aabb {
        min: [2.5, 0., 2.],
        max: [3.5, 1., 4.],
    });
    let dirty = baker.affected_tiles(object.bounds()).unwrap();
    assert_eq!(dirty, [CELL]);
    for coord in dirty {
        let stale = baker.bake_tile(coord, 1, &[]).unwrap();
        assert_eq!(stale.coord(), coord);
        assert_eq!(stale.source_fingerprint(), baker.fingerprint());
        assert_eq!(stale.request_revision(), 1);
        assert!(!stale.is_empty());
        cache
            .replace(baker.bake_tile(coord, 2, &[&object]).unwrap())
            .unwrap();
        assert_eq!(cache.replace(stale), Err(bake::BakeError::StaleRevision));
    }
    let bundle = cache.compile().unwrap().unwrap();
    assert_ne!(bundle.digest(), before.digest());
    assert_eq!(
        bundle,
        baker
            .bake_all_with_obstacles(&[&object])
            .unwrap()
            .compile()
            .unwrap()
            .unwrap()
    );
    assert_eq!(bundle.tiles.len(), 3);
    assert!(!bundle.seams.is_empty());
    let world = cook::mount_bundle_3d(&bundle).unwrap();
    let saved = cook::capture_portable_3d(
        &world,
        RootProductSource::Installed(&bundle),
        None,
        CaptureScope::Full,
    )
    .unwrap();
    let restored = cook::restore_portable_3d(
        &checkpoint(&saved.checkpoint),
        &saved.bundles,
        &mut BinaryBudget::default(),
    )
    .unwrap();
    assert_eq!(restored.digest(), world.digest());
    let view = restored.view();
    let q = view.query();
    let filter = NavQueryFilter::all(profile);
    let hit = |x, z| q.nearest_surface(Q::new(x, 0., z), Q::Y, filter);
    assert!(hit(3., 3.).is_none());
    assert_eq!(hit(8., 3.).unwrap().area, area(5));
    let start = hit(1., 2.75).unwrap().location();
    let goals = [
        hit(16.5, 4.).unwrap().location(),
        hit(8.25, 2.5).unwrap().location(),
    ];
    let mut scratch = QueryScratch::with_capacity(4096, 512);
    let mut out = PathOutput3d::with_capacity(512);
    for goals in [goals, [goals[1], goals[0]], [goals[0]; 2]] {
        let (index, cost) = reference_goals(&bundle, start, &goals);
        let result = q.find_path_to_any(start.point, &goals, filter, WORK, &mut scratch, &mut out);
        assert_eq!(result.outcome, SearchOutcome::Complete);
        assert_eq!(result.selected_goal, Some(index));
        assert_eq!(result.goal_location, Some(goals[index]));
        assert!(
            (out.cost - cost).abs() <= 16. * f64::EPSILON * cost,
            "{} vs {cost}",
            out.cost
        );
        assert!(out.corridor.tile_keys().count() >= 2);
    }
}

// Build the directed midpoint graph directly from the flat cooked asset.
// Interior half-edges pair by reversed indices. Only explicit seams can
// connect different products. No runtime frontier or adjacency is consulted.
fn reference_goals(
    bundle: &cook::CookedBundle3d,
    start: SurfaceLocation3d,
    goals: &[SurfaceLocation3d],
) -> (usize, f64) {
    use hodox_oracle::dijkstra_ref::{ReferenceEdge, ReferenceState::*, solve_dijkstra_to_any};
    use std::collections::BTreeMap;
    let mut graph = BTreeMap::new();
    let mut entries = vec![(Start, start.key, start.point)];
    let mut exits = BTreeMap::<_, Vec<_>>::new();
    let mut rates = BTreeMap::new();
    let mut edges = BTreeMap::new();
    for (key, tile) in &bundle.tiles {
        let mut pending = BTreeMap::new();
        for (i, tri) in tile.triangles.iter().enumerate() {
            let face = SurfaceKey {
                tile: key.coord,
                sheet: tile.sheets[i],
                face: tile.logical_faces[i],
                ..start.key
            };
            rates.insert(face, tile.area_costs[tile.areas[i].index()]);
            for side in 0..3 {
                let (a, b) = (tri[side], tri[(side + 1) % 3]);
                let point = |i: u32| Q::from_array(tile.vertices[i as usize]);
                let mid = (point(a) + point(b)) * 0.5;
                let edge = (*key, (i as u32, side as u8));
                edges.insert(edge, (face, mid));
                if let Some((peer, other)) = pending.remove(&(b, a)) {
                    for (from, to, via) in [(peer, face, side), (face, peer, other)] {
                        let arrival = Portal {
                            surface: entries.len() as u64,
                            direction: via as u8,
                            interval: 0,
                        };
                        entries.push((arrival, to, mid));
                        exits.entry(from).or_default().push((arrival, mid));
                    }
                } else {
                    pending.insert((a, b), (face, side));
                }
            }
        }
    }
    for (&id, seam) in &bundle.seams {
        assert_eq!(seam.seam.interval, [0., 1.]);
        let (a, mid) = edges[&(seam.tile_a, seam.edge_a)];
        let (b, other) = edges[&(seam.tile_b, seam.edge_b)];
        assert_eq!(mid, other);
        for (from, to) in [(a, b), (b, a)] {
            let arrival = Portal {
                surface: entries.len() as u64,
                direction: 3,
                interval: id,
            };
            entries.push((arrival, to, mid));
            exits.entry(from).or_default().push((arrival, mid));
        }
    }
    for (state, face, p) in entries {
        let edge = |to, q: Q| ReferenceEdge {
            to,
            cost: (q - p).length() * rates[&face],
        };
        let mut next: Vec<_> = exits
            .get(&face)
            .into_iter()
            .flatten()
            .map(|&(to, q)| edge(to, q))
            .collect();
        for (i, goal) in goals.iter().enumerate() {
            if goal.key == face {
                next.push(edge(GoalAt(i), goal.point));
            }
        }
        graph.insert(state, next);
    }
    let (index, route) = solve_dijkstra_to_any(graph, Start, goals.len()).unwrap();
    (index, route.cost)
}

#[test]
fn provisional_link_and_convex_carve_survive_both_portable_decisions() {
    let _guard = DeterministicFpGuard::enter();
    let profile = AgentProfile::new(0.125, 1., 0.5, 1.).unwrap();
    let bundle = cook::RawMesh2d::new(rect(0., 0., 8., 8.), vec![[0, 1, 2], [0, 2, 3]], profile)
        .compile_single_tile(
            CELL,
            TileGridSpec::origin_zero(8.),
            IslandId(0),
            TileVariantId(0),
        )
        .unwrap();
    let mut world = cook::mount_bundle_2d(&bundle).unwrap();
    let mut tx = world.begin_transaction();
    let polygon = CarvePolygon2d::new([P::new(2., 2.), P::new(6., 2.), P::new(2., 6.)]).unwrap();
    tx.upsert_obstacle(ObstacleId(7), DynamicObstacle::convex(polygon, [0., 1.]));
    tx.set_face_area(BaseFaceRef::default(), area(5));
    world.commit(tx).unwrap();
    let report = world.step_tier1_carving(1, CarveBudget::default()).unwrap();
    assert_eq!(report.publications.len(), 1);
    let prior = world.digest();
    let mut tx = world.begin_transaction();
    let id = tx
        .create_link(
            OffMeshLinkDesc::new(P::new(1., 0.5), P::new(5.5, 5.)).traversal(OffMeshKind(17)),
            OffMeshLinkPolicy::Open,
        )
        .unwrap();
    let token = world.publish_provisional(tx).unwrap();
    let saved = cook::capture_portable_2d(
        &world,
        RootProductSource::Installed(&bundle),
        Some(RootProductSource::Installed(&bundle)),
        CaptureScope::Full,
    )
    .unwrap();
    assert_eq!(saved.bundles.len(), 1);
    assert!(saved.checkpoint.links.is_empty());
    assert!(
        saved
            .checkpoint
            .provisional
            .as_ref()
            .unwrap()
            .links
            .contains_key(&id)
    );
    let cp = checkpoint(&saved.checkpoint);
    let restore =
        || cook::restore_portable_2d(&cp, &saved.bundles, &mut BinaryBudget::default()).unwrap();
    let mut cancelled = restore();
    assert_eq!(
        cancelled.cancel_provisional(&token),
        Err(TransactionError::StaleToken)
    );
    cancelled
        .cancel_provisional(&cancelled.provisional_token().unwrap())
        .unwrap();
    assert_eq!(cancelled.digest(), prior);
    assert_eq!(cancelled.begin_transaction().allocate_link_id(), Ok(id));
    let mut committed = restore();
    let event = committed
        .finalize_provisional(&committed.provisional_token().unwrap())
        .unwrap();
    assert_eq!(event, world.finalize_provisional(&token).unwrap());
    assert_eq!(committed.digest(), world.digest());
    assert_eq!(event.changes.links, [id]);
    let view = committed.view();
    let filter = NavQueryFilter::all(profile);
    let q = view.query();
    assert!(q.nearest_surface(P::splat(3.), P::ZERO, filter).is_none());
    let outside = q.nearest_surface(P::new(5.5, 5.), P::ZERO, filter).unwrap();
    assert_eq!(outside.area, area(5));
    assert_eq!(view.base_face(outside.key), Some(BaseFaceRef::default()));
    assert!(
        view.regional_graph()
            .portals()
            .keys()
            .any(|key| matches!(key,PortalId::Link(c) if c.link==id && c.to==outside.key))
    );
}
