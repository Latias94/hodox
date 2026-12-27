use hodox::{filter::*, identity::*, seam::*, *};
use hodox_avoid as avoid;
use hodox_oracle::exact::{BigRational, Point, orient2d_exact};
use std::sync::Arc;
use verim::{DVec2 as P, DVec3 as Q, Vec2};

const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const BORDER: u64 = 4;
const ID: ObstacleId = ObstacleId(19);
const TRIANGLES: [[u32; 3]; 2] = [[0, 1, 2], [0, 2, 3]];
const WORK: QueryBudget = QueryBudget(20_000);
const SOLID: WallClearanceConvention = WallClearanceConvention::SolidBoundary;
const ERODED: WallClearanceConvention = WallClearanceConvention::ErodedAgentCenter;

fn profile() -> AgentProfile {
    AgentProfile::new(0.125, 0.5, 0.5, 1.).unwrap()
}

fn filter() -> NavQueryFilter {
    NavQueryFilter::new(profile(), NavAreaMask::ALL)
}

fn product<V: SurfacePoint>(points: Vec<V>, triangles: Vec<[u32; 3]>) -> Arc<NavTile<V>> {
    let areas = vec![NavAreaId::new(3).unwrap(); triangles.len()];
    Arc::new(NavTile::new(points, triangles, areas, profile(), SOLID).unwrap())
}

fn square(lo: P, hi: P) -> Arc<NavTile2d> {
    product(
        vec![lo, P::new(hi.x, lo.y), hi, P::new(lo.x, hi.y)],
        TRIANGLES.to_vec(),
    )
}

fn pair() -> NavWorld2d {
    let mut world = NavWorld::new();
    let mut edit = world.begin_transaction();
    edit.mount_tile(A, square(P::ZERO, P::ONE));
    edit.mount_tile(B, square(P::X, P::new(2., 1.)));
    let flat = SeamHeightProfile::new(vec![(0., 0.), (1., 0.)]).unwrap();
    edit.register_seam(SeamBinding {
        tile_a: A,
        tile_b: B,
        edge_a: (0, 1),
        edge_b: (1, 2),
        seam: CanonicalSeam {
            border: BORDER,
            interval: [0., 1.],
            sheet: SurfaceSheetId(0),
            provenance: SeamProvenance::SharedSourceEdge(11),
            outgoing: flat.clone(),
            incoming: flat,
        },
    });
    world.commit(edit).unwrap();
    world
}

fn mount<V: SurfacePoint>(base: Arc<NavTile<V>>) -> NavWorld<V> {
    let mut world = NavWorld::new();
    let mut edit = world.begin_transaction();
    edit.mount_tile(A, base);
    world.commit(edit).unwrap();
    world
}

fn edit<V: SurfacePoint>(world: &mut NavWorld<V>, tick: u64, obstacle: Option<DynamicObstacle<V>>) {
    let mut edit = world.begin_transaction_at(tick);
    if let Some(obstacle) = obstacle {
        edit.upsert_obstacle(ID, obstacle);
    } else {
        edit.remove_obstacle(ID);
    }
    world.commit(edit).unwrap();
}

fn spanning() -> DynamicObstacle2d {
    DynamicObstacle::new(P::new(0.9375, 0.4375), P::new(1.0625, 0.5625))
}

fn path<V: SurfacePoint>(view: &NavView<V>, start: V, end: V) -> (SearchOutcome, PathOutput<V>) {
    let mut output = PathOutput::with_capacity(128);
    let status = view.query().find_path(
        start,
        end,
        filter(),
        WORK,
        &mut QueryScratch::with_capacity(256, 128),
        &mut output,
    );
    (status, output)
}

fn waypoint_bits(view: &NavView2d) -> Vec<[u64; 2]> {
    let (outcome, output) = path(view, P::new(0.25, 0.5), P::new(1.75, 0.5));
    assert_eq!(outcome, SearchOutcome::Complete);
    output
        .steps
        .into_iter()
        .map(|step| match step {
            NavPathStep::Surface(point) => point.to_array().map(f64::to_bits),
            _ => panic!("unexpected traversal"),
        })
        .collect()
}

fn pending(view: &NavView2d) {
    assert!(!view.masked_faces(A).is_empty() && !view.masked_faces(B).is_empty());
    assert_eq!(view.seam_intervals(BORDER), Some(&[][..]));
    assert_ne!(
        path(view, P::new(0.25, 0.5), P::new(1., 0.5)).0,
        SearchOutcome::Complete
    );
}

fn assert_single_radius(wall: NavWallSegment2d) {
    assert_eq!(wall.clearance, ERODED);
    let segment = avoid::WallSegment {
        ends: wall
            .ends
            .map(|point| Vec2::new(point.x as f32, point.y as f32)),
        height_span: wall.height_span.map(|height| height as f32),
        clearance: avoid::WallClearanceConvention::ErodedAgentCenter,
    };
    let agent = avoid::AvoidAgentInput {
        id: avoid::AvoidAgentId(1),
        position: Vec2::new(0.5625, 0.5),
        velocity: Vec2::ZERO,
        preferred_velocity: Vec2::X,
        radius: 0.125,
        max_speed: 1.,
        height_span: [0., 0.5],
    };
    let mut out = [avoid::AvoidOutcome::Feasible(Vec2::ZERO)];
    avoid::solve_orca_batch(
        &[agent],
        &[],
        &[segment],
        avoid::AvoidParams { horizon: 1. },
        &mut avoid::AvoidScratch::with_batch_capacities(1, 0, 1),
        &mut out,
    )
    .unwrap();
    let avoid::AvoidOutcome::Feasible(velocity) = out[0] else {
        panic!("{out:?}")
    };
    assert_eq!(agent.position.x + velocity.x, 0.8125);
}

#[test]
fn cross_seam_carve_publishes_atomically_and_replays_bit_for_bit() {
    let _guard = verim::fp_guard::DeterministicFpGuard::enter();
    let mut world = pair();
    let (before, before_digest) = world.capture_with_digest();
    let run = |world: &mut NavWorld2d| {
        edit(world, 10, Some(spanning()));
        pending(&world.view());
        let masked = world.digest();
        let stage = world
            .step_tier1_carving_at(11, 1, CarveBudget::default())
            .unwrap();
        assert!(stage.deferred.is_empty() && stage.publications.is_empty());
        pending(&world.view());
        let (staged, staged_digest) = world.capture_with_digest();
        assert_ne!(masked, staged_digest);
        let publish = world
            .step_tier1_carving_at(12, 1, CarveBudget::default())
            .unwrap();
        assert!(publish.deferred.is_empty(), "{publish:?}");
        assert_eq!(publish.publications.len(), 1, "{publish:?}");
        assert_eq!(publish.publications[0].changes.tiles, [A, B]);
        assert_eq!(publish.publications[0].tick, 12);
        let view = world.view();
        assert_eq!(
            view.seam_intervals(BORDER).unwrap(),
            [[0., 0.3125], [0.6875, 1.]]
        );
        assert!(view.masked_faces(A).is_empty() && view.masked_faces(B).is_empty());
        for height in [0.125, 0.875] {
            let (from, to) = (P::new(0.25, height), P::new(1.75, height));
            assert_eq!(path(&view, from, to).0, SearchOutcome::Complete);
            assert_eq!(
                view.query().nav_raycast(from, to, filter()).outcome,
                NavRaycastOutcome::Clear
            );
        }
        let query = view.query();
        assert!(
            query
                .nearest_surface(P::new(1., 0.5), P::ZERO, filter())
                .is_none()
        );
        let hit = query.nav_raycast(P::new(0.25, 0.5), P::new(1.75, 0.5), filter());
        assert_eq!(
            (hit.outcome, hit.position),
            (NavRaycastOutcome::Hit, P::new(0.8125, 0.5))
        );
        let mut walls = [NavWallSegment2d::default(); 64];
        let count = query
            .collect_wall_segments(P::ZERO, P::splat(2.), filter(), &mut walls)
            .unwrap();
        assert!(
            walls[..count]
                .iter()
                .any(|wall| wall.clearance == SOLID && wall.ends.iter().all(|p| p.x == 0.))
        );
        let cut = walls[..count]
            .iter()
            .find(|wall| {
                wall.ends.iter().all(|point| point.x == 0.8125)
                    && wall.ends[0].y.min(wall.ends[1].y) <= 0.5
                    && wall.ends[0].y.max(wall.ends[1].y) >= 0.5
            })
            .unwrap();
        assert_single_radius(*cut);
        let visible = world.digest();
        let steps = waypoint_bits(&view);
        world.restore(&staged);
        assert_eq!(world.digest(), staged_digest);
        pending(&world.view());
        assert_eq!(
            world
                .step_tier1_carving_at(12, 2, CarveBudget::default())
                .unwrap(),
            publish
        );
        assert_eq!(world.digest(), visible);
        assert_eq!(waypoint_bits(&world.view()), steps);
        ([masked, staged_digest, visible], steps)
    };
    let first = run(&mut world);
    let abandoned = world.issue_publication_token();
    world.restore(&before);
    assert_eq!(world.digest(), before_digest);
    assert!(!world.validate_publication_token(&abandoned));
    assert_eq!(run(&mut world), first);
}

#[test]
fn tangent_and_interior_boxes_preserve_only_real_seam_splits() {
    for (right, expected) in [
        (0.75, &[[0., 1.]][..]),
        (0.875, &[[0., 0.3125], [0.6875, 1.]][..]),
    ] {
        let mut world = pair();
        edit(
            &mut world,
            2,
            Some(DynamicObstacle::new(
                P::new(0.5, 0.4375),
                P::new(right, 0.5625),
            )),
        );
        let report = world.step_tier1_carving(2, CarveBudget::default()).unwrap();
        assert!(report.deferred.is_empty(), "{report:?}");
        assert_eq!(world.view().seam_intervals(BORDER).unwrap(), expected);
    }
}

#[test]
fn barrel_leaves_lower_floor_and_ramp_carves_only_the_height_band() {
    let base = product(
        vec![
            Q::ZERO,
            Q::new(4., 0., 0.),
            Q::new(4., 0., 2.),
            Q::new(0., 0., 2.),
            Q::new(0., 3., 0.),
            Q::new(4., 3., 0.),
            Q::new(4., 3., 2.),
            Q::new(0., 3., 2.),
            Q::new(0., 0., 4.),
            Q::new(6., 3., 4.),
            Q::new(6., 3., 10.),
            Q::new(0., 0., 10.),
        ],
        (0..3)
            .flat_map(|layer| TRIANGLES.map(|tri| tri.map(|index| index + 4 * layer)))
            .collect(),
    );
    let mut world = mount(base.clone());
    edit(
        &mut world,
        2,
        Some(DynamicObstacle::new(
            Q::new(1., 3., 0.75),
            Q::new(1.5, 4.25, 1.25),
        )),
    );
    assert_eq!(
        world
            .step_tier1_carving(2, CarveBudget::default())
            .unwrap()
            .publications
            .len(),
        1
    );
    let view = world.view();
    let tile = view.tile(A).unwrap();
    let floor: Vec<_> = tile
        .triangles()
        .iter()
        .enumerate()
        .filter(|(face, _)| tile.sheets()[*face] == SurfaceSheetId(0))
        .map(|(face, tri)| {
            (
                tile.logical_faces()[face],
                tri.map(|index| tile.vertices()[index as usize]),
            )
        })
        .collect();
    assert_eq!(
        floor,
        TRIANGLES
            .into_iter()
            .enumerate()
            .map(|(face, tri)| (
                base.logical_faces()[face],
                tri.map(|index| base.vertices()[index as usize])
            ))
            .collect::<Vec<_>>()
    );
    assert!(
        view.query()
            .nearest_surface(Q::new(1.25, 3., 1.), Q::ZERO, filter())
            .is_none()
    );
    assert_eq!(
        path(&view, Q::new(0.5, 0., 1.), Q::new(3., 0., 1.)).0,
        SearchOutcome::Complete
    );
    edit(
        &mut world,
        4,
        Some(DynamicObstacle::new(
            Q::new(0., 1., 4.),
            Q::new(6., 1.5, 10.),
        )),
    );
    let report = world.step_tier1_carving(2, CarveBudget::default()).unwrap();
    assert_eq!(report.publications.len(), 1, "{report:?}");
    let view = world.view();
    for (x, height, open) in [(0.5, 0.25, true), (2., 1., false), (4.5, 2.25, true)] {
        assert_eq!(
            view.query()
                .nearest_surface(Q::new(x, height, 5.), Q::ZERO, filter())
                .is_some(),
            open
        );
    }
    for (from, to, boundary) in [(0.5, 4., 1.), (4., 0.5, 3.)] {
        let hit = view.query().nav_raycast(
            Q::new(from, from / 2., 5.),
            Q::new(to, to / 2., 5.),
            filter(),
        );
        assert_eq!(hit.outcome, NavRaycastOutcome::Hit);
        assert!((hit.position.x - boundary).abs() <= f64::EPSILON * 4.);
    }
}

fn exact(point: P) -> Point {
    point
        .to_array()
        .map(|value| BigRational::from_f64(value).unwrap())
}

fn area(ring: &[Point]) -> BigRational {
    (1..ring.len() - 1).fold(0.into(), |sum, index| {
        &sum + &orient2d_exact(&ring[0], &ring[index], &ring[index + 1])
    })
}

fn separated(a: &[Point], b: &[Point]) -> bool {
    a.iter().zip(a.iter().cycle().skip(1)).any(|(from, to)| {
        b.iter()
            .all(|point| orient2d_exact(from, to, point).sign() <= 0)
    })
}

#[test]
fn convex_polygon_and_circle_match_independent_exact_area_and_overlap_oracles() {
    let corners = [P::ZERO, P::new(16., 0.), P::splat(16.)];
    let angled = CarvePolygon2d::new([
        P::new(4., 1.),
        P::new(5., 1.),
        P::new(6., 1.),
        P::new(7., 2.),
        P::new(5., 2.),
    ])
    .unwrap();
    let circle = CarvePolygon2d::regular_ngon(P::new(10., 4.), 1., 12).unwrap();
    for (polygon, from, to, tolerance) in [
        (angled, P::new(3., 1.5), P::new(8., 1.5), 0.),
        (circle, P::new(8., 4.), P::new(12., 4.), 1e-12),
    ] {
        let polygons = &[polygon];
        let triangles = carve_single_face_2d(corners, polygons, CarveBudget::default()).unwrap();
        let boundary: Vec<_> = polygons[0].vertices().iter().copied().map(exact).collect();
        let tris: Vec<_> = triangles
            .iter()
            .map(|triangle| triangle.map(exact))
            .collect();
        let expected = &area(&corners.map(exact)) - &area(&boundary);
        let mut actual = 0.into();
        for (index, triangle) in tris.iter().enumerate() {
            let twice_area = area(triangle);
            assert!(twice_area.sign() > 0);
            actual = &actual + &twice_area;
            assert!(separated(triangle, &boundary) || separated(&boundary, triangle));
            for prior in &tris[..index] {
                assert!(separated(triangle, prior) || separated(prior, triangle));
            }
        }
        let margin = BigRational::from_f64(tolerance).unwrap();
        let missing = &expected - &actual;
        assert!(
            missing.sign() >= 0 && (&missing - &margin).sign() <= 0,
            "{missing:?}"
        );
        let base = product(corners.to_vec(), vec![[0, 1, 2]]);
        let TileReplacement::Surface { tile, .. } =
            carve_tile_with_polygons(&base, [], polygons, CarveBudget::default()).unwrap()
        else {
            panic!("missing carved mesh")
        };
        let world = mount(tile);
        assert_eq!(
            world.view().query().nav_raycast(from, to, filter()).outcome,
            NavRaycastOutcome::Hit
        );
        let (outcome, route) = path(&world.view(), from, to);
        assert_eq!(outcome, SearchOutcome::Complete);
        assert!(route.steps.len() >= 3);
    }
}

#[test]
fn twenty_clean_slate_rebuilds_and_removal_recover_the_same_arc() {
    let base = square(P::ZERO, P::splat(16.));
    let mut world = mount(base.clone());
    for step in 0..20u32 {
        let x = 1. + f64::from(step) * 0.5;
        let obstacle = DynamicObstacle::new(P::new(x, 4.), P::new(x + 0.5, 4.5));
        edit(&mut world, 2 + u64::from(step) * 2, Some(obstacle));
        assert!(Arc::ptr_eq(world.next_dirty_tile().unwrap().base, &base));
        assert_eq!(
            world
                .step_tier1_carving(1, CarveBudget::default())
                .unwrap()
                .publications
                .len(),
            1
        );
        let fresh = carve_tile(&base, [obstacle], CarveBudget::default()).unwrap();
        assert_eq!(
            world.logical_state().tiles[&(IslandId(0), A)]
                .overlay
                .as_ref(),
            Some(&fresh)
        );
    }
    edit(&mut world, 42, None);
    assert_eq!(
        world
            .step_tier1_carving(1, CarveBudget::default())
            .unwrap()
            .publications
            .len(),
        1
    );
    assert!(Arc::ptr_eq(
        &world.capture().tiles()[&(IslandId(0), A)],
        &base
    ));
}

#[test]
fn fully_occluded_tile_publishes_and_recovers_without_stranding_its_peer() {
    let mut world = pair();
    let base = world.capture().tiles()[&(IslandId(0), A)].clone();
    edit(
        &mut world,
        2,
        Some(DynamicObstacle::new(P::splat(-1.), P::new(1., 2.))),
    );
    assert_eq!(
        world
            .step_tier1_carving(2, CarveBudget::default())
            .unwrap()
            .publications
            .len(),
        1
    );
    assert_eq!(
        world.logical_state().tiles[&(IslandId(0), A)].overlay,
        Some(TileReplacement::FullyBlocked)
    );
    assert!(world.view().tile(A).unwrap().triangles().is_empty());
    assert_eq!(
        path(&world.view(), P::new(1.5, 0.25), P::new(1.75, 0.75)).0,
        SearchOutcome::Complete
    );
    edit(&mut world, 5, None);
    assert_eq!(
        world
            .step_tier1_carving(2, CarveBudget::default())
            .unwrap()
            .publications
            .len(),
        1
    );
    assert!(Arc::ptr_eq(
        &world.capture().tiles()[&(IslandId(0), A)],
        &base
    ));
    assert_eq!(world.view().seam_intervals(BORDER).unwrap(), [[0., 1.]]);
}

#[test]
fn tight_budgets_defer_and_keep_the_conservative_mask() {
    let mut world = pair();
    edit(&mut world, 3, Some(spanning()));
    let digest = world.digest();
    let default = CarveBudget::default();
    for budget in [
        CarveBudget {
            max_output_faces: 1,
            ..default
        },
        CarveBudget {
            max_pieces_per_face: 1,
            ..default
        },
        CarveBudget {
            max_limbs: 0,
            ..default
        },
    ] {
        let input = world.next_dirty_tile().unwrap();
        let group = input.group;
        assert_eq!(
            carve_dirty_tile(input, [], budget),
            Err(CarveError::BudgetExceeded)
        );
        let report = world.step_tier1_carving(2, budget).unwrap();
        assert_eq!(report.deferred, [group]);
        assert!(report.publications.is_empty());
        pending(&world.view());
        assert_eq!(world.digest(), digest);
    }
    assert_eq!(
        world
            .step_tier1_carving(2, default)
            .unwrap()
            .publications
            .len(),
        1
    );
}

#[test]
fn huge_triangle_tiny_intrusion_touching_corners_and_overlapping_boxes() {
    let extent = 16_777_216.;
    let base = product(
        vec![P::ZERO, P::new(extent, 0.), P::splat(extent)],
        vec![[0, 1, 2]],
    );
    let touch = DynamicObstacle::new(P::new(-1., -1.), P::splat(-0.125));
    let default = CarveBudget::default();
    assert_eq!(
        carve_tile(&base, [touch], default),
        Ok(TileReplacement::Inherited(base.clone()))
    );
    let needle = DynamicObstacle::new(P::new(0.05, 0.2999999996), P::new(0.1, 0.4));
    let profile = AgentProfile::new(0.1, 0.5, 0.5, 1.).unwrap();
    let base = Arc::new(
        NavTile2d::new(
            base.vertices().to_vec(),
            [[0, 1, 2]],
            [NavAreaId::new(3).unwrap()],
            profile,
            SOLID,
        )
        .unwrap(),
    );
    assert_eq!(
        carve_tile(
            &base,
            [needle],
            CarveBudget {
                max_limbs: 1,
                ..default
            }
        ),
        Err(CarveError::BudgetExceeded)
    );
    let mut world = mount(base);
    let mut tx = world.begin_transaction();
    tx.upsert_obstacle(ID, needle);
    tx.upsert_obstacle(
        ObstacleId(20),
        DynamicObstacle::new(P::new(0.15, 0.15), P::new(0.4, 0.35)),
    );
    world.commit(tx).unwrap();
    let report = world.step_tier1_carving(1, default).unwrap();
    assert_eq!(report.publications.len(), 1, "{report:?}");
    let view = world.view();
    let query = view.query();
    let filter = NavQueryFilter::new(profile, NavAreaMask::ALL);
    assert!(
        query
            .nearest_surface(P::splat(0.1999999998), P::ZERO, filter)
            .is_none()
    );
    assert!(
        query
            .nearest_surface(P::new(10., 5.), P::ZERO, filter)
            .is_some()
    );
}

#[test]
fn provisioned_queries_do_not_allocate_across_carved_seams() {
    let mut world = pair();
    edit(&mut world, 3, Some(spanning()));
    assert_eq!(
        world
            .step_tier1_carving(2, CarveBudget::default())
            .unwrap()
            .publications
            .len(),
        1
    );
    let view = world.view();
    let query = view.query();
    let mut scratch = QueryScratch::with_capacity(256, 128);
    let mut output = PathOutput::with_capacity(128);
    let mut steps = Vec::with_capacity(128);
    let mut walls = [NavWallSegment2d::default(); 64];
    let measure = allocation_counter::measure(|| {
        for height in [0.125, 0.875] {
            let (from, to) = (P::new(0.25, height), P::new(1.75, height));
            assert!(query.nearest_surface(from, P::ZERO, filter()).is_some());
            assert_eq!(
                query.find_path(from, to, filter(), WORK, &mut scratch, &mut output),
                SearchOutcome::Complete
            );
            assert_eq!(
                query.pull_funnel(&output.corridor, WORK, &mut scratch, &mut steps),
                SearchOutcome::Complete
            );
            assert_eq!(
                query.nav_raycast(from, to, filter()).outcome,
                NavRaycastOutcome::Clear
            );
            assert!(
                query
                    .collect_wall_segments(P::ZERO, P::splat(2.), filter(), &mut walls)
                    .unwrap()
                    > 0
            );
        }
    });
    assert_eq!(measure.count_total, 0);
}
