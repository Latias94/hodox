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
    DynamicObstacle::aabb(P::new(0.9375, 0.4375), P::new(1.0625, 0.5625))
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
    let x = wall.ends[0].x as f32;
    let direction = if wall.key.tile == A { 1. } else { -1. };
    assert_eq!(wall.clearance, ERODED);
    let segment = avoid::WallSegment {
        ends: wall
            .ends
            .map(|point| Vec2::new(point.x as f32, point.y as f32)),
        height_span: wall.height_span.map(|height| height as f32),
        clearance: avoid::WallClearanceConvention::ErodedAgentCenter,
    };
    let agent = avoid::AvoidAgentInput::new(
        avoid::AvoidAgentId(1),
        Vec2::new(x - direction * 0.25, 0.5),
        0.125,
        1.,
        1.,
    )
    .preferred_velocity(Vec2::X * direction)
    .height_span([0., 0.5]);
    let mut out = [avoid::AvoidOutcome::Feasible(Vec2::ZERO)];
    avoid::solve_orca_batch(
        &[agent],
        &[],
        &[segment],
        1. / 60.,
        &mut avoid::AvoidBatchScratch::with_capacity(1, 0, 1),
        &mut out,
    )
    .unwrap();
    let avoid::AvoidOutcome::Feasible(velocity) = out[0] else {
        panic!("{out:?}")
    };
    assert_eq!(agent.agent.position.x + velocity.x, x);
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
        assert_eq!(
            publish.publications[0]
                .changes
                .static_tiles()
                .collect::<Vec<_>>(),
            [A, B]
        );
        assert_eq!(publish.tick, 12);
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
            Some(DynamicObstacle::aabb(
                P::new(0.5, 0.4375),
                P::new(right, 0.5625),
            )),
        );
        let report = world.step_tier1_carving(2, CarveBudget::default()).unwrap();
        assert!(report.deferred.is_empty(), "{report:?}");
        assert_eq!(world.view().seam_intervals(BORDER).unwrap(), expected);
        if right == 0.875 {
            let mut walls = [NavWallSegment2d::default(); 64];
            let count = world
                .view()
                .query()
                .collect_wall_segments(P::ZERO, P::splat(2.), filter(), &mut walls)
                .unwrap();
            // On A the cut removes the strip up to the seam. On B the
            // obstacle only touches the original border, leaving a wall there.
            for (tile, x) in [(A, 0.375), (B, 1.)] {
                let wall = walls[..count]
                    .iter()
                    .find(|wall| {
                        let [p, q] = wall.ends;
                        wall.key.tile == tile
                            && p.x == x
                            && q.x == x
                            && p.y.min(q.y) < 0.5
                            && p.y.max(q.y) > 0.5
                    })
                    .unwrap();
                if tile == B {
                    assert_eq!(wall.ends.map(|p| p.y), [0.6875, 0.3125]);
                }
                assert_single_radius(*wall);
            }
        }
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
        Some(DynamicObstacle::aabb(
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
        Some(DynamicObstacle::aabb(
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

mod geometry;
mod logical;
mod queue;
mod seams;
