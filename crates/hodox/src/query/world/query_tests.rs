use super::*;
use crate::{prelude::*, seam::*};
use alloc::vec;
use core::ops::ControlFlow;
#[cfg(feature = "2d")]
use verim::DVec2;

const WORK: QueryBudget = QueryBudget(4096);
const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const DECK: IslandId = IslandId(1);
fn filter() -> NavQueryFilter {
    NavQueryFilter::all(AgentProfile::humanoid_default())
}
fn other() -> NavAreaId {
    NavAreaId::new(1).unwrap()
}
fn point<V: SurfacePoint>(x: f64, z: f64) -> V {
    V::from_xyz(DVec3::new(x, 0., z))
}
fn room<V: SurfacePoint>(x: f64) -> NavTile<V> {
    NavTile::from_triangles(
        [
            point(x, 0.),
            point(x + 4., 0.),
            point(x + 4., 4.),
            point(x, 4.),
        ],
        [[0, 1, 2], [0, 2, 3]],
        filter().profile,
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap()
}
fn rooms<V: SurfacePoint>(interval: [f64; 2]) -> NavWorld<V> {
    let mut world = NavWorld::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, room(0.));
    tx.mount_tile(B, room(4.));
    tx.register_seam(SeamBinding {
        tile_a: A,
        tile_b: B,
        edge_a: (0, 1),
        edge_b: (1, 2),
        seam: CanonicalSeam {
            border: 19,
            interval,
            sheet: SurfaceSheetId(0),
            provenance: SeamProvenance::ExplicitBorderContract(19),
            outgoing: SeamHeightProfile::flat(0.).unwrap(),
            incoming: SeamHeightProfile::flat(0.).unwrap(),
        },
    });
    world.commit(tx).unwrap();
    world
}
fn location<V: SurfacePoint>(view: &NavView<V>, p: V) -> SurfaceLocation<V> {
    view.query()
        .nearest_surface(p, V::default(), filter())
        .unwrap()
        .location()
}
#[cfg(feature = "2d")]
fn path(view: &NavView2d, start: DVec2, goal: DVec2, capacity: usize) -> PathOutput2d {
    let mut out = PathOutput2d::with_capacity(capacity);
    assert_eq!(
        view.query().find_path(
            start,
            goal,
            filter(),
            WORK,
            &mut QueryScratch::with_capacity(80, 24),
            &mut out
        ),
        SearchOutcome::Complete
    );
    out
}

#[cfg(feature = "3d")]
#[test]
fn folded_slope_uses_true_arc_length_and_lifts_on_the_reached_plane() {
    let _fp = DeterministicFpGuard::enter();
    let mut world = NavWorld3d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(
        A,
        NavTile3d::from_triangles(
            [
                DVec3::new(-2., 1., 0.),
                DVec3::new(0., 0., -2.),
                DVec3::new(0., 0., 2.),
                DVec3::new(2., 1., 0.),
            ],
            [[0, 1, 2], [1, 3, 2]],
            filter().profile,
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap(),
    );
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let start = location(&view, DVec3::new(-0.5, 0.25, 0.));
    let mut visits = [SurfaceVisit::default(); 2];
    let mut scratch = QueryScratch::default();
    for request in [
        SurfaceMotionRequest3d::stop(start, DVec3::X, WORK),
        SurfaceMotionRequest3d::slide(start, DVec3::X, WORK),
    ] {
        let result = q.move_along_surface(request, filter(), &mut scratch, &mut visits);
        assert_eq!(result.outcome, SurfaceMotionOutcome::Complete);
        assert_eq!(result.visited_count, 2);
        assert_eq!(visits[0].surface, start.key);
        assert_eq!(visits[1].surface, result.location.key);
        assert_eq!(visits[1].entered_via.unwrap().edge, 1);
        let p = result.location.point;
        assert!((p.y - p.x * 0.5).abs() <= 1e-12);
        assert!((p.length() + start.point.length() - 1.).abs() <= 1e-12);
        assert!((0.5 - p.x - 0.105573).abs() < 1e-6);
        assert_eq!(result.remaining_distance, 0.);
        assert_eq!(
            q.validate_location(result.location, filter()),
            Some(result.location)
        );
        let short = q.move_along_surface(request, filter(), &mut scratch, &mut visits[..1]);
        assert_eq!(short.outcome, SurfaceMotionOutcome::ScratchTooSmall);
        assert_eq!(
            short.location,
            SurfaceLocation {
                key: start.key,
                point: DVec3::ZERO
            }
        );
        assert_eq!(short.visited_count, 1);
        let short = q.move_along_surface(
            SurfaceMotionRequest {
                budget: QueryBudget(2),
                ..request
            },
            filter(),
            &mut scratch,
            &mut visits,
        );
        assert_eq!(short.outcome, SurfaceMotionOutcome::BudgetExhausted);
        assert_eq!(short.visited_count, 1);
    }
    let mut route = PathOutput3d::with_capacity(8);
    let mut scratch = QueryScratch::with_capacity(16, 8);
    assert_eq!(
        q.find_path(
            start.point,
            DVec3::new(0.5, 0.25, 0.),
            filter(),
            WORK,
            &mut scratch,
            &mut route
        ),
        SearchOutcome::Complete
    );
    let mut steps = Vec::with_capacity(3);
    assert_eq!(
        q.pull_funnel_from(start, &route.corridor, 3, WORK, &mut scratch, &mut steps),
        SearchOutcome::Complete
    );
    assert_eq!(steps, route.steps);
    assert_eq!(steps[1], NavPathStep::Surface(DVec3::ZERO));
}

#[cfg(feature = "2d")]
#[test]
fn seam_fragments_slide_corner_and_area_override_are_solid() {
    let _fp = DeterministicFpGuard::enter();
    let mut world = rooms::<DVec2>([0.25, 0.75]);
    let view = world.view();
    let q = view.query();
    let mut scratch = QueryScratch::for_sampling(8);
    let mut visits = [SurfaceVisit::default(); 8];
    let start = location(&view, point(3.5, 0.5));
    let r = q.move_along_surface(
        SurfaceMotionRequest::stop(start, point(2., 0.), WORK),
        filter(),
        &mut scratch,
        &mut visits,
    );
    assert_eq!(r.outcome, SurfaceMotionOutcome::StoppedAtWall);
    assert_eq!(r.location.point, point(4., 0.5));
    assert_eq!(r.hit_wall, Some([point(4., 0.), point(4., 1.)]));
    assert_eq!(r.wall_normal, Some(DVec2::X));
    assert_eq!(r.visited_count, 1);
    let r = q.move_along_surface(
        SurfaceMotionRequest::slide(start, point(2., -0.25), WORK),
        filter(),
        &mut scratch,
        &mut visits,
    );
    assert_eq!(r.outcome, SurfaceMotionOutcome::SlidToStop);
    assert!((r.location.point - DVec2::new(4., 0.25)).length() < 1e-12);
    let r = q.move_along_surface(
        SurfaceMotionRequest::slide(start, point(3., -2.), WORK),
        filter(),
        &mut scratch,
        &mut visits,
    );
    assert_eq!(r.outcome, SurfaceMotionOutcome::SlidToStop);
    assert_eq!(r.location.point, point(4., 0.));
    let start = location(&view, point(3.5, 2.));
    let wall = q.distance_to_wall(start, 2., filter(), WORK, &mut scratch);
    assert_eq!(wall.distance, Some(crate::math::sqrt_f64(1.25)));
    let r = q.move_along_surface(
        SurfaceMotionRequest::stop(start, point(1., 0.), WORK),
        filter(),
        &mut scratch,
        &mut visits,
    );
    assert_eq!(r.outcome, SurfaceMotionOutcome::Complete);
    assert_eq!(
        visits[1].entered_via,
        Some(SurfaceCrossing {
            edge: 1,
            seam: Some((IslandId(0), 19)),
            interval: [0.25, 0.75]
        })
    );
    let mut tx = world.begin_transaction();
    tx.set_face_area(view.base_face(r.location.key).unwrap(), other());
    world.commit(tx).unwrap();
    let view = world.view();
    let mut f = filter();
    f.areas = f.areas.without(other());
    let q = view.query();
    let blocked = q.move_along_surface(
        SurfaceMotionRequest::stop(start, DVec2::X, WORK),
        f,
        &mut scratch,
        &mut visits,
    );
    assert_eq!(blocked.location.point, point(4., 2.));
    assert_eq!(blocked.outcome, SurfaceMotionOutcome::StoppedAtWall);
    assert_eq!(
        q.distance_to_wall(start, 1., f, WORK, &mut scratch)
            .distance,
        Some(0.5)
    );
    let invalid = q.move_along_surface(
        SurfaceMotionRequest::stop(r.location, DVec2::X, WORK),
        f,
        &mut scratch,
        &mut visits,
    );
    assert_eq!(invalid.outcome, SurfaceMotionOutcome::InvalidStart);
    let mut tx = world.begin_transaction();
    tx.upsert_obstacle(
        ObstacleId(1),
        DynamicObstacle2d::aabb(point(4.8, 2.), point(5., 2.2)),
    );
    world.commit(tx).unwrap();
    assert!(world.view().is_surface_masked(r.location.key));
    let blocked = world.view().query().move_along_surface(
        SurfaceMotionRequest::stop(start, DVec2::X, WORK),
        filter(),
        &mut scratch,
        &mut visits,
    );
    assert_eq!(blocked.outcome, SurfaceMotionOutcome::StoppedAtWall);
}

#[cfg(feature = "2d")]
#[test]
fn splice_reverses_one_or_many_crossings_atomically_and_rebinds() {
    let _fp = DeterministicFpGuard::enter();
    let mut world = rooms::<DVec2>([0.25, 0.75]);
    let mut tx = world.begin_transaction();
    tx.set_face_area(
        BaseFaceRef {
            product: TileProductKey {
                coord: B,
                ..Default::default()
            },
            face: 1,
        },
        other(),
    );
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let from = location(&view, point(3., 2.));
    let mut scratch = QueryScratch::with_capacity(32, 24);
    let mut visits = [SurfaceVisit::default(); 8];
    for dx in [2., 4.] {
        let r = q.move_along_surface(
            SurfaceMotionRequest::stop(from, point(dx, 0.), WORK),
            filter(),
            &mut scratch,
            &mut visits,
        );
        let walk = &visits[..r.visited_count];
        assert_eq!(walk.len(), if dx == 2. { 2 } else { 3 });
        let mut route = path(&view, from.point, point(3.5, 2.), 12).corridor;
        let mut small = route.clone();
        assert_eq!(
            small.move_position(r.location, walk, &view, filter()),
            CorridorMoveOutcome::ScratchTooSmall
        );
        assert_eq!(small, route);
        let mut forged = walk.to_vec();
        forged[1].entered_via.as_mut().unwrap().interval = [0., 1.];
        assert_eq!(
            route.move_position(r.location, &forged, &view, filter()),
            CorridorMoveOutcome::Invalidated
        );
        assert_eq!(route, small);
        assert_eq!(
            route.move_position(r.location, walk, &view, filter()),
            CorridorMoveOutcome::Spliced
        );
        assert_eq!(route.revalidate(&view, filter()), CorridorStatus::Valid);
        assert!(route.surfaces().eq(walk.iter().rev().map(|v| v.surface)));
        assert_eq!(route.tile_keys().count(), 2);
        let mut state = route.export_state();
        assert_eq!(state.visits[state.visits.len() - 2].area, other());
        let restored = NavWorld2d::from_logical_state(world.logical_state()).unwrap();
        assert_eq!(
            PathCorridor::rebind(&state, &restored.view(), filter()).unwrap(),
            route
        );
        state.visits[0].product[0] ^= 1;
        assert_eq!(
            PathCorridor::rebind(&state, &view, filter()),
            Err(CorridorStatus::TopologyChanged)
        );
        let mut steps = Vec::with_capacity(12);
        assert_eq!(
            q.pull_funnel(&route, WORK, &mut scratch, &mut steps),
            SearchOutcome::Complete
        );
        assert_eq!(steps.first(), Some(&NavPathStep::Surface(r.location.point)));
        let reverse = q.move_along_surface(
            SurfaceMotionRequest::stop(r.location, point(-dx, 0.), WORK),
            filter(),
            &mut scratch,
            &mut visits,
        );
        assert_eq!(
            route.move_position(
                reverse.location,
                &visits[..reverse.visited_count],
                &view,
                filter()
            ),
            CorridorMoveOutcome::Valid
        );
        assert_eq!(route.len(), 1);
        assert_eq!(route.remaining()[0].entry, from.point.xyz());
        assert_eq!(route.first_surface(), Some(from.key));
        assert_eq!(route.last_surface(), Some(from.key));
        assert_eq!(route.layer(), Some(from.key.sheet));
        assert_eq!(route.remaining_len(), 1);
        assert_eq!(route.local_goal(), route.export_state().goal);
        assert_eq!(
            PathCorridor::rebind(&route.export_state(), &view, filter()).unwrap(),
            route
        );
    }
}

#[cfg(feature = "2d")]
#[test]
fn incident_fan_filters_each_face_and_keeps_disconnected_owners_separate() {
    let _fp = DeterministicFpGuard::enter();
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    let ring = [
        (0., 0.),
        (2., 0.),
        (2., 2.),
        (0., 2.),
        (-2., 2.),
        (-2., 0.),
        (-2., -2.),
        (0., -2.),
        (2., -2.),
    ];
    let fan = NavTile2d::new(
        ring.map(|(x, y)| point(x, y)),
        core::array::from_fn::<_, 8, _>(|i| [0, i as u32 + 1, (i as u32 + 1) % 8 + 1]),
        [NavAreaId::DEFAULT, other()].repeat(4),
        filter().profile,
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap();
    tx.mount_tile(A, fan);
    tx.mount_tile(B, room(0.));
    tx.mount_island(DECK, IslandPose::default());
    tx.mount_tile_on_island(DECK, A, room(0.));
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let mut out = [q
        .nearest_surface(DVec2::ZERO, DVec2::ZERO, filter())
        .unwrap(); 8];
    assert_eq!(
        q.collect_incident_surfaces(DVec2::ZERO, DVec2::ZERO, filter(), &mut out),
        Ok(8)
    );
    assert!(
        out.iter().enumerate().all(|(i, v)| v.key.tile == A
            && v.key.island == IslandId(0)
            && v.key.face.0 == i as u64)
    );
    assert_eq!(
        q.collect_incident_surfaces(DVec2::ZERO, DVec2::ZERO, filter(), &mut out[..7]),
        Err(QueryCapacityError)
    );
    let mut f = filter();
    f.areas = NavAreaMask::single(NavAreaId::DEFAULT);
    assert_eq!(
        q.collect_incident_surfaces(DVec2::ZERO, DVec2::ZERO, f, &mut out[..4]),
        Ok(4)
    );
    assert!(
        out[..4]
            .iter()
            .enumerate()
            .all(|(i, v)| v.key.face.0 == 2 * i as u64)
    );
    assert_eq!(
        q.collect_incident_surfaces(DVec2::X, DVec2::ZERO, filter(), &mut out),
        Ok(2)
    );
    assert_eq!(
        q.collect_incident_surfaces(DVec2::X, DVec2::ZERO, f, &mut out),
        Ok(1)
    );
    let start = location(&view, point(1., 0.5));
    let mut visits = [SurfaceVisit::default(); 8];
    let r = q.move_along_surface(
        SurfaceMotionRequest::stop(start, point(-2., -1.), WORK),
        filter(),
        &mut QueryScratch::default(),
        &mut visits,
    );
    assert_eq!(r.outcome, SurfaceMotionOutcome::Complete);
    assert_eq!(r.location.point, point(-1., -0.5));
    assert_eq!(r.visited_count, 5);
    assert!(visits[1..5].iter().all(|v| v.entered_via.is_some()));
}

#[cfg(feature = "2d")]
#[test]
fn local_queries_stay_inside_ball_and_never_board_links() {
    let _fp = DeterministicFpGuard::enter();
    let mut world = rooms::<DVec2>([0., 1.]);
    let mut tx = world.begin_transaction();
    tx.mount_island(
        DECK,
        IslandPose::new(point(3., 0.), core::f64::consts::FRAC_PI_2).unwrap(),
    );
    tx.mount_tile_on_island(DECK, A, room(0.));
    tx.create_link(
        OffMeshLinkDesc2d::new(
            point::<DVec2>(3.5, 2.),
            LinkAnchor::IslandLocal {
                island: DECK,
                point: point(2., 1.),
            },
        ),
        OffMeshLinkPolicy::Open,
    )
    .unwrap();
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let start = location(&view, point(3.5, 2.));
    let mut scratch = QueryScratch::for_sampling(4);
    assert_eq!(scratch.search.frontier.states.capacity(), 0);
    let mut seen = Vec::new();
    assert_eq!(
        q.visit_reachable_in_radius(start, 1., filter(), WORK, &mut scratch, |k, d| {
            seen.push((k.tile, d));
            ControlFlow::Continue(())
        }),
        LocalQueryOutcome::Complete
    );
    assert_eq!(seen, [(A, 0.), (B, 0.5)]);
    assert_eq!(
        q.visit_reachable_in_radius(start, 9., filter(), WORK, &mut scratch, |_, _| {
            ControlFlow::Break(())
        }),
        LocalQueryOutcome::Stopped
    );
    assert_eq!(
        q.distance_to_wall(start, 1., filter(), WORK, &mut scratch)
            .distance,
        None
    );
    let wall = q.distance_to_wall(start, 4., filter(), WORK, &mut scratch);
    assert_eq!(wall.outcome, LocalQueryOutcome::Complete);
    assert_eq!(wall.distance, Some(2.));
    assert_eq!(wall.normal, Some(-DVec2::Y));
    assert_eq!(wall.point, Some(point(3.5, 0.)));
    let mut batch = [start; 128];
    for pass in 0..2 {
        let prior = batch;
        let sampled =
            q.sample_reachable_in_radius(start, 1., filter(), WORK, &mut scratch, 192, &mut batch);
        assert_eq!(
            sampled,
            ReachableSampleResult {
                outcome: LocalQueryOutcome::Complete,
                count: 128
            }
        );
        if pass == 1 {
            assert_eq!(batch, prior);
        }
        assert!(batch.iter().all(|p| p.key.island == IslandId(0)
            && (p.point - start.point).length() <= 1.
            && q.validate_location(*p, filter()).is_some()));
        assert!(batch.iter().any(|p| p.key.tile == B));
    }
    assert_eq!(
        q.distance_to_wall(start, 4., filter(), QueryBudget(0), &mut scratch)
            .outcome,
        LocalQueryOutcome::BudgetExhausted
    );
    assert_eq!(
        q.distance_to_wall(
            start,
            4.,
            filter(),
            WORK,
            &mut QueryScratch::for_sampling(1)
        )
        .outcome,
        LocalQueryOutcome::ScratchTooSmall
    );
    let mut bounds = Vec::new();
    assert_eq!(
        q.visit_surfaces_in_bounds(point(1.9, 1.9), point(2.1, 2.1), filter(), |key| {
            bounds.push(key);
            ControlFlow::Continue(())
        }),
        ControlFlow::Continue(())
    );
    assert_eq!(bounds.len(), 3);
    assert!(bounds.is_sorted());
    assert_eq!(bounds[2].island, DECK);
    assert_eq!(
        q.visit_surfaces_in_bounds(point(0., 0.), point(8., 4.), filter(), |_| {
            ControlFlow::Break(())
        }),
        ControlFlow::Break(())
    );
}

#[cfg(feature = "2d")]
#[test]
fn live_lookahead_stops_at_action_and_continuous_motion_cannot_skip_it() {
    let _fp = DeterministicFpGuard::enter();
    let mut world = rooms::<DVec2>([0., 1.]);
    let mut tx = world.begin_transaction();
    let id = tx
        .create_link(
            OffMeshLinkDesc2d::new(point::<DVec2>(3., 1.), point::<DVec2>(5., 2.))
                .cost_multiplier(0.01),
            OffMeshLinkPolicy::Open,
        )
        .unwrap();
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let start = location(&view, point(2., 1.));
    let mut route = path(&view, start.point, point(5., 2.), 12);
    assert_eq!(route.corridor.next_link().unwrap().0, id);
    let mut scratch = QueryScratch::with_capacity(64, 12);
    let mut steps = Vec::with_capacity(3);
    let live = location(&view, point(2.5, 1.));
    for n in 0..=4 {
        assert_eq!(
            q.pull_funnel_from(live, &route.corridor, n, WORK, &mut scratch, &mut steps),
            SearchOutcome::Complete
        );
        assert_eq!(steps.len(), n.min(3));
        if n > 0 {
            assert_eq!(steps[0], NavPathStep::Surface(live.point));
        }
        if n > 1 {
            assert_eq!(steps[1..], route.steps[1..steps.len()]);
        }
    }
    assert!(matches!(steps[2],NavPathStep::OffMeshLink{id:i,..} if i==id));
    assert_eq!(
        q.pull_funnel_from(
            live,
            &route.corridor,
            2,
            QueryBudget(0),
            &mut scratch,
            &mut steps
        ),
        SearchOutcome::BudgetExhausted
    );
    assert!(steps.is_empty());
    let mut visits = [SurfaceVisit::default(); 8];
    let r = q.move_along_surface(
        SurfaceMotionRequest::stop(start, point(3., 1.), WORK),
        filter(),
        &mut scratch,
        &mut visits,
    );
    assert_eq!(r.location.point, point(5., 2.));
    assert_eq!(visits[1].entered_via.unwrap().seam, Some((IslandId(0), 19)));
    let state = route.corridor.export_state();
    assert_eq!(
        route
            .corridor
            .move_position(r.location, &visits[..r.visited_count], &view, filter()),
        CorridorMoveOutcome::Blocked
    );
    assert_eq!(route.corridor.export_state(), state);
    assert_eq!(
        PathCorridor::rebind(&state, &view, filter()).unwrap(),
        route.corridor
    );
    let mut tx = world.begin_transaction();
    tx.set_link_policy(id, OffMeshLinkPolicy::Closed);
    world.commit(tx).unwrap();
    assert_eq!(
        PathCorridor::rebind(&state, &world.view(), filter()),
        Err(CorridorStatus::Blocked)
    );
}

// Independently authored graph for the two rooms and optional moving deck.
// Nodes are (face number, world point). Duplicate portal points keep both
// incident face rates. No search transitions or runtime cost helpers are used.
fn exhaustive(
    nodes: &[(usize, DVec3)],
    edges: &[(usize, usize, f64)],
    rates: [f64; 5],
) -> Vec<f64> {
    let mut costs = vec![f64::INFINITY; nodes.len()];
    let mut done = vec![false; nodes.len()];
    costs[0] = 0.;
    while let Some(i) = (0..nodes.len())
        .filter(|&i| !done[i])
        .min_by(|&a, &b| costs[a].total_cmp(&costs[b]))
    {
        done[i] = true;
        let (face, p) = nodes[i];
        for (j, &(other, q)) in nodes.iter().enumerate() {
            let rate = if face == other {
                rates[face]
            } else if let Some(&(_, _, rate)) = edges
                .iter()
                .find(|&&(a, b, _)| (a, b) == (i, j) || (a, b) == (j, i))
            {
                rate
            } else {
                continue;
            };
            costs[j] = costs[j].min(costs[i] + (q - p).length() * rate);
        }
    }
    costs
}
fn compare_multi_goal<V: SurfacePoint>() {
    let _fp = DeterministicFpGuard::enter();
    let mut world = rooms::<V>([0., 1.]);
    let mut scratch = QueryScratch::with_capacity(128, 24);
    let mut out = PathOutput::with_capacity(24);
    let mut tx = world.begin_transaction();
    tx.create_link(
        OffMeshLinkDesc::<V>::new(point::<V>(1., 2.), point::<V>(7., 1.)).cost_multiplier(0.125),
        OffMeshLinkPolicy::Open,
    )
    .unwrap();
    world.commit(tx).unwrap();
    let mut retained = None;
    for stage in 0..4 {
        let offset = if stage == 3 { 16. } else { 12. };
        let mut tx = world.begin_transaction();
        match stage {
            1 => tx.set_face_area(BaseFaceRef::default(), other()),
            2 => {
                tx.mount_island(DECK, IslandPose::new(point(offset, 0.), 0.).unwrap());
                tx.mount_tile_on_island(DECK, A, room(0.));
                tx.create_link(
                    OffMeshLinkDesc::<V>::new(
                        point::<V>(5., 2.),
                        LinkAnchor::IslandLocal {
                            island: DECK,
                            point: point::<V>(3., 1.),
                        },
                    )
                    .cost_multiplier(0.25),
                    OffMeshLinkPolicy::Open,
                )
                .unwrap();
            }
            3 => tx.set_island_pose(DECK, IslandPose::new(point(offset, 0.), 0.).unwrap()),
            _ => {}
        }
        world.commit(tx).unwrap();
        let view = world.view();
        let q = view.query();
        let mut nodes = vec![
            (0, 1., 3.),
            (0, 2., 2.),
            (1, 2., 2.),
            (1, 4., 2.),
            (2, 4., 2.),
            (2, 6., 2.),
            (3, 6., 2.),
            (0, 1., 2.),
            (3, 7., 1.),
        ];
        let mut edges = vec![(1, 2, 0.), (3, 4, 0.), (5, 6, 0.), (7, 8, 0.125)];
        let mut ends = vec![(1, 3., 1.), (2, 5., 3.), (3, 7.5, 1.), (0, 0.5, 0.75)];
        if stage >= 2 {
            nodes.extend([(2, 5., 2.), (4, offset + 3., 1.)]);
            edges.push((9, 10, 0.25));
            ends.push((4, offset + 3., 0.5));
        }
        let base = nodes.len();
        nodes.extend_from_slice(&ends);
        let nodes: Vec<_> = nodes
            .into_iter()
            .map(|(face, x, z)| (face, DVec3::new(x, 0., z)))
            .collect();
        let start = V::from_xyz(nodes[0].1);
        let ends: Vec<_> = ends
            .iter()
            .map(|&(_, x, z)| location(&view, point(x, z)))
            .collect();
        if stage == 3 {
            let route: &PathCorridor = retained.as_ref().unwrap();
            assert_eq!(route.goal(&view), ends.last().copied());
            assert_eq!(
                PathCorridor::rebind(&route.export_state(), &view, filter()),
                Err(CorridorStatus::TopologyChanged)
            );
        }
        for rate in [0.0625, 1., 8.] {
            let f = filter().with_area_cost(other(), rate).unwrap();
            let costs = exhaustive(
                &nodes,
                &edges,
                [1., if stage > 0 { rate } else { 1. }, 1., 1., 1.],
            );
            for mask in 1..(1 << ends.len()) {
                let mut goals = Vec::new();
                let mut expected = None;
                for (i, &goal) in ends.iter().enumerate().rev() {
                    if mask & (1 << i) != 0 {
                        let candidate = (costs[base + i], goals.len());
                        if expected.is_none_or(|prior| candidate < prior) {
                            expected = Some(candidate);
                        }
                        goals.push(goal);
                    }
                }
                let (cost, winner) = expected.unwrap();
                let result = q.find_path_to_any(start, &goals, f, WORK, &mut scratch, &mut out);
                assert_eq!(
                    result.outcome,
                    SearchOutcome::Complete,
                    "stage {stage} mask {mask}"
                );
                assert_eq!(result.selected_goal, Some(winner));
                assert_eq!(result.goal_location, Some(goals[winner]));
                assert!(
                    (cost - out.cost).abs() < 1e-12,
                    "stage {stage} mask {mask} rate {rate} expected {cost} got {}",
                    out.cost
                );
                if stage == 2 && mask == 16 {
                    retained = Some(out.corridor.clone());
                }
            }
        }
        let mut invalid = ends[0];
        invalid.key.incarnation = IslandIncarnation(999);
        let tie = [invalid, ends[2], ends[2]];
        let result = q.find_path_from_to_any(
            location(&view, start),
            &tie,
            filter(),
            WORK,
            &mut scratch,
            &mut out,
        );
        assert_eq!(result.selected_goal, Some(1));
        let failed = q.find_path_to_any(
            start,
            &tie,
            filter(),
            QueryBudget(2),
            &mut scratch,
            &mut out,
        );
        assert_eq!(failed.outcome, SearchOutcome::BudgetExhausted);
        assert_eq!(failed.selected_goal, None);
        assert!(out.corridor.is_empty() && out.steps.is_empty());
        assert_eq!(
            q.find_path_to_any(start, &[invalid], filter(), WORK, &mut scratch, &mut out)
                .outcome,
            SearchOutcome::Unknown
        );
    }
}
#[cfg(feature = "2d")]
#[test]
fn planar_multi_goal_matches_exhaustive_dijkstra() {
    compare_multi_goal::<DVec2>();
}
#[cfg(feature = "3d")]
#[test]
fn spatial_multi_goal_matches_exhaustive_dijkstra() {
    compare_multi_goal::<DVec3>();
}

#[cfg(feature = "3d")]
#[test]
fn elevated_seam_charges_the_step_and_rejects_excess_climb() {
    let _fp = DeterministicFpGuard::enter();
    for rise in [0.25, 1.] {
        let mut world = rooms::<DVec3>([0., 1.]);
        let mut tx = world.begin_transaction();
        tx.mount_tile(
            B,
            NavTile3d::from_triangles(
                [
                    DVec3::new(4., rise, 0.),
                    DVec3::new(8., rise, 0.),
                    DVec3::new(8., rise, 4.),
                    DVec3::new(4., rise, 4.),
                ],
                [[0, 1, 2], [0, 2, 3]],
                filter().profile,
                WallClearanceConvention::SolidBoundary,
            )
            .unwrap(),
        );
        tx.register_seam(SeamBinding {
            tile_a: A,
            tile_b: B,
            edge_a: (0, 1),
            edge_b: (1, 2),
            seam: CanonicalSeam {
                border: 19,
                interval: [0., 1.],
                sheet: SurfaceSheetId(0),
                provenance: SeamProvenance::ExplicitBorderContract(19),
                outgoing: SeamHeightProfile::flat(0.).unwrap(),
                incoming: SeamHeightProfile::flat(rise).unwrap(),
            },
        });
        world.commit(tx).unwrap();
        let view = world.view();
        let q = view.query();
        let start = location(&view, point(3.5, 2.));
        let mut scratch = QueryScratch::for_sampling(4);
        let mut visits = [SurfaceVisit::default(); 2];
        let r = q.move_along_surface(
            SurfaceMotionRequest::stop(start, DVec3::X, WORK),
            filter(),
            &mut scratch,
            &mut visits,
        );
        if rise > filter().profile.max_climb() {
            assert_eq!(r.outcome, SurfaceMotionOutcome::StoppedAtWall);
            assert_eq!(r.wall_normal, Some(DVec3::X));
            assert_eq!(r.location.point, point(4., 2.));
            assert_eq!(r.remaining_distance, 0.5);
        } else {
            assert_eq!(r.outcome, SurfaceMotionOutcome::Complete);
            assert_eq!(r.location.point, DVec3::new(4.25, rise, 2.));
            let mut hits = [q
                .nearest_surface(start.point, DVec3::ZERO, filter())
                .unwrap(); 2];
            assert_eq!(
                q.collect_incident_surfaces(point(4., 2.), DVec3::Y, filter(), &mut hits),
                Ok(1)
            );
            assert_eq!(hits[0].key, start.key);
            for (radius, count) in [(0.51, 1), (0.6, 2)] {
                let mut seen = 0;
                let outcome = q.visit_reachable_in_radius(
                    start,
                    radius,
                    filter(),
                    WORK,
                    &mut scratch,
                    |_, _| {
                        seen += 1;
                        ControlFlow::Continue(())
                    },
                );
                assert_eq!(outcome, LocalQueryOutcome::Complete);
                assert_eq!(seen, count);
            }
        }
    }
}

#[cfg(feature = "2d")]
#[test]
fn bounds_stream_custom_faces_in_order_across_multiple_batches() {
    let _fp = DeterministicFpGuard::enter();
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    for i in 0..70 {
        let x = f64::from(i) * 2.;
        vertices.extend([point::<DVec2>(x, 0.), point(x + 1., 0.), point(x, 1.)]);
        triangles.push([3 * i, 3 * i + 1, 3 * i + 2]);
    }
    let tile = NavTile2d::from_triangles(
        vertices,
        triangles,
        filter().profile,
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap()
    .with_surface_ids(
        Some(vec![SurfaceSheetId(0); 70]),
        Some((0..70).rev().map(LogicalFaceId).collect()),
    )
    .unwrap();
    tx.mount_tile(A, tile);
    world.commit(tx).unwrap();
    let mut ids = Vec::new();
    let flow = world.view().query().visit_surfaces_in_bounds(
        DVec2::ZERO,
        point(140., 1.),
        filter(),
        |k| {
            ids.push(k.face.0);
            ControlFlow::Continue(())
        },
    );
    assert!(flow.is_continue());
    assert!(ids.into_iter().eq(0..70));
}

#[cfg(feature = "3d")]
mod spatial_regressions;

#[cfg(feature = "2d")]
#[test]
fn nearest_across_pages_keeps_distance_cost_and_surface_ties() {
    let _guard = DeterministicFpGuard::enter();
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    for i in 0..80 {
        let x = if i == 0 {
            -5.
        } else if i == 79 {
            1.
        } else {
            i as f64 * 10.
        };
        tx.mount_tile(TileCoord(i, 0), room(x));
    }
    world.commit(tx).unwrap();
    let mut tx = world.begin_transaction();
    tx.set_face_area(
        BaseFaceRef {
            product: TileProductKey {
                coord: TileCoord(79, 0),
                ..Default::default()
            },
            face: 1,
        },
        other(),
    );
    world.commit(tx).unwrap();
    let view = world.view();
    for (cost, expected) in [(1., 0), (0.5, 79)] {
        let hit = view
            .query()
            .nearest_surface(
                DVec2::new(0., 2.),
                DVec2::splat(1000.),
                filter().with_area_cost(other(), cost).unwrap(),
            )
            .unwrap();
        assert_eq!(hit.distance_squared, 1.);
        assert_eq!(hit.key.tile, TileCoord(expected, 0));
    }
}
