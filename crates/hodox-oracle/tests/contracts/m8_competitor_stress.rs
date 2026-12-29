//! Host regressions for streaming, layered geometry, narrow portals and local steering.
use hodox::{
    NavTile, NavView, PathOutput, SurfacePoint, d2::prelude::*, d3::prelude::*,
    identity::SurfaceSheetId, seam::*,
};
use hodox_cook as cook;
use std::sync::Arc;

mod avoidance;
mod large_world;
mod links;
mod routes;
mod sliding;

const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const QUAD: [[u32; 3]; 2] = [[0, 1, 2], [0, 2, 3]];
const SOLID: WallClearanceConvention = WallClearanceConvention::SolidBoundary;
const AREA: NavAreaId = NavAreaId::DEFAULT;
const PROFILE: AgentProfile = AgentProfile::humanoid_default();
const FILTER: NavQueryFilter = NavQueryFilter::all(PROFILE);
const WORK: QueryBudget = QueryBudget(10000);

fn tile<V: SurfacePoint>(
    vertices: impl Into<Vec<V>>,
    faces: impl Into<Vec<[u32; 3]>>,
) -> Arc<NavTile<V>> {
    let faces = faces.into();
    let areas = vec![AREA; faces.len()];
    Arc::new(NavTile::new(vertices, faces, areas, PROFILE, SOLID).unwrap())
}
fn square(x: f64) -> [DVec2; 4] {
    [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y].map(|v| v + DVec2::X * x)
}
fn floors(x: f64, heights: &[f64]) -> Arc<NavTile3d> {
    let mut points = Vec::new();
    let mut faces = Vec::new();
    for &y in heights {
        let base = points.len() as u32;
        points.extend(square(x).map(|v| DVec3::new(v.x, y, v.y)));
        faces.extend(QUAD.map(|t| t.map(|i| i + base)));
    }
    tile(points, faces)
}
fn seam(step: f64, interval: [f64; 2]) -> SeamBinding {
    let flat = |y| SeamHeightProfile::new(vec![(0., y), (1., y)]).unwrap();
    SeamBinding {
        tile_a: A,
        tile_b: B,
        edge_a: (0, 1),
        edge_b: (1, 2),
        seam: CanonicalSeam {
            border: 73,
            interval,
            sheet: SurfaceSheetId(0),
            provenance: SeamProvenance::ExplicitBorderContract(793),
            outgoing: flat(0.),
            incoming: flat(step),
        },
    }
}
fn path<V: SurfacePoint>(view: &NavView<V>, a: V, b: V) -> (SearchOutcome, PathOutput<V>) {
    let mut out = PathOutput::with_capacity(128);
    let result = view.query().find_path(
        a,
        b,
        FILTER,
        WORK,
        &mut QueryScratch::with_capacity(256, 128),
        &mut out,
    );
    (result, out)
}

#[test]
fn recast_793_one_climb_across_stacked_tile_edges() {
    let _guard = DeterministicFpGuard::enter();
    for (factor, open) in [(1.5, false), (0.9, true)] {
        let step = PROFILE.max_climb() * factor;
        let mut w = NavWorld3d::new();
        let mut tx = w.begin_transaction();
        tx.mount_tile(A, floors(0., &[0., 3.]));
        tx.mount_tile(B, floors(1., &[step, 3.]));
        tx.register_seam(seam(step, [0., 1.]));
        w.commit(tx).unwrap();
        let v = w.view();
        let a = DVec3::new(0.5, 0., 0.5);
        let b = DVec3::new(1.5, step, 0.5);
        for (start, end) in [(a, b), (b, a)] {
            assert_eq!(
                path(&v, start, end).0,
                if open {
                    SearchOutcome::Complete
                } else {
                    SearchOutcome::Unreachable
                }
            );
            let ray = v.query().nav_raycast(start, end, FILTER);
            assert_eq!(
                ray.outcome,
                if open {
                    NavRaycastOutcome::Clear
                } else {
                    NavRaycastOutcome::Hit
                }
            );
            assert_eq!(ray.t, if open { 1. } else { 0.5 });
        }
        // Exact geometric contact on the upper floors has no source connectivity.
        assert_eq!(
            path(&v, DVec3::new(0.5, 3., 0.5), DVec3::new(1.5, 3., 0.5)).0,
            SearchOutcome::Unreachable
        );
    }
}

#[test]
fn recast_416_polyanya_66_three_floors_at_vertices_and_seams() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld3d::new();
    let mut tx = w.begin_transaction();
    for (key, x) in [(A, 0.), (B, 1.)] {
        let tile = floors(x, &[0., 2., 4.]);
        assert_eq!(
            tile.bounds(),
            (DVec3::new(x, 0., 0.), DVec3::new(x + 1., 4., 1.))
        );
        tx.mount_tile(key, tile);
    }
    w.commit(tx).unwrap();
    let view = w.view();
    for (i, y) in [0., 2., 4.].into_iter().enumerate() {
        for (x, z) in [(1., 0.), (1. - 1e-7, 1.), (1. + 1e-7, 0.5), (1., 1.)] {
            for dy in [-0.999, 0., 0.999] {
                let hit = view
                    .query()
                    .nearest_surface(DVec3::new(x, y + dy, z), DVec3::splat(5.), FILTER)
                    .unwrap();
                assert_eq!(hit.point, DVec3::new(x, y, z));
                assert_eq!(hit.key.sheet, SurfaceSheetId(i as u32));
                assert_eq!(hit.key.tile, if x <= 1. { A } else { B });
            }
        }
    }
}

#[test]
fn recast_73_continuous_motion_across_partial_and_carved_portals() {
    let _guard = DeterministicFpGuard::enter();
    for carve in [false, true] {
        let mut w = NavWorld2d::new();
        let mut tx = w.begin_transaction();
        tx.mount_tile(A, tile(square(0.), QUAD));
        tx.mount_tile(B, tile(square(1.), QUAD));
        tx.register_seam(seam(0., if carve { [0., 1.] } else { [0.25, 0.75] }));
        w.commit(tx).unwrap();
        if carve {
            let mut edit = w.begin_transaction_at(1);
            // Exact dyadic cuts keep this a test of the published portal.
            let mut obstacle =
                DynamicObstacle2d::aabb(DVec2::new(0.9375, 0.4375), DVec2::new(1.0625, 0.5625));
            obstacle.padding = 0.375 - PROFILE.radius();
            edit.upsert_obstacle(ObstacleId(1), obstacle);
            w.commit(edit).unwrap();
            let report = w
                .step_tier1_carving_at(1, 2, CarveBudget::default())
                .unwrap();
            assert_eq!(report.publications.len(), 1);
        }
        let view = w.view();
        let intervals = view.seam_intervals(73).unwrap();
        assert_eq!(intervals.len(), if carve { 2 } else { 1 });
        for &[lo, hi] in intervals {
            let y = if lo == 0. { hi - 1e-7 } else { lo + 1e-7 };
            let p = |x| DVec2::new(x, y);
            let (status, mut route) = path(&view, p(0.25), p(1.75));
            assert_eq!(status, SearchOutcome::Complete);
            let mut n = route.corridor.len();
            assert!(n > 1);
            for i in 0..12 {
                let x = 0.25 + f64::from(i) / 8.;
                let ray = view.query().nav_raycast(p(x), p(x + 0.125), FILTER);
                assert_eq!(
                    (ray.outcome, ray.t, ray.position),
                    (NavRaycastOutcome::Clear, 1., p(x + 0.125))
                );
                let key = ray.last.unwrap();
                assert!(route.corridor.advance(key));
                assert_eq!(route.corridor.current_surface(), Some(key));
                assert!(route.corridor.len() <= n);
                n = route.corridor.len();
            }
            assert_eq!(n, 1);
        }
    }
}

fn banks() -> cook::CookedBundle<2> {
    cook::RawMesh {
        vertices: [0., 5.]
            .into_iter()
            .flat_map(square)
            .map(|p| p.to_array())
            .collect(),
        triangles: QUAD
            .into_iter()
            .chain(QUAD.map(|t| t.map(|i| i + 4)))
            .collect(),
        areas: vec![AREA; 4],
        area_costs: [1.; 64],
        profile: PROFILE,
        wall_clearance: SOLID,
    }
    .compile(cook::TileGridSpec {
        origin: [0.; 2],
        tile_size: 1.,
    })
    .unwrap()
}
fn roundtrip(w: &NavWorld2d, bundle: &cook::CookedBundle<2>) -> NavWorld2d {
    let bytes = cook::export_checkpoint_2d(w, bundle)
        .unwrap()
        .encode()
        .unwrap();
    assert_eq!(&bytes[..8], b"HODXCP\x02\0");
    let decoded = cook::PortableCheckpoint::decode(&bytes).unwrap();
    let restored = cook::restore_checkpoint_2d(&decoded, bundle).unwrap();
    assert_eq!(w.digest(), restored.digest());
    restored
}

#[test]
fn recast_477_235_116_landmass_192_streamed_link_rebinds_in_both_modes() {
    let _guard = DeterministicFpGuard::enter();
    let bundle = banks();
    let products = cook::mount_bundle_2d(&bundle)
        .unwrap()
        .logical_state()
        .tiles;
    let far = TileCoord(5, 0);
    let product = |key| products[&(IslandId(0), key)].package.base.clone();
    let a = DVec2::splat(0.5);
    let b = a + DVec2::X * 5.;
    for both in [false, true] {
        let mut w = NavWorld2d::new();
        let id = w.allocate_link_id().unwrap();
        let desc = OffMeshLinkDesc2d::new(a, b)
            .bidirectional(both)
            .cost_multiplier(0.8)
            .area(AREA)
            .tag(477)
            .traversal(OffMeshKind(192))
            .max_snap_distance(0.1);
        let mut tx = w.begin_transaction();
        tx.mount_tile(A, product(A));
        tx.upsert_link(id, desc, OffMeshLinkPolicy::Open);
        w.commit(tx).unwrap();
        assert!(
            w.logical_state().links[&id].binding.as_ref().unwrap().state
                != hodox::LinkBindingState::Active
        );
        assert!(w.view().link(id).is_none());
        assert!(w.view().regional_graph().portals().is_empty());
        w = roundtrip(&w, &bundle);
        let snapshot = w.capture();
        let mut repeat = w.begin_transaction();
        repeat.upsert_link(id, desc, OffMeshLinkPolicy::Open);
        assert!(w.commit(repeat).unwrap().changes.links.is_empty());
        assert!(Arc::ptr_eq(&snapshot, &w.capture()));
        let mut tx = w.begin_transaction();
        tx.mount_tile(far, product(far));
        let NavPublication {
            changes: change,
            delta,
        } = w.commit(tx).unwrap();
        assert_eq!(change.links, [id]);
        assert_eq!(delta.portals.len(), 4 * (1 + usize::from(both)));
        for view in [w.view(), roundtrip(&w, &bundle).view()] {
            assert_eq!(view.link(id).unwrap().desc, desc);
            for (start, end, allowed) in [(a, b, true), (b, a, both)] {
                let (status, mut out) = path(&view, start, end);
                if !allowed {
                    assert_eq!(status, SearchOutcome::Unreachable);
                    assert!(out.corridor.is_empty());
                    continue;
                }
                assert_eq!(status, SearchOutcome::Complete);
                assert_eq!(out.cost, 4.);
                assert_eq!(
                    out.corridor.next_link(),
                    Some((id, OffMeshLinkPolicy::Open))
                );
                assert!(out.corridor.complete_next_link(id));
                assert_eq!(out.corridor.next_link(), None);
            }
        }
    }
}

#[test]
fn vleue_69_godot_124766_point_and_back_to_back_edits_keep_every_dirty_mark() {
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, tile(square(0.).map(|v| v * 8.), QUAD));
    w.commit(tx).unwrap();
    let id = ObstacleId(69);
    let mut prior = None;
    for tick in 0..10 {
        let _guard = DeterministicFpGuard::enter();
        let center = DVec2::new(if tick % 2 == 0 { 2. } else { 6. }, 4.);
        for r in [0., 0.75, 0.125] {
            let size = DVec2::splat(r);
            let obstacle = DynamicObstacle2d::aabb(center - size, center + size);
            let mut edit = w.begin_transaction_at(tick);
            edit.upsert_obstacle(id, obstacle.clone());
            w.commit(edit).unwrap();
            let work = w.next_dirty_tile().unwrap();
            assert_ne!(prior, Some(work.group));
            prior = Some(work.group);
            assert_eq!(work.first_enqueued_tick, tick);
            assert_eq!(work.obstacles[&id], obstacle);
            assert!(!w.view().masked_faces(A).is_empty());
        }
        let report = w
            .step_tier1_carving_at(tick, 1, CarveBudget::default())
            .unwrap();
        assert_eq!(report.publications.len(), 1);
        assert!(w.next_dirty_tile().is_none());
        let v = w.view();
        let free = |p| v.query().nearest_surface(p, DVec2::ZERO, FILTER).is_some();
        assert!(!free(center));
        assert!(free(DVec2::new(8. - center.x, 4.)));
    }
}

#[test]
fn landmass_polyanya_spade_vertex_fan_and_slim_triangle_match_dijkstra() {
    use hodox_oracle::dijkstra_ref::{ReferenceEdge, ReferenceState::*, solve_dijkstra};
    use std::collections::BTreeMap;
    let _guard = DeterministicFpGuard::enter();
    // The missing fourth quadrant is solid. Every portal in the 270 degree
    // fan shares the same apex, with a narrow wedge next to the negative X axis.
    let rim = [
        DVec2::X,
        DVec2::ONE,
        DVec2::Y,
        DVec2::new(-1., 1.),
        DVec2::new(-1., 1e-7),
        -DVec2::X,
        -DVec2::ONE,
        -DVec2::Y,
    ];
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    let vertices = [DVec2::ZERO].into_iter().chain(rim).collect::<Vec<_>>();
    tx.mount_tile(
        A,
        tile(vertices, (1..8).map(|i| [0, i, i + 1]).collect::<Vec<_>>()),
    );
    world.commit(tx).unwrap();
    let view = world.view();
    for (start, goal) in [
        (rim[0], rim[7]),
        (DVec2::ZERO, rim[7]),
        (rim[7], DVec2::ZERO),
    ] {
        // Enumerate the two directed arrivals per shared spoke independently
        // of runtime half-edges. The origin belongs to face zero by key order.
        let (first, last) = if start == rim[7] { (6, 0) } else { (0, 6) };
        let mut arrivals = vec![(Start, first, start)];
        let mut edges = Vec::new();
        for (i, &v) in rim.iter().enumerate().take(7).skip(1) {
            for (from, to) in [(i - 1, i), (i, i - 1)] {
                let key = Portal {
                    surface: to as u64,
                    direction: u8::from(to > from),
                    interval: 0,
                };
                arrivals.push((key, to, v * 0.5));
                edges.push((from, key, v * 0.5));
            }
        }
        edges.push((last, Goal, goal));
        let mut graph = BTreeMap::new();
        for (state, face, p) in arrivals {
            let next = edges
                .iter()
                .filter(|e| e.0 == face)
                .map(|&(_, to, q)| ReferenceEdge {
                    to,
                    cost: (p - q).length(),
                })
                .collect();
            graph.insert(state, next);
        }
        let expected = solve_dijkstra(&graph, Start).unwrap();
        let (status, out) = path(&view, start, goal);
        assert_eq!(status, SearchOutcome::Complete);
        assert_eq!(out.cost, expected.cost);
        assert!(out.steps.contains(&NavPathStep::Surface(DVec2::ZERO)));
    }
    for (dy, expected) in [
        (1e-7, NavRaycastOutcome::Clear),
        (0., NavRaycastOutcome::Clear),
        (-1e-7, NavRaycastOutcome::Hit),
    ] {
        let p = |x| DVec2::new(x, x + dy);
        let ray = view.query().nav_raycast(p(0.75), p(-0.75), FILTER);
        assert_eq!(ray.outcome, expected);
        assert!(ray.t > 0. && ray.position.is_finite());
    }
}

#[test]
fn host_defaults_masks_and_empty_corridor_are_consistent() {
    const DEFAULT_ONLY: NavAreaMask = NavAreaMask::EMPTY.union(NavAreaMask::single(AREA));
    let last = NavAreaId::new(63).unwrap();
    let selected = DEFAULT_ONLY.union(NavAreaMask::single(last));
    assert_eq!(selected.0, 1 | (1 << 63));
    assert_eq!(selected.without(last), DEFAULT_ONLY);
    assert!(!NavAreaMask::ALL.without(AREA).contains(AREA));
    assert_eq!(FILTER, NavQueryFilter::new(PROFILE, NavAreaMask::ALL));
    assert_eq!(
        AgentProfile::new(0.35, 1.8, 0.45, core::f64::consts::FRAC_PI_4),
        Some(PROFILE)
    );
    let empty = PathCorridor::default();
    assert!(empty.is_empty());
    assert_eq!(
        (empty.len(), empty.current_surface(), empty.next_link()),
        (0, None, None)
    );
    let link = OffMeshLinkDesc2d::new(DVec2::ZERO, DVec2::X);
    assert!(link.bidirectional);
    assert_eq!(
        (
            link.cost_multiplier,
            link.area,
            link.tag,
            link.traversal,
            link.max_snap_distance
        ),
        (1., AREA, 0, OffMeshKind(0), 0.25)
    );
    let a = hodox_avoid::AvoidAgentInput::new(
        hodox_avoid::AvoidAgentId(1),
        hodox::verim::Vec2::X,
        0.35,
        1.,
        1.,
    );
    assert_eq!(a.agent.height_span, [0., 1.8]);
    assert_eq!(
        [a.agent.velocity, a.preferred_velocity],
        [hodox::verim::Vec2::ZERO; 2]
    );
}
