use WallClearanceConvention::*;
use hodox::{NavRaycastOutcome::*, filter::*, identity::*, seam::*, *};
use std::sync::Arc;
use verim::{DVec2 as P, DVec3 as Q};

const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const TRIS: [[u32; 3]; 2] = [[0, 1, 2], [0, 2, 3]];
fn profile() -> AgentProfile {
    AgentProfile::new(0.1, 1.8, 0.5, 0.8).unwrap()
}
fn filter() -> NavQueryFilter {
    NavQueryFilter::new(profile(), NavAreaMask::ALL)
}
fn area(i: u8) -> NavAreaId {
    NavAreaId::new(i).unwrap()
}
fn square(x: f64) -> [P; 4] {
    [
        P::new(x, 0.),
        P::new(x + 1., 0.),
        P::new(x + 1., 1.),
        P::new(x, 1.),
    ]
}
fn tile(x: f64) -> Arc<NavTile2d> {
    Arc::new(NavTile2d::new(square(x), TRIS, [area(0); 2], profile(), ErodedAgentCenter).unwrap())
}
fn floor(x: f64, y: f64) -> [Q; 4] {
    square(x).map(|p| Q::new(p.x, y, p.y))
}
fn binding(provenance: SeamProvenance) -> SeamBinding {
    let flat = SeamHeightProfile::new(vec![(0., 0.), (1., 0.)]).unwrap();
    SeamBinding {
        tile_a: A,
        tile_b: B,
        edge_a: (0, 1),
        edge_b: (1, 2),
        seam: CanonicalSeam {
            border: 44,
            sheet: SurfaceSheetId(0),
            interval: [0., 1.],
            provenance,
            outgoing: flat.clone(),
            incoming: flat,
        },
    }
}
fn pair(b: SeamBinding) -> NavWorld2d {
    let mut world = NavWorld2d::default();
    let mut tx = world.begin_transaction();
    tx.mount_tile(B, tile(1.));
    tx.register_seam(b);
    tx.mount_tile(A, tile(0.));
    let changes = world.commit(tx).unwrap().changes;
    assert_eq!(changes.topology, TopologyRevision(1));
    assert_eq!(changes.static_tiles().collect::<Vec<_>>(), [A, B]);
    world
}

#[test]
fn validates_binary64_winding_indices_manifold_and_costs() {
    use SurfaceError::*;
    let thin = [P::ZERO, P::new(1e-20, 0.), P::ONE];
    let make = |v| NavTile2d::new(v, [[0, 2, 1]], [area(0)], profile(), SolidBoundary);
    let a = make(thin).unwrap();
    assert_eq!(a.triangles(), [[0, 1, 2]]);
    assert_eq!(a.triangle_areas(), [5e-21]);
    let b = NavTile3d::new(
        thin.map(|p| Q::new(p.x, p.y, p.y)),
        [[0, 2, 1]],
        [area(0)],
        profile(),
        SolidBoundary,
    )
    .unwrap();
    assert_eq!(b.triangles(), a.triangles());
    assert_eq!(b.triangle_areas(), a.triangle_areas());
    assert_eq!(b.height_at(0, 0.5, 0.5), Some(0.5));
    assert_eq!(make([P::ZERO; 3]), Err(InvalidTriangle(0)));
    assert_eq!(make([P::new(f64::NAN, 0.); 3]), Err(InvalidVertex(0)));
    let faces = [[0, 1, 2], [1, 0, 3], [0, 1, 4]];
    let v = [P::ZERO, P::X, P::Y, -P::Y, P::ONE];
    assert_eq!(
        NavTile2d::new(v, faces, [area(0); 3], profile(), SolidBoundary),
        Err(NonManifoldEdge([0, 1]))
    );
    assert_eq!(
        NavTile3d::new(
            v.map(|p| Q::new(p.x, 0., p.y)),
            faces,
            [area(0); 3],
            profile(),
            SolidBoundary
        ),
        Err(NonManifoldEdge([0, 1]))
    );
    assert_eq!(
        NavTile3d::new(
            floor(0., 0.),
            [[0, 1, 4]],
            [area(0)],
            profile(),
            SolidBoundary
        ),
        Err(InvalidTriangle(0))
    );
    assert_eq!(
        NavTile2d::new(thin, [[0, 1, 2]], [], profile(), SolidBoundary),
        Err(InvalidAreaCount)
    );
    let mut f = filter();
    for invalid in [0., -1., f64::INFINITY, f64::NAN] {
        let mut costs = [1.; AREA_COUNT];
        costs[63] = invalid;
        assert!(!f.set_area_cost(area(63), invalid));
        assert_eq!(
            NavTile3d::new_with_costs(
                floor(0., 0.),
                TRIS,
                [area(0); 2],
                costs,
                profile(),
                SolidBoundary
            ),
            Err(InvalidAreaCost(area(63)))
        );
    }
    assert_eq!(f.min_area_cost(&[2.; AREA_COUNT]), Some(2.));
    assert!(f.set_area_cost(area(63), 0.5));
    assert_eq!(f.min_area_cost(&[2.; AREA_COUNT]), Some(0.5));
    f.areas = NavAreaMask(0);
    assert_eq!(f.min_area_cost(&[2.; AREA_COUNT]), None);
}

#[test]
fn incident_edge_and_vertex_use_admission_then_cost_then_key() {
    let mut costs = [1.; AREA_COUNT];
    costs[0] = 3.;
    let product = NavTile2d::new_with_costs(
        square(0.),
        TRIS,
        [area(0), area(1)],
        costs,
        profile(),
        SolidBoundary,
    )
    .unwrap();
    assert_eq!(product.opposite()[0][2], Some(3));
    assert_eq!(product.opposite()[1][0], Some(2));
    assert_eq!(product.sheets(), [SurfaceSheetId(0); 2]);
    let mut world = NavWorld2d::default();
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, Arc::new(product));
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let only = NavQueryFilter::new(profile(), NavAreaMask(2));
    for p in [P::splat(0.5), P::ZERO, P::ONE] {
        for (f, face) in [
            (filter(), 1),
            (only, 1),
            (filter().with_area_cost(area(0), 1.).unwrap(), 0),
            (filter().with_area_cost(area(0), 0.5).unwrap(), 0),
        ] {
            let hit = q.nearest_surface(p, P::ZERO, f).unwrap();
            assert_eq!(
                (hit.point, hit.distance_squared, hit.key.face),
                (p, 0., LogicalFaceId(face))
            );
            assert_eq!(crate::resolved_rank(&view, hit.key), Some((0, face as u32)));
        }
    }
    let hit = q.nav_raycast(P::new(0.25, 0.75), P::new(0.75, 0.25), only);
    assert_eq!((hit.outcome, hit.t), (Hit, 0.5));
    let mut walls = [NavWallSegment2d::default(); 3];
    assert_eq!(
        q.collect_wall_segments(P::ZERO, P::ONE, only, &mut walls),
        Ok(3)
    );
    assert_eq!(
        q.collect_wall_segments(P::new(0.1, 0.7), P::new(0.2, 0.8), only, &mut walls),
        Ok(0)
    );
}

#[test]
fn directed_seams_require_provenance() {
    use SeamProvenance::*;
    for (b, allowed) in [
        (binding(None), false),
        (binding(SharedSourceEdge(2)), true),
        (binding(ContinuousSourceFace(4)), true),
    ] {
        let world = pair(b);
        let view = world.view();
        let q = view.query();
        assert_eq!(view.seams().len(), 1);
        let (a, b) = (P::new(0.25, 0.5), P::new(1.75, 0.5));
        for (from, to) in [(a, b), (b, a)] {
            let hit = q.nav_raycast(from, to, filter());
            if allowed {
                assert_eq!((hit.outcome, hit.position, hit.t), (Clear, to, 1.));
            } else {
                assert_eq!((hit.outcome, hit.t), (Hit, 0.5));
                // The higher-key side must remain distinguishable on re-entry.
                let x = if from == a { 1. } else { 1_f64.next_up() };
                assert_eq!(hit.position.x, x);
                assert!((hit.position.y - 0.5).abs() <= f64::EPSILON);
                assert_eq!(q.nav_raycast(hit.position, from, filter()).outcome, Clear);
            }
        }
        let mut walls = [NavWallSegment2d::default(); 8];
        let n = q
            .collect_wall_segments(P::ZERO, P::new(2., 1.), filter(), &mut walls)
            .unwrap();
        assert_eq!(n, if allowed { 6 } else { 8 });
        assert!(walls[..n].iter().all(|w| w.clearance == ErodedAgentCenter));
        assert!(
            walls[..n]
                .windows(2)
                .all(|p| (p[0].key, p[0].edge) < (p[1].key, p[1].edge))
        );
        for (i, w) in walls[..n].iter().enumerate() {
            assert!(walls[..i].iter().all(|v| w.wall_id != v.wall_id));
            if allowed {
                assert!(!w.ends.iter().all(|p| p.x == 1.));
            }
        }
    }
}

#[test]
fn partial_interval_keeps_the_complement_as_directed_walls() {
    let mut b = binding(SeamProvenance::SharedSourceEdge(1));
    b.seam.interval = [0.125, 0.5];
    let world = pair(b);
    let view = world.view();
    let q = view.query();
    for (y, outcome) in [(0.0625, Hit), (0.25, Clear), (0.75, Hit)] {
        for (x, z) in [(0.5, 1.5), (1.5, 0.5)] {
            assert_eq!(
                q.nav_raycast(P::new(x, y), P::new(z, y), filter()).outcome,
                outcome
            );
        }
    }
    let mut out = [NavWallSegment2d::default(); 4];
    assert_eq!(
        q.collect_wall_segments(P::new(1., 0.01), P::new(1., 0.99), filter(), &mut out),
        Ok(4)
    );
    assert_eq!(
        out.map(|w| w.ends.map(|p| p.y)),
        [[0., 0.125], [0.5, 1.], [1., 0.5], [0.125, 0.]]
    );
}

fn stacked() -> NavWorld3d {
    let vertices: Vec<_> = floor(0., 0.).into_iter().chain(floor(0., 3.)).collect();
    let product = NavTile3d::new(
        vertices,
        [TRIS[0], TRIS[1], [4, 5, 6], [4, 6, 7]],
        [area(0); 4],
        profile(),
        SolidBoundary,
    )
    .unwrap();
    let mut world = NavWorld3d::default();
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, Arc::new(product));
    world.commit(tx).unwrap();
    world
}

#[test]
fn stacked_projections_and_walks_keep_the_selected_sheet() {
    let world = stacked();
    let view = world.view();
    let q = view.query();
    for (y, sheet) in [(0.1, 0), (2.8, 1)] {
        let p = Q::new(0.5, y, 0.5);
        let hit = q.nearest_surface(p, Q::splat(4.), filter()).unwrap();
        assert_eq!(hit.key.sheet, SurfaceSheetId(sheet));
        assert_eq!(hit.point.y, 3. * f64::from(sheet));
        assert!(q.nearest_surface(p, Q::splat(0.01), filter()).is_none());
    }
    let from = Q::new(0.25, 0., 0.75);
    let hit = q.nav_raycast(from, Q::new(0.75, 3., 0.25), filter());
    assert_eq!(
        (hit.outcome, hit.position, hit.last.unwrap().sheet),
        (Clear, Q::new(0.75, 0., 0.25), SurfaceSheetId(0))
    );
    assert_eq!(
        q.nav_raycast(Q::new(0.5, 1.5, 0.5), from, filter()).outcome,
        NoSurface
    );
    let mut out = [NavWallSegment3d::default(); 4];
    assert_eq!(
        q.collect_wall_segments(Q::ZERO, Q::ONE, filter(), &mut out),
        Ok(4)
    );
    assert!(
        out.iter()
            .all(|w| w.height_span == [0., 0.] && w.clearance == SolidBoundary)
    );
}

fn desc() -> OffMeshLinkDesc2d {
    OffMeshLinkDesc2d {
        start: P::new(-0.125, 0.5).into(),
        end: P::new(1.75, 0.5).into(),
        bidirectional: true,
        cost_multiplier: 1.25,
        area: area(3),
        tag: 77,
        traversal: OffMeshKind(2),
        max_snap_distance: 0.125,
    }
}
#[test]
fn typed_links_snap_atomically_and_rays_ignore_them_across_rollback() {
    let mut world = pair(binding(SeamProvenance::None));
    let id = world.allocate_link_id().unwrap();
    let initial = world.capture_with_digest().1;
    let mut tx = world.begin_transaction();
    let mut bad = desc();
    bad.max_snap_distance = 0.1;
    tx.upsert_link(id, bad, OffMeshLinkPolicy::Open);
    tx.remove_seam(44);
    assert_eq!(world.commit(tx), Err(TransactionError::InvalidLink));
    assert_eq!(world.capture_with_digest().1, initial);
    let mut tx = world.begin_transaction();
    tx.upsert_link(id, desc(), OffMeshLinkPolicy::Open);
    let change = world.commit(tx).unwrap().changes;
    assert_eq!(change.links, [id]);
    assert_eq!(change.topology, TopologyRevision(2));
    let view = world.view();
    assert_eq!(view.find_link(true, 77, area(3)), Some(id));
    assert_eq!(view.find_link(false, 77, area(3)), None);
    let link = view.link(id).unwrap();
    assert_eq!(link.points[0], P::new(0., 0.5));
    assert_eq!(
        link.incident_faces.each_ref().map(|faces| faces[0].tile),
        [A, B]
    );
    let hit = view
        .query()
        .nav_raycast(link.points[0], link.points[1], filter());
    assert_eq!(
        (hit.outcome, hit.position, hit.normal),
        (Hit, P::new(1., 0.5), P::X)
    );
    let (snapshot, digest) = world.capture_with_digest();
    let mut tx = world.begin_transaction();
    tx.unmount_tile(B);
    let changes = world.commit(tx).unwrap().changes;
    assert_eq!(changes.static_tiles().collect::<Vec<_>>(), [A, B]);
    assert_eq!(changes.links, [id]);
    assert!(world.view().seams().is_empty());
    assert!(world.view().link(id).is_none());
    assert!(view.link(id).is_some());
    assert_ne!(world.capture_with_digest().1, digest);
    world.restore(&snapshot);
    assert_eq!(world.capture_with_digest().1, digest);
    assert_eq!(world.view().link(id), Some(link));
    assert_eq!(world.view().seams(), view.seams());
    let mut tx = world.begin_transaction();
    tx.remove_link(id);
    tx.remove_seam(44);
    assert_eq!(world.commit(tx).unwrap().changes.links, [id]);
    assert_eq!(world.view().policy(id), None);
}

#[test]
fn queries_and_capacity_failures_allocate_nothing() {
    let w = pair(binding(SeamProvenance::ContinuousSourceFace(5)));
    let v = w.view();
    let q = v.query();
    let w3 = stacked();
    let v3 = w3.view();
    let q3 = v3.query();
    let mut out = [NavWallSegment2d::default(); 6];
    let mut out3 = [NavWallSegment3d::default(); 4];
    let counts = allocation_counter::measure(|| {
        let p = P::new(0.25, 0.5);
        let end = P::new(2.25, 0.5);
        assert!(q.nearest_surface(p, P::ONE, filter()).is_some());
        let hit = q.nav_raycast(p, end, filter());
        assert_eq!(
            (hit.outcome, hit.position, hit.normal, hit.t),
            (Hit, P::new(2., 0.5), P::X, 0.875)
        );
        assert_eq!(
            q.collect_wall_segments(P::ZERO, P::splat(2.), filter(), &mut out),
            Ok(6)
        );
        assert_eq!(
            q.collect_wall_segments(P::ZERO, P::splat(2.), filter(), &mut out[..5]),
            Err(QueryCapacityError)
        );
        assert!(
            q3.nearest_surface(Q::new(0.25, 0.1, 0.25), Q::ONE, filter())
                .is_some()
        );
        assert_eq!(q3.nav_raycast(Q::ZERO, Q::ONE, filter()).outcome, Clear);
        assert_eq!(
            q3.collect_wall_segments(Q::ZERO, Q::ONE, filter(), &mut out3),
            Ok(4)
        );
        assert_eq!(
            q3.collect_wall_segments(Q::ZERO, Q::ONE, filter(), &mut []),
            Err(QueryCapacityError)
        );
    });
    assert_eq!(counts.count_total, 0);
}

#[test]
fn nearly_collinear_coordinates_preserve_exact_edge_signs() {
    // n*n - (n-1)*(n+1) = 1, even when both products round to the same f64.
    let n = 134217728.;
    let b = P::new(n, n - 1.);
    let c = P::new(n + 1., n);
    let t = NavTile2d::new(
        [P::ZERO, b, c],
        [[0, 2, 1]],
        [area(0)],
        profile(),
        SolidBoundary,
    )
    .unwrap();
    assert_eq!(t.triangle_areas(), [0.5]);
    assert_eq!(t.triangles(), [[0, 1, 2]]);
    let mut world = NavWorld2d::default();
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, Arc::new(t));
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let hit = q.nav_raycast(b * 0.5, b * 0.5 + P::X, filter());
    assert_eq!((hit.outcome, hit.t), (Hit, 0.));
}

#[test]
fn spatial_steps_respect_both_geometry_and_the_canonical_profile() {
    for (height, expected) in [(0.25, Clear), (2., Hit)] {
        let mut world = NavWorld3d::default();
        let mut tx = world.begin_transaction();
        for (coord, h) in [(A, 0.), (B, height)] {
            let t = NavTile3d::new(
                floor(coord.0.into(), h),
                TRIS,
                [area(0); 2],
                profile(),
                SolidBoundary,
            )
            .unwrap();
            tx.mount_tile(coord, Arc::new(t));
        }
        let mut b = binding(SeamProvenance::SharedSourceEdge(10));
        b.seam.incoming = SeamHeightProfile::new(vec![(0., 0.25), (1., 0.25)]).unwrap();
        tx.register_seam(b.clone());
        world.commit(tx).unwrap();
        let view = world.view();
        let q = view.query();
        let a = Q::new(0.25, 0., 0.5);
        let z = Q::new(1.75, height, 0.5);
        for (from, to) in [(a, z), (z, a)] {
            let hit = q.nav_raycast(from, to, filter());
            assert_eq!(hit.outcome, expected);
            assert_eq!(
                hit.position.y,
                if expected == Clear { to.y } else { from.y }
            );
        }
        let mut tx = world.begin_transaction();
        tx.register_seam(b);
        assert_eq!(
            world.commit(tx),
            Err(TransactionError::Surface(SurfaceError::DuplicateSeam))
        );
    }
}

mod audit;
mod replay;

#[test]
fn explicit_locations_resolve_full_width_ids_and_enforce_admission() {
    let _guard = verim::fp_guard::DeterministicFpGuard::enter();
    let tile = Arc::new(
        NavTile3d::from_triangles(floor(0., 0.), TRIS, profile(), SolidBoundary)
            .unwrap()
            .with_surface_ids(
                Some(vec![SurfaceSheetId(42); 2]),
                Some(vec![LogicalFaceId(1 << 40), LogicalFaceId(1)]),
            )
            .unwrap(),
    );
    let mut world = NavWorld3d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, tile.clone());
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let p = Q::new(0.75, 0., 0.25);
    let key = q.nearest_surface(p, Q::ZERO, filter()).unwrap().key;
    assert_eq!(key.face, LogicalFaceId(1 << 40));
    assert_eq!(tile.resolve_face(key), Some(0));
    assert_eq!(
        tile.resolve_face(SurfaceKey {
            face: LogicalFaceId(0),
            ..key
        }),
        None
    );
    let location = SurfaceLocation3d {
        key,
        point: p + Q::Y * profile().max_climb(),
    };
    assert_eq!(q.validate_location(location, filter()).unwrap().point, p);
    let too_high = SurfaceLocation {
        key,
        point: p + Q::Y * profile().max_climb().next_up(),
    };
    assert_eq!(q.nav_raycast_from(too_high, p, filter()).outcome, NoSurface);
    for denied in [
        NavQueryFilter::new(profile(), NavAreaMask::EMPTY),
        NavQueryFilter::all(AgentProfile::humanoid_default()),
    ] {
        assert_eq!(q.validate_location(location, denied), None);
        assert_eq!(q.nav_raycast_from(location, p, denied).outcome, NoSurface);
    }
}
