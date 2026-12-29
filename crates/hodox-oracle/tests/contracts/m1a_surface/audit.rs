use super::*;
use SeamProvenance::SharedSourceEdge;
use SearchOutcome::Complete;

#[test]
fn replacing_even_an_identical_border_requires_fresh_evidence() {
    let mut w = pair(binding(SharedSourceEdge(9)));
    let prior = w.view();
    let mut tx = w.begin_transaction();
    tx.mount_tile(B, tile(1.));
    let NavPublication { changes, delta } = w.commit(tx).unwrap();
    assert_eq!(changes.static_tiles().collect::<Vec<_>>(), [A, B]);
    assert_eq!(delta.portals.len(), 2);
    assert!(w.view().seams().is_empty());
    for (view, expected) in [(prior, Clear), (w.view(), Hit)] {
        assert_eq!(
            view.query()
                .nav_raycast(P::splat(0.5), P::new(1.5, 0.5), filter())
                .outcome,
            expected
        );
    }
}

#[test]
fn bump_leaves_two_portals_and_only_the_middle_wall() {
    let mut b = binding(SharedSourceEdge(10));
    b.seam.incoming = SeamHeightProfile::new(vec![(0., 0.), (0.25, 0.75), (1., 0.)]).unwrap();
    let world = pair(b);
    let view = world.view();
    let q = view.query();
    let mut walls = [NavWallSegment2d::default(); 2];
    let mut scratch = QueryScratch::with_capacity(32, 16);
    let mut out = PathOutput2d::with_capacity(16);
    let low = 1. / 6.;
    assert_eq!(view.seam_intervals(44).unwrap(), [[0., low], [0.5, 1.]]);
    let counts = allocation_counter::measure(|| {
        assert_eq!(
            q.collect_wall_segments(P::new(1., 0.01), P::new(1., 0.99), filter(), &mut walls),
            Ok(2)
        );
        assert_eq!(walls.map(|w| w.ends.map(|p| p.y)), [[low, 0.5], [0.5, low]]);
        for (x, z) in [(0.5, 1.5), (1.5, 0.5)] {
            for (y, expected) in [(0.1, Clear), (0.25, Hit), (0.5, Clear), (0.75, Clear)] {
                let (a, b) = (P::new(x, y), P::new(z, y));
                assert_eq!(q.nav_raycast(a, b, filter()).outcome, expected);
                assert_eq!(
                    q.find_path(a, b, filter(), QueryBudget(100), &mut scratch, &mut out),
                    Complete
                );
                if expected == Hit {
                    assert!(out.steps.iter().any(|p| matches!(p,NavPathStep::Surface(p) if p.x == 1. && (p.y == low || p.y == 0.5))));
                }
            }
        }
    });
    assert_eq!(counts.count_total, 0);
}

#[test]
fn tiny_canonical_parameters_survive_both_windings() {
    let mut b = binding(SharedSourceEdge(9));
    b.seam.interval = [2e-20, 0.5];
    let w = pair(b);
    let view = w.view();
    let q = view.query();
    for (x, z) in [(0.5, 1.5), (1.5, 0.5)] {
        for (y, expected) in [(1e-20, Hit), (2e-20, Clear), (3e-20, Clear)] {
            assert_eq!(
                q.nav_raycast(P::new(x, y), P::new(z, y), filter()).outcome,
                expected
            );
        }
        let mut out = PathOutput2d::with_capacity(16);
        assert_eq!(
            q.find_path(
                P::new(x, 1e-20),
                P::new(z, 1e-20),
                filter(),
                QueryBudget(100),
                &mut QueryScratch::with_capacity(32, 16),
                &mut out
            ),
            Complete
        );
        assert!(out.steps.contains(&NavPathStep::Surface(P::new(1., 2e-20))));
    }
    let mut walls = [NavWallSegment2d::default(); 2];
    assert_eq!(
        q.collect_wall_segments(P::new(1., 1e-20), P::new(1., 1e-20), filter(), &mut walls),
        Ok(2)
    );
    assert_eq!(
        walls.map(|w| w.ends.map(|p| p.y)),
        [[0., 2e-20], [2e-20, 0.]]
    );
}

#[test]
fn vertex_hit_uses_the_exiting_half_space() {
    let t = NavTile2d::new(
        [P::ZERO, P::X, P::Y],
        [[0, 1, 2]],
        [area(0)],
        profile(),
        SolidBoundary,
    )
    .unwrap();
    let mut w = NavWorld2d::default();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, Arc::new(t));
    w.commit(tx).unwrap();
    let hit = w
        .view()
        .query()
        .nav_raycast(P::ZERO, P::new(-1., 0.5), filter());
    assert_eq!((hit.outcome, hit.normal, hit.t), (Hit, -P::X, 0.));
}

#[test]
fn steep_triangle_is_rejected_and_thin_airborne_point_projects_to_an_edge() {
    let make =
        |points, profile| NavTile3d::new(points, [[0, 1, 2]], [area(0)], profile, SolidBoundary);
    let limited = AgentProfile::new(0.1, 1.8, 0.5, 0.1).unwrap();
    assert_eq!(
        make([Q::ZERO, Q::new(1., 2., 0.), Q::Z], limited),
        Err(SurfaceError::ExceedsMaxSlope(0))
    );
    let agent = AgentProfile::new(0.1, 1.8, 0.5, 1.).unwrap();
    let t = make(
        [Q::new(1., 0., 1.), Q::ZERO, Q::new(1e-20, 1e-20, 0.)],
        agent,
    )
    .unwrap();
    assert_eq!(t.height_at(0, 0.5, 0.5), Some(0.));
    let mut w = NavWorld3d::default();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, Arc::new(t));
    w.commit(tx).unwrap();
    let hit = w
        .view()
        .query()
        .nearest_surface(
            Q::new(0.5, 0.25, 0.5),
            Q::ONE,
            NavQueryFilter::new(agent, NavAreaMask::ALL),
        )
        .unwrap();
    assert_eq!(hit.point, Q::new(0.5, 0., 0.5));
    assert_eq!(hit.distance_squared, 0.0625);
}

#[test]
fn source_keys_survive_sparse_ids_and_reordered_triangles() {
    let sheet = SurfaceSheetId(u32::MAX);
    let ids = [LogicalFaceId(u64::MAX), LogicalFaceId(42)];
    let mut b = binding(SharedSourceEdge(9));
    b.seam.sheet = sheet;
    b.edge_b.0 = 0;
    let mut world = NavWorld2d::default();
    let mut tx = world.begin_transaction();
    for (coord, order) in [(A, [0, 1]), (B, [1, 0])] {
        let t = NavTile2d::new(
            square(coord.0.into()),
            order.map(|i| TRIS[i]),
            [area(0); 2],
            profile(),
            SolidBoundary,
        )
        .unwrap();
        assert_eq!(
            t.clone().with_surface_ids(None, Some(vec![ids[0]; 2])),
            Err(SurfaceError::InvalidSurfaceIds)
        );
        assert_eq!(
            t.clone()
                .with_surface_ids(Some(vec![sheet, SurfaceSheetId(7)]), None),
            Err(SurfaceError::InvalidSurfaceIds)
        );
        let t = t
            .with_surface_ids(Some(vec![sheet; 2]), Some(order.map(|i| ids[i]).to_vec()))
            .unwrap();
        tx.mount_tile(coord, Arc::new(t));
    }
    tx.register_seam(b);
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let (a, b) = (P::new(0.25, 0.75), P::new(1.75, 0.25));
    let hit = q.nearest_surface(b, P::ZERO, filter()).unwrap();
    assert_eq!((hit.key.sheet, hit.key.face), (sheet, ids[0]));
    assert_eq!(crate::resolved_rank(&view, hit.key), Some((1, 1)));
    assert_eq!(q.nav_raycast(a, b, filter()).last, Some(hit.key));
    let mut scratch = QueryScratch::with_capacity(32, 16);
    let mut out = PathOutput2d::with_capacity(16);
    assert_eq!(
        q.find_path(a, b, filter(), QueryBudget(100), &mut scratch, &mut out),
        Complete
    );
    assert_eq!(
        out.corridor.surfaces().map(|k| k.face).collect::<Vec<_>>(),
        [ids[1], ids[0], ids[1], ids[0]]
    );
    assert_eq!(
        q.find_first_unreachable_face(a, filter(), &mut scratch),
        Ok(None)
    );
    let sample = q
        .sample_reachable(a, filter(), 7, QueryBudget(100), &mut scratch)
        .unwrap()
        .unwrap();
    let face = view.resolve_surface(sample.key).unwrap().face;
    assert_eq!(
        view.tile(sample.key.tile).unwrap().logical_faces()[face as usize],
        sample.key.face
    );
}

#[test]
fn saved_links_match_endpoints_before_id() {
    let mut w = pair(binding(SharedSourceEdge(9)));
    let first = w.allocate_link_id().unwrap();
    let second = w.allocate_link_id().unwrap();
    let mut tx = w.begin_transaction();
    tx.upsert_link(first, desc(), OffMeshLinkPolicy::Open);
    tx.upsert_link(
        second,
        OffMeshLinkDesc {
            start: P::new(0.75, 0.25).into(),
            ..desc()
        },
        OffMeshLinkPolicy::Open,
    );
    w.commit(tx).unwrap();
    let view = w.view();
    assert_eq!(view.find_link(true, 77, area(3)), None);
    for id in [first, second] {
        let [a, b] = view
            .link(id)
            .unwrap()
            .incident_faces
            .each_ref()
            .map(|f| f[0]);
        assert_eq!(
            view.find_link_by_endpoints(a, b, true, 77, area(3)),
            Some(id)
        );
        assert_eq!(
            view.find_link_by_endpoints(b, a, true, 77, area(3)),
            Some(id)
        );
        assert_eq!(view.find_link_by_endpoints(a, b, false, 77, area(3)), None);
    }
}

#[test]
fn stale_retire_and_empty_commit_keep_the_published_root_without_allocations() {
    let mut w = NavWorld2d::default();
    let old = TileOwner {
        region: 3,
        instance: 8,
        generation: 1,
    };
    let current = TileOwner {
        generation: 2,
        ..old
    };
    for owner in [old, current] {
        let mut tx = w.begin_transaction();
        tx.mount_tile(A, TilePackage2d::new(tile(0.)).with_owner(owner));
        w.commit(tx).unwrap();
    }
    let snapshot = w.capture();
    let mut stale = w.begin_transaction();
    stale.retire_tile(A, old);
    let mut same = w.begin_transaction();
    same.mount_tile(A, TilePackage2d::new(tile(0.)).with_owner(current));
    same.set_connectivity_complete(true);
    let edits = [stale, same, w.begin_transaction()];
    let counts = allocation_counter::measure(|| {
        for tx in edits {
            let NavPublication { changes, delta } = w.commit(tx).unwrap();
            assert!(changes.tile_keys.is_empty() && delta.portals.is_empty());
            assert!(Arc::ptr_eq(&snapshot, &w.capture()));
        }
    });
    assert_eq!(counts.count_total, 0);
    assert_eq!(w.view().tile_owner(A), Some(current));
    let mut tx = w.begin_transaction();
    tx.retire_tile(A, current);
    w.commit(tx).unwrap();
    assert!(w.view().tile(A).is_none());
    w.restore(&snapshot);
    assert_eq!(w.view().tile_owner(A), Some(current));
}

#[test]
fn signed_zero_worlds_have_identical_height_and_endpoint_bits() {
    let publish = |zero| {
        let mut w = NavWorld3d::default();
        let id = w.allocate_link_id().unwrap();
        let mut tx = w.begin_transaction();
        let tile = NavTile3d::new(
            floor(0., zero),
            TRIS,
            [area(0); 2],
            profile(),
            SolidBoundary,
        )
        .unwrap();
        tx.mount_tile(A, Arc::new(tile));
        tx.upsert_link(
            id,
            OffMeshLinkDesc {
                start: Q::splat(zero).into(),
                end: Q::new(1., zero, zero).into(),
                bidirectional: true,
                cost_multiplier: 1.,
                area: area(0),
                tag: 0,
                traversal: OffMeshKind(0),
                max_snap_distance: zero,
            },
            OffMeshLinkPolicy::Open,
        );
        w.commit(tx).unwrap();
        let view = w.view();
        let h = view.tile(A).unwrap().height_at(0, 0.5, 0.25).unwrap();
        let link = view.link(id).unwrap();
        let profile = SeamHeightProfile::new(vec![(zero, zero), (1., zero)]).unwrap();
        assert_eq!(profile.height(0.).unwrap().to_bits(), 0);
        let LinkAnchor::World(start) = link.desc.start else {
            panic!()
        };
        assert_eq!(start.to_array().map(f64::to_bits), [0; 3]);
        assert_eq!(link.points[1].y.to_bits(), 0);
        (w.capture_with_digest().1, h.to_bits())
    };
    let positive = publish(0.);
    assert_eq!(positive.1, 0);
    assert_eq!(positive, publish(-0.));
}

#[test]
fn slopes_on_opposite_sides_of_one_binary32_angle_are_distinct() {
    for limit in [1e-10, 0.1, core::f64::consts::FRAC_PI_4, 1.4] {
        let agent = AgentProfile::new(0.1, 1.8, 0.5, limit).unwrap();
        for (scale, admitted) in [(1. - 1e-10, true), (1. + 1e-10, false)] {
            let t = NavTile3d::new(
                [Q::ZERO, Q::new(1., limit.tan() * scale, 0.), Q::Z],
                [[0, 1, 2]],
                [area(0)],
                agent,
                SolidBoundary,
            );
            assert_eq!(t.is_ok(), admitted, "{limit} {scale}");
        }
    }
}

#[test]
fn unchanged_seam_and_policy_skip_root_cloning() {
    let mut w = pair(binding(SharedSourceEdge(9)));
    let id = w.allocate_link_id().unwrap();
    let mut tx = w.begin_transaction();
    tx.upsert_link(id, desc(), OffMeshLinkPolicy::Open);
    w.commit(tx).unwrap();
    let mut tx = w.begin_transaction();
    tx.remove_seam(44);
    tx.register_seam(binding(SharedSourceEdge(9)));
    tx.upsert_link(id, desc(), OffMeshLinkPolicy::Open);
    let root = w.capture();
    let counts = allocation_counter::measure(|| {
        let NavPublication { changes, delta } = w.commit(tx).unwrap();
        assert!(changes.tile_keys.is_empty() && changes.links.is_empty());
        assert!(delta.link_policies.is_empty() && delta.portals.is_empty());
    });
    assert_eq!(counts.count_total, 0);
    assert!(Arc::ptr_eq(&root, &w.capture()));
}

#[test]
fn mounted_ramp_clips_the_authored_openings_before_publication() {
    let mut w = NavWorld3d::default();
    let mut tx = w.begin_transaction();
    for (coord, slope) in [(A, 0.), (B, 1.)] {
        let points = square(coord.0.into()).map(|p| Q::new(p.x, p.y * slope, p.y));
        let t = NavTile3d::new(points, TRIS, [area(0); 2], profile(), SolidBoundary).unwrap();
        tx.mount_tile(coord, Arc::new(t));
    }
    let mut seam = binding(SharedSourceEdge(9));
    seam.seam.incoming =
        SeamHeightProfile::new(vec![(0., 0.), (0.25, 1.), (0.5, 0.), (1., 0.)]).unwrap();
    tx.register_seam(seam);
    w.commit(tx).unwrap();
    let view = w.view();
    assert_eq!(
        view.seam_intervals(44).unwrap(),
        [[0., 0.125], [0.375, 0.5]]
    );
    for (z, expected) in [(0.0625, Clear), (0.25, Hit), (0.4375, Clear), (0.75, Hit)] {
        let a = Q::new(0.5, 0., z);
        let b = Q::new(1.5, z, z);
        for (start, end) in [(a, b), (b, a)] {
            assert_eq!(
                view.query().nav_raycast(start, end, filter()).outcome,
                expected
            );
        }
    }
}
