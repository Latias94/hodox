use super::*;

#[test]
fn digest_tracks_contents_independently_of_edit_order_and_revisions() {
    let publish = |reverse: bool, epoch, source, tag| {
        let mut world = NavWorld2d::default();
        let id = world.allocate_link_id().unwrap();
        let mut tx = world.begin_transaction();
        let mut d = desc();
        d.tag = tag;
        let seam = binding(SeamProvenance::SharedSourceEdge(source));
        let a = Arc::new((*tile(0.)).clone().with_epoch(TileEpoch(epoch)));
        if reverse {
            tx.upsert_link(id, d, OffMeshLinkPolicy::Open);
            tx.mount_tile(B, tile(1.));
            tx.register_seam(seam);
            tx.mount_tile(A, a);
        } else {
            tx.mount_tile(A, a);
            tx.mount_tile(B, tile(1.));
            tx.register_seam(seam);
            tx.upsert_link(id, d, OffMeshLinkPolicy::Open);
        }
        world.commit(tx).unwrap();
        world.capture_with_digest().1
    };
    let digest = publish(false, 1, 2, 3);
    assert_eq!(digest, publish(true, 1, 2, 3));
    assert_ne!(digest, publish(false, 2, 2, 3));
    assert_ne!(digest, publish(false, 1, 3, 3));
    assert_ne!(digest, publish(false, 1, 2, 4));
}

#[test]
fn vertex_crossing_can_use_either_connected_side_of_a_fan() {
    let vertices = [
        P::ZERO,
        P::X,
        P::ONE,
        P::Y,
        P::new(-1., 1.),
        -P::X,
        -P::ONE,
        -P::Y,
        P::new(1., -1.),
    ];
    let faces: Vec<_> = (0..8).map(|i| [0, i + 1, 1 + (i + 1) % 8]).collect();
    let from = P::new(0.75, 0.25);
    let mut world = NavWorld2d::default();
    for (blocked, expected) in [(&[6][..], Clear), (&[2][..], Clear), (&[2, 6][..], Hit)] {
        let areas: Vec<_> = (0..8)
            .map(|i| area(u8::from(blocked.contains(&i))))
            .collect();
        let product =
            NavTile2d::new(vertices, faces.clone(), areas, profile(), SolidBoundary).unwrap();
        let mut tx = world.begin_transaction();
        tx.mount_tile(A, Arc::new(product));
        world.commit(tx).unwrap();
        let view = world.view();
        let q = view.query();
        let f = NavQueryFilter::new(profile(), NavAreaMask(1));
        for p in [from, -from] {
            let result = q.nav_raycast(p, -p, f);
            assert_eq!(result.outcome, expected, "{blocked:?} {result:?}");
        }
    }
}

#[test]
fn spatial_link_snaps_to_distinct_floors_but_never_transfers_a_ray() {
    let mut world = stacked();
    let id = world.allocate_link_id().unwrap();
    let mut tx = world.begin_transaction();
    let start = Q::new(0.5, 0.125, 0.5);
    let end = Q::new(0.5, 2.875, 0.5);
    tx.upsert_link(
        id,
        OffMeshLinkDesc3d {
            start: start.into(),
            end: end.into(),
            bidirectional: false,
            cost_multiplier: 2.,
            area: area(1),
            tag: 5,
            traversal: OffMeshKind(4),
            max_snap_distance: 0.125,
        },
        OffMeshLinkPolicy::Open,
    );
    world.commit(tx).unwrap();
    let view = world.view();
    let link = view.link(id).unwrap();
    assert_eq!(
        link.incident_faces.each_ref().map(|faces| faces[0].sheet),
        [SurfaceSheetId(0), SurfaceSheetId(1)]
    );
    assert_eq!(link.points.map(|v| v.y), [0., 3.]);
    let ray = view.query().nav_raycast(start, end, filter());
    assert_eq!(ray.position, link.points[0]);
    assert_eq!(ray.last, Some(link.incident_faces[0][0]));
}

#[test]
fn flat_bvh_matches_inclusive_grid_boxes_and_clips_diagonal_walls() {
    let vertices: Vec<_> = (0..128).flat_map(|i| square(f64::from(i) * 2.)).collect();
    let faces: Vec<_> = (0..128).map(|i| [4 * i, 4 * i + 1, 4 * i + 2]).collect();
    let product =
        NavTile2d::new(vertices, faces, [area(0); 128], profile(), SolidBoundary).unwrap();
    let mut ids = Vec::new();
    product.visit_candidates(P::new(31., 0.), P::new(34., 0.5), |i| ids.push(i));
    ids.sort_unstable();
    assert_eq!(ids, [15, 16, 17]);
    let mut world = NavWorld2d::default();
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, Arc::new(product));
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let mut walls = [NavWallSegment2d::default(); 384];
    let counts = allocation_counter::measure(|| {
        assert_eq!(
            q.collect_wall_segments(P::ZERO, P::splat(256.), filter(), &mut walls),
            Ok(384)
        );
        assert_eq!(
            q.collect_wall_segments(P::new(0.1, 0.7), P::new(0.3, 0.8), filter(), &mut []),
            Ok(0)
        );
    });
    assert_eq!(counts.count_total, 0);
}
