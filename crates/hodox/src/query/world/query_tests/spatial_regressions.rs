use super::*;

fn level() -> NavQueryFilter {
    NavQueryFilter::all(AgentProfile::new(0.125, 1., 0., 1.).unwrap())
}
fn triangle(points: [DVec3; 3]) -> NavTile3d {
    NavTile3d::from_triangles(
        points,
        [[0, 1, 2]],
        level().profile,
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap()
}
#[test]
fn isolated_height_contact_is_not_a_structural_opening() {
    let _guard = DeterministicFpGuard::enter();
    let mut world = NavWorld3d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, triangle([DVec3::ZERO, DVec3::X * 2., DVec3::Z]));
    tx.mount_tile(
        B,
        triangle([DVec3::new(2., 1., 0.), -DVec3::Y, DVec3::new(0., -1., -2.)]),
    );
    tx.register_seam(SeamBinding {
        tile_a: A,
        edge_a: (0, 0),
        tile_b: B,
        edge_b: (0, 0),
        seam: CanonicalSeam {
            border: 1,
            interval: [0., 1.],
            sheet: SurfaceSheetId(0),
            provenance: SeamProvenance::SharedSourceEdge(1),
            incoming: SeamHeightProfile::flat(0.).unwrap(),
            outgoing: SeamHeightProfile::flat(0.).unwrap(),
        },
    });
    let id = tx
        .create_link(
            OffMeshLinkDesc3d::new(DVec3::X, DVec3::Z).max_snap_distance(0.),
            OffMeshLinkPolicy::Open,
        )
        .unwrap();
    world.commit(tx).unwrap();
    let v = world.view();
    assert_eq!(v.seam_intervals(1), Some(&[][..]));
    assert_eq!(v.link(id).unwrap().incident_faces[0].len(), 1);
    let q = v.query();
    let mut out = [q.nearest_surface(DVec3::X, DVec3::ZERO, level()).unwrap(); 2];
    assert_eq!(
        q.collect_incident_surfaces(DVec3::X, DVec3::ZERO, level(), &mut out),
        Ok(1)
    );
}
#[test]
fn opposite_windings_produce_identical_one_third_elevation() {
    let _guard = DeterministicFpGuard::enter();
    let mut world = NavWorld3d::new();
    let mut tx = world.begin_transaction();
    let tile = NavTile3d::from_triangles(
        [
            DVec3::ZERO,
            DVec3::new(3., 1., 0.),
            DVec3::Z * 3.,
            DVec3::new(3., 1., -3.),
        ],
        [[0, 1, 2], [1, 0, 3]],
        level().profile,
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap();
    let p = DVec3::new(1., 1. / 3., 0.);
    for i in 0..2 {
        assert_eq!(
            tile.height_at(i, p.x, p.z).unwrap().to_bits(),
            p.y.to_bits()
        );
    }
    tx.mount_tile(A, tile);
    world.commit(tx).unwrap();
    let v = world.view();
    let q = v.query();
    let mut out = [q.nearest_surface(p, DVec3::ZERO, level()).unwrap(); 2];
    assert_eq!(
        q.collect_incident_surfaces(p, DVec3::ZERO, level(), &mut out),
        Ok(2)
    );
    for hit in out {
        assert_eq!(
            q.validate_location(hit.location(), level()),
            Some(hit.location())
        );
    }
}
fn check_stall(translation: DVec3, displacement: DVec3) {
    let mut world = NavWorld3d::new();
    let mut tx = world.begin_transaction();
    tx.mount_island(DECK, IslandPose3d::new(translation, 0.).unwrap());
    tx.mount_tile_on_island(
        DECK,
        A,
        triangle([DVec3::ZERO, DVec3::new(2., 1., 0.), DVec3::Z * 2.]),
    );
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let start = q
        .nearest_surface(translation, DVec3::ZERO, level())
        .unwrap()
        .location();
    for request in [
        SurfaceMotionRequest3d::stop(start, displacement, WORK),
        SurfaceMotionRequest3d::slide(start, displacement, WORK),
    ] {
        let r = q.move_along_surface(
            request,
            level(),
            &mut QueryScratch::default(),
            &mut [SurfaceVisit::default(); 1],
        );
        assert_eq!(r.location, start);
        assert_eq!(q.validate_location(r.location, level()), Some(r.location));
        assert_eq!(r.remaining_distance, displacement.length());
        assert_eq!(
            r.outcome,
            if request.mode == SurfaceMotionMode::Stop {
                SurfaceMotionOutcome::StoppedAtWall
            } else {
                SurfaceMotionOutcome::SlidToStop
            }
        );
    }
}
#[test]
fn pure_vertical_displacement_retains_its_budget() {
    let _guard = DeterministicFpGuard::enter();
    check_stall(DVec3::ZERO, DVec3::Y);
}
#[test]
fn collapsed_deck_step_does_not_leave_an_invalid_world_location() {
    let _guard = DeterministicFpGuard::enter();
    let dx = 1. / (1u64 << 30) as f64;
    check_stall(DVec3::X * 16777216., DVec3::new(dx, dx / 2., 0.));
}
