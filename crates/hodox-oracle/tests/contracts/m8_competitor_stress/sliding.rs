use super::*;
use NavRaycastOutcome::{Clear, Hit};
use hodox::{IslandPose, NavWorld};

fn ramp<V: SurfacePoint>(x: f64, z: f64) -> V {
    V::from_xyz(DVec3::new(x, x * 0.25, z))
}
fn frames<V: SurfacePoint>() -> [IslandPose<V>; 2] {
    [
        IslandPose::default(),
        IslandPose::new(V::from_xyz(DVec3::splat(16_777_216.)), 0.73).unwrap(),
    ]
}
fn slide<V: SurfacePoint>() {
    for pose in frames::<V>() {
        let mut w = NavWorld::new();
        let mut tx = w.begin_transaction();
        let ship = IslandId(1);
        tx.mount_island(ship, pose);
        tx.mount_tile_on_island(
            ship,
            A,
            tile([ramp(0., 0.), ramp(8., 0.), ramp(0., 3.)], [[0, 1, 2]]),
        );
        w.commit(tx).unwrap();
        let view = w.view();
        let q = view.query();
        let point = |x, z| pose.local_to_world(ramp(x, z));
        for i in 1..=64 {
            let hit = q.nav_raycast(point(1., 0.5), point(9., f64::from(i) / 16.), FILTER);
            assert_eq!(hit.outcome, Hit);
            let p = pose.world_to_local(hit.position).plane();
            assert!((3. * p.x + 8. * p.y - 24.).abs() < 1e-7);
            assert!(
                q.nearest_surface(hit.position, V::default(), FILTER)
                    .is_some(),
                "{hit:?}"
            );
            let mut from = hit.position;
            // Move tangentially in bounded steps until reaching the acute tip.
            for _ in 0..10 {
                let local = pose.world_to_local(from).plane();
                if local.x >= 8. - 1e-8 {
                    break;
                }
                let x = (local.x.round() + 1.).min(8.);
                let ray = q.nav_raycast(from, point(x, (8. - x) * 0.375), FILTER);
                assert_eq!(ray.outcome, Clear, "{ray:?}");
                assert_eq!(ray.t, 1.);
                assert!(
                    q.nearest_surface(ray.position, V::default(), FILTER)
                        .is_some()
                );
                from = ray.position;
            }
            assert!((from.xyz() - point(8., 0.).xyz()).length() < 1e-8);
        }
    }
}

#[test]
fn recast_263_436_753_diagonal_hits_slide_into_acute_corners() {
    let _guard = DeterministicFpGuard::enter();
    slide::<DVec2>();
    slide::<DVec3>();
}

fn shared_wall<V: SurfacePoint>() {
    for pose in frames::<V>() {
        let mut w = NavWorld::new();
        let mut tx = w.begin_transaction();
        let ship = IslandId(1);
        tx.mount_island(ship, pose);
        for (key, x) in [(A, 0.), (B, 1.)] {
            tx.mount_tile_on_island(ship, key, tile(square(x).map(|v| ramp(v.x, v.y)), QUAD));
        }
        w.commit(tx).unwrap();
        let v = w.view();
        let q = v.query();
        let point = |x, z| pose.local_to_world(ramp(x, z));
        for (key, x, end) in [(A, 0.5, 1.5), (B, 1.5, 0.5)] {
            let hit = q.nav_raycast(point(x, 0.25), point(end, 0.25), FILTER);
            assert_eq!(hit.outcome, Hit);
            assert_eq!(hit.last.unwrap().tile, key);
            let mut start = hit.position;
            for z in [0.5, 0.75, 0.375] {
                let slide = q.nav_raycast(start, point(1., z), FILTER);
                assert_eq!(slide.outcome, Clear);
                assert_eq!(slide.last.unwrap().tile, key, "{pose:?} {hit:?}");
                start = slide.position;
            }
            let back = q.nav_raycast(start, point(x, 0.375), FILTER);
            assert_eq!(back.outcome, Clear);
            assert_eq!(back.last.unwrap().tile, key);
        }
    }
}
#[test]
fn recast_377_zero_gap_slides_keep_the_departure_component() {
    let _guard = DeterministicFpGuard::enter();
    shared_wall::<DVec2>();
    shared_wall::<DVec3>();
}

fn collinear<V: SurfacePoint>() {
    for pose in frames::<V>() {
        let mut w = NavWorld::new();
        let mut tx = w.begin_transaction();
        let ship = IslandId(1);
        tx.mount_island(ship, pose);
        for (key, x) in [(A, 0.), (B, 1.)] {
            tx.mount_tile_on_island(ship, key, tile(square(x).map(|v| ramp(v.x, v.y)), QUAD));
        }
        tx.register_seam_on_island(ship, seam(0., [0., 1.]));
        w.commit(tx).unwrap();
        let view = w.view();
        let q = view.query();
        let stats = allocation_counter::measure(|| {
            for (a, b) in [
                (DVec2::ZERO, DVec2::X * 2.),
                (DVec2::Y, DVec2::new(2., 1.)),
                (DVec2::X, DVec2::ONE),
                (DVec2::ZERO, DVec2::ONE),
            ] {
                let mid = (a + b) * 0.5;
                for (from, to) in [(a, b), (b, a), (mid, a), (mid, b)] {
                    let [from, to] = [from, to].map(|p| ramp(p.x, p.y));
                    let local = q.nav_raycast_on_island(ship, from, to, FILTER);
                    assert_eq!((local.outcome, local.t, local.position), (Clear, 1., to));
                    let [start, end] = [from, to].map(|p| pose.local_to_world(p));
                    let ray = q.nav_raycast(start, end, FILTER);
                    assert_eq!(
                        (ray.outcome, ray.t),
                        (Clear, 1.),
                        "{pose:?} {from:?} {to:?} {ray:?}"
                    );
                    assert!((ray.position.xyz() - end.xyz()).length() < 1e-8);
                }
            }
        });
        assert_eq!(stats.count_total, 0);
    }
}

#[test]
fn recast_367_556_collinear_wall_and_portal_starts() {
    let _guard = DeterministicFpGuard::enter();
    collinear::<DVec2>();
    collinear::<DVec3>();
}

#[test]
fn recast_556_slivers_and_oblique_ramps_reenter_at_zero_extent() {
    use hodox_oracle::exact::{BigRational, orient2d_exact};
    let _guard = DeterministicFpGuard::enter();
    for [a, b, c] in [
        [
            DVec3::ZERO,
            DVec3::new(2., 0., 0.),
            DVec3::new(0., 0., 1e-20),
        ],
        [
            DVec3::ZERO,
            DVec3::new(5., 1.1, 0.),
            DVec3::new(0., 0.7, 3.),
        ],
        [
            DVec3::ZERO,
            DVec3::new(5., 1.1, 0.),
            DVec3::new(0., 0.7, 3.),
        ]
        .map(|p| p + DVec3::splat(16_777_216.)),
    ] {
        let mut w = NavWorld3d::new();
        let mut tx = w.begin_transaction();
        tx.mount_tile(A, tile([a, b, c], [[0, 1, 2]]));
        w.commit(tx).unwrap();
        let v = w.view();
        let q = v.query();
        let exact = |p: DVec3| [p.x, p.z].map(|x| BigRational::from_f64(x).unwrap());
        let tri = [a, b, c].map(exact);
        let start = a * 0.5 + (b + c) * 0.25;
        for i in 1..=24 {
            let end = b + (c - a) * (f64::from(i) / 12.);
            let mut hit = None;
            let stats =
                allocation_counter::measure(|| hit = Some(q.nav_raycast(start, end, FILTER)));
            assert_eq!(stats.count_total, 0);
            let hit = hit.unwrap();
            assert_eq!(hit.outcome, Hit);
            let p = exact(hit.position);
            assert!((0..3).all(|i| orient2d_exact(&tri[i], &tri[(i + 1) % 3], &p).sign() >= 0));
            assert!(
                q.nearest_surface(hit.position, DVec3::ZERO, FILTER)
                    .is_some(),
                "{hit:?}"
            );
            assert_eq!(q.nav_raycast(hit.position, start, FILTER).outcome, Clear);
        }
    }
}

#[test]
fn recast_377_a_closed_span_stays_closed_on_reentry() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, tile(square(0.), QUAD));
    tx.mount_tile(B, tile(square(1.), QUAD));
    tx.register_seam(seam(0., [0.5, 1.]));
    w.commit(tx).unwrap();
    let v = w.view();
    let q = v.query();
    let end = DVec2::new(0.5, 0.25);
    let hit = q.nav_raycast(DVec2::new(1.5, 0.25), end, FILTER);
    assert_eq!(hit.outcome, Hit);
    let retry = q.nav_raycast(hit.position, end, FILTER);
    assert_eq!(retry.outcome, Hit);
    assert_eq!(retry.last.unwrap().tile, B);
    let along = q.nav_raycast(hit.position, DVec2::new(1., 0.75), FILTER);
    assert_eq!(along.outcome, Clear);
    assert_eq!(
        q.nav_raycast(along.position, DVec2::new(0.5, 0.75), FILTER)
            .outcome,
        Clear
    );
}
