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

#[test]
fn exact_seam_threshold_is_inclusive_only_on_the_open_side() {
    let _guard = DeterministicFpGuard::enter();
    for (interval, closed) in [
        ([0.5, 1.], 0.5f64.next_down()),
        ([0., 0.5], 0.5f64.next_up()),
    ] {
        let mut w = NavWorld2d::new();
        let mut tx = w.begin_transaction();
        tx.mount_tile(A, tile(square(0.), QUAD));
        tx.mount_tile(B, tile(square(1.), QUAD));
        tx.register_seam(seam(0., interval));
        w.commit(tx).unwrap();
        let view = w.view();
        let q = view.query();
        // The midpoint rounds onto the threshold from the closed side.
        let a = DVec2::new(0.5, closed);
        let b = DVec2::new(1.5, 0.5);
        let stats = allocation_counter::measure(|| {
            for (from, to) in [(a, b), (b, a)] {
                let ray = q.nav_raycast(from, to, FILTER);
                assert_eq!((ray.outcome, ray.t), (Hit, 0.5));
                let exact = q.nav_raycast(DVec2::new(from.x, 0.5), DVec2::new(to.x, 0.5), FILTER);
                assert_eq!(exact.outcome, Clear);
            }
        });
        assert_eq!(stats.count_total, 0);
    }
}

#[test]
fn one_ulp_face_keeps_contact_identity_and_a_reusable_position() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, tile(square(0.), QUAD));
    let from = DVec2::new(1f64.next_up(), 0.5);
    tx.mount_tile(B, tile([DVec2::X, from, DVec2::ONE], [[0, 1, 2]]));
    w.commit(tx).unwrap();
    let view = w.view();
    let q = view.query();
    let key = q.nearest_surface(from, DVec2::ZERO, FILTER).unwrap().key;
    let end = DVec2::splat(0.5);
    let hit = q.nav_raycast_from(SurfaceLocation2d { key, point: from }, end, FILTER);
    assert_eq!(
        (hit.outcome, hit.last, hit.position),
        (Hit, Some(key), DVec2::new(1., 0.5))
    );
    let contact = SurfaceLocation {
        key,
        point: hit.position,
    };
    assert_eq!(q.validate_location(contact, FILTER), Some(contact));
    assert_eq!(q.nav_raycast_from(contact, end, FILTER).outcome, Hit);
    let retry = q.nav_raycast(from, end, FILTER);
    assert_eq!(
        (retry.outcome, retry.last, retry.position),
        (Hit, Some(key), from)
    );
    assert_eq!(q.nav_raycast(retry.position, end, FILTER).last, Some(key));
}

#[test]
fn overlapping_faces_have_independent_locations_and_routes() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    for (key, l) in [(A, 2.), (B, 4.)] {
        tx.mount_tile(
            key,
            tile([DVec2::ZERO, DVec2::X * l, DVec2::Y * l], [[0, 1, 2]]),
        );
    }
    w.commit(tx).unwrap();
    let view = w.view();
    let q = view.query();
    let point = DVec2::splat(0.25);
    let outer = DVec2::new(3., 0.25);
    let [small, large] = [point, outer].map(|p| SurfaceLocation {
        key: q.nearest_surface(p, DVec2::ZERO, FILTER).unwrap().key,
        point,
    });
    assert_eq!(q.nav_raycast_from(small, outer, FILTER).outcome, Hit);
    let goal = SurfaceLocation {
        point: outer,
        ..large
    };
    let mut scratch = QueryScratch::with_capacity(32, 16);
    let mut out = PathOutput2d::with_capacity(16);
    let stats = allocation_counter::measure(|| {
        assert_eq!(q.nav_raycast_from(large, outer, FILTER).outcome, Clear);
        assert_eq!(
            q.find_path_from(large, goal, FILTER, WORK, &mut scratch, &mut out),
            SearchOutcome::Complete
        );
        assert_eq!(
            q.find_path_from(small, goal, FILTER, WORK, &mut scratch, &mut out),
            SearchOutcome::Unreachable
        );
        let ray = q.nav_raycast(outer, point, FILTER);
        assert_eq!(ray.last, Some(large.key));
        assert_eq!(
            q.nav_raycast(ray.position, outer, FILTER).last,
            Some(large.key)
        );
    });
    assert_eq!(stats.count_total, 0);
    for i in 0..5 {
        let mut invalid = small;
        match i {
            0 => invalid.key.face.0 = 1 << 32,
            1 => invalid.key.sheet.0 += 1,
            2 => invalid.key.incarnation.0 += 1,
            3 => invalid.key.tile = TileCoord(99, 0),
            _ => invalid.point = outer,
        }
        assert!(q.validate_location(invalid, FILTER).is_none());
        assert_eq!(
            q.nav_raycast_from(invalid, outer, FILTER).outcome,
            NavRaycastOutcome::NoSurface
        );
        assert_eq!(
            q.find_path_from(large, invalid, FILTER, WORK, &mut scratch, &mut out),
            SearchOutcome::Unknown
        );
        assert!(out.steps.is_empty());
    }
}

#[test]
fn nearest_repairs_inside_both_the_triangle_and_clipped_box() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(
        A,
        tile([DVec2::ZERO, DVec2::X * 5., DVec2::Y * 3.], [[0, 1, 2]]),
    );
    w.commit(tx).unwrap();
    let v = w.view();
    let q = v.query();
    for (x, e) in [(2., DVec2::splat(10.)), (1., DVec2::new(0., 3.))] {
        let p = DVec2::new(x, 3.);
        let hit = q.nearest_surface(p, e, FILTER).unwrap();
        let d = (hit.point - p).abs();
        assert!(d.x <= e.x && d.y <= e.y);
        assert!(q.nearest_surface(hit.point, DVec2::ZERO, FILTER).is_some());
        assert!((3. * hit.point.x + 5. * hit.point.y - 15.).abs() < 1e-12);
    }
}

#[test]
fn tiny_and_large_faces_preserve_hit_fraction_normal_and_elevation() {
    let _guard = DeterministicFpGuard::enter();
    let ramp = tile(
        [
            DVec3::Y,
            DVec3::new(5., 1f64.next_up(), 0.),
            DVec3::new(0., 1., 3.),
        ],
        [[0, 1, 2]],
    );
    assert_eq!(ramp.height_at(0, 0.1, 0.5), Some(1.));
    for l in [2f64.powi(-550), 1e154] {
        let t = tile(
            [DVec3::ZERO, DVec3::new(l, l / 2., 0.), DVec3::Z * l],
            [[0, 1, 2]],
        );
        assert_eq!(t.height_at(0, l / 4., l / 4.), Some(l / 8.));
        let mut w = NavWorld3d::new();
        let mut tx = w.begin_transaction();
        tx.mount_tile(A, t);
        w.commit(tx).unwrap();
        let view = w.view();
        let q = view.query();
        let ray = q.nav_raycast(DVec3::ZERO, DVec3::new(l, 0., l), FILTER);
        assert_eq!((ray.outcome, ray.t), (Hit, 0.5));
        assert!(ray.normal.is_finite() && (ray.normal.length() - 1.).abs() < 1e-15);
        assert!(
            q.nearest_surface(ray.position, DVec3::ZERO, FILTER)
                .is_some()
        );
    }
}

#[test]
fn transforms_keep_vertical_error_out_of_wall_tests_and_expand_the_broad_phase() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld3d::new();
    let mut tx = w.begin_transaction();
    let ship = IslandId(9);
    let pose = IslandPose3d::new(DVec3::Y * 2f64.powi(48), 0.).unwrap();
    tx.mount_island(ship, pose);
    tx.mount_tile_on_island(
        ship,
        A,
        tile([DVec3::ZERO, DVec3::X, DVec3::Z], [[0, 1, 2]]),
    );
    w.commit(tx).unwrap();
    let a = DVec3::new(0.25, 0., 0.25);
    let b = DVec3::new(1.5, 0., 0.25);
    let v = w.view();
    let q = v.query();
    let ray = q.nav_raycast(pose.local_to_world(a), pose.local_to_world(b), FILTER);
    assert_eq!(ray.outcome, Hit);
    let local = SurfaceLocation3d {
        key: ray.last.unwrap(),
        point: a,
    };
    assert_eq!(
        q.nav_raycast_from_on_island(ship, local, b, FILTER).outcome,
        Hit
    );
    assert_eq!(
        q.nav_raycast_from_on_island(IslandId(0), local, b, FILTER)
            .outcome,
        NavRaycastOutcome::NoSurface
    );
    let pose = IslandPose3d::new(DVec3::X * 2f64.powi(24), 0.).unwrap();
    let mut tx = w.begin_transaction();
    tx.set_island_pose(ship, pose);
    let left = DVec3::X * 0.2;
    tx.mount_tile_on_island(
        ship,
        A,
        tile([left, DVec3::X, left + DVec3::Z], [[0, 1, 2]]),
    );
    w.commit(tx).unwrap();
    let p = pose.local_to_world(left + DVec3::Z * 0.5);
    let mut walls = [NavWallSegment3d::default(); 3];
    assert_eq!(
        w.view()
            .query()
            .collect_wall_segments(p, p, FILTER, &mut walls),
        Ok(1)
    );
    let wall = &walls[0];
    let rebased = wall.try_rebase_f32(p).unwrap();
    assert_eq!(rebased.clearance, SOLID);
    assert_eq!(rebased.height_span, [0.; 2]);
    assert!(wall.try_rebase_f32(DVec3::Z * 1e12).is_none());
    assert!(wall.try_rebase_f32(DVec3::Y * 1e100).is_none());
}

#[test]
fn enormous_offsets_and_overflowing_edge_differences_keep_finite_contacts() {
    let _guard = DeterministicFpGuard::enter();
    let x = f64::MAX / 2.;
    let step = (x.next_up() - x) * 16.;
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    for (key, sign) in [(A, -1.), (B, 1.)] {
        tx.mount_tile(
            key,
            tile(
                [
                    DVec2::new(x, 0.),
                    DVec2::new(x + sign * step, 0.),
                    DVec2::new(x, 1.),
                ],
                [[0, 1, 2]],
            ),
        );
    }
    w.commit(tx).unwrap();
    let view = w.view();
    let q = view.query();
    let ray = q.nav_raycast(
        DVec2::new(x + step / 2., 0.25),
        DVec2::new(x - step, 0.25),
        FILTER,
    );
    assert_eq!(ray.outcome, Hit);
    assert_eq!(ray.position.x, x.next_up());
    assert_eq!(
        q.nearest_surface(ray.position, DVec2::ZERO, FILTER)
            .unwrap()
            .key
            .tile,
        B
    );
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(
        A,
        tile(
            [
                DVec2::new(-f64::MAX, 0.),
                DVec2::new(f64::MAX, 0.),
                DVec2::new(0., 0.25),
            ],
            [[0, 1, 2]],
        ),
    );
    w.commit(tx).unwrap();
    let v = w.view();
    let q = v.query();
    let p = DVec2::new(0., -0.125);
    let ray = q.nav_raycast(-p, p, FILTER);
    assert_eq!(
        (ray.outcome, ray.position, ray.normal),
        (Hit, DVec2::ZERO, -DVec2::Y)
    );
    assert_eq!(
        q.nearest_surface(p, DVec2::new(f64::MAX, 1.), FILTER)
            .unwrap()
            .point,
        DVec2::ZERO
    );
}
