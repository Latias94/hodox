use super::*;

const X: f64 = (1u64 << 52) as f64;

#[test]
fn rounded_ramp_never_exposes_the_blocked_parent_plane() {
    let profile = AgentProfile::new(0.125, 0.5, 0.5, 1.5).unwrap();
    let base = Arc::new(
        NavTile3d::new(
            [
                Q::new(X, 0., 0.),
                Q::new(X + 16., 8., 0.),
                Q::new(X, 2., 4.),
            ],
            [[0, 1, 2]],
            [NavAreaId::new(3).unwrap()],
            profile,
            SOLID,
        )
        .unwrap(),
    );
    let mut world = mount(base);
    edit(
        &mut world,
        2,
        Some(DynamicObstacle::aabb(
            Q::new(X, 0., 0.375),
            Q::new(X + 16., 1.25, 1.125),
        )),
    );
    let report = world
        .step_tier1_carving_at(3, 1, CarveBudget::default())
        .unwrap();
    let view = world.view();
    if report.publications.is_empty() {
        assert_eq!(report.deferred.len(), 1);
        assert_eq!(view.masked_faces(A), [0]);
    } else {
        let tile = view.tile(A).unwrap();
        let point = exact(P::new(X + 2., 0.375));
        for triangle in tile.triangles() {
            let vertices = triangle.map(|i| tile.vertices()[i as usize]);
            for v in vertices {
                assert_eq!(v.y, ((v.x - X) + v.z) * 0.5);
            }
            let projected = vertices.map(|p| exact(p.plane()));
            assert!((0..3).any(|i| {
                orient2d_exact(&projected[i], &projected[(i + 1) % 3], &point).sign() < 0
            }));
        }
    }
    assert!(
        view.query()
            .nearest_surface(
                Q::new(X + 2., 1.1875, 0.375),
                Q::Y * 16.,
                NavQueryFilter::new(profile, NavAreaMask::ALL)
            )
            .is_none()
    );
}

#[test]
fn outward_box_limits_enclose_exact_binary64_sums() {
    let rat = |x| BigRational::from_f64(x).unwrap();
    for (x, radius, padding) in [
        (X, 1.25, 0.),
        (1., 0.1, 0.),
        (1., 0.25, 0.),
        (1., 1., 0.1),
        (1., 0.25, f64::EPSILON / 16.),
    ] {
        let profile = AgentProfile::new(radius, 0.5, 0.5, 1.).unwrap();
        let base = Arc::new(
            NavTile2d::new(
                [P::new(x - 8., 0.), P::new(x + 8., 0.), P::new(x, 16.)],
                [[0, 1, 2]],
                [NavAreaId::new(3).unwrap()],
                profile,
                SOLID,
            )
            .unwrap(),
        );
        let mut obstacle = DynamicObstacle::aabb(P::new(x, 0.), P::new(x, 0.));
        obstacle.padding = padding;
        let TileReplacement::Surface { tile, .. } =
            carve_tile(&base, [obstacle], CarveBudget::default()).unwrap()
        else {
            panic!()
        };
        let xs = tile.vertices().iter().filter(|p| p.y == 0.).map(|v| v.x);
        let lo = xs.clone().filter(|&v| v < x).reduce(f64::max).unwrap();
        let hi = xs.filter(|&v| v > x).reduce(f64::min).unwrap();
        let d = &rat(radius) + &rat(padding);
        assert!((&rat(lo) - &(&rat(x) - &d)).sign() <= 0);
        assert!((&rat(hi) - &(&rat(x) + &d)).sign() >= 0);
        if radius == 0.25 && padding == 0. {
            assert_eq!([lo, hi], [0.75, 1.25]);
        }
    }
}

#[test]
fn split_child_keeps_geometry_identity_when_left_sibling_disappears() {
    let base = product(vec![P::ZERO, P::X * 8., P::Y * 8.], vec![[0, 1, 2]]);
    let strip = DynamicObstacle::aabb(P::new(3., 0.), P::new(4., 8.));
    let left = DynamicObstacle::aabb(P::ZERO, P::new(3., 8.));
    let right = |obstacles: &[DynamicObstacle2d]| {
        let TileReplacement::Surface { tile, .. } =
            carve_tile(&base, obstacles.iter().cloned(), CarveBudget::default()).unwrap()
        else {
            panic!()
        };
        let i = tile
            .triangles()
            .iter()
            .position(|tri| tri.iter().all(|&v| tile.vertices()[v as usize].x > 4.))
            .unwrap();
        assert!(!tile.logical_faces().contains(&base.logical_faces()[0]));
        tile.logical_faces()[i]
    };
    assert_eq!(right(core::slice::from_ref(&strip)), right(&[strip, left]));
}

#[test]
fn mixed_exponent_normal_preserves_a_shallow_slope() {
    let pow = |exp: i32| f64::from_bits(((1023 + exp) as u64) << 52);
    let build = |limit| {
        NavTile3d::new(
            [Q::ZERO, Q::X * pow(-450), Q::new(0., pow(-800), pow(-750))],
            [[0, 1, 2]],
            [NavAreaId::new(3).unwrap()],
            AgentProfile::new(0.125, 0.5, 0.5, limit).unwrap(),
            SOLID,
        )
    };
    build(0.5).unwrap();
    build(pow(-49)).unwrap();
    assert_eq!(build(pow(-51)), Err(SurfaceError::ExceedsMaxSlope(0)));
}

#[test]
fn standing_space_uses_the_outward_lower_height_limit() {
    let profile = AgentProfile::new(0.125, 0.1, 0.5, 1.).unwrap();
    let exact_lo =
        &BigRational::from_f64(1.).unwrap() - &BigRational::from_f64(profile.height()).unwrap();
    let lo = 0.9f64.next_down();
    assert!((&BigRational::from_f64(lo).unwrap() - &exact_lo).sign() < 0);
    assert!((&BigRational::from_f64(lo.next_up()).unwrap() - &exact_lo).sign() > 0);
    for (y, hit) in [(lo, true), (lo.next_down(), false)] {
        let tile = NavTile3d::new(
            [Q::ZERO, Q::X, Q::Z].map(|p| p + Q::Y * y),
            [[0, 1, 2]],
            [NavAreaId::new(3).unwrap()],
            profile,
            SOLID,
        )
        .unwrap();
        let mut world = mount(Arc::new(tile));
        let p = Q::new(0.25, 1., 0.25);
        edit(&mut world, 2, Some(DynamicObstacle::aabb(p, p)));
        assert_eq!(!world.view().masked_faces(A).is_empty(), hit);
    }
}

#[test]
fn disjoint_blocker_does_not_charge_for_tentative_fragments() {
    let parent = [
        P::ONE,
        P::new(2_000_001., 1.),
        P::new(2_000_001., 1_000_000.),
    ];
    let blocker = CarvePolygon2d::new([
        P::new(100_000., 1_900_000.),
        P::new(1_000_003., 1_000_000.),
        P::new(1_000_004., 1_000_000.),
        P::new(1_000_004., 1_900_000.),
    ])
    .unwrap();
    let budget = CarveBudget {
        max_limbs: 1,
        ..Default::default()
    };
    assert_eq!(
        carve_single_face_2d(parent, &[blocker], budget),
        Ok(vec![parent])
    );
}

#[test]
fn lossy_facade_cannot_publish_a_cut_outside_its_parent() {
    #[derive(Clone, Copy, Debug, Default, PartialEq)]
    struct Narrow(f32, f32);
    impl SurfacePoint for Narrow {
        const HAS_ELEVATION: bool = false;
        fn xyz(self) -> Q {
            Q::new(self.0.into(), 0., self.1.into())
        }
        fn from_xyz(p: Q) -> Self {
            Self(p.x as f32, p.z as f32)
        }
    }
    let mut world = mount(product(
        vec![Narrow(0., 0.), Narrow(8., 0.), Narrow(8., 6.)],
        vec![[0, 1, 2]],
    ));
    // The left support intersects z = 3x/4 at a value that rounds outward in f32.
    let x = 7.25_f32.next_up().next_up();
    let cut = f64::from(x) - profile().radius();
    let height = cut * 0.75;
    assert!(f64::from(height as f32) > height);
    edit(
        &mut world,
        1,
        Some(DynamicObstacle::aabb(Narrow(x, 5.), Narrow(7.5, 7.))),
    );
    let report = world.step_tier1_carving(1, CarveBudget::default()).unwrap();
    NavWorld::from_logical_state(world.logical_state()).unwrap();
    assert!(report.publications.is_empty());
    assert_eq!(report.deferred.len(), 1);
    assert_eq!(
        report.deferred[0].reason,
        CarveFailure::Construction(CarveError::PrecisionLoss)
    );
    assert_eq!(world.view().masked_faces(A), [0]);
}
