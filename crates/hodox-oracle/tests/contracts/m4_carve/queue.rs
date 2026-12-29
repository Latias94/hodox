use super::*;

#[test]
fn twenty_clean_slate_rebuilds_and_removal_recover_the_same_arc() {
    let base = square(P::ZERO, P::splat(16.));
    let mut world = mount(base.clone());
    for step in 0..20u32 {
        let x = 1. + f64::from(step) * 0.5;
        let obstacle = DynamicObstacle::aabb(P::new(x, 4.), P::new(x + 0.5, 4.5));
        edit(&mut world, 2 + u64::from(step) * 2, Some(obstacle.clone()));
        assert!(Arc::ptr_eq(world.next_dirty_tile().unwrap().base, &base));
        assert_eq!(
            world
                .step_tier1_carving(1, CarveBudget::default())
                .unwrap()
                .publications
                .len(),
            1
        );
        let fresh = carve_tile(&base, [obstacle], CarveBudget::default()).unwrap();
        assert_eq!(
            world.logical_state().tiles[&(IslandId(0), A)]
                .overlay
                .as_ref(),
            Some(&fresh)
        );
    }
    edit(&mut world, 42, None);
    assert_eq!(
        world
            .step_tier1_carving(1, CarveBudget::default())
            .unwrap()
            .publications
            .len(),
        1
    );
    assert!(Arc::ptr_eq(
        &world.capture().tiles()[&(IslandId(0), A)],
        &base
    ));
}

#[test]
fn fully_occluded_tile_publishes_and_recovers_without_stranding_its_peer() {
    let mut world = pair();
    let base = world.capture().tiles()[&(IslandId(0), A)].clone();
    edit(
        &mut world,
        2,
        Some(DynamicObstacle::aabb(P::splat(-1.), P::new(1., 2.))),
    );
    assert_eq!(
        world
            .step_tier1_carving(2, CarveBudget::default())
            .unwrap()
            .publications
            .len(),
        1
    );
    assert_eq!(
        world.logical_state().tiles[&(IslandId(0), A)].overlay,
        Some(TileReplacement::FullyBlocked)
    );
    assert!(world.view().tile(A).unwrap().triangles().is_empty());
    assert_eq!(
        path(&world.view(), P::new(1.5, 0.25), P::new(1.75, 0.75)).0,
        SearchOutcome::Complete
    );
    edit(&mut world, 5, None);
    assert_eq!(
        world
            .step_tier1_carving(2, CarveBudget::default())
            .unwrap()
            .publications
            .len(),
        1
    );
    assert!(Arc::ptr_eq(
        &world.capture().tiles()[&(IslandId(0), A)],
        &base
    ));
    assert_eq!(world.view().seam_intervals(BORDER).unwrap(), [[0., 1.]]);
}

#[test]
fn tight_budgets_defer_and_keep_the_conservative_mask() {
    let mut world = pair();
    edit(&mut world, 3, Some(spanning()));
    let mut expected = world.logical_state();
    let default = CarveBudget::default();
    for budget in [
        CarveBudget {
            max_output_faces: 1,
            ..default
        },
        CarveBudget {
            max_pieces_per_face: 1,
            ..default
        },
        CarveBudget {
            max_limbs: 0,
            ..default
        },
    ] {
        let input = world.next_dirty_tile().unwrap();
        let group = input.group;
        assert_eq!(
            carve_dirty_tile(input, [], budget),
            Err(CarveError::BudgetExceeded)
        );
        let before = world.digest();
        let report = world.step_tier1_carving(2, budget).unwrap();
        assert!(report.deferred.iter().map(|d| d.group).eq([group]));
        assert!(report.publications.is_empty());
        pending(&world.view());
        for work in expected.dirty_queue.values_mut() {
            work.deferral_count += 1;
        }
        assert_eq!(world.logical_state(), expected);
        assert_ne!(world.digest(), before);
    }
    assert_eq!(
        world
            .step_tier1_carving(2, default)
            .unwrap()
            .publications
            .len(),
        1
    );
}

#[test]
fn huge_triangle_tiny_intrusion_touching_corners_and_overlapping_boxes() {
    let extent = 16_777_216.;
    let base = product(
        vec![P::ZERO, P::new(extent, 0.), P::splat(extent)],
        vec![[0, 1, 2]],
    );
    let touch = DynamicObstacle::aabb(P::new(-1., -1.), P::splat(-0.125));
    let default = CarveBudget::default();
    assert_eq!(
        carve_tile(&base, [touch], default),
        Ok(TileReplacement::Inherited {
            tile: base.clone(),
            origins: ReplacementFaceOrigins::Identity
        })
    );
    let needle = DynamicObstacle::aabb(P::new(0.05, 0.2999999996), P::new(0.1, 0.4));
    let profile = AgentProfile::new(0.1, 0.5, 0.5, 1.).unwrap();
    let base = Arc::new(
        NavTile2d::new(
            base.vertices().to_vec(),
            [[0, 1, 2]],
            [NavAreaId::new(3).unwrap()],
            profile,
            SOLID,
        )
        .unwrap(),
    );
    assert_eq!(
        carve_tile(
            &base,
            [needle.clone()],
            CarveBudget {
                max_limbs: 1,
                ..default
            }
        ),
        Err(CarveError::BudgetExceeded)
    );
    let mut world = mount(base);
    let mut tx = world.begin_transaction();
    tx.upsert_obstacle(ID, needle);
    tx.upsert_obstacle(
        ObstacleId(20),
        DynamicObstacle::aabb(P::new(0.15, 0.15), P::new(0.4, 0.35)),
    );
    world.commit(tx).unwrap();
    let report = world.step_tier1_carving(1, default).unwrap();
    assert_eq!(report.publications.len(), 1, "{report:?}");
    let view = world.view();
    let query = view.query();
    let filter = NavQueryFilter::new(profile, NavAreaMask::ALL);
    assert!(
        query
            .nearest_surface(P::splat(0.1999999998), P::ZERO, filter)
            .is_none()
    );
    assert!(
        query
            .nearest_surface(P::new(10., 5.), P::ZERO, filter)
            .is_some()
    );
}

#[test]
fn provisioned_queries_do_not_allocate_across_carved_seams() {
    let mut world = pair();
    edit(&mut world, 3, Some(spanning()));
    assert_eq!(
        world
            .step_tier1_carving(2, CarveBudget::default())
            .unwrap()
            .publications
            .len(),
        1
    );
    let view = world.view();
    let query = view.query();
    let mut scratch = QueryScratch::with_capacity(256, 128);
    let mut output = PathOutput::with_capacity(128);
    let mut steps = Vec::with_capacity(128);
    let mut walls = [NavWallSegment2d::default(); 64];
    let measure = allocation_counter::measure(|| {
        for height in [0.125, 0.875] {
            let (from, to) = (P::new(0.25, height), P::new(1.75, height));
            assert!(query.nearest_surface(from, P::ZERO, filter()).is_some());
            assert_eq!(
                query.find_path(from, to, filter(), WORK, &mut scratch, &mut output),
                SearchOutcome::Complete
            );
            assert_eq!(
                query.pull_funnel(&output.corridor, WORK, &mut scratch, &mut steps),
                SearchOutcome::Complete
            );
            assert_eq!(
                query.nav_raycast(from, to, filter()).outcome,
                NavRaycastOutcome::Clear
            );
            assert!(
                query
                    .collect_wall_segments(P::ZERO, P::splat(2.), filter(), &mut walls)
                    .unwrap()
                    > 0
            );
        }
    });
    assert_eq!(measure.count_total, 0);
}

#[test]
fn failed_attempts_are_charged_to_the_tier1_tile_budget() {
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    for i in 0..8 {
        let offset = P::X * f64::from(2 * i);
        tx.mount_tile(TileCoord(i, 0), square(offset, offset + P::ONE));
        let p = offset + P::splat(0.5);
        tx.upsert_obstacle(ObstacleId(i as u64), DynamicObstacle::aabb(p, p));
    }
    world.commit(tx).unwrap();
    let mut expected = world.logical_state();
    let group = world.next_dirty_tile().unwrap().group;
    let budget = CarveBudget {
        max_output_faces: 0,
        ..CarveBudget::default()
    };
    let report = world.step_tier1_carving_at(2, 1, budget).unwrap();
    assert!(report.deferred.iter().map(|d| d.group).eq([group]));
    assert!(report.publications.is_empty());
    for work in expected
        .dirty_queue
        .values_mut()
        .filter(|w| w.group == group)
    {
        work.deferral_count += 1;
    }
    assert_eq!(world.logical_state(), expected);
    assert_ne!(world.next_dirty_tile().unwrap().group, group);
}

#[test]
fn remote_extremes_are_filtered_and_overflowing_commits_are_atomic() {
    let base = square(P::ZERO, P::ONE);
    let local = DynamicObstacle::aabb(P::splat(0.5), P::splat(0.5));
    let remote = |x| DynamicObstacle::aabb(P::splat(x), P::splat(x));
    let budget = CarveBudget {
        max_limbs: 8,
        ..CarveBudget::default()
    };
    let expected = carve_tile(&base, [local.clone()], budget).unwrap();
    assert_eq!(
        carve_tile(&base, [remote(f64::MAX), local.clone()], budget).unwrap(),
        expected
    );
    let mut world = mount(base);
    let mut tx = world.begin_transaction();
    tx.upsert_obstacle(ID, remote(f64::MAX));
    let before = world.digest();
    assert_eq!(world.commit(tx), Err(TransactionError::InvalidObstacle));
    assert_eq!(world.digest(), before);
    let mut tx = world.begin_transaction();
    tx.upsert_obstacle(ID, remote(f64::MAX.next_down()));
    tx.upsert_obstacle(ObstacleId(21), local);
    world.commit(tx).unwrap();
    assert_eq!(
        world
            .step_tier1_carving(1, budget)
            .unwrap()
            .publications
            .len(),
        1
    );
    assert_eq!(
        world.logical_state().tiles[&(IslandId(0), A)].overlay,
        Some(expected)
    );
}
