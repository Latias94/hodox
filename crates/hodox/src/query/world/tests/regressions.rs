use super::*;
use alloc::boxed::Box;
use core::ops::ControlFlow;

const SHIP: IslandId = IslandId(7);
const WORK: QueryBudget = QueryBudget(4096);
const G: f64 = (1u64 << 53) as f64;

fn triangle(points: [DVec2; 3]) -> NavTile2d {
    NavTile2d::from_triangles(
        points,
        [[0, 1, 2]],
        profile(),
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap()
}

#[test]
fn unit_links_after_two_to_the_53_are_not_free() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    let points = [
        DVec2::ZERO,
        DVec2::Y,
        DVec2::Y * 2.,
        DVec2::Y * 3.,
        DVec2::Y * 4.,
        DVec2::Y * 5.,
        DVec2::X * 4.,
    ];
    for (i, &p) in points.iter().enumerate() {
        tx.mount_tile(
            TileCoord(i as i32, 0),
            triangle([p, p + DVec2::X * 0.25, p + DVec2::Y * 0.25]),
        );
    }
    for i in 0..5 {
        tx.create_link(
            OffMeshLinkDesc2d::new(points[i], points[i + 1])
                .bidirectional(false)
                .cost_multiplier(if i == 0 { G } else { 1. }),
            Open,
        )
        .unwrap();
    }
    let direct = tx
        .create_link(
            OffMeshLinkDesc2d::new(points[0], points[6])
                .bidirectional(false)
                .cost_multiplier((G + 2.) / 4.),
            Open,
        )
        .unwrap();
    w.commit(tx).unwrap();
    let v = w.view();
    let q = v.query();
    let mut out = PathOutput2d::with_capacity(32);
    let mut scratch = QueryScratch::with_capacity(64, 32);
    let goals = [5, 6].map(|i| {
        q.nearest_surface(points[i], DVec2::ZERO, filter())
            .unwrap()
            .location()
    });
    for (goal, expected) in goals.iter().zip([G + 4., G + 2.]) {
        assert_eq!(
            q.find_path(
                points[0],
                goal.point,
                filter(),
                WORK,
                &mut scratch,
                &mut out
            ),
            SearchOutcome::Complete
        );
        assert_eq!(out.cost, expected);
    }
    let best = q.find_path_to_any(points[0], &goals, filter(), WORK, &mut scratch, &mut out);
    assert_eq!(best.selected_goal, Some(1));
    assert_eq!(out.cost, G + 2.);
    assert_eq!(out.corridor.next_link(), Some((direct, Open)));
    // The presence of a second frame disables the Euclidean heuristic.
    let mut tx = w.begin_transaction();
    tx.mount_island(SHIP, IslandPose2d::default());
    w.commit(tx).unwrap();
    let result = w.view().query().find_path_to_any(
        points[0],
        &goals,
        filter(),
        WORK,
        &mut scratch,
        &mut out,
    );
    assert_eq!(result.selected_goal, best.selected_goal);
    assert_eq!(out.cost, G + 2.);
}

fn ship() -> NavWorld2d {
    let mut w = world();
    let mut tx = w.begin_transaction();
    tx.mount_island(SHIP, IslandPose2d::default());
    tx.mount_tile_on_island(SHIP, A, room(0.));
    w.commit(tx).unwrap();
    w
}
fn retire(w: &NavWorld2d, remount: bool) -> NavTransaction<DVec2> {
    let mut tx = w.begin_transaction();
    tx.unmount_island(SHIP);
    if remount {
        tx.mount_island(SHIP, IslandPose2d::default());
        tx.mount_tile_on_island(SHIP, A, room(0.));
    }
    tx
}
fn rejects_successor(w: &NavWorld2d, edit: impl FnOnce(&mut NavWorldLogicalState<DVec2>)) {
    let mut before = w.logical_state();
    let mut after = before.clone();
    after.topology.0 += 1;
    after.pose.0 += 1;
    edit(&mut after);
    assert!(!before.valid_island_successor(&after));
    before.provisional = Some(Box::new(after));
    assert!(matches!(
        NavWorld2d::from_logical_state(before),
        Err(TransactionError::InvalidLogicalState)
    ));
}
#[test]
fn retired_slot_cannot_be_resurrected_or_forgotten_on_topology_change() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = ship();
    let first = w.logical_state().islands[&SHIP];
    let tx = retire(&w, false);
    w.commit(tx).unwrap();
    assert_eq!(
        w.logical_state().retired_islands[&SHIP],
        IslandIncarnation(1)
    );
    rejects_successor(&w, |s| {
        s.retired_islands.remove(&SHIP);
        s.islands.insert(SHIP, first);
    });
    rejects_successor(&w, |s| {
        s.retired_islands.remove(&SHIP);
    });
    rejects_successor(&w, |s| {
        s.retired_islands.insert(SHIP, IslandIncarnation(0));
    });
}
#[test]
fn topology_and_global_motion_cannot_hide_pose_or_incarnation_regression() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = ship();
    w.set_island_pose(SHIP, IslandPose2d::new(DVec2::X, 0.).unwrap())
        .unwrap();
    rejects_successor(&w, |s| {
        s.islands.get_mut(&SHIP).unwrap().pose_revision = PoseRevision(0)
    });
    rejects_successor(&w, |s| {
        s.islands.get_mut(&SHIP).unwrap().pose = IslandPose2d::default()
    });
    rejects_successor(&w, |s| {
        s.islands.get_mut(&SHIP).unwrap().incarnation = IslandIncarnation(0)
    });
}
fn safety_during_retirement(remount: bool) {
    let mut w = ship();
    let tx = retire(&w, remount);
    let token = w.publish_provisional(tx).unwrap();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ObstacleId(1), obstacle(CENTER).on_island(SHIP));
    w.commit(tx).unwrap();
    assert!(!w.logical_state().face_masks[&(SHIP, A)].is_empty());
    assert_eq!(w.provisional_view().unwrap().dirty_tile_count(), 0);
    restore(&w);
    w.finalize_provisional(&token).unwrap();
    assert!(w.logical_state().obstacles.is_empty());
    assert_eq!(
        w.view().island(SHIP).map(|i| i.incarnation),
        remount.then_some(IslandIncarnation(2))
    );
}
#[test]
fn unmounted_candidate_cannot_veto_prior_safety() {
    let _guard = DeterministicFpGuard::enter();
    safety_during_retirement(false);
}
#[test]
fn remounted_candidate_does_not_inherit_prior_hazard() {
    let _guard = DeterministicFpGuard::enter();
    safety_during_retirement(true);
}
#[test]
fn moving_away_clears_surviving_source_but_removal_spares_new_occupant() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = ship();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ObstacleId(1), obstacle(CENTER));
    tx.upsert_obstacle(ObstacleId(2), obstacle(CENTER).on_island(SHIP));
    w.commit(tx).unwrap();
    let mut tx = retire(&w, true);
    let fresh = obstacle(DVec2::ONE).on_island(SHIP);
    tx.upsert_obstacle(ObstacleId(2), fresh.clone());
    let token = w.publish_provisional(tx).unwrap();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ObstacleId(1), obstacle(CENTER).on_island(SHIP));
    tx.remove_obstacle(ObstacleId(2));
    w.commit(tx).unwrap();
    restore(&w);
    w.finalize_provisional(&token).unwrap();
    assert_eq!(
        w.logical_state().obstacles,
        BTreeMap::from([(ObstacleId(2), fresh)])
    );
}

fn seam(interval: [f64; 2]) -> CanonicalSeam {
    CanonicalSeam {
        border: 1,
        interval,
        sheet: SurfaceSheetId(0),
        provenance: SeamProvenance::ExplicitBorderContract(1),
        outgoing: SeamHeightProfile::flat(0.).unwrap(),
        incoming: SeamHeightProfile::flat(0.).unwrap(),
    }
}
fn coupled() -> NavWorld2d {
    let mut w = world();
    let mut tx = w.begin_transaction();
    tx.mount_tile(B, room(8.));
    tx.register_seam(SeamBinding {
        tile_a: A,
        edge_a: (0, 1),
        tile_b: B,
        edge_b: (1, 2),
        seam: seam([0., 1.]),
    });
    tx.upsert_obstacle(ObstacleId(1), obstacle(DVec2::new(1., 7.)));
    w.commit(tx).unwrap();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ObstacleId(1), obstacle(DVec2::new(15., 1.)));
    w.commit(tx).unwrap();
    assert_eq!(w.view().dirty_tile_count(), 2);
    assert_eq!(w.view().dirty_group_count(), 1);
    w
}
#[test]
fn inherited_rotated_and_renumbered_edges_fail_locally_and_on_restore() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = coupled();
    let group = w.next_dirty_tile().unwrap().group;
    let token = w.issue_publication_token();
    for (triangles, parents) in [
        ([[1, 2, 0], [0, 2, 3]], [0, 1]),
        ([[0, 2, 3], [0, 1, 2]], [1, 0]),
    ] {
        let tile = NavTile2d::from_triangles(
            room(0.).vertices().to_vec(),
            triangles,
            profile(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap();
        let bad = TileReplacement::Inherited {
            tile: Arc::new(tile),
            origins: ReplacementFaceOrigins::Parents(Arc::from(parents)),
        };
        assert_eq!(
            w.stage_tile_replacement(&token, group, (STATIC, A), bad.clone()),
            Err(TransactionError::Surface(SurfaceError::InvalidSeam))
        );
        let mut state = w.logical_state();
        state.dirty_queue.get_mut(&(STATIC, A)).unwrap().staged = Some(bad.clone());
        assert!(NavWorld2d::from_logical_state(state).is_err());
        let mut state = w.logical_state();
        state.tiles.get_mut(&(STATIC, A)).unwrap().overlay = Some(bad);
        assert!(NavWorld2d::from_logical_state(state).is_err());
    }
    carve(&mut w);
}
#[test]
fn joint_seam_failure_reopens_every_staged_member() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = coupled();
    let group = w.next_dirty_tile().unwrap().group;
    let token = w.issue_publication_token();
    let peer = TileReplacement::Surface {
        tile: Arc::new(triangle([
            DVec2::new(8., 0.),
            DVec2::new(16., 8.),
            DVec2::new(8., 8.),
        ])),
        origins: ReplacementFaceOrigins::Parents(Arc::from([1])),
        seams: vec![ReplacementSeam {
            border: 1,
            edge: (0, 2),
            interval: [0., 1.],
        }],
    };
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ObstacleId(2), obstacle(DVec2::new(1., 7.)));
    w.commit(tx).unwrap();
    assert!(!w.validate_publication_token(&token));
    let token = w.issue_publication_token();
    let group2 = w.next_dirty_tile().unwrap().group;
    assert_ne!(group, group2);
    let missing = TileReplacement::Surface {
        tile: Arc::new(triangle([DVec2::ZERO, DVec2::X * 8., DVec2::splat(8.)])),
        origins: ReplacementFaceOrigins::Identity,
        seams: vec![],
    };
    assert_eq!(
        w.stage_tile_replacement(&token, group2, (STATIC, A), missing),
        Ok(None)
    );
    assert_eq!(
        w.stage_tile_replacement(&token, group2, (STATIC, B), peer),
        Err(TransactionError::Surface(SurfaceError::InvalidSeam))
    );
    assert!(
        w.logical_state()
            .dirty_queue
            .values()
            .all(|w| w.staged.is_none())
    );
    assert_eq!(w.logical_state().face_masks.len(), 2);
    carve(&mut w);
}

#[test]
fn rounded_one_third_does_not_admit_a_point_at_exact_one_third() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    let end = DVec2::X * 3.;
    tx.mount_tile(A, triangle([DVec2::ZERO, end, DVec2::Y]));
    tx.mount_tile(B, triangle([end, DVec2::ZERO, -DVec2::Y]));
    tx.register_seam(SeamBinding {
        tile_a: A,
        edge_a: (0, 0),
        tile_b: B,
        edge_b: (0, 0),
        seam: seam([0., 1. / 3.]),
    });
    let id = tx
        .create_link(OffMeshLinkDesc2d::new(DVec2::X, DVec2::Y), Open)
        .unwrap();
    w.commit(tx).unwrap();
    let v = w.view();
    assert_eq!(v.link(id).unwrap().incident_faces[0].len(), 1);
    let q = v.query();
    let mut hits = [q.nearest_surface(DVec2::X, DVec2::ZERO, filter()).unwrap(); 2];
    assert_eq!(
        q.collect_incident_surfaces(DVec2::X, DVec2::ZERO, filter(), &mut hits),
        Ok(1)
    );
    assert_eq!(
        q.collect_incident_surfaces(DVec2::X * 0.5, DVec2::ZERO, filter(), &mut hits),
        Ok(2)
    );
    let portal = v
        .root
        .portal(v.root.key((STATIC, A), 0), 0, &filter())
        .unwrap();
    assert_eq!(
        portal.crossing_interval(DVec2::ONE, DVec2::new(1., -1.), DVec2::ZERO, end),
        None
    );
}

#[test]
fn rounded_motion_cannot_overspend_or_report_a_stall_as_complete() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, room(G));
    w.commit(tx).unwrap();
    let v = w.view();
    let q = v.query();
    let start = q
        .nearest_surface(DVec2::new(G, 6.), DVec2::ZERO, filter())
        .unwrap()
        .location();
    for (requested, actual) in [(1., 0.), (1.25, 0.), (3., 2.), (2., 2.), (0., 0.)] {
        let r = q.move_along_surface(
            SurfaceMotionRequest::stop(start, DVec2::X * requested, WORK),
            filter(),
            &mut QueryScratch::default(),
            &mut [SurfaceVisit::default(); 2],
        );
        assert_eq!(r.location.point - start.point, DVec2::X * actual);
        assert_eq!(r.remaining_distance, requested - actual);
        assert_eq!(
            r.outcome,
            if actual == requested {
                SurfaceMotionOutcome::Complete
            } else {
                SurfaceMotionOutcome::StoppedAtWall
            }
        );
    }
}
#[test]
fn consumed_diagonal_entry_is_representable_on_destination() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(
        A,
        NavTile2d::from_triangles(
            [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y].map(|p| p * 2. + DVec2::X * G),
            [[0, 1, 2], [0, 2, 3]],
            profile(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap(),
    );
    w.commit(tx).unwrap();
    let mut route = path(&w, DVec2::new(G, 2.), DVec2::new(G + 2., 0.), filter()).corridor;
    assert!(route.advance_to_visit(1));
    assert_eq!(
        PathCorridor::rebind(&route.export_state(), &w.view(), filter()).unwrap(),
        route
    );
}
#[test]
fn repriced_suffix_is_immediately_usable_and_rebindable() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let start = DVec2::new(6., 1.);
    let mut route = path(&w, start, DVec2::new(1., 6.), filter()).corridor;
    let mut tx = w.begin_transaction();
    tx.set_face_area(base(1), other());
    w.commit(tx).unwrap();
    let v = w.view();
    let f = filter().with_area_cost(other(), 2.).unwrap();
    let here = SurfaceLocation {
        key: route.current_surface().unwrap(),
        point: start + DVec2::Y,
    };
    assert_eq!(
        route.move_position(here, &[], &v, f),
        CorridorMoveOutcome::CostChanged
    );
    assert_eq!(route.revalidate(&v, f), CorridorStatus::Valid);
    let mut steps = Vec::with_capacity(8);
    assert_eq!(
        v.query().pull_funnel_from(
            here,
            &route,
            8,
            WORK,
            &mut QueryScratch::with_capacity(8, 8),
            &mut steps
        ),
        SearchOutcome::Complete
    );
    assert_eq!(steps.first(), Some(&NavPathStep::Surface(here.point)));
    assert_eq!(
        PathCorridor::rebind(&route.export_state(), &v, f).unwrap(),
        route
    );
}
#[test]
fn rebind_into_preserves_visit_storage_across_success_and_failure() {
    let _guard = DeterministicFpGuard::enter();
    let (w, _) = linked();
    let route = path(&w, CENTER, CENTER + DVec2::X * 12., filter()).corridor;
    let mut state = route.export_state();
    let mut target = PathCorridor::default();
    target.reserve_for(24, 2);
    let ptr = target.visits.as_ptr();
    for status in [
        CorridorStatus::Valid,
        CorridorStatus::TopologyChanged,
        CorridorStatus::Valid,
    ] {
        assert_eq!(target.rebind_into(&state, &w.view(), filter()), status);
        assert_eq!(target.visits.as_ptr(), ptr);
        assert!(target.visits.capacity() >= 24);
        if status == CorridorStatus::Valid {
            assert_eq!(target, route);
        } else {
            assert!(target.is_empty());
        }
        state.visits[0].product[0] ^= 1;
    }
}
#[test]
fn zero_radius_finds_wall_and_reaches_shared_edge_at_one_over_49() {
    let _guard = DeterministicFpGuard::enter();
    for shared in [false, true] {
        let mut w = NavWorld2d::new();
        let mut tx = w.begin_transaction();
        let mut faces = vec![[0, 1, 2]];
        if shared {
            faces.push([1, 0, 3]);
        }
        tx.mount_tile(
            A,
            NavTile2d::from_triangles(
                [DVec2::ZERO, DVec2::X * 49., DVec2::Y, -DVec2::Y],
                faces,
                profile(),
                WallClearanceConvention::SolidBoundary,
            )
            .unwrap(),
        );
        w.commit(tx).unwrap();
        let v = w.view();
        let q = v.query();
        let start = q
            .nearest_surface(DVec2::X, DVec2::ZERO, filter())
            .unwrap()
            .location();
        let mut scratch = QueryScratch::for_sampling(2);
        let wall = q.distance_to_wall(start, 0., filter(), WORK, &mut scratch);
        assert_eq!(wall.distance, (!shared).then_some(0.));
        assert_eq!(wall.point, (!shared).then_some(DVec2::X));
        let mut count = 0;
        assert_eq!(
            q.visit_reachable_in_radius(start, 0., filter(), WORK, &mut scratch, |_, d| {
                assert_eq!(d, 0.);
                count += 1;
                ControlFlow::Continue(())
            }),
            LocalQueryOutcome::Complete
        );
        assert_eq!(count, if shared { 2 } else { 1 });
    }
}
#[test]
fn smallest_subnormal_double_area_still_samples_interior() {
    let _guard = DeterministicFpGuard::enter();
    let d = f64::from_bits((1023 - 537) << 52);
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, triangle([DVec2::ZERO, DVec2::X * d, DVec2::Y * d]));
    w.commit(tx).unwrap();
    let v = w.view();
    let q = v.query();
    let start = q
        .nearest_surface(DVec2::ZERO, DVec2::ZERO, filter())
        .unwrap()
        .location();
    let mut out = [start; 4];
    let r = q.sample_reachable_in_radius(
        start,
        1.,
        filter(),
        WORK,
        &mut QueryScratch::for_sampling(1),
        42,
        &mut out,
    );
    assert_eq!(r.count, out.len());
    assert!(
        out.iter()
            .all(|s| s.point.x > 0. && s.point.y > 0. && s.point.x + s.point.y < d)
    );
}
#[test]
fn next_tick_serves_independent_tile_after_carve_budget_failure() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let mut tx = w.begin_transaction_at(0);
    tx.mount_tile(B, room(12.));
    tx.upsert_obstacle(ObstacleId(1), obstacle(CENTER));
    tx.upsert_obstacle(
        ObstacleId(2),
        DynamicObstacle2d::aabb(DVec2::new(11., -1.), DVec2::new(21., 9.)),
    );
    w.commit(tx).unwrap();
    assert_eq!(w.view().dirty_group_count(), 2);
    let budget = CarveBudget {
        max_output_faces: 0,
        ..Default::default()
    };
    let first = w.step_tier1_carving_at(1, 1, budget).unwrap();
    assert_eq!(first.deferred[0].tile, (STATIC, A));
    assert_eq!(
        first.deferred[0].reason,
        CarveFailure::Construction(CarveError::BudgetExceeded)
    );
    let mut copy = restore(&w);
    for branch in [&mut w, &mut copy] {
        assert_eq!(branch.next_dirty_tile().unwrap().key, (STATIC, B));
        let second = branch.step_tier1_carving_at(2, 1, budget).unwrap();
        assert_eq!(second.publications.len(), 1);
        assert!(second.deferred.is_empty());
        assert_eq!(branch.view().dirty_group_count(), 1);
        assert_eq!(branch.next_dirty_tile().unwrap().key, (STATIC, A));
    }
    assert_eq!(copy.digest(), w.digest());
}
#[test]
fn custom_deferral_counts_the_whole_group_and_keeps_mask_order() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = coupled();
    let before = w.digest();
    assert_eq!(
        w.logical_state().seam_masks,
        BTreeSet::from([((STATIC, 1), 0)])
    );
    w.step_dirty_queue(1, 1, |_| BuildStepResult::Deferred)
        .unwrap();
    let state = w.logical_state();
    assert!(state.dirty_queue.values().all(|p| p.deferral_count == 1));
    assert_ne!(before, w.digest());
    let restored = restore(&w);
    for _ in 0..8 {
        assert_eq!(restored.view().dirty_group_count(), 1);
        assert_eq!(restored.digest(), w.digest());
    }
    carve(&mut w);
    assert_eq!(w.view().dirty_group_count(), 0);
    assert!(w.logical_state().seam_masks.is_empty());
    restore(&w);
}
#[test]
fn stale_surface_cannot_relabel_or_clear_reused_occupants() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = ship();
    let old = w.root.key((SHIP, A), 0);
    let mut tx = retire(&w, true);
    tx.set_surface_area(old, other());
    assert_eq!(w.commit(tx), Err(TransactionError::InvalidSurface));
    let tx = retire(&w, true);
    w.commit(tx).unwrap();
    let current = w.root.key((SHIP, A), 0);
    let mut tx = w.begin_transaction();
    tx.set_surface_area(current, other());
    w.commit(tx).unwrap();
    for clear in [true, false] {
        let mut tx = w.begin_transaction();
        if clear {
            tx.clear_surface_area(old);
        } else {
            tx.set_surface_area(old, NavAreaId::DEFAULT);
        }
        assert_eq!(w.commit(tx), Err(TransactionError::InvalidSurface));
        assert_eq!(w.view().effective_area(current), Some(other()));
    }
    let mut tx = w.begin_transaction();
    tx.mount_tile_on_island(SHIP, A, room(1.));
    tx.clear_surface_area(current);
    assert_eq!(w.commit(tx), Err(TransactionError::InvalidSurface));
    let tx = retire(&w, false);
    w.commit(tx).unwrap();
    let mut tx = w.begin_transaction();
    tx.set_surface_area(current, other());
    assert_eq!(w.commit(tx), Err(TransactionError::InvalidSurface));
}
#[test]
fn surface_area_edits_follow_child_origin_and_transaction_order() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ObstacleId(1), obstacle(CENTER));
    w.commit(tx).unwrap();
    carve(&mut w);
    let child = w.root.key((STATIC, A), 3);
    let parent = w.view().base_face(child).unwrap();
    let mut tx = w.begin_transaction();
    tx.set_surface_area(child, other());
    w.commit(tx).unwrap();
    assert_eq!(w.view().base_face_area(parent), Some(other()));
    let mut tx = w.begin_transaction();
    tx.set_face_area(parent, other());
    tx.clear_surface_area(child);
    w.commit(tx).unwrap();
    assert!(w.logical_state().area_overrides.is_empty());
}

#[test]
fn repricing_a_pending_link_refreshes_both_saved_rates() {
    let _guard = DeterministicFpGuard::enter();
    let (w, id) = linked();
    let v = w.view();
    let mut route = path(&w, CENTER, CENTER + DVec2::X * 12., filter()).corridor;
    let here = SurfaceLocation {
        key: route.current_surface().unwrap(),
        point: CENTER,
    };
    let f = filter().with_area_cost(NavAreaId::DEFAULT, 3.).unwrap();
    assert_eq!(
        route.move_position(here, &[], &v, f),
        CorridorMoveOutcome::CostChanged
    );
    assert_eq!(route.next_link(), Some((id, Open)));
    assert_eq!(route.revalidate(&v, f), CorridorStatus::Valid);
    assert_eq!(
        PathCorridor::rebind(&route.export_state(), &v, f).unwrap(),
        route
    );
}

#[test]
fn moving_an_unchanged_pose_revision_or_adding_history_needs_world_revisions() {
    let _guard = DeterministicFpGuard::enter();
    let w = ship();
    let before = w.logical_state();
    let mut after = before.clone();
    after
        .retired_islands
        .insert(IslandId(8), IslandIncarnation(1));
    assert!(!before.valid_island_successor(&after));
    after.topology.0 += 1;
    assert!(before.valid_island_successor(&after));
    let moved = after.islands.get_mut(&SHIP).unwrap();
    moved.pose_revision.0 += 1;
    moved.pose = IslandPose2d::new(DVec2::X, 0.).unwrap();
    assert!(!before.valid_island_successor(&after));
    after.pose.0 += 1;
    assert!(before.valid_island_successor(&after));
}
