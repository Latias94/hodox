use super::*;

#[test]
fn interior_box_preserves_horizontal_vertical_and_diagonal_seams() {
    for (side, other) in [(0, -P::Y), (1, P::ONE), (2, -P::X)] {
        let points = [P::ZERO, P::X, P::Y];
        let mut world = NavWorld2d::new();
        let mut tx = world.begin_transaction();
        tx.mount_tile(A, product(points.to_vec(), vec![[0, 1, 2]]));
        tx.mount_tile(
            B,
            product(
                vec![points[(side + 1) % 3], points[side], other],
                vec![[0, 1, 2]],
            ),
        );
        let mut binding = pair().logical_state().seams[&(IslandId(0), BORDER)].clone();
        binding.edge_a = (0, side as u8);
        binding.edge_b = (0, 0);
        tx.register_seam(binding);
        let p = P::splat(0.25);
        tx.upsert_obstacle(ID, DynamicObstacle::aabb(p, p));
        world.commit(tx).unwrap();
        let report = world
            .step_tier1_carving_at(2, 1, CarveBudget::default())
            .unwrap();
        assert!(report.deferred.is_empty(), "{side}: {report:?}");
        assert_eq!(report.publications.len(), 1);
        let view = world.view();
        assert_eq!(view.seam_intervals(BORDER).unwrap(), [[0., 1.]]);
        assert!(view.query().nearest_surface(p, P::ZERO, filter()).is_none());
        let mid = (points[side] + points[(side + 1) % 3]) * 0.5;
        let a = mid + (points[(side + 2) % 3] - mid) * 0.0625;
        let b = mid + (other - mid) * 0.0625;
        assert_eq!(
            view.query().nav_raycast(a, b, filter()).outcome,
            NavRaycastOutcome::Clear
        );
    }
}

fn stepped_pair() -> NavWorld3d {
    let mut world = NavWorld3d::new();
    let mut tx = world.begin_transaction();
    for (coord, origin) in [(A, Q::Y * 0.25), (B, Q::X)] {
        tx.mount_tile(
            coord,
            product(
                [Q::ZERO, Q::X, Q::X + Q::Z, Q::Z]
                    .map(|p| origin + p)
                    .to_vec(),
                TRIANGLES.to_vec(),
            ),
        );
    }
    let mut binding = pair().logical_state().seams[&(IslandId(0), BORDER)].clone();
    binding.seam.outgoing = SeamHeightProfile::new(vec![(0., 0.25), (1., 0.25)]).unwrap();
    tx.register_seam(binding);
    world.commit(tx).unwrap();
    world
}

#[test]
fn one_sided_height_cut_stages_and_publishes_both_ends_together() {
    for unrelated in [false, true] {
        let mut world = stepped_pair();
        if unrelated {
            let mut tx = world.begin_transaction();
            let p = Q::new(1.75, 0., 0.5);
            tx.upsert_obstacle(ObstacleId(1), DynamicObstacle::aabb(p, p));
            world.commit(tx).unwrap();
        }
        edit(
            &mut world,
            3,
            Some(DynamicObstacle::aabb(
                Q::new(0.9375, 0.625, 0.4375),
                Q::new(1.0625, 1., 0.5625),
            )),
        );
        let state = world.logical_state();
        let group = |c| state.dirty_queue[&(IslandId(0), c)].group;
        assert_eq!(group(A), group(B));
        let first = world
            .step_tier1_carving_at(4, 1, CarveBudget::default())
            .unwrap();
        assert!(first.deferred.is_empty() && first.publications.is_empty());
        assert!(world.view().seam_intervals(BORDER).unwrap().is_empty());
        let mut world = NavWorld3d::from_logical_state(world.logical_state()).unwrap();
        let report = world
            .step_tier1_carving_at(5, 1, CarveBudget::default())
            .unwrap();
        assert_eq!(report.publications.len(), 1, "{report:?}");
        assert_eq!(
            report.publications[0]
                .changes
                .static_tiles()
                .collect::<Vec<_>>(),
            [A, B]
        );
        let view = world.view();
        assert!(view.has_overlay(B));
        assert_eq!(
            view.seam_intervals(BORDER).unwrap(),
            [[0., 0.3125], [0.6875, 1.]]
        );
        for z in [0.125, 0.5, 0.875] {
            let a = Q::new(0.5, 0.25, z);
            let b = Q::new(1.5, 0., z);
            for (from, to) in [(a, b), (b, a)] {
                let outcome = view.query().nav_raycast(from, to, filter()).outcome;
                assert_eq!(
                    outcome,
                    if z == 0.5 {
                        NavRaycastOutcome::Hit
                    } else {
                        NavRaycastOutcome::Clear
                    }
                );
            }
        }
        let mut world = NavWorld3d::from_logical_state(world.logical_state()).unwrap();
        edit(&mut world, 6, None);
        let report = world
            .step_tier1_carving_at(7, 2, CarveBudget::default())
            .unwrap();
        assert_eq!(report.publications.len(), 1);
        assert_eq!(world.view().seam_intervals(BORDER).unwrap(), [[0., 1.]]);
        assert_eq!(world.view().has_overlay(B), unrelated);
    }
}

#[test]
fn retiring_and_restoring_a_binding_releases_and_rebuilds_the_split_peer() {
    let mut world = stepped_pair();
    let seam = world.logical_state().seams[&(IslandId(0), BORDER)].clone();
    edit(
        &mut world,
        2,
        Some(DynamicObstacle::aabb(
            Q::new(0.9375, 0.625, 0.4375),
            Q::new(1.0625, 1., 0.5625),
        )),
    );
    world.step_tier1_carving(2, CarveBudget::default()).unwrap();
    assert!(world.view().has_overlay(B));
    let mut tx = world.begin_transaction();
    tx.remove_seam(BORDER);
    world.commit(tx).unwrap();
    let mut world = NavWorld3d::from_logical_state(world.logical_state()).unwrap();
    assert!(!world.view().has_overlay(B));
    let mut tx = world.begin_transaction();
    tx.register_seam(seam);
    world.commit(tx).unwrap();
    let mut world = NavWorld3d::from_logical_state(world.logical_state()).unwrap();
    let report = world.step_tier1_carving(2, CarveBudget::default()).unwrap();
    assert_eq!(report.publications.len(), 1);
    assert_eq!(
        world.view().seam_intervals(BORDER).unwrap(),
        [[0., 0.3125], [0.6875, 1.]]
    );
}
