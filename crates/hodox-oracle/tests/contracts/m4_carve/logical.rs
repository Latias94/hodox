use super::*;

const KEY: TileKey = (IslandId(0), A);

fn reject<V: SurfacePoint>(state: NavWorldLogicalState<V>) {
    assert!(NavWorld::from_logical_state(state).is_err());
}

#[test]
fn cannot_split_live_or_retained_dependencies_even_without_a_seam_mask() {
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, square(P::ZERO, P::ONE));
    tx.mount_tile(B, square(P::X, P::new(2., 1.)));
    world.commit(tx).unwrap();
    for obstacle in [Some(spanning()), None] {
        edit(&mut world, 2, obstacle);
        let mut state = world.logical_state();
        NavWorld2d::from_logical_state(state.clone()).unwrap();
        state.dirty_queue.get_mut(&KEY).unwrap().group = CoupledGroupId(state.next_group);
        state.next_group += 1;
        reject(state);
    }
}

#[test]
fn active_obstacle_keeps_later_independent_edits_in_one_group() {
    let mut world = pair();
    edit(&mut world, 2, Some(spanning()));
    world.step_tier1_carving(2, CarveBudget::default()).unwrap();
    let mut tx = world.begin_transaction();
    for (id, x) in [(1, 0.25), (2, 1.75)] {
        let p = P::new(x, 0.5);
        tx.upsert_obstacle(ObstacleId(id), DynamicObstacle::aabb(p, p));
    }
    world.commit(tx).unwrap();
    let mut state = world.logical_state();
    assert_eq!(
        state.dirty_queue[&KEY].group,
        state.dirty_queue[&(IslandId(0), B)].group
    );
    NavWorld2d::from_logical_state(state.clone()).unwrap();
    state.dirty_queue.get_mut(&KEY).unwrap().group = CoupledGroupId(state.next_group);
    state.next_group += 1;
    reject(state);
}

#[test]
fn orphan_and_forged_overlay_geometry_cannot_be_restored() {
    let mut world = mount(square(P::ZERO, P::ONE));
    let mut orphan = world.logical_state();
    orphan.tiles.get_mut(&KEY).unwrap().overlay = Some(TileReplacement::FullyBlocked);
    reject(orphan);
    edit(&mut world, 2, Some(DynamicObstacle::aabb(P::ZERO, P::ONE)));
    world.step_tier1_carving(1, CarveBudget::default()).unwrap();
    let mut state = world.logical_state();
    NavWorld2d::from_logical_state(state.clone()).unwrap();
    for replacement in [
        TileReplacement::Inherited {
            tile: square(P::splat(2.), P::splat(3.)),
            origins: ReplacementFaceOrigins::Identity,
        },
        TileReplacement::Surface {
            origins: ReplacementFaceOrigins::Identity,
            tile: square(P::splat(2.), P::splat(3.)),
            seams: vec![],
        },
    ] {
        state.tiles.get_mut(&KEY).unwrap().overlay = Some(replacement);
        reject(state.clone());
    }
}

#[test]
fn reject_wrong_sheet_area_or_height_on_an_otherwise_contained_triangle() {
    let triangle = |y, area, sheet| {
        Arc::new(
            NavTile3d::new(
                [Q::ZERO, Q::X, Q::Z].map(|v| v + Q::Y * y),
                [[0, 1, 2]],
                [NavAreaId::new(area).unwrap()],
                profile(),
                SOLID,
            )
            .unwrap()
            .with_surface_ids(Some(vec![SurfaceSheetId(sheet)]), None)
            .unwrap(),
        )
    };
    let mut world = mount(triangle(0., 3, 0));
    // Pure corner contact leaves the inherited face safe and unchanged.
    let p = Q::new(-0.125, 0., -0.125);
    edit(&mut world, 2, Some(DynamicObstacle::aabb(p, p)));
    world.step_tier1_carving(1, CarveBudget::default()).unwrap();
    let mut state = world.logical_state();
    NavWorld3d::from_logical_state(state.clone()).unwrap();
    for tile in [triangle(1., 3, 0), triangle(0., 4, 0), triangle(0., 3, 1)] {
        state.tiles.get_mut(&KEY).unwrap().overlay = Some(TileReplacement::Inherited {
            tile,
            origins: ReplacementFaceOrigins::Identity,
        });
        reject(state.clone());
    }
}

#[test]
fn provisional_domains_must_advance_on_change_and_never_regress() {
    let mut world = pair();
    let island = IslandId(1);
    let id = world.allocate_link_id().unwrap();
    let mut tx = world.begin_transaction();
    tx.mount_island(island, IslandPose::default());
    tx.set_link_policy(id, OffMeshLinkPolicy::Open);
    world.commit(tx).unwrap();
    world
        .set_island_pose(island, IslandPose::new(P::X, 0.).unwrap())
        .unwrap();
    let mut tx = world.begin_transaction();
    tx.set_island_pose(island, IslandPose::new(P::Y, 0.).unwrap());
    tx.set_link_policy(id, OffMeshLinkPolicy::Closed);
    tx.set_connectivity_complete(false);
    world.publish_provisional(tx).unwrap();
    let state = world.logical_state();
    NavWorld2d::from_logical_state(state.clone()).unwrap();
    for stale in [true, false] {
        for domain in 0..3 {
            let mut bad = state.clone();
            let after = bad.provisional.as_mut().unwrap();
            let offset = u64::from(!stale);
            match domain {
                0 => after.topology.0 = bad.topology.0 - offset,
                1 => after.pose.0 = bad.pose.0 - offset,
                _ => after.admission.0 = bad.admission.0 - offset,
            }
            reject(bad);
        }
    }
}
