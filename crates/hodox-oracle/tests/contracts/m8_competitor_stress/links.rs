use super::*;

const FAR: TileCoord = TileCoord(5, 0);
const BOX: ObstacleId = ObstacleId(1);
fn obstacle(p: DVec2, radius: f64) -> DynamicObstacle2d {
    let mut o = DynamicObstacle2d::aabb(p, p);
    o.padding = radius - PROFILE.radius();
    o
}
fn rebuild(w: &mut NavWorld2d) {
    assert_eq!(
        w.step_tier1_carving(1, CarveBudget::default())
            .unwrap()
            .publications
            .len(),
        1
    );
    assert!(w.next_dirty_tile().is_none());
}
fn crossing(w: &NavWorld2d, id: OffMeshLinkId, a: DVec2, b: DVec2, pairs: usize) {
    let v = w.view();
    let open = pairs != 0;
    assert_eq!(v.regional_graph().portals().len(), 2 * pairs);
    for (from, to) in [(a, b), (b, a)] {
        let (status, out) = path(&v, from, to);
        if open {
            assert_eq!(status, SearchOutcome::Complete);
            let [
                NavPathStep::Surface(first),
                NavPathStep::OffMeshLink {
                    id: key,
                    start,
                    end,
                    ..
                },
                NavPathStep::Surface(last),
            ] = &out.steps[..]
            else {
                panic!("missing traversal: {:?}", out.steps)
            };
            assert_eq!((*key, *start, *end), (id, from, to));
            assert_eq!((*first, *last), (from, to));
        } else {
            assert!(matches!(
                status,
                SearchOutcome::Unreachable | SearchOutcome::Unknown
            ));
            assert!(out.corridor.is_empty() && out.steps.is_empty());
        }
    }
}

#[test]
fn recast_113_dormant_departure_tracks_carved_faces() {
    let _guard = DeterministicFpGuard::enter();
    let bundle = banks();
    let mut w = cook::mount_bundle_2d(&bundle).unwrap();
    let id = w.allocate_link_id().unwrap();
    let a = DVec2::new(0.25, 0.125);
    let desc = OffMeshLinkDesc2d::new(a, a + DVec2::X * 5.).max_snap_distance(0.01);
    let mut tx = w.begin_transaction();
    tx.unmount_tile(FAR);
    tx.upsert_link(id, desc, OffMeshLinkPolicy::Open);
    w.commit(tx).unwrap();
    let old = w.logical_state().links[&id]
        .binding
        .as_ref()
        .unwrap()
        .incident_faces[0][0];
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(BOX, obstacle(DVec2::new(0.875, 0.125), 0.375));
    w.commit(tx).unwrap();
    rebuild(&mut w);
    let hit = w
        .view()
        .query()
        .nearest_surface(a, DVec2::ZERO, FILTER)
        .unwrap();
    assert_ne!(old, hit.key);
    let link = w.logical_state().links[&id].clone();
    let binding = link.binding.as_ref().unwrap();
    assert_eq!(binding.state, LinkBindingState::WaitingForDestination);
    assert_eq!(&*binding.incident_faces[0], &[old]);
    assert!(binding.incident_faces[1].is_empty());
    assert_eq!(w.view().base_face(hit.key).unwrap().face, 0);
    assert_eq!(binding.local_points, [a, DVec2::ZERO]);
    let mut w = roundtrip(&w, &bundle);
    let root = w.capture();
    let mut tx = w.begin_transaction();
    tx.upsert_link(id, desc, OffMeshLinkPolicy::Open);
    assert!(w.commit(tx).unwrap().changes.links.is_empty());
    assert!(Arc::ptr_eq(&root, &w.capture()));
}

#[test]
fn recast_139_195_link_masks_carves_and_recovers_through_delta() {
    let _guard = DeterministicFpGuard::enter();
    let bundle = banks();
    let [a, b] = [0., 5.].map(|x| DVec2::new(x + 0.5, 0.5));
    for (p, key) in [(a, A), (b, FAR)] {
        for full in [false, true] {
            let mut w = cook::mount_bundle_2d(&bundle).unwrap();
            let id = w.allocate_link_id().unwrap();
            let mut tx = w.begin_transaction();
            tx.upsert_link(
                id,
                OffMeshLinkDesc2d::new(a, b).max_snap_distance(0.01),
                OffMeshLinkPolicy::Open,
            );
            w.commit(tx).unwrap();
            crossing(&w, id, a, b, 4);
            let mut tx = w.begin_transaction();
            tx.upsert_obstacle(BOX, obstacle(p, if full { 1. } else { 0.375 }));
            w.commit(tx).unwrap();
            assert!(!w.view().masked_faces(key).is_empty());
            crossing(&w, id, a, b, 0);
            w = roundtrip(&w, &bundle);
            let before = cook::export_checkpoint_2d(&w, &bundle).unwrap();
            rebuild(&mut w);
            let state = w.logical_state();
            assert_eq!(
                matches!(
                    state.tiles[&(IslandId(0), key)].overlay,
                    Some(hodox::TileReplacement::FullyBlocked)
                ),
                full
            );
            crate::assert_no_crossings(&w.view(), id);
            crossing(&w, id, a, b, 0);
            let after = cook::export_checkpoint_2d(&w, &bundle).unwrap();
            let bytes = cook::compute_delta(&before, &after).encode().unwrap();
            let applied =
                cook::apply_delta(&before, &cook::SparseDelta::decode(&bytes).unwrap()).unwrap();
            assert_eq!(applied.encode().unwrap(), after.encode().unwrap());
            let digest = w.digest();
            w = cook::restore_checkpoint_2d(&applied, &bundle).unwrap();
            assert_eq!(w.digest(), digest);
            w = roundtrip(&w, &bundle);
            let mut tx = w.begin_transaction();
            tx.remove_obstacle(BOX);
            w.commit(tx).unwrap();
            rebuild(&mut w);
            crossing(&roundtrip(&w, &bundle), id, a, b, 4);
        }
    }
}

#[test]
fn recast_400_797_exact_link_vertices_survive_variant_switches() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let id = w.allocate_link_id().unwrap();
    let mut tx = w.begin_transaction();
    for (key, x) in [(A, 0.), (FAR, 5.)] {
        let mut package = TilePackage2d::new(tile(square(x), QUAD));
        package
            .variants
            .insert(TileVariantId(1), tile(square(x), [[1, 2, 3]]));
        tx.mount_tile(key, package);
    }
    let (a, b) = (DVec2::ZERO, DVec2::X * 5.);
    tx.upsert_link(
        id,
        OffMeshLinkDesc2d::new(a, b).max_snap_distance(0.),
        OffMeshLinkPolicy::Open,
    );
    w.commit(tx).unwrap();
    crossing(&w, id, a, b, 4);
    for key in [A, FAR] {
        for variant in [1, 0] {
            let mut tx = w.begin_transaction();
            tx.set_tile_variant(key, TileVariantId(variant));
            w.commit(tx).unwrap();
            assert_eq!(
                w.logical_state().links[&id].binding.as_ref().unwrap().state
                    != hodox::LinkBindingState::Active,
                variant == 1
            );
            crossing(&w, id, a, b, if variant == 0 { 4 } else { 0 });
        }
    }
}

#[test]
fn recast_237_501_859_zero_tile_obstacles_never_queue() {
    let _guard = DeterministicFpGuard::enter();
    let bundle = banks();
    let mut w = cook::mount_bundle_2d(&bundle).unwrap();
    for value in [Some(30.), Some(-30.), None] {
        let mut tx = w.begin_transaction();
        let o = value.map(|x| obstacle(DVec2::splat(x), 1.));
        if let Some(o) = o.clone() {
            tx.upsert_obstacle(BOX, o);
        } else {
            tx.remove_obstacle(BOX);
        }
        w.commit(tx).unwrap();
        w = roundtrip(&w, &bundle);
        assert_eq!(w.logical_state().obstacles.get(&BOX), o.as_ref());
        assert!(w.logical_state().dirty_queue.is_empty());
        assert!(
            w.step_tier1_carving(1, CarveBudget::default())
                .unwrap()
                .publications
                .is_empty()
        );
    }
}

#[test]
fn recast_113_dormant_snaps_follow_variants_and_replacements() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let id = w.allocate_link_id().unwrap();
    let mut package = TilePackage2d::new(tile(square(0.), QUAD));
    package
        .variants
        .insert(TileVariantId(1), tile(square(0.375), QUAD));
    let a = DVec2::new(0.25, 0.125);
    let b = a + DVec2::X * 5.;
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, package);
    tx.upsert_link(id, OffMeshLinkDesc2d::new(a, b), OffMeshLinkPolicy::Open);
    w.commit(tx).unwrap();
    for x in [0.375, 0.5] {
        let mut tx = w.begin_transaction();
        if x == 0.375 {
            tx.set_tile_variant(A, TileVariantId(1));
        } else {
            tx.mount_tile(A, tile(square(x), QUAD));
        }
        assert_eq!(w.commit(tx).unwrap().changes.links, [id]);
        let state = w.logical_state();
        let link = &state.links[&id];
        assert!(
            link.binding.as_ref().unwrap().state == hodox::LinkBindingState::WaitingForDestination
        );
        assert_eq!(
            link.binding.as_ref().unwrap().local_points,
            [DVec2::new(x, a.y), DVec2::ZERO]
        );
    }
    let mut tx = w.begin_transaction();
    tx.mount_tile(FAR, tile(square(5.), QUAD));
    w.commit(tx).unwrap();
    crossing(&w, id, DVec2::new(0.5, a.y), b, 1);
}

#[test]
fn replacing_a_bound_link_requires_two_snaps_and_is_atomic() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let id = w.allocate_link_id().unwrap();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, tile(square(0.), QUAD));
    let desc = OffMeshLinkDesc2d::new(DVec2::ZERO, DVec2::ONE);
    tx.upsert_link(id, desc, OffMeshLinkPolicy::Open);
    w.commit(tx).unwrap();
    let original = w.capture();
    let mut tx = w.begin_transaction();
    tx.upsert_link(
        id,
        OffMeshLinkDesc2d {
            end: DVec2::splat(5.).into(),
            ..desc
        },
        OffMeshLinkPolicy::Closed,
    );
    assert_eq!(w.commit(tx), Err(hodox::TransactionError::InvalidLink));
    assert!(Arc::ptr_eq(&original, &w.capture()));
    assert_eq!(w.view().link(id).unwrap().desc, desc);
    // The two coordinates each pass a box test but exceed the radial limit.
    let r = 2f64.powi(-550);
    let mut tx = w.begin_transaction();
    tx.upsert_link(
        id,
        OffMeshLinkDesc2d::new(DVec2::splat(-r), DVec2::ONE).max_snap_distance(r),
        OffMeshLinkPolicy::Open,
    );
    assert_eq!(w.commit(tx), Err(hodox::TransactionError::InvalidLink));
    assert!(Arc::ptr_eq(&original, &w.capture()));
}

#[test]
fn a_carved_departure_does_not_freeze_the_local_landing() {
    use hodox::{
        LinkAnchor::{IslandLocal, World},
        OffMeshLinkDesc,
    };
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let id = w.allocate_link_id().unwrap();
    let ship = IslandId(8);
    let p = DVec2::splat(0.5);
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, tile(square(0.), QUAD));
    tx.mount_island(ship, IslandPose2d::new(DVec2::X * 5., 0.).unwrap());
    tx.mount_tile_on_island(ship, A, tile(square(0.), QUAD));
    tx.upsert_link(
        id,
        OffMeshLinkDesc::new(
            World(p),
            IslandLocal {
                island: ship,
                point: p,
            },
        )
        .max_snap_distance(0.),
        OffMeshLinkPolicy::Open,
    );
    w.commit(tx).unwrap();
    let loc = SurfaceLocation {
        key: w.view().link(id).unwrap().incident_faces[0][0],
        point: p,
    };
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(BOX, obstacle(p, 1.));
    w.commit(tx).unwrap();
    assert!(w.view().query().validate_location(loc, FILTER).is_none());
    rebuild(&mut w);
    let mut tx = w.begin_transaction();
    tx.mount_tile_on_island(ship, A, tile(square(2.), QUAD));
    tx.mount_tile_on_island(ship, B, tile(square(0.), QUAD));
    w.commit(tx).unwrap();
    let state = w.logical_state();
    crate::assert_no_crossings(&w.view(), id);
    assert_eq!(
        state.links[&id].binding.as_ref().unwrap().incident_faces[1][0].tile,
        B
    );
    let mut w = NavWorld2d::from_logical_state(state).unwrap();
    let mut tx = w.begin_transaction();
    tx.unmount_tile_on_island(ship, A);
    tx.remove_obstacle(BOX);
    w.commit(tx).unwrap();
    rebuild(&mut w);
    assert_eq!(w.view().link(id).unwrap().incident_faces[1][0].tile, B);
}

#[test]
fn dormant_policy_changes_report_the_same_tiles_through_both_commit_paths() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let id = w.allocate_link_id().unwrap();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, tile(square(0.), QUAD));
    tx.upsert_link(
        id,
        OffMeshLinkDesc2d::new(DVec2::ZERO, DVec2::X * 5.),
        OffMeshLinkPolicy::Open,
    );
    w.commit(tx).unwrap();
    let mut other = NavWorld2d::from_logical_state(w.logical_state()).unwrap();
    let edit = |w: &NavWorld2d| {
        let mut tx = w.begin_transaction();
        tx.set_link_policy(id, OffMeshLinkPolicy::Closed);
        tx
    };
    let direct = w.commit(edit(&w)).unwrap();
    let token = other.publish_provisional(edit(&other)).unwrap();
    assert_eq!(direct.changes.tile_keys, [(IslandId(0), A)]);
    assert_eq!(direct, other.finalize_provisional(&token).unwrap());
}

#[test]
fn a_custom_replacement_cannot_weld_unlinked_walls_on_the_same_sheet() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let [a, b, c, d] = square(0.);
    // The duplicate diagonal is a wall even though both faces have the same
    // sheet label. A remote third triangle supplies the dirty footprint.
    let vertices = [
        a,
        b,
        c,
        a,
        c,
        d,
        DVec2::new(5., 0.),
        DVec2::new(6., 0.),
        DVec2::new(5., 1.),
    ];
    let base =
        NavTile2d::from_triangles(vertices, [[0, 1, 2], [3, 4, 5], [6, 7, 8]], PROFILE, SOLID)
            .unwrap()
            .with_surface_ids(Some(vec![SurfaceSheetId(0); 3]), None)
            .unwrap();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, Arc::new(base));
    tx.upsert_obstacle(BOX, obstacle(DVec2::new(5., 0.), 0.5));
    w.commit(tx).unwrap();
    let group = w.next_dirty_tile().unwrap().group;
    let before = w.capture();
    let token = w.issue_publication_token();
    assert_eq!(
        w.stage_tile_replacement(&token, group, (IslandId(0), A), tile(square(0.), QUAD)),
        Err(hodox::TransactionError::InvalidOverlay)
    );
    assert!(Arc::ptr_eq(&before, &w.capture()));
}

fn verify_gate(w: &NavWorld2d) {
    let state = w.logical_state();
    let after = state.provisional.as_ref().unwrap();
    assert!(after.next_group >= state.next_group);
    let restored = NavWorld2d::from_logical_state(state.clone()).unwrap();
    assert_eq!(restored.logical_state(), state);
}

#[test]
fn provisional_obstacles_preserve_group_order_with_an_empty_candidate() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(BOX, obstacle(DVec2::splat(0.5), 0.5));
    let token = w.publish_provisional(tx).unwrap();
    verify_gate(&w);
    w.cancel_provisional(&token).unwrap();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, tile(square(0.), QUAD));
    w.commit(tx).unwrap();
    let mut tx = w.begin_transaction();
    tx.unmount_tile(A);
    let token = w.publish_provisional(tx).unwrap();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(BOX, obstacle(DVec2::splat(0.5), 0.5));
    w.commit(tx).unwrap();
    assert!(w.next_dirty_tile().is_some());
    verify_gate(&w);
    w.finalize_provisional(&token).unwrap();
    assert!(w.next_dirty_tile().is_none());
}

#[test]
fn provisional_motion_can_bind_a_dormant_world_landing_on_another_island() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let id = w.allocate_link_id().unwrap();
    let ship = IslandId(3);
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, tile(square(0.), QUAD));
    tx.mount_island(ship, IslandPose2d::new(DVec2::X * 10., 0.).unwrap());
    tx.mount_tile_on_island(ship, B, tile(square(0.), QUAD));
    tx.upsert_link(
        id,
        OffMeshLinkDesc2d::new(DVec2::ZERO, DVec2::X * 5.),
        OffMeshLinkPolicy::Open,
    );
    w.commit(tx).unwrap();
    assert!(
        w.logical_state().links[&id].binding.as_ref().unwrap().state
            != hodox::LinkBindingState::Active
    );
    let mut tx = w.begin_transaction();
    tx.set_island_pose(ship, IslandPose2d::new(DVec2::X * 5., 0.).unwrap());
    let token = w.publish_provisional(tx).unwrap();
    verify_gate(&w);
    w.finalize_provisional(&token).unwrap();
    assert_eq!(w.view().link(id).unwrap().incident_faces[1][0].island, ship);
}
