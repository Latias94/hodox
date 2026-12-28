use super::*;

const FAR: TileCoord = TileCoord(5, 0);
const BOX: ObstacleId = ObstacleId(1);
fn obstacle(p: DVec2, radius: f64) -> DynamicObstacle2d {
    let mut o = DynamicObstacle2d::new(p, p);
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
fn crossing(w: &NavWorld2d, id: OffMeshLinkId, a: DVec2, b: DVec2, open: bool) {
    let v = w.view();
    assert_eq!(v.regional_graph().portals().len(), if open { 2 } else { 0 });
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
    let old = w.logical_state().links[&id].binding.unwrap().faces[0];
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
    assert!(link.dormant);
    assert_eq!(link.binding.unwrap().faces, [hit.key; 2]);
    assert_eq!(link.binding.unwrap().local_points, [a; 2]);
    let mut w = roundtrip(&w, &bundle);
    let root = w.capture();
    let mut tx = w.begin_transaction();
    tx.upsert_link(id, desc, OffMeshLinkPolicy::Open);
    assert!(w.commit(tx).unwrap().0.links.is_empty());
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
            crossing(&w, id, a, b, true);
            let mut tx = w.begin_transaction();
            tx.upsert_obstacle(BOX, obstacle(p, if full { 1. } else { 0.375 }));
            w.commit(tx).unwrap();
            assert!(!w.view().masked_faces(key).is_empty());
            crossing(&w, id, a, b, false);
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
            assert!(state.links[&id].dormant && w.view().link(id).is_none());
            crossing(&w, id, a, b, false);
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
            crossing(&roundtrip(&w, &bundle), id, a, b, true);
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
        tx.mount_tile_package(key, package);
    }
    let (a, b) = (DVec2::ZERO, DVec2::X * 5.);
    tx.upsert_link(
        id,
        OffMeshLinkDesc2d::new(a, b).max_snap_distance(0.),
        OffMeshLinkPolicy::Open,
    );
    w.commit(tx).unwrap();
    crossing(&w, id, a, b, true);
    for key in [A, FAR] {
        for variant in [1, 0] {
            let mut tx = w.begin_transaction();
            tx.set_tile_variant(key, TileVariantId(variant));
            w.commit(tx).unwrap();
            assert_eq!(w.logical_state().links[&id].dormant, variant == 1);
            crossing(&w, id, a, b, variant == 0);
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
        if let Some(o) = o {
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
    tx.mount_tile_package(A, package);
    tx.upsert_link(id, OffMeshLinkDesc2d::new(a, b), OffMeshLinkPolicy::Open);
    w.commit(tx).unwrap();
    for x in [0.375, 0.5] {
        let mut tx = w.begin_transaction();
        if x == 0.375 {
            tx.set_tile_variant(A, TileVariantId(1));
        } else {
            tx.mount_tile(A, tile(square(x), QUAD));
        }
        assert_eq!(w.commit(tx).unwrap().0.links, [id]);
        let state = w.logical_state();
        let link = &state.links[&id];
        assert!(link.dormant);
        assert_eq!(link.binding.unwrap().local_points, [DVec2::new(x, a.y); 2]);
    }
    let mut tx = w.begin_transaction();
    tx.mount_tile(FAR, tile(square(5.), QUAD));
    w.commit(tx).unwrap();
    crossing(&w, id, DVec2::new(0.5, a.y), b, true);
}
