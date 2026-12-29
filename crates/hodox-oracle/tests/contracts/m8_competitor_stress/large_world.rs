use super::*;

fn strip(range: core::ops::Range<i32>) -> NavWorld2d {
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    for x in range.clone().rev() {
        tx.mount_tile(TileCoord(x, 0), tile(square(f64::from(x)), QUAD));
    }
    if range.contains(&1) {
        tx.register_seam(seam(0., [0., 1.]));
    }
    w.commit(tx).unwrap();
    w
}

#[test]
fn local_queries_on_2048_tiles_match_the_two_tile_scene_without_allocations() {
    let _guard = DeterministicFpGuard::enter();
    let small = strip(0..2).view();
    let large = strip(-1573..475).view();
    assert_eq!(large.tiles().len(), 2048);
    let (from, to) = (DVec2::new(0.25, 0.75), DVec2::new(1.75, 0.25));
    let lo = DVec2::new(0.125, 0.);
    let hi = DVec2::new(1.875, 1.);
    let projection = small
        .query()
        .nearest_surface(to, DVec2::ZERO, FILTER)
        .unwrap();
    let face = small.resolve_surface(projection.key).unwrap().face;
    let ray = small.query().nav_raycast(from, to, FILTER);
    let (status, expected) = path(&small, from, to);
    let mut walls = [NavWallSegment2d::default(); 4];
    assert_eq!(
        small
            .query()
            .collect_wall_segments(lo, hi, FILTER, &mut walls),
        Ok(4)
    );
    assert_eq!(status, SearchOutcome::Complete);
    assert_eq!(ray.outcome, NavRaycastOutcome::Clear);
    let q = large.query();
    let mut output = PathOutput2d::with_capacity(16);
    let mut scratch = QueryScratch::with_capacity(64, 16);
    let mut actual = [NavWallSegment2d::default(); 4];
    let stats = allocation_counter::measure(|| {
        let hit = q.nearest_surface(to, DVec2::ZERO, FILTER).unwrap();
        assert_eq!(crate::resolved_rank(&large, hit.key), Some((1574, face)));
        assert_eq!(hit, projection);
        assert_eq!(
            q.find_path(from, to, FILTER, WORK, &mut scratch, &mut output),
            status
        );
        assert_eq!(output, expected);
        assert_eq!(q.nav_raycast(from, to, FILTER), ray);
        assert_eq!(q.collect_wall_segments(lo, hi, FILTER, &mut actual), Ok(4));
        assert_eq!(actual, walls);
    });
    assert_eq!(stats.count_total, 0, "{stats:?}");
}

#[test]
fn rotations_replacements_and_page_merges_preserve_global_ranks_and_old_views() {
    let _guard = DeterministicFpGuard::enter();
    let ship = IslandId(1);
    let mut world = strip(-777..0);
    let mut tx = world.begin_transaction();
    let pose = IslandPose2d::new(DVec2::new(60., 50.), core::f64::consts::FRAC_PI_2).unwrap();
    tx.mount_island(ship, pose);
    for i in 0..1271 {
        tx.mount_tile_on_island(ship, TileCoord(i, 0), tile(square(f64::from(i)), QUAD));
    }
    world.commit(tx).unwrap();
    let w = world.capture();
    let old = world.view();
    let key = TileCoord(1101, 0);
    let mut edit = world.begin_transaction();
    for x in -777..-277 {
        edit.unmount_tile(TileCoord(x, 0));
    }
    edit.mount_tile_on_island(ship, key, tile(square(-5000.), QUAD));
    world.commit(edit).unwrap();
    for (view, x, rank) in [(&old, 1101., 1878), (&world.view(), -5000., 1378)] {
        let q = view.query();
        let p = DVec2::new(x + 0.25, 0.75);
        let local = q
            .nearest_surface_on_island(ship, p, DVec2::ZERO, FILTER)
            .unwrap();
        let hit = q
            .nearest_surface(pose.local_to_world(p), DVec2::ZERO, FILTER)
            .unwrap();
        assert_eq!(local.key.tile, key);
        assert_eq!(local.key, hit.key);
        assert_eq!(view.base_face(local.key), view.base_face(hit.key));
        assert_eq!(crate::resolved_rank(view, hit.key), Some((rank, 1)));
        let mut walls = [NavWallSegment2d::default(); 4];
        let lo = DVec2::new(x + 0.125, 0.);
        let hi = DVec2::new(x + 0.875, 1.);
        assert_eq!(
            q.collect_wall_segments_on_island(ship, lo, hi, FILTER, &mut walls),
            Ok(2)
        );
        assert!(
            walls[..2]
                .iter()
                .all(|s| s.key.tile == key && s.key.island == ship)
        );
    }
    world.restore(&w);
    assert_eq!(world.view().tiles().len(), 2048);
}
