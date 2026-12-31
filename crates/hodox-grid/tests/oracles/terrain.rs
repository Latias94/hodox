use super::*;
use alloc::sync::Arc;
extern crate alloc;
#[test]
fn snapshot_detaches_only_touched_pages() {
    for n in [0, 65] {
        assert!(matches!(
            ChunkedGrid::new(STRICT, n),
            Err(GridError::InvalidChunkSize)
        ))
    }
    let mut g = ChunkedGrid::new(STRICT, 4).unwrap();
    let a = ChunkCoord::new(-1, -1);
    let b = ChunkCoord::default();
    assert_eq!(g.cell_to_chunk_local(c(-1, -4)), (a, 3, 0));
    g.ensure_chunk(a).unwrap();
    g.ensure_chunk(b).unwrap();
    g.clear_dirty_chunks();
    let mut other = ChunkedGrid::new(STRICT, 4).unwrap();
    other.ensure_chunk(b).unwrap();
    other.ensure_chunk(a).unwrap();
    let digest = g.digest();
    let rev = g.revision();
    let snap = g.capture_snapshot();
    let before = g.clone();
    g.set_rect_cost(ZERO, c(1, 1), 99).unwrap();
    g.set_rect_opaque(ZERO, ZERO, true).unwrap();
    assert_ne!(g.digest(), digest);
    assert!(g.revision() > rev);
    for key in [a, b] {
        assert_eq!(
            Arc::ptr_eq(&g.resident_chunks()[&key], &before.resident_chunks()[&key]),
            key == a
        )
    }
    assert_eq!(g.take_dirty_chunks().into_iter().collect::<Vec<_>>(), [b]);
    g.unmount_chunk(a).unwrap();
    g.restore_snapshot(&snap);
    assert!(g.dirty_chunks().is_empty());
    assert_eq!(g.revision(), rev);
    assert_eq!(g.digest(), digest);
    other.set_rect_cost(ZERO, ZERO, 0).unwrap();
    other.set_rect_cost(ZERO, ZERO, 10).unwrap();
    assert_eq!(other.digest(), digest);
    assert_eq!(
        g.set_rect_blocked(c(-1, -1), ZERO, true),
        Err(GridError::OutOfBounds)
    );
    assert_eq!(g.digest(), digest);
    g.set_rect_area_mask(ZERO, c(1, 1), 2).unwrap();
    g.set_rect_cost(ZERO, c(1, 1), 17).unwrap();
    assert_eq!(g.cost_range_for_mask(1), Some((10, 10)));
    assert_eq!(g.cost_range_for_mask(2), Some((10, 17)));
    assert_eq!(g.cost_range_for_mask(0), None);
}

struct Units;
impl GridRule for Units {
    fn access(&self, _: &ChunkedGrid, p: GridCell) -> CellAccess {
        match p.x {
            1 => CellAccess::PassThroughOnly,
            3 => CellAccess::StopOnEnter,
            _ => CellAccess::Passable,
        }
    }

    fn extra_cost(&self, _: &ChunkedGrid, from: GridCell, to: GridCell) -> u64 {
        if from.x < to.x { 3 } else { 8 }
    }
}

#[test]
fn directed_zoc_forward_reverse_and_ties() {
    let mut g = ChunkedGrid::from_dimensions(GridTopology::Square4, 5, 1, 2).unwrap();
    g.set_rect_cost(c(2, 0), c(2, 0), 17).unwrap();
    let mut s = GridScratch::with_capacity(8);
    let opts = SearchOptions::default();
    let flood = compute_reachable(&g, ZERO, 100, &Units, opts, &mut s).unwrap();
    assert_eq!(flood.cost(c(1, 0)), Some(13));
    assert!(!flood.can_stop(c(1, 0)));
    assert!(flood.can_stop(c(3, 0)));
    assert_eq!(flood.cost(c(4, 0)), None);
    let mut path = Vec::new();
    assert_eq!(flood.reconstruct_path(c(3, 0), &mut path), Some(46));
    assert_eq!(path, [ZERO, c(1, 0), c(2, 0), c(3, 0)]);
    assert_eq!(
        g.find_path_jps(ZERO, c(3, 0), &Units, opts, &mut s)
            .unwrap()
            .unwrap()
            .total_cost,
        46
    );
    assert!(
        g.find_path_astar(ZERO, c(1, 0), &Units, opts, &mut s)
            .unwrap()
            .is_none()
    );
    let field =
        compute_flow_field(&g, &[c(3, 0), c(1, 0)], None, 46, &Units, opts, &mut s).unwrap();
    assert!(field.is_goal(c(3, 0)));
    assert!(!field.is_goal(c(1, 0)));
    assert_eq!(field.integration_cost(ZERO), Some(46));
    assert_eq!(field.integration_cost(c(4, 0)), Some(18));
    assert_eq!(field.best_neighbor(c(1, 0)), Some(c(2, 0)));
    let field = compute_flow_field(&g, &[c(4, 0)], None, 100, &Units, opts, &mut s).unwrap();
    assert_eq!(field.integration_cost(c(2, 0)), None);
    let g = square(GridTopology::Square4, 3);
    let rule = AreaMaskRule::default();
    for goals in [[c(1, 0), c(0, 1)], [c(0, 1), c(1, 0)]] {
        let field =
            compute_flow_field(&g, &goals, Some((ZERO, c(1, 1))), 10, &rule, opts, &mut s).unwrap();
        assert_eq!(field.best_neighbor(ZERO), Some(c(1, 0)));
        assert_eq!(field.integration_cost(c(2, 0)), None);
    }
}

#[test]
fn square_and_hex_steering() {
    let mut s = GridScratch::with_capacity(32);
    let opts = SearchOptions::default();
    let rule = AreaMaskRule::default();
    let mut g = square(GridTopology::Square4, 4);
    let field = compute_flow_field(&g, &[c(2, 2)], None, 200, &rule, opts, &mut s).unwrap();
    let p = DVec2::new(1.9, 1.5);
    let v = sample_flow_direction(&field, &g, orth(), p, 1);
    assert!(v.x > v.y && v.y > 0.);
    assert_eq!(field.best_neighbor(c(1, 1)), Some(c(2, 1)));
    g.set_rect_blocked(c(2, 2), c(2, 2), true).unwrap();
    assert_eq!(
        sample_flow_direction(&field, &g, orth(), p, 1),
        verim::Vec2::X
    );
    let g = square(GridTopology::Hex, 4);
    let projection = GridProjection::HexPointy {
        origin: DVec2::ZERO,
        radius: 1.,
    };
    let field = compute_flow_field(&g, &[c(2, 1)], None, 100, &rule, opts, &mut s).unwrap();
    let v = sample_flow_direction(&field, &g, projection, projection.cell_center(c(1, 1)), 1);
    assert_eq!(v, verim::Vec2::X);
}

#[test]
fn footprints_across_pages_live_masks_and_sweeps() {
    let mut scratch = GridScratch::with_capacity(128);
    let opts = SearchOptions::default();
    for n in [2u8, 3] {
        let mut g = square(STRICT, 9);
        let land = AreaMaskRule(GridFilter {
            area_mask: 1,
            footprint: n,
        });
        let both = AreaMaskRule(GridFilter {
            area_mask: 3,
            footprint: n,
        });
        g.set_rect_area_mask(c(3, 0), c(3, 8), 2).unwrap();
        let a = c(2, 2);
        let b = c(3, 3);
        assert!(
            g.find_path_jps(a, b, &land, opts, &mut scratch)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            g.find_path_jps(a, b, &both, opts, &mut scratch)
                .unwrap()
                .unwrap()
                .total_cost,
            14
        );
        let side = c(2 + i32::from(n), 2);
        g.set_rect_cost(side, side, 0).unwrap();
        assert_eq!(
            g.find_path_astar(a, b, &both, opts, &mut scratch)
                .unwrap()
                .unwrap()
                .total_cost,
            20
        );
        g.set_rect_blocked(a, a, true).unwrap();
        assert!(
            g.find_path_astar(a, b, &both, opts, &mut scratch)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            square(GridTopology::Hex, 4).find_path_astar(a, b, &both, opts, &mut scratch),
            Err(GridError::InvalidFootprint)
        );
    }
}

#[test]
fn canonical_signed_page_digest() {
    let mut g = ChunkedGrid::new(STRICT, 2).unwrap();
    for x in [0, -1] {
        g.ensure_chunk(ChunkCoord::new(x, 0)).unwrap()
    }
    g.set_cell(
        c(-1, 1),
        CellData {
            cost: 0x0201,
            area_mask: 0xabcdef01,
            blocked: false,
            opaque: true,
        },
    )
    .unwrap();
    g.set_rect_blocked(ZERO, c(1, 0), true).unwrap();
    const EXPECTED: [u8; 32] = [
        198, 81, 37, 248, 239, 66, 47, 85, 217, 57, 117, 99, 14, 160, 234, 176, 190, 164, 59, 230,
        246, 55, 249, 246, 112, 10, 86, 248, 253, 86, 108, 136,
    ];
    assert_eq!(g.digest(), EXPECTED);
}

#[test]
fn stale_diagonal_requires_live_side_clearance() {
    let mut g = square(STRICT, 3);
    let field = compute_flow_field(
        &g,
        &[c(1, 1)],
        None,
        100,
        &AreaMaskRule::default(),
        SearchOptions::default(),
        &mut GridScratch::with_capacity(16),
    )
    .unwrap();
    assert_eq!(field.best_neighbor(ZERO), Some(c(1, 1)));
    for side in [c(0, 1), c(1, 0)] {
        g.set_rect_blocked(side, side, true).unwrap();
        assert_eq!(
            sample_flow_direction(&field, &g, orth(), DVec2::splat(0.5), 1),
            verim::Vec2::ZERO
        );
        g.set_rect_blocked(side, side, false).unwrap();
    }
}

#[test]
fn steering_checks_first_exit_from_actual_position() {
    let mut g = square(GridTopology::Square4, 3);
    g.set_rect_blocked(c(0, 1), c(0, 1), true).unwrap();
    let field = compute_flow_field(
        &g,
        &[c(1, 2)],
        None,
        100,
        &AreaMaskRule::default(),
        SearchOptions::default(),
        &mut GridScratch::with_capacity(16),
    )
    .unwrap();
    assert_eq!(field.best_neighbor(ZERO), Some(c(1, 0)));
    assert_eq!(field.best_neighbor(c(1, 0)), Some(c(1, 1)));
    assert_eq!(
        sample_flow_direction(&field, &g, orth(), DVec2::new(0.75, 0.99), 1),
        verim::Vec2::X
    );
    assert!(sample_flow_direction(&field, &g, orth(), DVec2::new(0.75, 0.5), 1).y > 0.);
}

#[test]
fn partial_signed_chunks_exclude_unaddressable_columns() {
    for (column, pad, x) in [(715827882, 2, i32::MAX), (-715827883, 0, i32::MIN)] {
        let key = ChunkCoord::new(column, 0);
        let mut grid = ChunkedGrid::new(STRICT, 3).unwrap();
        let mut reference = grid.clone();
        reference.ensure_chunk(key).unwrap();
        let mut cells = vec![CellData::default(); 9];
        for row in cells.as_chunks_mut::<3>().0 {
            row[pad].cost = 1;
            row[pad].area_mask = 2;
        }
        grid.mount_chunk(key, GridChunk::new(3, cells).unwrap())
            .unwrap();
        assert_eq!(grid.digest(), reference.digest());
        assert_eq!(grid.cost_range_for_mask(2), Some((10, 10)));
        let mut hash = blake3::Hasher::new();
        hash.update(&[1, 3, 0]);
        hash.update(&column.to_le_bytes());
        hash.update(&0_i32.to_le_bytes());
        for _ in 0..6 {
            hash.update(&[0, 0, 10, 0, 255, 255, 255, 255]);
        }
        assert_eq!(grid.digest(), *hash.finalize().as_bytes());
        for cost in [10, 7] {
            grid.set_rect_cost(c(x, 0), c(x, 2), cost).unwrap();
            let page = &grid.resident_chunks()[&key];
            assert_eq!(page.non_default_costs(), if cost == 10 { 0 } else { 3 });
            assert_eq!(grid.cost_range_for_mask(1), Some((cost, 10)));
            for i in (pad..9).step_by(3) {
                assert_eq!(
                    page.cells()[i],
                    CellData {
                        blocked: true,
                        opaque: true,
                        ..CellData::default()
                    }
                );
                assert_eq!(page.static_clearance()[i], 0);
            }
            if x == i32::MAX {
                assert_eq!(page.static_clearance()[1], 1);
            }
        }
    }
}

#[test]
fn batch_matches_sequential_edits_and_restores_shared_pages() {
    let mut grid = ChunkedGrid::new(STRICT, 3).unwrap();
    let edge = c(i32::MAX, i32::MIN);
    for cell in [ZERO, c(-1, 0), edge, c(4, 4)] {
        grid.ensure_chunk(grid.cell_to_chunk_local(cell).0).unwrap();
    }
    grid.clear_dirty_chunks();
    let before = grid.clone();
    let snapshot = grid.capture_snapshot();
    let mut sequential = grid.clone();
    let value = |cost| CellData {
        cost,
        area_mask: 5,
        ..CellData::default()
    };
    let edits = [
        (ZERO, value(1)),
        (c(1, 1), value(3)),
        (edge, value(0)),
        (c(-1, 0), value(u16::MAX)),
        (ZERO, value(7)),
        (c(2, 0), value(0)),
    ];
    for (cell, data) in edits {
        sequential.set_cell(cell, data).unwrap();
    }
    grid.edit_batch(edits).unwrap();
    assert_eq!(grid.digest(), sequential.digest());
    assert_eq!(grid.dirty_chunks(), sequential.dirty_chunks());
    assert_eq!(grid.revision(), sequential.revision());
    assert_eq!(grid.cost_range_for_mask(1), Some((3, u16::MAX)));
    assert_eq!(grid.cost_range_for_mask(2), Some((10, 10)));
    for (key, page) in grid.resident_chunks() {
        let expected = &sequential.resident_chunks()[key];
        assert_eq!(page.revision(), expected.revision());
        assert_eq!(page.cells(), expected.cells());
        assert_eq!(page.static_clearance(), expected.static_clearance());
        assert_eq!(page.non_default_costs(), expected.non_default_costs());
        assert_eq!(
            Arc::ptr_eq(page, &before.resident_chunks()[key]),
            !grid.dirty_chunks().contains(key)
        );
    }
    grid.restore_snapshot(&snapshot);
    assert_eq!(grid.digest(), before.digest());
    assert_eq!(grid.cost_range_for_mask(1), Some((10, 10)));
    let missing = c(i32::MAX - 2, i32::MIN);
    assert_eq!(
        grid.edit_batch(
            [(edge, value(1)), (missing, value(2))]
                .into_iter()
                .chain(core::iter::once_with(|| panic!("read past missing cell")))
        ),
        Err(GridError::OutOfBounds)
    );
    grid.edit_batch([]).unwrap();
    assert_eq!(grid.digest(), before.digest());
    assert_eq!(grid.revision(), before.revision());
    assert!(grid.dirty_chunks().is_empty());
}

#[test]
fn mask_extrema_follow_replacements_evictions_and_duplicate_weights() {
    let mut grid = ChunkedGrid::new(STRICT, 2).unwrap();
    let mut seed = 42;
    for _ in 0..180 {
        let key = ChunkCoord::new((rng(&mut seed) % 11) as i32, 0);
        let value = CellData {
            cost: [0, 1, 10, 17, u16::MAX][(rng(&mut seed) % 5) as usize],
            area_mask: rng(&mut seed),
            ..CellData::default()
        };
        match rng(&mut seed) % 4 {
            0 => {
                grid.unmount_chunk(key);
            }
            1 if grid.is_chunk_resident(key) => {
                grid.edit_batch([(c(key.x * 2, 0), value)]).unwrap();
            }
            _ => grid.fill_chunk(key, value).unwrap(),
        }
        for mask in (0..32).map(|i| 1 << i).chain([0, rng(&mut seed)]) {
            let expected = grid
                .resident_chunks()
                .values()
                .flat_map(|p| p.cells())
                .filter(|v| v.is_passable(mask))
                .map(|v| (v.cost, v.cost))
                .reduce(|(a, b), (c, d)| (a.min(c), b.max(d)));
            assert_eq!(grid.cost_range_for_mask(mask), expected);
        }
    }
}

#[test]
fn batch_rebuilds_clearance_across_a_full_size_page() {
    let mut grid = ChunkedGrid::from_dimensions(STRICT, 64, 64, 64).unwrap();
    grid.clear_dirty_chunks();
    let mut reference = grid.clone();
    let edits = (0..64).map(|i| {
        (
            c(i, i),
            CellData {
                blocked: true,
                ..CellData::default()
            },
        )
    });
    for (cell, value) in edits.clone() {
        reference.set_cell(cell, value).unwrap();
    }
    grid.edit_batch(edits).unwrap();
    let key = ChunkCoord::default();
    assert_eq!(grid.digest(), reference.digest());
    assert_eq!(grid.revision(), reference.revision());
    assert_eq!(grid.dirty_chunks(), reference.dirty_chunks());
    assert_eq!(
        grid.resident_chunks()[&key].static_clearance(),
        reference.resident_chunks()[&key].static_clearance()
    );
}
