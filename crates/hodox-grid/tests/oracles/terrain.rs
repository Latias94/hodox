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
