use super::*;
use alloc::{
    collections::{BTreeMap, BinaryHeap},
    vec::Vec,
};
use core::cmp::Reverse;
extern crate alloc;

// Deliberately separate frontier, neighbor enumeration, costs and diagonal tests.
fn oracle(g: &ChunkedGrid, start: GridCell, goal: GridCell) -> Option<u64> {
    let open = |p| {
        g.get_cell(p)
            .filter(|t| !t.blocked && t.cost != 0 && t.area_mask != 0)
    };
    open(start)?;
    open(goal)?;
    let mut q = BinaryHeap::from([Reverse((0, start))]);
    let mut best = BTreeMap::new();
    while let Some(Reverse((cost, a))) = q.pop() {
        if a == goal {
            return Some(cost);
        }
        if best.contains_key(&a) {
            continue;
        }
        best.insert(a, cost);
        for x in -1..=1 {
            for y in -1..=1 {
                let Some(b) = a.checked_offset(x, y) else {
                    continue;
                };
                let Some(t) = open(b) else { continue };
                if best.contains_key(&b) {
                    continue;
                }
                let mut w = u64::from(t.cost);
                if x != 0 && y != 0 {
                    match g.topology() {
                        GridTopology::Square4 => continue,
                        GridTopology::Hex => {
                            if x == y {
                                continue;
                            }
                        }
                        GridTopology::Square8 { corner_cutting } => {
                            let count = [c(a.x, b.y), c(b.x, a.y)]
                                .into_iter()
                                .filter(|&p| open(p).is_some())
                                .count();
                            if count
                                < match corner_cutting {
                                    CornerCutting::Never => 2,
                                    CornerCutting::AtLeastOne => 1,
                                    CornerCutting::Always => 0,
                                }
                            {
                                continue;
                            }
                            w = (w * 7 + 2) / 5;
                        }
                    }
                }
                q.push(Reverse((cost + w, b)));
            }
        }
    }
    None
}

fn compare(g: &ChunkedGrid, a: GridCell, b: GridCell, s: &mut GridScratch) {
    let opts = SearchOptions::default();
    let rule = AreaMaskRule::default();
    let expected = oracle(g, a, b);
    let astar = g.find_path_astar(a, b, &rule, opts, s).unwrap();
    let jps = g.find_path_jps(a, b, &rule, opts, s).unwrap();
    for path in [&astar, &jps] {
        assert_eq!(
            path.as_ref().map(|p| p.total_cost),
            expected,
            "{a:?} -> {b:?}, {path:?}"
        );
        if let Some(p) = path {
            assert_eq!(p.cells.first(), Some(&a));
            assert_eq!(p.cells.last(), Some(&b));
            let mut cost = 0;
            for edge in p.cells.windows(2) {
                let (u, v) = (edge[0], edge[1]);
                assert_eq!(u.chebyshev_distance(v), 1);
                assert!(g.get_cell(v).unwrap().is_passable(u32::MAX));
                if g.topology() == STRICT && u.x != v.x && u.y != v.y {
                    for side in [c(u.x, v.y), c(v.x, u.y)] {
                        assert!(g.get_cell(side).unwrap().is_passable(u32::MAX))
                    }
                }
                cost += oracle(g, u, v).unwrap();
            }
            assert_eq!(cost, p.total_cost);
        }
    }
    if g.topology() != STRICT || g.cost_range_for_mask(u32::MAX).is_some_and(|(a, b)| a != b) {
        assert_eq!(astar, jps)
    }
}

#[test]
fn exhaustive_512_three_by_three_layouts_and_9216_ordered_queries() {
    let mut s = GridScratch::with_capacity(9);
    let mut count = 0;
    for mask in 0..512 {
        let mut g = square(STRICT, 3);
        for i in 0..9 {
            if mask & (1 << i) != 0 {
                let p = c(i % 3, i / 3);
                g.set_rect_blocked(p, p, true).unwrap()
            }
        }
        for i in 0..9 {
            for j in 0..9 {
                if i != j && mask & (1 << i | 1 << j) == 0 {
                    compare(&g, c(i % 3, i / 3), c(j % 3, j / 3), &mut s);
                    count += 1
                }
            }
        }
    }
    assert_eq!(count, 9216)
}

#[test]
fn signed_multichunk_and_weighted_fallback() {
    let mut seed = 96;
    let mut s = GridScratch::with_capacity(144);
    for case in 0..180 {
        let topology = match case % 10 {
            0 => GridTopology::Hex,
            1 => GridTopology::Square4,
            2 => GridTopology::Square8 {
                corner_cutting: CornerCutting::Always,
            },
            3 => GridTopology::Square8 {
                corner_cutting: CornerCutting::AtLeastOne,
            },
            _ => STRICT,
        };
        let mut g = ChunkedGrid::new(topology, 3).unwrap();
        for x in -2..2 {
            for y in -2..2 {
                let data = (0..9)
                    .map(|_| CellData {
                        blocked: rng(&mut seed) % 10 < 3,
                        cost: match case % 10 {
                            0..=4 => (rng(&mut seed) % 13 + 1) as u16,
                            5 => 1,
                            _ => 10,
                        },
                        ..CellData::default()
                    })
                    .collect();
                g.mount_chunk(ChunkCoord::new(x, y), GridChunk::new(3, data).unwrap())
                    .unwrap();
            }
        }
        let mut coord = || ((rng(&mut seed) >> 8) % 12) as i32 - 6;
        for _ in 0..6 {
            compare(&g, c(coord(), coord()), c(coord(), coord()), &mut s)
        }
    }
}

#[test]
fn extremes_budgets_and_compression() {
    let mut s = GridScratch::with_capacity(128);
    let rule = AreaMaskRule::default();
    let opts = SearchOptions::default();
    let (a, b) = (c(i32::MIN, i32::MIN), c(i32::MAX, i32::MAX));
    assert_eq!(a.s(), 4294967296);
    assert_eq!(a.hex_distance(b), 8589934590);
    assert_eq!(a.manhattan_distance(b), 8589934590);
    let mut g = ChunkedGrid::new(STRICT, 3).unwrap();
    for p in [a, b] {
        g.ensure_chunk(g.cell_to_chunk_local(p).0).unwrap()
    }
    compare(&g, a, b, &mut s);
    compare(&g, b, a, &mut s);
    compare(&g, a, a.checked_offset(1, 1).unwrap(), &mut s);
    let mut g = square(STRICT, 9);
    let end = c(8, 5);
    let full = g
        .find_path_jps(ZERO, end, &rule, opts, &mut s)
        .unwrap()
        .unwrap();
    assert!(full.expansions < full.cells.len());
    let smooth = g
        .find_path_jps(
            ZERO,
            end,
            &rule,
            SearchOptions {
                smooth: true,
                ..opts
            },
            &mut s,
        )
        .unwrap()
        .unwrap();
    assert_eq!(smooth.cells, [ZERO, c(5, 5), end]);
    assert_eq!(smooth.total_cost, 100);
    for limit in [
        SearchOptions {
            max_scans: full.scans - 1,
            ..opts
        },
        SearchOptions {
            max_expansions: 1,
            ..opts
        },
    ] {
        assert_eq!(
            g.find_path_jps(ZERO, end, &rule, limit, &mut s),
            Err(GridError::InvalidBudget)
        );
    }
    let mut tiny = Vec::with_capacity(2);
    assert_eq!(
        g.find_path_jps_into(ZERO, end, &rule, opts, &mut s, &mut tiny),
        Err(GridError::ScratchTooSmall)
    );
    assert_eq!(
        g.find_path_astar(ZERO, end, &rule, opts, &mut GridScratch::with_capacity(1)),
        Err(GridError::ScratchTooSmall)
    );
    g.set_rect_cost(ZERO, c(8, 8), 1).unwrap();
    compare(&g, ZERO, end, &mut s);
    g.set_rect_cost(c(4, 4), c(4, 4), 20).unwrap();
    compare(&g, ZERO, end, &mut s);
}

#[test]
fn invalid_footprint_clears_reused_paths() {
    let g = square(STRICT, 3);
    let mut scratch = GridScratch::with_capacity(16);
    let mut out = Vec::with_capacity(16);
    for search in [
        ChunkedGrid::find_path_astar_into,
        ChunkedGrid::find_path_jps_into,
    ] {
        for footprint in [1, 0] {
            let rule = AreaMaskRule(GridFilter {
                footprint,
                ..GridFilter::default()
            });
            let result = search(
                &g,
                ZERO,
                c(2, 2),
                &rule,
                SearchOptions::default(),
                &mut scratch,
                &mut out,
            );
            if footprint == 1 {
                assert!(result.unwrap().is_some());
                assert!(!out.is_empty());
            } else {
                assert_eq!(result, Err(GridError::InvalidFootprint));
                assert!(out.is_empty());
            }
        }
    }
}

#[test]
fn square_side_cache_preserves_hook_order_and_scan_budget() {
    #[derive(Default)]
    struct Log(core::cell::RefCell<Vec<GridCell>>);
    impl GridRule for Log {
        fn access(&self, _: &ChunkedGrid, cell: GridCell) -> CellAccess {
            self.0.borrow_mut().push(cell);
            CellAccess::Passable
        }
    }
    let grid = ChunkedGrid::from_dimensions(STRICT, 3, 3, 1).unwrap();
    let mut scratch = GridScratch::with_capacity(9);
    let rule = Log::default();
    let opts = SearchOptions {
        max_scans: 5,
        ..Default::default()
    };
    let start = c(1, 1);
    let goal = c(2, 0);
    assert_eq!(
        grid.find_path_astar(start, goal, &rule, opts, &mut scratch),
        Err(GridError::InvalidBudget)
    );
    assert_eq!(
        *rule.0.borrow(),
        [
            start,
            goal,
            start,
            c(1, 0),
            c(2, 1),
            c(1, 2),
            c(0, 1),
            goal,
            c(1, 0),
            c(2, 1)
        ]
    );
    rule.0.borrow_mut().clear();
    assert!(matches!(
        compute_reachable(&grid, start, 100, &rule, opts, &mut scratch),
        Err(GridError::InvalidBudget)
    ));
    assert_eq!(
        *rule.0.borrow(),
        [
            start,
            start,
            c(1, 0),
            c(2, 1),
            c(1, 2),
            c(0, 1),
            c(1, 0),
            c(2, 1),
            goal
        ]
    );
}
