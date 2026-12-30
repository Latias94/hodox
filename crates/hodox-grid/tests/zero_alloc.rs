//! Fixed-buffer regressions. `python3 tests/count_allocations.py` also runs the
//! warmed batch under the counting global allocator from verim's test suite.
//! Implementing GlobalAlloc in a workspace target requires forbidden unsafe code.

use hodox_grid::{verim::DVec2, *};

/// Run the same workload under Cargo and an external allocator observer.
pub fn warmed_queries(mut measure: impl FnMut(&mut dyn FnMut())) {
    let topology = GridTopology::Square8 {
        corner_cutting: CornerCutting::Never,
    };
    let mut grid = ChunkedGrid::from_dimensions(topology, 16, 16, 4).unwrap();
    let mut hex = ChunkedGrid::from_dimensions(GridTopology::Hex, 16, 16, 4).unwrap();
    let (start, goal) = (GridCell::new(1, 1), GridCell::new(13, 14));
    grid.set_rect_blocked(GridCell::new(4, 2), GridCell::new(4, 9), true)
        .unwrap();
    grid.set_rect_opaque(GridCell::new(3, 0), GridCell::new(3, 3), true)
        .unwrap();
    hex.set_rect_opaque(GridCell::new(3, 1), GridCell::new(3, 1), true)
        .unwrap();
    let opts = SearchOptions::default();
    let rule = AreaMaskRule::default();
    let mut scratch = GridScratch::with_capacity(256);
    let mut cells = Vec::with_capacity(256);
    let mut walls = Vec::with_capacity(256);
    let mut range = ReachableRange::with_capacity(256);
    let mut flow = GridFlowField::with_capacity(256);
    let projection = GridProjection::Orthogonal {
        origin: DVec2::ZERO,
        cell_size: DVec2::new(1., 1.),
    };
    let mut batch = || {
        let a = grid
            .find_path_astar_into(start, goal, &rule, opts, &mut scratch, &mut cells)
            .unwrap()
            .unwrap();
        let j = grid
            .find_path_jps_into(start, goal, &rule, opts, &mut scratch, &mut cells)
            .unwrap()
            .unwrap();
        assert_eq!(a.total_cost, j.total_cost);
        compute_reachable_into(&grid, start, 500, &rule, opts, &mut scratch, &mut range).unwrap();
        compute_flow_field_into(
            &grid,
            &[goal],
            None,
            500,
            &rule,
            opts,
            &mut scratch,
            &mut flow,
        )
        .unwrap();
        assert_eq!(range.cost(goal), Some(a.total_cost));
        assert_eq!(flow.integration_cost(start), Some(a.total_cost));
        for (end, blocker) in [
            (GridCell::new(6, 1), Some(GridCell::new(3, 1))),
            (GridCell::new(2, 2), None),
        ] {
            for mode in [SquareLosMode::Bresenham, SquareLosMode::Supercover] {
                assert_eq!(
                    raycast_square_into(&grid, start, end, mode, &mut cells),
                    Ok(blocker)
                );
                assert_eq!(cells.last(), Some(&blocker.unwrap_or(end)));
            }
            for policy in [HexEdgePolicy::BlockOnTouch, HexEdgePolicy::PassOnTouch] {
                assert_eq!(
                    raycast_hex_into(&hex, start, end, policy, &mut cells),
                    Ok(blocker)
                );
                assert_eq!(cells.last(), Some(&blocker.unwrap_or(end)));
            }
        }
        for g in [&grid, &hex] {
            compute_fov_into(
                g,
                start,
                12,
                FovOptions::default(),
                &mut scratch,
                &mut cells,
            )
            .unwrap();
            assert!(cells.contains(&start));
        }
        extract_wall_segments_into(
            &grid,
            projection,
            DVec2::ZERO,
            24.,
            1,
            GridWallClearance::SolidBoundary,
            &mut scratch,
            &mut walls,
        )
        .unwrap();
        assert_eq!(walls.len(), 8);
    };
    batch();
    measure(&mut batch);
    assert_eq!(cells.capacity(), 256);
    assert_eq!(walls.capacity(), 256);
}

#[test]
fn fixed_outputs_after_warmup() {
    warmed_queries(|batch| {
        for _ in 0..4 {
            batch()
        }
    })
}

#[test]
fn insufficient_buffers_fail_without_growth() {
    let grid = ChunkedGrid::from_dimensions(GridTopology::Square4, 4, 4, 2).unwrap();
    let start = GridCell::default();
    let goal = GridCell::new(3, 3);
    let opts = SearchOptions::default();
    let rule = AreaMaskRule::default();
    let mut scratch = GridScratch::with_capacity(16);
    let mut cells = Vec::new();
    let small = GridError::ScratchTooSmall;
    assert_eq!(
        grid.find_path_astar_into(start, goal, &rule, opts, &mut scratch, &mut cells),
        Err(small)
    );
    assert_eq!(
        compute_fov_into(
            &grid,
            start,
            2,
            FovOptions::default(),
            &mut scratch,
            &mut cells
        ),
        Err(small)
    );
    assert_eq!(
        compute_reachable_into(
            &grid,
            start,
            100,
            &rule,
            opts,
            &mut scratch,
            &mut ReachableRange::default()
        ),
        Err(small)
    );
    assert_eq!(
        compute_flow_field_into(
            &grid,
            &[goal],
            None,
            100,
            &rule,
            opts,
            &mut scratch,
            &mut GridFlowField::default()
        ),
        Err(small)
    );
    let p = GridProjection::Orthogonal {
        origin: DVec2::ZERO,
        cell_size: DVec2::new(1., 1.),
    };
    assert_eq!(
        extract_wall_segments_into(
            &grid,
            p,
            DVec2::ZERO,
            8.,
            1,
            GridWallClearance::SolidBoundary,
            &mut scratch,
            &mut Vec::new()
        ),
        Err(small)
    );
    assert_eq!(cells.capacity(), 0);
}

// The standalone observer links verim's CountingSystem as a separate test fixture.
// This file and the grid itself are compiled with unsafe_code forbidden in both runs.
#[cfg(not(test))]
#[global_allocator]
static ALLOCATOR: verim_counter::CountingSystem = verim_counter::CountingSystem::new();

#[cfg(not(test))]
fn main() {
    let before = ALLOCATOR.bytes();
    core::hint::black_box(Vec::<u8>::with_capacity(128));
    assert!(
        ALLOCATOR.bytes() >= before + 128,
        "counter must observe a positive control"
    );
    warmed_queries(|batch| {
        for _ in 0..8 {
            let before = ALLOCATOR.bytes();
            batch();
            assert_eq!(
                ALLOCATOR.bytes() - before,
                0,
                "heap bytes allocated by the warmed batch"
            );
        }
    });
    println!("8 warmed batches allocated zero bytes");
}
