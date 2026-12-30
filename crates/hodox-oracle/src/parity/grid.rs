use super::*;
use hodox_avoid as avoid;
use hodox_cook::{self as cook, TileGridSpec, TilemapMeshMode};
use hodox_grid::*;
use verim::Vec2;

const SQUARE: GridTopology = GridTopology::Square8 {
    corner_cutting: CornerCutting::Never,
};
const START: GridCell = GridCell::new(1, 1);
const GOAL: GridCell = GridCell::new(6, 1);
const ORTHO: GridProjection = GridProjection::Orthogonal {
    origin: P::ZERO,
    cell_size: P::ONE,
};

struct FrontLine;
impl GridRule for FrontLine {
    fn access(&self, _: &ChunkedGrid, cell: GridCell) -> CellAccess {
        if cell.x == 2 {
            CellAccess::StopOnEnter
        } else {
            CellAccess::Passable
        }
    }
}

fn record_cells(trace: &mut Trace<'_>, cells: &[GridCell]) {
    trace.hash.field(&(cells.len() as u64).to_le_bytes());
    for c in cells {
        trace.hash.field(&c.x.to_le_bytes());
        trace.hash.field(&c.y.to_le_bytes());
    }
}

fn projections(trace: &mut Trace<'_>) {
    let iso = StaggeredIsoAdapter {
        axis: StaggerAxis::Y,
        parity: StaggerParity::Odd,
    };
    let offset = HexOffsetAdapter {
        axis: StaggerAxis::X,
        parity: StaggerParity::Even,
    };
    let diamond = iso.offset_to_logical(-3, 5).unwrap();
    let axial = offset.offset_to_logical(-3, 5).unwrap();
    assert_eq!(iso.logical_to_offset(diamond), Some((-3, 5)));
    assert_eq!(offset.logical_to_offset(axial), Some((-3, 5)));
    let origin = P::new(4., -2.);
    for (projection, cell) in [
        (ORTHO, diamond),
        (
            GridProjection::IsoDiamond {
                origin,
                tile_size: P::new(2., 1.),
            },
            diamond,
        ),
        (
            GridProjection::HexPointy {
                origin,
                radius: 1.25,
            },
            axial,
        ),
        (
            GridProjection::HexFlat {
                origin,
                radius: 1.25,
            },
            axial,
        ),
    ] {
        let center = projection.cell_center(cell);
        assert_eq!(projection.world_to_cell(center), Some(cell));
        trace.point(center);
    }
}

fn budgeted_path(
    trace: &mut Trace<'_>,
    grid: &ChunkedGrid,
    scratch: &mut GridScratch,
    cells: &mut Vec<GridCell>,
    jump: bool,
) -> PathStats {
    let search = if jump {
        ChunkedGrid::find_path_jps_into
    } else {
        ChunkedGrid::find_path_astar_into
    };
    let rule = AreaMaskRule::default();
    let mut run = |trace: &mut Trace<'_>, options| {
        let result = trace.hot(|| search(grid, START, GOAL, &rule, options, scratch, cells));
        match result {
            Ok(Some(stats)) => {
                trace.hash.field(&[1]);
                trace.hash.field(&stats.total_cost.to_le_bytes());
                trace.hash.field(&(stats.expansions as u64).to_le_bytes());
                trace.hash.field(&(stats.scans as u64).to_le_bytes());
            }
            Err(GridError::InvalidBudget) => trace.hash.field(&[0]),
            other => panic!("unexpected path result {other:?}"),
        }
        record_cells(trace, cells);
        result
    };
    let stats = run(trace, SearchOptions::default()).unwrap().unwrap();
    for (max_expansions, max_scans) in [
        (stats.expansions, stats.scans),
        (stats.expansions - 1, stats.scans),
        (stats.expansions, stats.scans - 1),
    ] {
        trace.hash.field(&(max_expansions as u64).to_le_bytes());
        trace.hash.field(&(max_scans as u64).to_le_bytes());
        let got = run(
            trace,
            SearchOptions {
                max_expansions,
                max_scans,
                smooth: false,
            },
        );
        if max_expansions == stats.expansions && max_scans == stats.scans {
            assert_eq!(got, Ok(Some(stats)));
        } else {
            assert_eq!(got, Err(GridError::InvalidBudget));
        }
    }
    stats
}

fn rays(trace: &mut Trace<'_>, grid: &ChunkedGrid, cells: &mut Vec<GridCell>) {
    for (target, blocker) in [
        (GOAL, Some(GridCell::new(4, 1))),
        (GridCell::new(3, 3), None),
    ] {
        let record = |trace: &mut Trace<'_>, hit: Option<GridCell>| {
            assert_eq!(hit, blocker);
            record_cells(trace, hit.as_slice());
        };
        if grid.topology() == GridTopology::Hex {
            for policy in [HexEdgePolicy::BlockOnTouch, HexEdgePolicy::PassOnTouch] {
                let hit = trace
                    .hot(|| raycast_hex_into(grid, START, target, policy, cells))
                    .unwrap();
                record(trace, hit);
                record_cells(trace, cells);
            }
        } else {
            for mode in [SquareLosMode::Bresenham, SquareLosMode::Supercover] {
                let hit = trace
                    .hot(|| raycast_square_into(grid, START, target, mode, cells))
                    .unwrap();
                record(trace, hit);
                record_cells(trace, cells);
            }
        }
    }
}

fn tactics(trace: &mut Trace<'_>, topology: GridTopology) {
    let mut grid = ChunkedGrid::from_dimensions(topology, 8, 8, 4).unwrap();
    let lo = GridCell::new(4, 1);
    let hi = GridCell::new(4, 5);
    grid.set_rect_blocked(lo, hi, true).unwrap();
    grid.set_rect_opaque(lo, hi, true).unwrap();
    let saved = grid.capture_snapshot();
    let before = grid.digest();
    grid.set_rect_blocked(lo, hi, false).unwrap();
    let edited = grid.digest();
    assert_ne!(edited, before);
    trace.hash.field(&edited);
    grid.restore_snapshot(&saved);
    assert_eq!(grid.digest(), before);
    trace.hash.field(&before);

    let opts = SearchOptions::default();
    let mut scratch = GridScratch::with_capacity(128);
    let mut cells = Vec::with_capacity(128);
    let astar = budgeted_path(trace, &grid, &mut scratch, &mut cells, false);
    if topology == SQUARE {
        let jps = budgeted_path(trace, &grid, &mut scratch, &mut cells, true);
        assert_eq!(jps.total_cost, astar.total_cost);
        assert!(jps.scans > 0);
    }
    rays(trace, &grid, &mut cells);
    let mut range = ReachableRange::with_capacity(64);
    trace
        .hot(|| {
            compute_reachable_into(&grid, START, 40, &FrontLine, opts, &mut scratch, &mut range)
        })
        .unwrap();
    assert!(range.can_stop(GridCell::new(2, 1)));
    assert_eq!(range.cost(GridCell::new(3, 1)), None);
    for entry in range.cells() {
        record_cells(trace, &[entry.cell]);
        record_cells(trace, entry.parent.as_slice());
        trace.hash.field(&entry.cost.to_le_bytes());
        trace.hash.field(&[u8::from(entry.stoppable)]);
    }
    trace
        .hot(|| {
            compute_fov_into(
                &grid,
                START,
                6,
                FovOptions::default(),
                &mut scratch,
                &mut cells,
            )
        })
        .unwrap();
    assert!(cells.contains(&lo) && !cells.contains(&GOAL));
    record_cells(trace, &cells);
    if topology == SQUARE {
        steering(trace, &grid, &mut scratch, astar.total_cost);
    }
}

fn steering(trace: &mut Trace<'_>, grid: &ChunkedGrid, scratch: &mut GridScratch, cost: u64) {
    let goals = [GOAL, GridCell::new(6, 6)];
    let mut flow = GridFlowField::with_capacity(64);
    trace
        .hot(|| {
            compute_flow_field_into(
                grid,
                &goals,
                None,
                200,
                &AreaMaskRule::default(),
                SearchOptions::default(),
                scratch,
                &mut flow,
            )
        })
        .unwrap();
    assert_eq!(flow.integration_cost(START), Some(cost));
    for y in 0..8 {
        for x in 0..8 {
            let c = GridCell::new(x, y);
            trace
                .hash
                .field(&flow.integration_cost(c).unwrap_or(u64::MAX).to_le_bytes());
            record_cells(trace, flow.best_neighbor(c).as_slice());
        }
    }
    let center = P::new(2.625, 1.5);
    let preferred = trace.hot(|| sample_flow_direction(&flow, grid, ORTHO, center, 1));
    let mut edges = Vec::with_capacity(64);
    trace
        .hot(|| {
            extract_wall_segments_into(
                grid,
                ORTHO,
                center,
                10.,
                1,
                GridWallClearance::SolidBoundary,
                scratch,
                &mut edges,
            )
        })
        .unwrap();
    assert_eq!(edges.len(), 8);
    let mut walls = Vec::with_capacity(edges.len());
    for edge in &edges {
        trace.point(edge.start);
        trace.point(edge.end);
    }
    trace.hot(|| {
        for &edge in &edges {
            assert_eq!(edge.clearance, GridWallClearance::SolidBoundary);
            walls.push(avoid::WallSegment {
                ends: edge.try_rebase_f32(center).unwrap(),
                height_span: [0., 1.],
                clearance: avoid::WallClearanceConvention::SolidBoundary,
            });
        }
    });
    let agent = avoid::AvoidAgentInput::new(avoid::AvoidAgentId(1), Vec2::ZERO, 0.25, 1., 3.)
        .preferred_velocity(preferred)
        .height_span([0., 1.]);
    let mut solver = avoid::AvoidScratch::with_capacity(0, 0, walls.len());
    let outcome = trace
        .hot(|| avoid::solve_orca_agent(&agent, &[], &[], &walls, 1. / 60., &mut solver))
        .unwrap();
    let avoid::AvoidOutcome::Feasible(v) = outcome else {
        panic!("no feasible grid velocity")
    };
    let free = trace
        .hot(|| avoid::solve_orca_agent(&agent, &[], &[], &[], 1. / 60., &mut solver))
        .unwrap();
    assert_ne!(outcome, free, "walls must constrain steering");
    for value in [preferred.x, preferred.y, v.x, v.y] {
        trace.hash.field(&value.to_bits().to_le_bytes());
    }
}

fn recover(
    trace: &mut Trace<'_>,
    bundle: &cook::CookedBundle2d,
    world: &NavWorld2d,
    start: P,
    end: P,
) {
    let path = trace.path(&world.view(), start, end);
    let bytes = cook::export_checkpoint_2d(world, bundle)
        .unwrap()
        .encode()
        .unwrap();
    let cp = cook::PortableCheckpoint::decode(&bytes).unwrap();
    let restored = cook::restore_checkpoint_2d(&cp, bundle).unwrap();
    assert_eq!(restored.digest(), world.digest());
    trace.hash.field(&bytes);
    trace.hash.field(&restored.digest());
    let replay = trace.path(&restored.view(), start, end);
    assert_eq!(replay.steps, path.steps);
    assert_eq!(replay.cost.to_bits(), path.cost.to_bits());
}

fn rectangular(trace: &mut Trace<'_>, mode: TilemapMeshMode) {
    let spec = TileGridSpec::origin_zero(4.);
    let mut map = cook::Tilemap2d::from_bool_grid(8, 4, 1., &[true; 32], profile());
    let mut bundle = cook::compile_tilemap_2d(&map, spec, mode).unwrap();
    let mut world = cook::mount_bundle_2d(&bundle).unwrap();
    let mut chunks = [A, B].map(|coord| cook::TilemapChunk2d {
        coord,
        width: 4,
        height: 4,
        cell_size: map.cell_size,
        cells: vec![Some(area()); 16],
        layer_id: 0,
        profile: map.profile,
        wall_clearance: map.wall_clearance,
        area_costs: map.area_costs,
    });
    let compile =
        |chunk: &cook::TilemapChunk2d| cook::compile_tilemap_2d_tile(chunk, spec, mode).unwrap();
    let neighbor = compile(&chunks[1]);
    // Leave a single crossing on the top row. Reuse the right tile unchanged.
    for y in 0..3 {
        chunks[0].cells[y * 4 + 3] = None;
        map.cells[y * 8 + 3] = None;
    }
    let products = [compile(&chunks[0]), neighbor];
    bundle.seams = cook::reconcile_tilemap_seams_2d(&products).unwrap();
    assert_eq!(bundle.seams.len(), 1);
    bundle
        .tiles
        .insert(cook::TileKey::default(), products[0].tile.clone().unwrap());
    let mut tx = world.begin_transaction();
    cook::apply_tilemap_tile_2d(&mut tx, &products[0], &bundle.seams).unwrap();
    trace.delta(&world.commit(tx).unwrap().delta);
    let full = cook::compile_tilemap_2d(&map, spec, mode).unwrap();
    assert_eq!(bundle.encode().unwrap(), full.encode().unwrap());
    recover(trace, &bundle, &world, P::new(0.25, 1.5), P::new(7.75, 1.5));
}

pub(super) fn run(trace: &mut Trace<'_>) {
    projections(trace);
    tactics(trace, SQUARE);
    tactics(trace, GridTopology::Hex);
    rectangular(trace, TilemapMeshMode::PerCell);
    rectangular(trace, TilemapMeshMode::GreedyRectMerged);
    let map = cook::HexTilemap2d {
        orientation: cook::HexOrientation::Pointy,
        origin: [2.; 2],
        radius: 1.,
        cells: vec![([0, 0], area()), ([1, 0], area()), ([2, 0], area())],
        profile: profile(),
        wall_clearance: SOLID,
        area_costs: [1.; AREA_COUNT],
    };
    let bundle = cook::compile_hex_tilemap_2d(&map, TileGridSpec::origin_zero(8.)).unwrap();
    let world = cook::mount_bundle_2d(&bundle).unwrap();
    recover(trace, &bundle, &world, P::splat(2.), P::new(5.5, 2.));
}
