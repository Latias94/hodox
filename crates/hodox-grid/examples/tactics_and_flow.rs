//! Plan a turn, scout a hex map and steer units toward either exit.
#![forbid(unsafe_code)]

use hodox_grid::{
    verim::{DVec2, fp_guard::DeterministicFpGuard},
    *,
};

// A unit may enter the sentry line, but must end its turn there.
struct SentryLine(i32);
impl GridRule for SentryLine {
    fn access(&self, _: &ChunkedGrid, cell: GridCell) -> CellAccess {
        if cell.x == self.0 {
            CellAccess::StopOnEnter
        } else {
            CellAccess::Passable
        }
    }
}

fn main() -> Result<(), GridError> {
    let _guard = DeterministicFpGuard::enter();
    let mut scratch = GridScratch::with_capacity(128);
    let mut cells = Vec::with_capacity(128);
    let terrain = AreaMaskRule::default();
    let opts = SearchOptions::default();
    let vision = FovOptions::default();

    // Route around a barricade. Movement and opacity are independent.
    let topology = GridTopology::Square8 {
        corner_cutting: CornerCutting::Never,
    };
    let mut square = ChunkedGrid::from_dimensions(topology, 8, 8, 4)?;
    let (lo, hi) = (GridCell::new(4, 1), GridCell::new(4, 5));
    square.set_rect_blocked(lo, hi, true)?;
    square.set_rect_opaque(lo, hi, true)?;
    let start = GridCell::new(1, 1);
    let exit = GridCell::new(6, 1);
    let route = square
        .find_path_jps_into(start, exit, &terrain, opts, &mut scratch, &mut cells)?
        .expect("the lower passage is open");
    let moves = cells.len() - 1;
    println!("Square JPS costs {} over {moves} moves", route.total_cost);

    let mut range = ReachableRange::with_capacity(64);
    compute_reachable_into(
        &square,
        start,
        40,
        &SentryLine(2),
        opts,
        &mut scratch,
        &mut range,
    )?;
    assert!(range.can_stop(GridCell::new(2, 1)));
    assert_eq!(range.cost(GridCell::new(3, 1)), None);
    // Square FOV uses symmetric shadowcasting. The barricade hides the exit.
    compute_fov_into(&square, start, 6, vision, &mut scratch, &mut cells)?;
    assert!(cells.contains(&lo) && !cells.contains(&exit));
    println!(
        "This turn reaches {} cells and sees {}",
        range.cells().len(),
        cells.len()
    );

    // Reverse Dijkstra shares one field across the whole squad.
    let exits = [exit, GridCell::new(6, 6)];
    let mut flow = GridFlowField::with_capacity(64);
    compute_flow_field_into(
        &square,
        &exits,
        None,
        200,
        &terrain,
        opts,
        &mut scratch,
        &mut flow,
    )?;
    assert_eq!(flow.integration_cost(start), Some(route.total_cost));
    let projection = GridProjection::Orthogonal {
        origin: DVec2::ZERO,
        cell_size: DVec2::ONE,
    };
    let position = projection.cell_center(start);
    let mask = terrain.filter().area_mask;
    let direction = sample_flow_direction(&flow, &square, projection, position, mask);
    let mut walls = Vec::with_capacity(64);
    extract_wall_segments_into(
        &square,
        projection,
        position,
        10.,
        mask,
        GridWallClearance::SolidBoundary,
        &mut scratch,
        &mut walls,
    )?;
    println!("Steer {direction:?} with {} directed walls", walls.len());

    // Smoke on an axial hex blocks exact rational sight but permits movement.
    let mut hex = ChunkedGrid::from_dimensions(GridTopology::Hex, 8, 8, 4)?;
    let scout = GridCell::axial(0, 0);
    let target = GridCell::axial(6, 1);
    let smoke = GridCell::axial(2, 1);
    hex.set_rect_opaque(smoke, smoke, true)?;
    let path = hex
        .find_path_astar_into(scout, target, &terrain, opts, &mut scratch, &mut cells)?
        .expect("smoke leaves the route open");
    let visible = has_line_of_sight_hex(&hex, scout, target, vision.hex_policy);
    compute_fov_into(&hex, scout, 7, vision, &mut scratch, &mut cells)?;
    assert!(!visible && !cells.contains(&target));
    println!(
        "Hex A* costs {} to reach the hidden target",
        path.total_cost
    );
    Ok(())
}
