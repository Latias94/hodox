use crate::*;
use hodox_cook::{CookedBundle2d, RawMesh2d};
use std::collections::BTreeMap;

/// Row-major cells, with the lower left corner of cell (0,0) at `origin`.
#[derive(Debug, Clone)]
pub struct Tilemap2d {
    /// Number of columns.
    pub width: usize,
    /// Number of rows.
    pub height: usize,
    /// Local XY lower bound.
    pub origin: [f64; 2],
    /// Uniform cell edge length.
    pub cell_size: f64,
    /// A missing area denotes a blocked cell.
    pub cells: Vec<Option<NavAreaId>>,
    /// Target agent.
    pub profile: AgentProfile,
    /// Interpretation of the walkable boundary.
    pub wall_clearance: WallClearanceConvention,
    /// Positive cost per traversal area.
    pub area_costs: [f64; AREA_COUNT],
}

impl Tilemap2d {
    /// Map row-major `true` cells to area zero and `false` cells to walls.
    /// Baking checks that the slice contains exactly `width * height` cells.
    /// Pass the result to [`bake_tilemap_2d_to_bundle`] for a mountable asset.
    pub fn from_bool_grid(
        width: usize,
        height: usize,
        cell_size: f64,
        walkable: &[bool],
        profile: AgentProfile,
    ) -> Self {
        let area = NavAreaId::new(0).unwrap();
        Self {
            width,
            height,
            origin: [0.; 2],
            cell_size,
            cells: walkable.iter().map(|&open| open.then_some(area)).collect(),
            profile,
            wall_clearance: WallClearanceConvention::SolidBoundary,
            area_costs: [1.; AREA_COUNT],
        }
    }
}

/// Emit two CCW faces per walkable cell. A checkerboard saddle has two
/// separate corner indices. Every orthogonal neighbor shares a complete edge.
pub fn bake_tilemap_2d(map: &Tilemap2d) -> Result<RawMesh2d, BakeError> {
    let count = check_grid(map.width, map.height, map.cell_size)?;
    check_costs(&map.area_costs)?;
    if map.cells.len() != count {
        return Err(BakeError::InvalidSurface);
    }
    let xs = axis(map.origin[0], map.cell_size, map.width)?;
    let ys = axis(map.origin[1], map.cell_size, map.height)?;
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    let mut areas = Vec::new();
    let mut corners = BTreeMap::new();
    let open = |x: usize, y: usize| map.cells[y * map.width + x].is_some();
    for (cell, area) in map.cells.iter().enumerate() {
        let Some(area) = area else { continue };
        let (x, y) = (cell % map.width, cell / map.width);
        let [a, b, c, d] = [(x, y), (x + 1, y), (x + 1, y + 1), (x, y + 1)].map(|(i, j)| {
            let split = i > 0
                && i < map.width
                && j > 0
                && j < map.height
                && open(i - 1, j - 1) == open(i, j)
                && open(i - 1, j) == open(i, j - 1)
                && open(i, j) != open(i - 1, j);
            *corners.entry((i, j, split && x == i)).or_insert_with(|| {
                let id = vertices.len() as u32;
                vertices.push([xs[i], ys[j]]);
                id
            })
        });
        triangles.extend([[a, b, c], [a, c, d]]);
        areas.extend([*area; 2]);
    }
    if triangles.is_empty() {
        return Err(BakeError::EmptySurface);
    }
    Ok(RawMesh2d {
        vertices,
        triangles,
        areas,
        area_costs: map.area_costs,
        profile: map.profile,
        wall_clearance: map.wall_clearance,
    })
}
/// Compile a walkability grid into a sliced planar asset.
pub fn bake_tilemap_2d_to_bundle(
    map: &Tilemap2d,
    grid: TileGridSpec,
) -> Result<CookedBundle2d, BakeError> {
    Ok(bake_tilemap_2d(map)?.compile(grid)?)
}
