//! Rectangular and axial grids compiled from integer topology.
//! The full aligned compiler uses island zero. For streaming, use one stable
//! layer (island) and cell resolution per grid, and retain empty results too.

mod borders;
mod hex;
mod mesh;
pub use borders::*;
pub use hex::*;

use crate::{
    CookError, CookedBundle2d, CookedTile2d, ProfileProduct, RawMesh2d, TileGridSpec, TileKey,
    codec::Result, slicer::edge_id,
};
use alloc::{collections::BTreeMap, vec, vec::Vec};
use hodox::{
    filter::{AREA_COUNT, NavAreaId},
    identity::{
        AgentProfile, IslandId, LogicalFaceId, SurfaceSheetId, TileCoord, WallClearanceConvention,
    },
    math::canonicalize_f64 as zero,
};

/// Choice of triangulation. Path costs can differ between modes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum TilemapMeshMode {
    /// Reserve two source faces per slot, including blocked cells. The parent
    /// ID is `2 * (y * width + x) + half` within the full aligned tile or the
    /// unaligned source map. See [`compile_tilemap_2d`] for slice IDs.
    #[default]
    PerCell,
    /// Merge same-area rectangles within each tile and triangulate their perimeters.
    /// Face IDs name integer triangle geometry. Editing a rectangle can replace its faces.
    GreedyRectMerged,
}

/// Row-major cells, with the lower left corner of cell (0,0) at `origin`.
#[derive(Debug, Clone, PartialEq)]
pub struct Tilemap2d {
    /// Number of columns.
    pub width: usize,
    /// Number of rows.
    pub height: usize,
    /// Local XY lower bound.
    pub origin: [f64; 2],
    /// Cell width and height in local units.
    pub cell_size: [f64; 2],
    /// A missing area denotes a blocked cell.
    pub cells: Vec<Option<NavAreaId>>,
    /// Target agent. Pass `None` to constructors for [`AgentProfile::humanoid_default`].
    pub profile: AgentProfile,
    /// Interpretation of the walkable boundary.
    pub wall_clearance: WallClearanceConvention,
    /// Positive cost per traversal area.
    pub area_costs: [f64; AREA_COUNT],
}

impl Tilemap2d {
    /// Map row-major square cells to area zero (`true`) or walls (`false`).
    pub fn from_bool_grid(
        width: usize,
        height: usize,
        cell_size: f64,
        walkable: &[bool],
        profile: impl Into<Option<AgentProfile>>,
    ) -> Self {
        Self::from_bool_grid_rect(width, height, [cell_size; 2], walkable, profile)
    }

    /// Assign an optional traversal area to each row-major square cell.
    pub fn from_area_grid(
        width: usize,
        height: usize,
        cell_size: f64,
        cells: impl Into<Vec<Option<NavAreaId>>>,
        profile: impl Into<Option<AgentProfile>>,
    ) -> Self {
        Self::from_area_grid_rect(width, height, [cell_size; 2], cells, profile)
    }

    /// Map row-major rectangular cells to area zero (`true`) or walls (`false`).
    pub fn from_bool_grid_rect(
        width: usize,
        height: usize,
        cell_size: [f64; 2],
        walkable: &[bool],
        profile: impl Into<Option<AgentProfile>>,
    ) -> Self {
        let cells = walkable
            .iter()
            .map(|&open| open.then_some(NavAreaId::DEFAULT))
            .collect::<Vec<_>>();
        Self::from_area_grid_rect(width, height, cell_size, cells, profile)
    }

    /// Assign an optional traversal area to each row-major rectangular cell.
    /// Baking checks the dimensions and requires exactly `width * height` entries.
    pub fn from_area_grid_rect(
        width: usize,
        height: usize,
        cell_size: [f64; 2],
        cells: impl Into<Vec<Option<NavAreaId>>>,
        profile: impl Into<Option<AgentProfile>>,
    ) -> Self {
        Self {
            width,
            height,
            origin: [0.; 2],
            cell_size,
            cells: cells.into(),
            profile: profile
                .into()
                .unwrap_or_else(AgentProfile::humanoid_default),
            wall_clearance: WallClearanceConvention::SolidBoundary,
            area_costs: [1.; AREA_COUNT],
        }
    }
}

/// A complete, grid-aligned tile in row-major order, starting at its lower left.
#[derive(Debug, Clone, PartialEq)]
pub struct TilemapChunk2d {
    /// Address on the common grid.
    pub coord: TileCoord,
    /// Number of columns in one tile.
    pub width: usize,
    /// Number of rows in one tile.
    pub height: usize,
    /// Authored pitch, checked against the tile size on both axes.
    pub cell_size: [f64; 2],
    /// One traversal area per cell, or `None` for a wall.
    pub cells: Vec<Option<NavAreaId>>,
    /// Stable island namespace for border contracts.
    pub layer_id: u64,
    /// Agent admitted by this product.
    pub profile: AgentProfile,
    /// Meaning of the authored boundaries.
    pub wall_clearance: WallClearanceConvention,
    /// Positive traversal costs.
    pub area_costs: [f64; AREA_COUNT],
}

/// A loaded chunk, including the evidence needed to reconnect it independently.
#[derive(Debug, Clone, PartialEq)]
pub struct TileBakeResult2d {
    resolution: [usize; 2],
    bounds: [[f64; 2]; 2],
    pitch: [f64; 2],
    /// Grid address.
    pub coord: TileCoord,
    /// Base geometry, absent for a loaded but entirely blocked chunk.
    pub tile: Option<CookedTile2d>,
    /// Profile at product index zero.
    pub profile: AgentProfile,
    /// Clearance at product index zero.
    pub wall_clearance: WallClearanceConvention,
    /// Island namespace inherited from the input.
    pub layer_id: u64,
    /// Exposed edges ordered by side and increasing offset.
    pub borders: Vec<TileBorderWitness2d>,
}

impl TileBakeResult2d {
    fn key(&self) -> TileKey {
        TileKey {
            island: IslandId(self.layer_id),
            coord: self.coord,
            ..TileKey::default()
        }
    }
}

fn validate_cells(
    size: [usize; 2],
    pitch: [f64; 2],
    count: usize,
    costs: &[f64; AREA_COUNT],
) -> Result<()> {
    if size.contains(&0)
        || size[0].checked_mul(size[1]) != Some(count)
        || count > u32::MAX as usize / 2
        || !pitch.iter().chain(costs).all(|&v| v.is_finite() && v > 0.)
    {
        return Err(CookError::InvalidGeometry);
    }
    Ok(())
}

// The last plane belongs to the grid. Never reconstruct it by stepping from
// this tile's lower bound, even when the authored pitch divides the side.
fn planes(start: f64, step: f64, n: usize, end: Option<f64>) -> Result<Vec<f64>> {
    let mut values: Vec<_> = (0..n).map(|i| zero(start + i as f64 * step)).collect();
    values.push(zero(end.unwrap_or(start + n as f64 * step)));
    if values.windows(2).any(|p| {
        let delta = p[1] - p[0];
        !delta.is_finite() || delta <= 0. || (delta - step).abs() > step * 1e-9
    }) {
        return Err(CookError::GridMismatch);
    }
    Ok(values)
}

/// Build an unsliced per-cell source mesh, preserving row order and saddle splits.
/// Compiling this raw mesh uses dense source indices. Use [`compile_tilemap_2d`]
/// to retain cell slots. A fully blocked map returns [`CookError::InvalidGeometry`].
pub fn compile_tilemap_2d_to_raw(map: &Tilemap2d) -> Result<RawMesh2d> {
    Ok(per_cell_source(map)?.0)
}

fn per_cell_source(map: &Tilemap2d) -> Result<(RawMesh2d, Vec<LogicalFaceId>)> {
    let size = [map.width, map.height];
    validate_cells(size, map.cell_size, map.cells.len(), &map.area_costs)?;
    let xs = planes(map.origin[0], map.cell_size[0], map.width, None)?;
    let ys = planes(map.origin[1], map.cell_size[1], map.height, None)?;
    let mesh = mesh::build(size, size, &map.cells, TilemapMeshMode::PerCell)?;
    if mesh.triangles.is_empty() {
        return Err(CookError::InvalidGeometry);
    }
    Ok((
        RawMesh2d {
            vertices: mesh.vertices(&xs, &ys),
            triangles: mesh.triangles,
            areas: mesh.areas,
            area_costs: map.area_costs,
            profile: map.profile,
            wall_clearance: map.wall_clearance,
        },
        mesh.faces,
    ))
}

fn aligned(n: usize, step: f64, side: f64) -> bool {
    n > 0 && step * n as f64 == side
}

/// Compile a single tile without consulting any neighbor. Both authored pitches
/// must match the grid exactly by multiplication. A mismatched
/// resolution returns [`CookError::GridMismatch`].
pub fn compile_tilemap_2d_tile(
    chunk: &TilemapChunk2d,
    grid: TileGridSpec,
    mode: TilemapMeshMode,
) -> Result<TileBakeResult2d> {
    compile_chunk(chunk, [chunk.width, chunk.height], grid, mode)
}

// A finite map may end inside its last row or column of tiles. Keep the
// missing cells blocked implicitly, without allocating the padded rectangle.
fn compile_chunk(
    chunk: &TilemapChunk2d,
    resolution: [usize; 2],
    mut grid: TileGridSpec,
    mode: TilemapMeshMode,
) -> Result<TileBakeResult2d> {
    grid.origin = grid.origin.map(zero);
    grid.validate()?;
    let size = [chunk.width, chunk.height];
    if !(0..2).all(|i| aligned(resolution[i], chunk.cell_size[i], grid.tile_size)) {
        return Err(CookError::GridMismatch);
    }
    validate_cells(size, chunk.cell_size, chunk.cells.len(), &chunk.area_costs)?;
    let bounds = grid.bounds(chunk.coord)?;
    let axis = |i: usize| {
        planes(
            bounds[i][0],
            chunk.cell_size[i],
            size[i],
            (size[i] == resolution[i]).then_some(bounds[i][1]),
        )
    };
    let (xs, ys) = (axis(0)?, axis(1)?);
    let mut result = TileBakeResult2d {
        resolution,
        bounds,
        pitch: chunk.cell_size,
        coord: chunk.coord,
        tile: None,
        profile: chunk.profile,
        wall_clearance: chunk.wall_clearance,
        layer_id: chunk.layer_id,
        borders: Vec::new(),
    };
    if chunk.cells.iter().all(Option::is_none) {
        return Ok(result);
    }
    let mesh = mesh::build(size, resolution, &chunk.cells, mode)?;
    let vertices = mesh.vertices(&xs, &ys);
    // A planar layer has one stable sheet. Only indexed edges or explicit
    // reciprocal contracts supply connectivity, including at saddles.
    let tile = CookedTile2d {
        profile_index: 0,
        vertex_sources: (0..vertices.len() as u32).map(|i| edge_id(i, i)).collect(),
        vertices,
        sheets: vec![SurfaceSheetId(0); mesh.triangles.len()],
        triangles: mesh.triangles,
        logical_faces: mesh.faces,
        areas: mesh.areas,
        area_costs: chunk.area_costs,
    };
    tile.validate(chunk.profile, bounds, result.key(), &mut Default::default())?;
    result.borders = borders::collect(&result, &tile, &mesh.points)?;
    result.tile = Some(tile);
    Ok(result)
}

/// Compile on island zero. Maps starting at a tile corner with aligned cell
/// sizes use the streaming compiler, implicitly blocking cells beyond the map.
/// Aligned `PerCell` requires twice the full tile slot count to fit in `u32`.
/// Unaligned maps use row-major map slots as source parents, with the fragment
/// index in the upper 32 bits. Keep the grid, map origin, pitch and stride fixed.
/// Fully blocked maps return [`CookError::InvalidGeometry`].
///
/// ```
/// use hodox_cook::{Tilemap2d, TilemapMeshMode, TileGridSpec, compile_tilemap_2d};
/// let cells = Tilemap2d::from_bool_grid(4, 2, 1., &[true; 8], None);
/// let bundle = compile_tilemap_2d(&cells, TileGridSpec::origin_zero(2.),
///     TilemapMeshMode::GreedyRectMerged).unwrap();
/// assert_eq!(bundle.seams.len(), 2);
/// ```
pub fn compile_tilemap_2d(
    map: &Tilemap2d,
    mut grid: TileGridSpec,
    mode: TilemapMeshMode,
) -> Result<CookedBundle2d> {
    grid.origin = grid.origin.map(zero);
    grid.validate()?;
    let size = [map.width, map.height];
    validate_cells(size, map.cell_size, map.cells.len(), &map.area_costs)?;
    let first = grid.coord_at(map.origin)?;
    let bounds = grid.bounds(first)?;
    let [width, height] = map
        .cell_size
        .map(|pitch| (grid.tile_size / pitch + 0.5) as usize);
    let resolution = [width, height];
    if resolution.into_iter().enumerate().any(|(i, n)| {
        map.origin[i] != bounds[i][0] || !aligned(n, map.cell_size[i], grid.tile_size)
    }) {
        let (raw, parents) = per_cell_source(map)?;
        return raw.compile_with_parents(grid, Some(&parents));
    }
    if width
        .checked_mul(height)
        .is_none_or(|n| n > u32::MAX as usize / 2)
    {
        return match mode {
            TilemapMeshMode::PerCell => Err(CookError::InvalidGeometry),
            TilemapMeshMode::GreedyRectMerged => compile_tilemap_2d_to_raw(map)?.compile(grid),
        };
    }
    let mut results = Vec::new();
    for y in (0..map.height).step_by(height) {
        for x in (0..map.width).step_by(width) {
            let coord = TileCoord(
                first
                    .0
                    .checked_add((x / width) as i32)
                    .ok_or(CookError::GridMismatch)?,
                first
                    .1
                    .checked_add((y / height) as i32)
                    .ok_or(CookError::GridMismatch)?,
            );
            let width = width.min(map.width - x);
            let height = height.min(map.height - y);
            let cells = (y..y + height)
                .flat_map(|row| {
                    let start = row * map.width + x;
                    map.cells[start..start + width].iter().copied()
                })
                .collect();
            let chunk = TilemapChunk2d {
                coord,
                width,
                height,
                cells,
                cell_size: map.cell_size,
                layer_id: 0,
                profile: map.profile,
                wall_clearance: map.wall_clearance,
                area_costs: map.area_costs,
            };
            let result = compile_chunk(&chunk, resolution, grid, mode)?;
            if result.tile.is_some() {
                results.push(result);
            }
        }
    }
    if results.is_empty() {
        return Err(CookError::InvalidGeometry);
    }
    let seams = reconcile_tilemap_seams_2d(&results)?;
    let tiles = results
        .into_iter()
        .filter_map(|r| {
            let key = r.key();
            Some((key, r.tile?))
        })
        .collect();
    let bundle = CookedBundle2d {
        grid,
        profiles: vec![ProfileProduct {
            profile: map.profile,
            wall_clearance: map.wall_clearance,
        }],
        tiles,
        seams,
        links: BTreeMap::new(),
        debug_symbols: None,
    };
    bundle.validate()?;
    Ok(bundle)
}
