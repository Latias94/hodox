use crate::{BakeError, TileGridSpec};
use hodox_cook::{CookError, CookedBundle2d, RawMesh2d, compile_tilemap_2d_to_raw};
pub use hodox_cook::{HexOrientation, HexTilemap2d, Tilemap2d, TilemapMeshMode};

/// Emit two CCW faces per walkable cell, splitting checkerboard saddles.
pub fn bake_tilemap_2d(map: &Tilemap2d) -> Result<RawMesh2d, BakeError> {
    let count = crate::check_grid(map.width, map.height, map.cell_size[0])?;
    crate::check_costs(&map.area_costs)?;
    if map.cells.len() != count || !map.cell_size[1].is_finite() || map.cell_size[1] <= 0. {
        return Err(BakeError::InvalidSurface);
    }
    compile_tilemap_2d_to_raw(map).map_err(|err| match err {
        CookError::GridMismatch => BakeError::InvalidSettings,
        CookError::InvalidGeometry if map.cells.iter().all(Option::is_none) => {
            BakeError::EmptySurface
        }
        _ => BakeError::InvalidSurface,
    })
}

/// Keep the offline source-face ordering and sliced HODXBN provenance.
/// For independently replaceable tiles use [`hodox_cook::compile_tilemap_2d`].
pub fn bake_tilemap_2d_to_bundle(
    map: &Tilemap2d,
    grid: TileGridSpec,
) -> Result<CookedBundle2d, BakeError> {
    Ok(bake_tilemap_2d(map)?.compile(grid)?)
}
