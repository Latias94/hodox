use crate::*;
use hodox_cook::{CookedBundle3d, RawMesh3d, orient_2d, walkable_3d};

/// Regular XZ terrain. Heights are offsets from the origin's Y coordinate.
#[derive(Debug, Clone)]
pub struct Heightfield3d {
    /// Cell columns along X.
    pub cols: usize,
    /// Cell rows along Z.
    pub rows: usize,
    /// Base XYZ position of the first sample.
    pub origin: [f64; 3],
    /// XZ spacing.
    pub cell_size: f64,
    /// Row-major grid of (cols + 1) by (rows + 1) samples.
    pub heights: Vec<f64>,
    /// Optional row-major area per cell, defaulting to area zero.
    pub areas: Option<Vec<NavAreaId>>,
    /// Target agent and slope limit.
    pub profile: AgentProfile,
    /// Meaning of the terrain boundary.
    pub wall_clearance: WallClearanceConvention,
    /// Cost per traversal area.
    pub area_costs: [f64; AREA_COUNT],
}
/// Use the low-low to high-high diagonal, keeping each legal face independently.
/// Triangles use the compiler's CCW XZ convention. Runtime normals point up.
pub fn bake_heightfield_3d(h: &Heightfield3d) -> Result<RawMesh3d, BakeError> {
    let count = check_grid(h.cols, h.rows, h.cell_size)?;
    check_costs(&h.area_costs)?;
    let stride = h.cols + 1;
    if stride.checked_mul(h.rows + 1) != Some(h.heights.len())
        || h.areas.as_ref().is_some_and(|a| a.len() != count)
    {
        return Err(BakeError::InvalidSurface);
    }
    let xs = axis(h.origin[0], h.cell_size, h.cols)?;
    let zs = axis(h.origin[2], h.cell_size, h.rows)?;
    let mut vertices = Vec::with_capacity(h.heights.len());
    for (i, &height) in h.heights.iter().enumerate() {
        let y = zero(h.origin[1] + height);
        if !height.is_finite() || !h.origin[1].is_finite() {
            return Err(BakeError::InvalidSurface);
        }
        vertices.push([xs[i % stride], y, zs[i / stride]])
    }
    let mut triangles = Vec::new();
    let mut areas = Vec::new();
    for cell in 0..count {
        let a = cell + cell / h.cols;
        let d = a + stride;
        for tri in [[a, a + 1, d + 1], [a, d + 1, d]] {
            let local = tri.map(|i| {
                [
                    (i % stride) as f64 * h.cell_size,
                    h.heights[i],
                    (i / stride) as f64 * h.cell_size,
                ]
            });
            let walkable = walkable_3d(local, h.profile);
            let world = tri.map(|i| vertices[i]);
            // A large common height can hide a lost rise even if each sample
            // individually survived translation to within relative tolerance.
            if orient_2d(world.map(|[x, _, z]| [x, z])) <= 0.
                || (0..3).any(|i| {
                    let j = (i + 1) % 3;
                    !faithful_delta(world[i][1] - h.origin[1], local[i][1])
                        || !faithful_delta(world[j][1] - world[i][1], local[j][1] - local[i][1])
                })
                || walkable != walkable_3d(world, h.profile)
            {
                return Err(BakeError::InvalidSettings);
            }
            if walkable {
                triangles.push(tri.map(|v| v as u32));
                areas.push(
                    h.areas
                        .as_ref()
                        .map_or(NavAreaId::new(0).unwrap(), |a| a[cell]),
                );
            }
        }
    }
    if triangles.is_empty() {
        return Err(BakeError::EmptySurface);
    }
    Ok(RawMesh3d {
        vertices,
        triangles,
        areas,
        area_costs: h.area_costs,
        profile: h.profile,
        wall_clearance: h.wall_clearance,
    })
}
/// Compile a terrain without any binary32 or voxel conversion.
pub fn bake_heightfield_3d_to_bundle(
    h: &Heightfield3d,
    grid: TileGridSpec,
) -> Result<CookedBundle3d, BakeError> {
    Ok(bake_heightfield_3d(h)?.compile(grid)?)
}
