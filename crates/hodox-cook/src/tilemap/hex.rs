use super::*;

/// Orientation of the regular hexagons.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HexOrientation {
    /// Top and bottom corners lie on the vertical center line.
    Pointy,
    /// Left and right corners lie on the horizontal center line.
    Flat,
}

/// Sparse walkable axial cells. Omitted coordinates are blocked.
#[derive(Debug, Clone, PartialEq)]
pub struct HexTilemap2d {
    /// Grid orientation.
    pub orientation: HexOrientation,
    /// Center of axial cell (0,0).
    pub origin: [f64; 2],
    /// Center-to-corner distance.
    pub radius: f64,
    /// Unique axial coordinates and their traversal areas, in any order.
    pub cells: Vec<([i32; 2], NavAreaId)>,
    /// Walkable agent profile.
    pub profile: AgentProfile,
    /// Meaning of the authored boundaries.
    pub wall_clearance: WallClearanceConvention,
    /// Positive traversal costs.
    pub area_costs: [f64; AREA_COUNT],
}

/// Emit four CCW triangles per hex. All neighbors index the same integer
/// lattice before projection. Duplicate cells and invalid radii are rejected.
pub fn compile_hex_tilemap_2d_to_raw(map: &HexTilemap2d) -> Result<RawMesh2d> {
    if !map.radius.is_finite()
        || map.radius <= 0.
        || map.cells.is_empty()
        || map.cells.len() > u32::MAX as usize / 12
        || !map.origin.iter().all(|x| x.is_finite())
        || !map.area_costs.iter().all(|&x| x.is_finite() && x > 0.)
    {
        return Err(CookError::InvalidGeometry);
    }
    let mut cells = map.cells.clone();
    cells.sort_unstable_by_key(|c| c.0);
    if cells.windows(2).any(|w| w[0].0 == w[1].0) {
        return Err(CookError::InvalidGeometry);
    }
    let half = map.radius * 0.5;
    let apothem = verim::sqrt_f64(3.) * half;
    let (pitch, offsets) = match map.orientation {
        HexOrientation::Pointy => (
            [apothem, half],
            [[1, 1], [0, 2], [-1, 1], [-1, -1], [0, -2], [1, -1]],
        ),
        HexOrientation::Flat => (
            [half, apothem],
            [[2, 0], [1, 1], [-1, 1], [-2, 0], [-1, -1], [1, -1]],
        ),
    };
    let mut indices = BTreeMap::new();
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    let mut areas = Vec::new();
    for (axial, area) in cells {
        let [q, r] = axial.map(i64::from);
        let [x, y] = match map.orientation {
            HexOrientation::Pointy => [2 * q + r, 3 * r],
            HexOrientation::Flat => [3 * q, q + 2 * r],
        };
        // Alternate the first corner by lattice column. At a shared vertex
        // the three fans then contribute either 4+1+1 or 2+2+2 faces.
        let column = match map.orientation {
            HexOrientation::Pointy => q + r,
            HexOrientation::Flat => q,
        };
        let mut order = offsets;
        if column & 1 != 0 {
            order.rotate_left(3);
        }
        let corners = order.map(|[dx, dy]| {
            let key = [x + dx, y + dy];
            *indices.entry(key).or_insert_with(|| {
                let index = vertices.len() as u32;
                vertices.push(core::array::from_fn(|i| {
                    zero(map.origin[i] + key[i] as f64 * pitch[i])
                }));
                index
            })
        });
        for i in 1..5 {
            let tri = [corners[0], corners[i], corners[i + 1]];
            let points: [[f64; 2]; 3] = tri.map(|j| vertices[j as usize]);
            if !points.iter().flatten().all(|x| x.is_finite()) {
                return Err(CookError::InvalidGeometry);
            }
            let det = crate::orient_2d(points);
            if !det.is_finite() || det <= 0. {
                return Err(CookError::InvalidGeometry);
            }
            triangles.push(tri);
            areas.push(area);
        }
    }
    Ok(RawMesh2d {
        vertices,
        triangles,
        areas,
        profile: map.profile,
        wall_clearance: map.wall_clearance,
        area_costs: map.area_costs,
    })
}

/// Slice the indexed axial mesh, preserving shared source edges across cuts.
pub fn compile_hex_tilemap_2d(map: &HexTilemap2d, grid: TileGridSpec) -> Result<CookedBundle2d> {
    compile_hex_tilemap_2d_to_raw(map)?.compile(grid)
}
