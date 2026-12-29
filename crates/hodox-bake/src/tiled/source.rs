//! Source identity, sparse tile discovery and binary64 clipping.
use super::*;
use hodox_cook::orient_2d;
use std::collections::BTreeSet;

pub(super) fn fingerprint(
    mesh: &PreparedMesh,
    s: &Bake3dSettings,
    g: TileGridSpec,
    c: &Config,
) -> [u8; 32] {
    let mut hash = blake3::Hasher::new_derive_key("hodox-bake tiled source v3");
    hash.update(&(mesh.faces.len() as u64).to_le_bytes());
    for face in &mesh.faces {
        for x in mesh.points(face).into_iter().flatten() {
            hash.update(&x.to_le_bytes());
        }
        hash.update(&[face.tag.index() as u8]);
    }
    let p = s.profile;
    for x in [
        p.radius(),
        p.height(),
        p.max_climb(),
        p.max_slope_rad(),
        g.origin[0],
        g.origin[1],
        g.tile_size,
    ]
    .into_iter()
    .chain(s.area_costs)
    {
        hash.update(&zero(x).to_le_bytes());
    }
    hash.update(&[
        u8::from(s.wall_clearance == WallClearanceConvention::ErodedAgentCenter),
        u8::from(s.face_sidedness == FaceSidedness::UpwardOnly),
    ]);
    for x in [
        s.cell_size,
        s.cell_height,
        s.max_simplification_error,
        s.detail_sample_dist,
        s.detail_sample_max_error,
        c.cell_size,
        c.detail_sample_dist,
        c.detail_sample_max_error,
    ] {
        hash.update(&x.to_le_bytes());
    }
    for x in [
        s.min_region_area,
        s.merge_region_area,
        s.max_edge_len,
        c.tile_size,
        c.border_size,
        c.walkable_height,
        c.walkable_climb,
        c.walkable_radius,
    ] {
        hash.update(&x.to_le_bytes());
    }
    hash.update(&(s.area_volumes.len() as u64).to_le_bytes());
    for volume in &s.area_volumes {
        hash.update(&(volume.vertices.len() as u64).to_le_bytes());
        for x in volume
            .vertices
            .iter()
            .flatten()
            .copied()
            .chain([volume.min_y, volume.max_y])
        {
            hash.update(&zero(x).to_le_bytes());
        }
        hash.update(&[match volume.modifier {
            AreaModifier3d::Block => 0,
            AreaModifier3d::Area(a) => bake3d::encode_area(a).0,
        }]);
    }
    *hash.finalize().as_bytes()
}

pub(super) fn validate_box(b: Aabb<3>) -> Result<(), BakeError> {
    if (0..3).all(|i| b.min[i].is_finite() && b.max[i].is_finite() && b.min[i] <= b.max[i]) {
        Ok(())
    } else {
        Err(BakeError::InvalidSurface)
    }
}

pub(super) fn bounds(grid: TileGridSpec, coord: TileCoord) -> Result<Limits, BakeError> {
    let limits = core::array::from_fn(|i| {
        [0., 1.]
            .map(|d| zero(grid.origin[i] + (f64::from([coord.0, coord.1][i]) + d) * grid.tile_size))
    });
    if limits
        .iter()
        .any(|b| !b[0].is_finite() || !b[1].is_finite() || b[0] >= b[1])
    {
        return Err(BakeError::InvalidSettings);
    }
    Ok(limits)
}

// Find planes by their actual rounded coordinates. A quotient can round up to
// the next tile, particularly for non-integral tile sizes at large offsets.
fn range(
    grid: TileGridSpec,
    axis: usize,
    [lo, hi]: [f64; 2],
    closed: bool,
) -> Result<[i32; 2], BakeError> {
    let plane = |i: i64| grid.origin[axis] + i as f64 * grid.tile_size;
    let locate = |value: f64, include_equal: bool| {
        let mut l = i64::from(i32::MIN);
        let mut r = i64::from(i32::MAX) + 1;
        while l < r {
            let m = l + (r - l) / 2;
            let x = plane(m);
            if x < value || (include_equal && x == value) {
                l = m + 1;
            } else {
                r = m;
            }
        }
        l - 1
    };
    if lo < plane(i32::MIN.into())
        || hi > plane(i64::from(i32::MAX) + 1)
        || !lo.is_finite()
        || !hi.is_finite()
    {
        return Err(BakeError::InvalidSettings);
    }
    Ok([
        locate(lo, !closed).max(i32::MIN.into()) as i32,
        locate(hi, closed) as i32,
    ])
}

// A positive-area intersection requires strict overlap on both box axes and
// on each triangle edge normal. Canonical walkable faces are clockwise in XZ.
pub(super) fn overlaps(points: [Point; 3], limits: Limits) -> bool {
    let points = points.map(|[x, _, z]| [x, z]);
    (0..2).all(|axis| {
        points.iter().any(|p| p[axis] > limits[axis][0])
            && points.iter().any(|p| p[axis] < limits[axis][1])
    }) && (0..3).all(|i| {
        let a = points[i];
        let b = points[(i + 1) % 3];
        let corner = [
            limits[0][usize::from(b[1] > a[1])],
            limits[1][usize::from(b[0] < a[0])],
        ];
        orient_2d([a, b, corner]) < 0.
    })
}

fn visit(
    grid: TileGridSpec,
    points: [Point; 3],
    lo: [i32; 2],
    hi: [i32; 2],
    max_tiles: usize,
    out: &mut BTreeSet<TileCoord>,
) -> Result<(), BakeError> {
    let coord = TileCoord(lo[0], lo[1]);
    let lower = bounds(grid, coord)?;
    let upper = bounds(grid, TileCoord(hi[0], hi[1]))?;
    if !overlaps(points, core::array::from_fn(|i| [lower[i][0], upper[i][1]])) {
        return Ok(());
    }
    if lo == hi {
        if out.len() == max_tiles && !out.contains(&coord) {
            return Err(BakeError::BudgetExceeded);
        }
        out.insert(coord);
        return Ok(());
    }
    let axis = usize::from(lo[0].abs_diff(hi[0]) < lo[1].abs_diff(hi[1]));
    let mut left = hi;
    let mut right = lo;
    left[axis] = lo[axis] + (lo[axis].abs_diff(hi[axis]) / 2) as i32;
    right[axis] = left[axis] + 1;
    visit(grid, points, lo, left, max_tiles, out)?;
    visit(grid, points, right, hi, max_tiles, out)
}

impl TiledBaker3d {
    /// Sorted tiles with positive-area walkable input, before filtering or erosion.
    /// Returns [`BakeError::BudgetExceeded`] beyond [`DEFAULT_MAX_TILES`].
    pub fn occupied_tiles(&self) -> Result<Vec<TileCoord>, BakeError> {
        self.occupied_tiles_bounded(DEFAULT_MAX_TILES)
    }

    /// Discover at most `max_tiles` distinct occupied tiles. Overlapping faces
    /// count once. Exceeding the budget fails without returning a partial list.
    pub fn occupied_tiles_bounded(&self, max_tiles: usize) -> Result<Vec<TileCoord>, BakeError> {
        let mut out = BTreeSet::new();
        for face in &self.mesh.faces {
            if !face.area.is_walkable() {
                continue;
            }
            let points = self.mesh.points(face);
            let extent = |k: usize| {
                let values = points.map(|p| p[k]);
                [
                    values.into_iter().fold(f64::INFINITY, f64::min),
                    values.into_iter().fold(f64::NEG_INFINITY, f64::max),
                ]
            };
            let [x, x1] = range(self.grid, 0, extent(0), false)?;
            let [z, z1] = range(self.grid, 1, extent(2), false)?;
            // A nondegenerate triangle covers at least one tile in every row
            // and column of its extent, even for a thin diagonal strip.
            if x.abs_diff(x1).max(z.abs_diff(z1)) as usize >= max_tiles {
                return Err(BakeError::BudgetExceeded);
            }
            visit(self.grid, points, [x, z], [x1, z1], max_tiles, &mut out)?;
        }
        Ok(out.into_iter().collect())
    }

    /// Sorted tiles whose closed padded footprints touch the changed box.
    /// Include border neighbors even when the change ends on a padding plane.
    /// Returns [`BakeError::BudgetExceeded`] beyond [`DEFAULT_MAX_TILES`].
    pub fn affected_tiles(&self, bounds: Aabb<3>) -> Result<Vec<TileCoord>, BakeError> {
        self.affected_tiles_bounded(bounds, DEFAULT_MAX_TILES)
    }

    /// Like [`Self::affected_tiles`], with a caller-selected limit checked
    /// before allocating the result.
    pub fn affected_tiles_bounded(
        &self,
        bounds: Aabb<3>,
        max_tiles: usize,
    ) -> Result<Vec<TileCoord>, BakeError> {
        validate_box(bounds)?;
        let pad = self.required_border();
        let axis = |k: usize| -> Result<[i32; 2], BakeError> {
            let [lo, hi] = range(
                self.grid,
                k / 2,
                [bounds.min[k] - pad, bounds.max[k] + pad],
                true,
            )?;
            // Subtracting the border from the box need not invert the rounded
            // padded plane. Check one more neighbor at both ends, then trim.
            let mut candidates = lo.saturating_sub(1)..=hi.saturating_add(1);
            let first = candidates
                .find(|&i| self.plane(k / 2, i, self.config.width) >= bounds.min[k])
                .ok_or(BakeError::InvalidSettings)?;
            let last = (first..=hi.saturating_add(1))
                .rfind(|&i| self.plane(k / 2, i, 0) <= bounds.max[k])
                .ok_or(BakeError::InvalidSettings)?;
            Ok([first, last])
        };
        let [x, x1] = axis(0)?;
        let [z, z1] = axis(2)?;
        let count = (u64::from(x.abs_diff(x1)) + 1)
            .checked_mul(u64::from(z.abs_diff(z1)) + 1)
            .filter(|&n| n <= max_tiles as u64)
            .ok_or(BakeError::BudgetExceeded)?;
        let mut out = Vec::new();
        out.try_reserve_exact(count as usize)
            .map_err(|_| BakeError::BudgetExceeded)?;
        for i in x..=x1 {
            for j in z..=z1 {
                out.push(TileCoord(i, j));
            }
        }
        Ok(out)
    }
}
