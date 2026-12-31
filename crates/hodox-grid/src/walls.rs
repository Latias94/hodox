use crate::storage::ChunkWindow;
use crate::{
    ChunkedGrid, GridCell, GridError, GridProjection, GridScratch, GridTopology,
    coords::{HEX, SQUARE},
    scratch::push,
};
use alloc::vec::Vec;
use verim::{DVec2, Vec2};

/// How an avoidance solver should account for agent radius.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GridWallClearance {
    /// Physical boundary. Apply one agent radius.
    SolidBoundary,
    /// Already offset to the agent center. Apply no additional radius.
    ErodedAgentCenter,
}

/// Directed boundary with walkable space on its left.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GridWallSegment {
    /// First vertex.
    pub start: DVec2,
    /// Last vertex.
    pub end: DVec2,
    /// Inherited radius convention.
    pub clearance: GridWallClearance,
}

impl GridWallSegment {
    /// Subtract the local frame origin before narrowing. Reject collapsed
    /// endpoints and any non-finite result.
    pub fn try_rebase_f32(self, origin: DVec2) -> Option<[Vec2; 2]> {
        let [a, b] = [self.start, self.end].map(|p| {
            let v = p - origin;
            Vec2::new(v.x as f32, v.y as f32)
        });
        let d = b - a;
        let length_sq = d.dot(d);
        (length_sq.is_finite()
            && length_sq > 0.
            && (self.start.x == self.end.x || d.x != 0.)
            && (self.start.y == self.end.y || d.y != 0.))
            .then_some([a, b])
    }
}

fn margin(projection: GridProjection) -> f64 {
    match projection {
        GridProjection::Orthogonal { cell_size: s, .. }
        | GridProjection::IsoDiamond { tile_size: s, .. } => s.x.max(s.y),
        GridProjection::HexPointy { radius, .. } | GridProjection::HexFlat { radius, .. } => radius,
    }
}

/// Extract oriented local boundaries in canonical cell and edge order.
/// Include cells whose centers lie within the radius plus one tile extent.
/// Collinear square edges are joined across page seams. The caller supplies
/// the clearance convention of the terrain, no additional erosion is applied.
#[expect(
    clippy::too_many_arguments,
    reason = "The query frame, terrain policy and both caller buffers are independent"
)]
pub fn extract_wall_segments_into(
    grid: &ChunkedGrid,
    projection: GridProjection,
    center: DVec2,
    radius: f64,
    area_mask: u32,
    clearance: GridWallClearance,
    scratch: &mut GridScratch,
    out: &mut Vec<GridWallSegment>,
) -> Result<(), GridError> {
    out.clear();
    let boundary = &mut scratch.boundary;
    boundary.clear();
    projection.validate(grid.topology())?;
    let reach = radius + margin(projection);
    if !center.is_finite() || !reach.is_finite() || radius < 0. {
        return Err(GridError::InvalidProjection);
    }
    let mut lo = (i64::MAX, i64::MAX);
    let mut hi = (i64::MIN, i64::MIN);
    for x in [-reach, reach] {
        for y in [-reach, reach] {
            let p = projection.inverse(center + DVec2::new(x, y));
            if !p.is_finite() {
                return Err(GridError::InvalidProjection);
            }
            lo.0 = lo.0.min((p.x as i64).saturating_sub(2));
            lo.1 = lo.1.min((p.y as i64).saturating_sub(2));
            hi.0 = hi.0.max((p.x as i64).saturating_add(2));
            hi.1 = hi.1.max((p.y as i64).saturating_add(2));
        }
    }
    let hex = grid.topology() == GridTopology::Hex;
    let normals = if hex { &HEX[..] } else { &SQUARE[..4] };
    let window = ChunkWindow::new(grid);
    let walkable = |c| window.get_cell(c).is_some_and(|v| v.is_passable(area_mask));
    let exposed = |c: GridCell, (dx, dy)| !c.checked_offset(dx, dy).is_some_and(walkable);
    for c in grid.resident_cells(lo, hi) {
        let delta = (projection.cell_center(c) - center) / reach;
        if delta.dot(delta) <= 1. && walkable(c) && normals.iter().any(|&d| exposed(c, d)) {
            let (points, n) = projection.cell_corners(c);
            // Each turn must remain strictly convex after projection. Translate
            // before summing areas to avoid cancellation at large origins.
            let mut area = 0.;
            for i in 0..n {
                let (a, b, d) = (points[i], points[(i + 1) % n], points[(i + 2) % n]);
                let turn = (b - a).perp_dot(d - a);
                if !turn.is_finite() || turn <= 0. {
                    return Err(GridError::InvalidProjection);
                }
                area += (a - points[0]).perp_dot(b - points[0]);
            }
            if !area.is_finite() || area <= 0. {
                return Err(GridError::InvalidProjection);
            }
            push(boundary, c)?
        }
    }
    boundary.sort_unstable_by_key(|c| c.key());
    for &c in boundary.iter() {
        let (points, n) = projection.cell_corners(c);
        for (i, &normal) in normals.iter().enumerate() {
            if !exposed(c, normal) {
                continue;
            }
            let mut last = c;
            if !hex {
                // Two consecutive edges with identical outward normal imply
                // two free and two solid quadrants. A saddle cannot satisfy this.
                let contiguous = |p: GridCell| {
                    boundary.binary_search_by_key(&p.key(), |v| v.key()).is_ok()
                        && exposed(p, normal)
                };
                let (dx, dy) = (-normal.1, normal.0);
                if c.checked_offset(-dx, -dy).is_some_and(contiguous) {
                    continue;
                }
                while let Some(next) = last.checked_offset(dx, dy).filter(|&p| contiguous(p)) {
                    last = next
                }
            }
            let start = points[i];
            let end = projection.cell_corners(last).0[(i + 1) % n];
            if start == end || !start.is_finite() || !end.is_finite() {
                return Err(GridError::InvalidProjection);
            }
            push(
                out,
                GridWallSegment {
                    start,
                    end,
                    clearance,
                },
            )?;
        }
    }
    Ok(())
}
