use crate::{GridCell, GridError, GridTopology};
use verim::{DVec2, sqrt_f64};

/// Continuous world mapping. Square origins are the logical (0,0) vertex.
/// Hex origins are the center of axial (0,0). Validate before projecting.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GridProjection {
    /// Axis-aligned rectangles.
    Orthogonal {
        /// Lower left vertex of cell zero.
        origin: DVec2,
        /// Width and height.
        cell_size: DVec2,
    },
    /// Logical axes run up-right and up-left.
    IsoDiamond {
        /// Bottom vertex of cell zero.
        origin: DVec2,
        /// Full horizontal and vertical diagonals.
        tile_size: DVec2,
    },
    /// Regular hexagons with a vertex pointing up.
    HexPointy {
        /// Center of cell zero.
        origin: DVec2,
        /// Circumradius.
        radius: f64,
    },
    /// Regular hexagons with a horizontal top edge.
    HexFlat {
        /// Center of cell zero.
        origin: DVec2,
        /// Circumradius.
        radius: f64,
    },
}

// Vertices in logical units for squares and thirds of axial units for hexes.
const SQUARE_VERTICES: [(i64, i64); 4] = [(0, 0), (1, 0), (1, 1), (0, 1)];
const HEX_VERTICES: [(i64, i64); 6] = [(2, -1), (1, 1), (-1, 2), (-2, 1), (-1, -1), (1, -2)];

// Core on the MSRV does not expose f64::floor. Inputs are range checked first.
fn floor(x: f64) -> i64 {
    let n = x as i64;
    n - i64::from(x < n as f64)
}

impl GridProjection {
    fn hex(self) -> bool {
        matches!(self, Self::HexPointy { .. } | Self::HexFlat { .. })
    }

    fn valid(self) -> bool {
        match self {
            Self::Orthogonal {
                origin,
                cell_size: s,
            }
            | Self::IsoDiamond {
                origin,
                tile_size: s,
            } => origin.is_finite() && s.is_finite() && s.x > 0. && s.y > 0.,
            Self::HexPointy { origin, radius } | Self::HexFlat { origin, radius } => {
                origin.is_finite() && radius.is_finite() && radius > 0.
            }
        }
    }

    /// Check dimensions and the logical graph family.
    pub fn validate(self, topology: GridTopology) -> Result<(), GridError> {
        if !self.valid() {
            Err(GridError::InvalidProjection)
        } else if self.hex() != (topology == GridTopology::Hex) {
            Err(GridError::IncompatibleProjection)
        } else {
            Ok(())
        }
    }

    fn project(self, x: f64, y: f64) -> DVec2 {
        match self {
            Self::Orthogonal {
                origin,
                cell_size: s,
            } => origin + DVec2::new(x * s.x, y * s.y),
            Self::IsoDiamond {
                origin,
                tile_size: s,
            } => origin + DVec2::new((x - y) * 0.5 * s.x, (x + y) * 0.5 * s.y),
            Self::HexPointy { origin, radius } => {
                origin + DVec2::new(sqrt_f64(3.) * (x + 0.5 * y), 1.5 * y) * radius
            }
            Self::HexFlat { origin, radius } => {
                origin + DVec2::new(1.5 * x, sqrt_f64(3.) * (y + 0.5 * x)) * radius
            }
        }
    }
    pub(crate) fn inverse(self, point: DVec2) -> DVec2 {
        match self {
            Self::Orthogonal {
                origin,
                cell_size: s,
            } => {
                let p = point - origin;
                DVec2::new(p.x / s.x, p.y / s.y)
            }
            Self::IsoDiamond {
                origin,
                tile_size: s,
            } => {
                let p = point - origin;
                let (x, y) = (p.x / s.x, p.y / s.y);
                DVec2::new(y + x, y - x)
            }
            Self::HexPointy { origin, radius } => {
                let p = (point - origin) / radius;
                let y = p.y / 1.5;
                DVec2::new(p.x / sqrt_f64(3.) - 0.5 * y, y)
            }
            Self::HexFlat { origin, radius } => {
                let p = (point - origin) / radius;
                let x = p.x / 1.5;
                DVec2::new(x, p.y / sqrt_f64(3.) - 0.5 * x)
            }
        }
    }

    /// World-space center of a logical cell.
    pub fn cell_center(self, cell: GridCell) -> DVec2 {
        let d = if self.hex() { 0. } else { 0.5 };
        self.project(f64::from(cell.x) + d, f64::from(cell.y) + d)
    }

    /// Half-open square ownership or nearest cube cell. Equal rounding errors
    /// are repaired in q, r, s priority order. Invalid or out-of-domain points return `None`.
    pub fn world_to_cell(self, point: DVec2) -> Option<GridCell> {
        if !self.valid() {
            return None;
        }
        let p = self.inverse(point);
        let limit = f64::from(i32::MAX) + 2.0;
        if !p.is_finite() || p.x.abs() > limit || p.y.abs() > limit {
            return None;
        }
        if !self.hex() {
            return self.square_owner(point, floor(p.x), floor(p.y));
        }
        let s = -(p.x + p.y);
        let (mut x, mut y, z) = (floor(p.x + 0.5), floor(p.y + 0.5), floor(s + 0.5));
        let (dx, dy, dz) = (
            (x as f64 - p.x).abs(),
            (y as f64 - p.y).abs(),
            (z as f64 - s).abs(),
        );
        if dx >= dy && dx >= dz {
            x = -y - z
        } else if dy >= dz {
            y = -x - z
        }
        GridCell::wide(x, y)
    }

    // The inverse can round up to a plane, even to MAX + 1. Keep the
    // candidate wide until checking the actual projected half-open edges.
    fn square_owner(self, point: DVec2, x: i64, y: i64) -> Option<GridCell> {
        if let Self::Orthogonal { origin, cell_size } = self {
            let locate = |value, base: f64, pitch: f64, candidate: i64| {
                let plane = |i: i64| base + i as f64 * pitch;
                [candidate, candidate - 1, candidate + 1]
                    .into_iter()
                    .find(|&i| plane(i) <= value && value < plane(i + 1))
            };
            return GridCell::wide(
                locate(point.x, origin.x, cell_size.x, x)?,
                locate(point.y, origin.y, cell_size.y, y)?,
            );
        }
        // Use the same directed edge for both owners. Subtract the nearer
        // endpoint so a tiny displacement at a vertex survives cancellation.
        let side = |a: DVec2, b: DVec2| {
            let u = point - a;
            let v = point - b;
            (b - a).perp_dot(if u.dot(u) <= v.dot(v) { u } else { v })
        };
        for i in [x, x - 1, x + 1] {
            for j in [y, y - 1, y + 1] {
                let Some(cell) = GridCell::wide(i, j) else {
                    continue;
                };
                let ([a, b, c, d, _, _], _) = self.cell_corners(cell);
                if side(a, b) >= 0. && side(d, c) < 0. && side(a, d) <= 0. && side(b, c) > 0. {
                    return Some(cell);
                }
            }
        }
        None
    }

    /// Counterclockwise polygon vertices and the used prefix length (4 or 6).
    pub fn cell_corners(self, cell: GridCell) -> ([DVec2; 6], usize) {
        let (vertices, scale): (&[_], i64) = if self.hex() {
            (&HEX_VERTICES, 3)
        } else {
            (&SQUARE_VERTICES, 1)
        };
        let mut out = [DVec2::ZERO; 6];
        for (p, &(x, y)) in out.iter_mut().zip(vertices) {
            *p = self.project(
                (i64::from(cell.x) * scale + x) as f64 / scale as f64,
                (i64::from(cell.y) * scale + y) as f64 / scale as f64,
            );
        }
        (out, vertices.len())
    }
}
