/// Logical square coordinates or axial hex coordinates.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct GridCell {
    /// Column or q.
    pub x: i32,
    /// Row or r.
    pub y: i32,
}

impl GridCell {
    /// Construct a logical cell.
    pub const fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }

    /// Construct an axial cell.
    pub const fn axial(q: i32, r: i32) -> Self {
        Self::new(q, r)
    }

    /// First cube coordinate.
    pub const fn q(self) -> i32 {
        self.x
    }

    /// Second cube coordinate.
    pub const fn r(self) -> i32 {
        self.y
    }

    /// Third cube coordinate, widened to cover the entire axial domain.
    pub fn s(self) -> i64 {
        -(i64::from(self.x) + i64::from(self.y))
    }

    /// Step without wrapping at either edge of the coordinate domain.
    pub fn checked_offset(self, dx: i32, dy: i32) -> Option<Self> {
        Some(Self::new(self.x.checked_add(dx)?, self.y.checked_add(dy)?))
    }
    pub(crate) fn wide(x: i64, y: i64) -> Option<Self> {
        Some(Self::new(x.try_into().ok()?, y.try_into().ok()?))
    }
    pub(crate) fn key(self) -> (i32, i32) {
        (self.y, self.x)
    }
    pub(crate) fn within(self, (a, b): (Self, Self)) -> bool {
        (a.x..=b.x).contains(&self.x) && (a.y..=b.y).contains(&self.y)
    }

    /// Minimum number of cardinal steps.
    pub fn manhattan_distance(self, b: Self) -> u64 {
        u64::from(self.x.abs_diff(b.x)) + u64::from(self.y.abs_diff(b.y))
    }

    /// Minimum number of eight-way steps.
    pub fn chebyshev_distance(self, b: Self) -> u64 {
        u64::from(self.x.abs_diff(b.x).max(self.y.abs_diff(b.y)))
    }

    /// Minimum number of axial steps.
    pub fn hex_distance(self, b: Self) -> u64 {
        self.chebyshev_distance(b).max(self.s().abs_diff(b.s()))
    }
}

/// Admissibility of a diagonal step past two adjacent cardinal neighbors.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum CornerCutting {
    /// Both neighbors must be open.
    Never,
    /// Either neighbor must be open.
    AtLeastOne,
    /// Side cells are ignored.
    Always,
}

/// Discrete movement graph, independent of projection.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum GridTopology {
    /// Cardinal steps only.
    Square4,
    /// Cardinal and diagonal steps.
    Square8 {
        /// Required side clearance.
        corner_cutting: CornerCutting,
    },
    /// Six axial neighbors.
    Hex,
}

pub(crate) const SQUARE: [(i32, i32); 8] = [
    (0, -1),
    (1, 0),
    (0, 1),
    (-1, 0),
    (1, -1),
    (1, 1),
    (-1, 1),
    (-1, -1),
];
pub(crate) const HEX: [(i32, i32); 6] = [(1, 0), (0, 1), (-1, 1), (-1, 0), (0, -1), (1, -1)];
impl GridTopology {
    pub(crate) fn directions(self) -> &'static [(i32, i32)] {
        match self {
            Self::Square4 => &SQUARE[..4],
            Self::Square8 { .. } => &SQUARE,
            Self::Hex => &HEX,
        }
    }
}

/// Invalid inputs or insufficient query resources. Discard partial output on error.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum GridError {
    /// Chunk side outside 1 through 64 or incompatible chunk.
    InvalidChunkSize,
    /// Invalid dimensions, radius or world coordinates.
    InvalidProjection,
    /// Projection does not support this topology.
    IncompatibleProjection,
    /// Footprints must be 1 through 8 and exactly 1 on hex grids.
    InvalidFootprint,
    /// The expansion or scan limit would be exceeded.
    InvalidBudget,
    /// Preallocated scratch or output cannot hold the result.
    ScratchTooSmall,
    /// Invalid bounds, unavailable storage or unrepresentable position.
    OutOfBounds,
    /// A topology-specific query was used on another graph.
    InvalidTopology,
}

/// Which storage index selects the stagger.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum StaggerAxis {
    /// Shift columns vertically.
    X,
    /// Shift rows horizontally.
    Y,
}

/// Indices shifted by half a tile in the positive direction.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum StaggerParity {
    /// Odd rows or columns.
    Odd,
    /// Even rows or columns.
    Even,
}

impl StaggerParity {
    fn half(self, x: i64) -> i64 {
        (x + i64::from(self == Self::Even)).div_euclid(2)
    }
}

/// Tight inclusive logical bounds of an inclusive storage rectangle.
/// Each component is monotone along each storage axis, including parity steps.
fn bounds(
    a: i32,
    b: i32,
    c: i32,
    d: i32,
    convert: impl Fn(i32, i32) -> Option<GridCell>,
) -> Option<(GridCell, GridCell)> {
    if c < a || d < b {
        return None;
    }
    let mut lo = convert(a, b)?;
    let mut hi = lo;
    for p in [convert(a, d)?, convert(c, b)?, convert(c, d)?] {
        lo.x = lo.x.min(p.x);
        lo.y = lo.y.min(p.y);
        hi.x = hi.x.max(p.x);
        hi.y = hi.y.max(p.y);
    }
    Some((lo, hi))
}

/// Staggered isometric storage to logical diamond cells, with offset (0,0) anchored at logical zero.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct StaggeredIsoAdapter {
    /// Staggered index.
    pub axis: StaggerAxis,
    /// Shifted indices.
    pub parity: StaggerParity,
}

impl StaggeredIsoAdapter {
    /// Convert a storage coordinate, rejecting overflow.
    pub fn offset_to_logical(self, col: i32, row: i32) -> Option<GridCell> {
        let (c, r) = (i64::from(col), i64::from(row));
        match self.axis {
            StaggerAxis::Y => {
                let y = self.parity.half(r) - c;
                GridCell::wide(r - y, y)
            }
            StaggerAxis::X => {
                let y = r - self.parity.half(c);
                GridCell::wide(c + y, y)
            }
        }
    }

    /// Invert the offset mapping.
    pub fn logical_to_offset(self, cell: GridCell) -> Option<(i32, i32)> {
        let (x, y) = (i64::from(cell.x), i64::from(cell.y));
        let (c, r) = match self.axis {
            StaggerAxis::Y => (self.parity.half(x + y) - y, x + y),
            StaggerAxis::X => (x - y, y + self.parity.half(x - y)),
        };
        Some((c.try_into().ok()?, r.try_into().ok()?))
    }

    /// Convert inclusive storage extrema to tight inclusive logical bounds.
    pub fn dirty_rect_to_logical_bounds(
        self,
        min_col: i32,
        min_row: i32,
        max_col: i32,
        max_row: i32,
    ) -> Option<(GridCell, GridCell)> {
        bounds(min_col, min_row, max_col, max_row, |x, y| {
            self.offset_to_logical(x, y)
        })
    }
}

/// Odd/even q (X) or r (Y) offset storage to axial cells.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct HexOffsetAdapter {
    /// Staggered index.
    pub axis: StaggerAxis,
    /// Shifted indices.
    pub parity: StaggerParity,
}

impl HexOffsetAdapter {
    /// Convert offset indices to axial coordinates.
    pub fn offset_to_logical(self, col: i32, row: i32) -> Option<GridCell> {
        let (c, r) = (i64::from(col), i64::from(row));
        match self.axis {
            StaggerAxis::Y => GridCell::wide(c - self.parity.half(r), r),
            StaggerAxis::X => GridCell::wide(c, r - self.parity.half(c)),
        }
    }

    /// Convert axial coordinates to offset indices.
    pub fn logical_to_offset(self, cell: GridCell) -> Option<(i32, i32)> {
        let (q, r) = (i64::from(cell.x), i64::from(cell.y));
        let (c, r) = match self.axis {
            StaggerAxis::Y => (q + self.parity.half(r), r),
            StaggerAxis::X => (q, r + self.parity.half(q)),
        };
        Some((c.try_into().ok()?, r.try_into().ok()?))
    }

    /// Convert inclusive storage extrema to tight inclusive logical bounds.
    pub fn dirty_rect_to_logical_bounds(
        self,
        min_col: i32,
        min_row: i32,
        max_col: i32,
        max_row: i32,
    ) -> Option<(GridCell, GridCell)> {
        bounds(min_col, min_row, max_col, max_row, |x, y| {
            self.offset_to_logical(x, y)
        })
    }
}
