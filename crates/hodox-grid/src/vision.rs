use crate::storage::ChunkWindow;
use crate::{ChunkedGrid, GridCell, GridError, GridScratch, GridTopology, scratch::push};
use alloc::vec::Vec;

/// Square ray coverage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SquareLosMode {
    /// Nearest center per major-axis step, half ties toward positive coordinates.
    Bresenham,
    /// All touched cells, including both neighbors at an exact corner.
    Supercover,
}

/// Square sight radius in cells.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum RadiusMetric {
    /// Maximum absolute coordinate difference.
    #[default]
    Chebyshev,
    /// Sum of absolute differences.
    Manhattan,
    /// Compare squared distance to squared radius.
    EuclideanSquared,
}

/// Treatment of a hex touched only along its boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum HexEdgePolicy {
    /// Include vertex and edge contact.
    #[default]
    BlockOnTouch,
    /// Require a nonempty interval in the open interior.
    PassOnTouch,
}

/// Topology-dispatched field of view settings.
#[derive(Clone, Copy, Debug, Default)]
pub struct FovOptions {
    /// Shape of the square-grid radius.
    pub metric: RadiusMetric,
    /// Hex edge contact convention.
    pub hex_policy: HexEdgePolicy,
}

fn opaque(grid: &ChunkWindow<'_>, c: GridCell) -> bool {
    grid.get_cell(c).is_none_or(|v| v.opaque)
}

struct Ray<'a> {
    window: &'a ChunkWindow<'a>,
    start: GridCell,
    out: Option<&'a mut Vec<GridCell>>,
    blocker: Option<GridCell>,
}

impl<'a> Ray<'a> {
    fn new(
        window: &'a ChunkWindow<'a>,
        start: GridCell,
        mut out: Option<&'a mut Vec<GridCell>>,
    ) -> Self {
        if let Some(cells) = &mut out {
            cells.clear()
        }
        Self {
            window,
            start,
            out,
            blocker: None,
        }
    }

    fn visit(&mut self, c: GridCell) -> Result<bool, GridError> {
        if let Some(cells) = &mut self.out {
            push(cells, c)?
        }
        if c != self.start && opaque(self.window, c) {
            self.blocker = Some(c);
            return Ok(false);
        }
        Ok(true)
    }

    fn square(mut self, end: GridCell, mode: SquareLosMode) -> Result<Option<GridCell>, GridError> {
        if self.window.topology() == GridTopology::Hex {
            return Err(GridError::InvalidTopology);
        }
        let a = self.start;
        self.visit(a)?;
        let dx = i128::from(end.x) - i128::from(a.x);
        let dy = i128::from(end.y) - i128::from(a.y);
        match mode {
            SquareLosMode::Bresenham => {
                let n = dx.abs().max(dy.abs());
                for i in 1..=n {
                    let at = |start: i32, d: i128| {
                        (i128::from(start) + (2 * d * i + n).div_euclid(2 * n)) as i32
                    };
                    if !self.visit(GridCell::new(at(a.x, dx), at(a.y, dy)))? {
                        break;
                    }
                }
            }
            SquareLosMode::Supercover => {
                let mut c = a;
                let (sx, sy) = (dx.signum() as i32, dy.signum() as i32);
                while c != end {
                    let tx = (2 * i128::from(c.x.abs_diff(a.x)) + 1) * dy.abs();
                    let ty = (2 * i128::from(c.y.abs_diff(a.y)) + 1) * dx.abs();
                    if tx == ty
                        && (!self.visit(GridCell::new(c.x + sx, c.y))?
                            || !self.visit(GridCell::new(c.x, c.y + sy))?)
                    {
                        break;
                    }
                    if tx <= ty {
                        c.x += sx
                    }
                    if ty <= tx {
                        c.y += sy
                    }
                    if !self.visit(c)? {
                        break;
                    }
                }
            }
        }
        Ok(self.blocker)
    }

    fn hex(mut self, end: GridCell, policy: HexEdgePolicy) -> Result<Option<GridCell>, GridError> {
        if self.window.topology() != GridTopology::Hex {
            return Err(GridError::InvalidTopology);
        }
        let a = self.start;
        let dq = i64::from(end.x) - i64::from(a.x);
        let dr = i64::from(end.y) - i64::from(a.y);
        let d = [dq, dr, -dq - dr];
        let axis = (0..3).max_by_key(|&i| d[i].abs()).unwrap();
        let other = (axis + 1) % 3;
        let n = d[axis].abs();
        if n == 0 {
            self.visit(a)?;
            return Ok(None);
        }
        // Slice along the dominant cube axis. The secondary slope lies in
        // [-1,0] relative to it. Its residual on the unit hex is a convex
        // combination of two cube coordinates up to sign, hence <= 2/3.
        // Only floor and ceil can intersect. Visit them in travel order.
        for i in 0..=n {
            let t = i128::from(i) * i128::from(d[other]);
            let low = t.div_euclid(i128::from(n)) as i64;
            let high = low + i64::from(t.rem_euclid(i128::from(n)) != 0);
            // Within one slice the center order follows the projection of
            // the secondary-minus-tertiary basis vector onto the ray.
            let candidates = if d[other] < d[(axis + 2) % 3] {
                [high, low]
            } else {
                [low, high]
            };
            for &j in &candidates[..if low == high { 1 } else { 2 }] {
                let mut delta = [0; 3];
                delta[axis] = i * d[axis].signum();
                delta[other] = j;
                delta[(axis + 2) % 3] = -delta[axis] - j;
                if intersects(dq, dr, delta[0], delta[1], policy) {
                    let Some(c) =
                        GridCell::wide(i64::from(a.x) + delta[0], i64::from(a.y) + delta[1])
                    else {
                        continue;
                    };
                    if !self.visit(c)? {
                        return Ok(self.blocker);
                    }
                }
            }
        }
        Ok(None)
    }
}

// Intersect [0,1] with each slab |velocity*t - center| <= 1. Keep
// denominators positive. Cross products need more than 64 bits at i32 extrema.
fn intersects(dq: i64, dr: i64, q: i64, r: i64, policy: HexEdgePolicy) -> bool {
    let strict = policy == HexEdgePolicy::PassOnTouch;
    let (mut lo, mut hi) = ((0i128, 1i128), (1i128, 1i128));
    for (v, c) in [
        (2 * dq + dr, 2 * q + r),
        (dq + 2 * dr, q + 2 * r),
        (dq - dr, q - r),
    ] {
        if v == 0 {
            if c.abs() > 1 || (strict && c.abs() == 1) {
                return false;
            }
            continue;
        }
        let d = i128::from(v.abs());
        let b = i128::from(c * v.signum());
        if (b - 1) * lo.1 > lo.0 * d {
            lo = (b - 1, d)
        }
        if (b + 1) * hi.1 < hi.0 * d {
            hi = (b + 1, d)
        }
    }
    if strict {
        lo.0 * hi.1 < hi.0 * lo.1
    } else {
        lo.0 * hi.1 <= hi.0 * lo.1
    }
}

/// Trace from the origin through the first opaque cell (inclusive), ignoring
/// opacity at the origin. Returns the blocker, including an opaque target.
pub fn raycast_square_into(
    grid: &ChunkedGrid,
    a: GridCell,
    b: GridCell,
    mode: SquareLosMode,
    out: &mut Vec<GridCell>,
) -> Result<Option<GridCell>, GridError> {
    Ray::new(&ChunkWindow::new(grid), a, Some(out)).square(b, mode)
}

/// Trace the exact axial segment into fixed storage, through its first blocker.
pub fn raycast_hex_into(
    grid: &ChunkedGrid,
    a: GridCell,
    b: GridCell,
    policy: HexEdgePolicy,
    out: &mut Vec<GridCell>,
) -> Result<Option<GridCell>, GridError> {
    Ray::new(&ChunkWindow::new(grid), a, Some(out)).hex(b, policy)
}

/// Square center line of sight. The first opaque target itself is visible.
pub fn has_line_of_sight_square(
    grid: &ChunkedGrid,
    a: GridCell,
    b: GridCell,
    mode: SquareLosMode,
) -> bool {
    Ray::new(&ChunkWindow::new(grid), a, None)
        .square(b, mode)
        .is_ok_and(|hit| hit.is_none_or(|c| c == b))
}

/// Exact axial sight. Only intermediate opaque cells occlude the target.
pub fn has_line_of_sight_hex(
    grid: &ChunkedGrid,
    a: GridCell,
    b: GridCell,
    policy: HexEdgePolicy,
) -> bool {
    Ray::new(&ChunkWindow::new(grid), a, None)
        .hex(b, policy)
        .is_ok_and(|hit| hit.is_none_or(|c| c == b))
}

/// Dispatch a center ray according to topology.
pub fn has_line_of_sight(
    grid: &ChunkedGrid,
    a: GridCell,
    b: GridCell,
    square: SquareLosMode,
    hex: HexEdgePolicy,
) -> bool {
    if grid.topology() == GridTopology::Hex {
        has_line_of_sight_hex(grid, a, b, hex)
    } else {
        has_line_of_sight_square(grid, a, b, square)
    }
}

#[derive(Clone, Copy, Debug)]
struct Slope(i64, i64);
impl Slope {
    fn edge(depth: i64, col: i64) -> Self {
        Self(2 * col - 1, 2 * depth)
    }

    fn scaled(self, depth: i64) -> i128 {
        i128::from(self.0) * i128::from(depth)
    }

    fn round_up(self, depth: i64) -> i64 {
        let den = i128::from(self.1);
        ((2 * self.scaled(depth) + den).div_euclid(2 * den)) as i64
    }

    fn round_down(self, depth: i64) -> i64 {
        -Self(-self.0, self.1).round_up(depth)
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Row {
    depth: i64,
    start: Slope,
    end: Slope,
}

impl Row {
    fn symmetric(self, col: i64) -> bool {
        self.start.scaled(self.depth) <= i128::from(col) * i128::from(self.start.1)
            && self.end.scaled(self.depth) >= i128::from(col) * i128::from(self.end.1)
    }
}

fn in_radius(d: i64, c: i64, r: i64, metric: RadiusMetric) -> bool {
    match metric {
        RadiusMetric::Chebyshev => d <= r,
        RadiusMetric::Manhattan => d + c.abs() <= r,
        RadiusMetric::EuclideanSquared => {
            i128::from(d).pow(2) + i128::from(c).pow(2) <= i128::from(r).pow(2)
        }
    }
}

// A floor is a point and a wall is a diamond. When the observer itself is
// opaque, reverse the point-to-diamond test to preserve expansive walls and
// reciprocity. The target cone spans less than one column at every earlier
// depth, so at most two tiles can narrow it and it can never split.
fn sees_wall(grid: &ChunkWindow<'_>, eye: GridCell, wall: GridCell) -> bool {
    let x = i64::from(eye.x);
    let y = i64::from(eye.y);
    let dx = i64::from(wall.x) - x;
    let dy = i64::from(wall.y) - y;
    let vertical = dy.abs() >= dx.abs();
    let (distance, col) = if vertical {
        (dy.abs(), dx)
    } else {
        (dx.abs(), dy)
    };
    let mut start = if col == -distance {
        Slope(-1, 1)
    } else {
        Slope::edge(distance, col)
    };
    let mut end = if col == distance {
        Slope(1, 1)
    } else {
        Slope::edge(distance, col + 1)
    };
    for d in 1..distance {
        let blocked = |i| {
            let (u, v) = if vertical {
                (i, d * dy.signum())
            } else {
                (d * dx.signum(), i)
            };
            GridCell::wide(x + u, y + v).is_none_or(|p| opaque(grid, p))
        };
        let left = start.round_up(d);
        let right = end.round_down(d);
        if blocked(left) {
            if left == right || blocked(right) {
                return false;
            }
            start = Slope::edge(d, right);
        } else if left != right && blocked(right) {
            end = Slope::edge(d, right)
        }
    }
    true
}

/// Albert Ford symmetric shadowcasting with expansive walls. The radius is
/// inclusive. Output is unique, sorted by `(y,x)` and restricted to resident cells.
pub fn compute_fov_square_into(
    grid: &ChunkedGrid,
    origin: GridCell,
    radius: u32,
    metric: RadiusMetric,
    scratch: &mut GridScratch,
    out: &mut Vec<GridCell>,
) -> Result<(), GridError> {
    out.clear();
    scratch.reset();
    scratch.rows.clear();
    if grid.topology() == GridTopology::Hex {
        return Err(GridError::InvalidTopology);
    }
    let window = ChunkWindow::new(grid);
    if window.get_cell(origin).is_none() {
        return Ok(());
    }
    push(out, origin)?;
    let r = i64::from(radius);
    if r == 0 {
        return Ok(());
    }
    if opaque(&window, origin) {
        let (x, y) = (i64::from(origin.x), i64::from(origin.y));
        for c in grid.resident_cells((x - r, y - r), (x + r, y + r)) {
            let dx = (i64::from(c.x) - x).abs();
            let dy = (i64::from(c.y) - y).abs();
            if c != origin
                && in_radius(dx.max(dy), dx.min(dy), r, metric)
                && (sees_wall(&window, c, origin)
                    || (opaque(&window, c) && sees_wall(&window, origin, c)))
            {
                push(out, c)?
            }
        }
        out.sort_unstable_by_key(|c| c.key());
        return Ok(());
    }
    for quadrant in 0..4 {
        push(
            &mut scratch.rows,
            Row {
                depth: 1,
                start: Slope(-1, 1),
                end: Slope(1, 1),
            },
        )?;
        while let Some(mut row) = scratch.rows.pop() {
            let d = row.depth;
            let mut prev = None;
            for col in row.start.round_up(d)..=row.end.round_down(d) {
                let (dx, dy) = match quadrant {
                    0 => (col, d),
                    1 => (d, col),
                    2 => (col, -d),
                    _ => (-d, col),
                };
                let cell = GridCell::wide(i64::from(origin.x) + dx, i64::from(origin.y) + dy);
                let data = cell.and_then(|c| window.get_cell(c));
                let wall = data.is_none_or(|v| v.opaque);
                if let Some(c) = cell
                    && data.is_some()
                    && (wall || row.symmetric(col))
                    && in_radius(d, col, r, metric)
                {
                    // Only the shared quadrant diagonals need deduplication.
                    if col.abs() != d {
                        push(out, c)?
                    } else if scratch.get(c).is_none() {
                        scratch.relax(c, 0, 0, None)?;
                        push(out, c)?
                    }
                }
                if prev == Some(true) && !wall {
                    row.start = Slope::edge(d, col)
                }
                if prev == Some(false) && wall && d < r {
                    push(
                        &mut scratch.rows,
                        Row {
                            depth: d + 1,
                            start: row.start,
                            end: Slope::edge(d, col),
                        },
                    )?
                }
                prev = Some(wall);
            }
            if prev == Some(false) && d < r {
                push(
                    &mut scratch.rows,
                    Row {
                        depth: d + 1,
                        ..row
                    },
                )?
            }
        }
    }
    out.sort_unstable_by_key(|c| c.key());
    Ok(())
}

/// Exact hex visibility over resident cells within the inclusive axial radius.
pub fn compute_fov_hex_into(
    grid: &ChunkedGrid,
    origin: GridCell,
    radius: u32,
    policy: HexEdgePolicy,
    _scratch: &mut GridScratch,
    out: &mut Vec<GridCell>,
) -> Result<(), GridError> {
    out.clear();
    if grid.topology() != GridTopology::Hex {
        return Err(GridError::InvalidTopology);
    }
    let window = ChunkWindow::new(grid);
    if window.get_cell(origin).is_none() {
        return Ok(());
    }
    let r = i64::from(radius);
    let (x, y) = (i64::from(origin.x), i64::from(origin.y));
    for c in grid.resident_cells((x - r, y - r), (x + r, y + r)) {
        if origin.hex_distance(c) <= u64::from(radius)
            && Ray::new(&window, origin, None)
                .hex(c, policy)
                .is_ok_and(|hit| hit.is_none_or(|p| p == c))
        {
            push(out, c)?
        }
    }
    out.sort_unstable_by_key(|c| c.key());
    Ok(())
}

/// Topology-dispatched visibility using fixed buffers.
pub fn compute_fov_into(
    grid: &ChunkedGrid,
    origin: GridCell,
    radius: u32,
    options: FovOptions,
    scratch: &mut GridScratch,
    out: &mut Vec<GridCell>,
) -> Result<(), GridError> {
    if grid.topology() == GridTopology::Hex {
        compute_fov_hex_into(grid, origin, radius, options.hex_policy, scratch, out)
    } else {
        compute_fov_square_into(grid, origin, radius, options.metric, scratch, out)
    }
}

/// Collect visible resident cells using the grid's topology.
pub fn compute_fov(
    grid: &ChunkedGrid,
    origin: GridCell,
    radius: u32,
    options: FovOptions,
    scratch: &mut GridScratch,
) -> Result<Vec<GridCell>, GridError> {
    let mut out = fov_buffer(grid, radius);
    compute_fov_into(grid, origin, radius, options, scratch, &mut out)?;
    Ok(out)
}

fn fov_buffer(grid: &ChunkedGrid, radius: u32) -> Vec<GridCell> {
    let resident = grid
        .resident_chunks()
        .len()
        .saturating_mul(usize::from(grid.chunk_size()).pow(2));
    let side = (radius as usize).saturating_mul(2).saturating_add(1);
    Vec::with_capacity(resident.min(side.saturating_mul(side)))
}

/// Collect square visibility using the chosen radius metric.
pub fn compute_fov_square(
    grid: &ChunkedGrid,
    origin: GridCell,
    radius: u32,
    metric: RadiusMetric,
    scratch: &mut GridScratch,
) -> Result<Vec<GridCell>, GridError> {
    let mut out = fov_buffer(grid, radius);
    compute_fov_square_into(grid, origin, radius, metric, scratch, &mut out)?;
    Ok(out)
}

/// Collect exact axial visibility.
pub fn compute_fov_hex(
    grid: &ChunkedGrid,
    origin: GridCell,
    radius: u32,
    policy: HexEdgePolicy,
    scratch: &mut GridScratch,
) -> Result<Vec<GridCell>, GridError> {
    let mut out = fov_buffer(grid, radius);
    compute_fov_hex_into(grid, origin, radius, policy, scratch, &mut out)?;
    Ok(out)
}
