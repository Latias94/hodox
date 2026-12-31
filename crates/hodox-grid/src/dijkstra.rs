use crate::storage::ChunkWindow;
use crate::{
    ChunkedGrid, GridCell, GridError, GridProjection, GridRule, GridScratch, GridTopology,
    SearchOptions,
    coords::{HEX, SQUARE},
    scratch::push,
    search::{Cardinals, Movement, sides_open},
};
use alloc::vec::Vec;
use verim::{DVec2, Vec2};

/// Settled forward distance and stop permission.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReachableCell {
    /// Logical anchor.
    pub cell: GridCell,
    /// Cheapest directed cost from the origin.
    pub cost: u64,
    /// Whether this is a legal movement destination.
    pub stoppable: bool,
    /// Previous anchor on a cheapest path, absent at the origin.
    pub parent: Option<GridCell>,
}

/// Bounded forward flood, indexed by logical row and then column.
#[derive(Debug, Clone, Default)]
pub struct ReachableRange(Vec<ReachableCell>);
impl ReachableRange {
    /// Preallocate a result for fixed-buffer floods.
    pub fn with_capacity(count: usize) -> Self {
        Self(Vec::with_capacity(count))
    }

    /// Settled cells, sorted by `(y,x)`.
    pub fn cells(&self) -> &[ReachableCell] {
        &self.0
    }

    fn get(&self, c: GridCell) -> Option<&ReachableCell> {
        self.0
            .binary_search_by_key(&c.key(), |e| e.cell.key())
            .ok()
            .map(|i| &self.0[i])
    }

    /// Minimum cost, including pass-through cells.
    pub fn cost(&self, c: GridCell) -> Option<u64> {
        Some(self.get(c)?.cost)
    }

    /// True only for reached cells where the unit can end movement.
    pub fn can_stop(&self, c: GridCell) -> bool {
        self.get(c).is_some_and(|e| e.stoppable)
    }

    /// Write an origin-to-destination route, growing `out` if necessary.
    /// Unreached or pass-through-only destinations return `None`.
    pub fn reconstruct_path(&self, dest: GridCell, out: &mut Vec<GridCell>) -> Option<u64> {
        out.clear();
        let mut e = self.get(dest)?;
        if !e.stoppable {
            return None;
        }
        let cost = e.cost;
        out.push(dest);
        while let Some(p) = e.parent {
            out.push(p);
            e = self.get(p)?
        }
        out.reverse();
        Some(cost)
    }
}

#[derive(Debug, Clone, Copy)]
struct FlowCell {
    cell: GridCell,
    cost: u64,
    next: Option<GridCell>,
}

/// Multi-source reverse distances and deterministic forward successors.
#[derive(Debug, Clone, Default)]
pub struct GridFlowField(Vec<FlowCell>);
impl GridFlowField {
    /// Preallocate a result for fixed-buffer floods.
    pub fn with_capacity(count: usize) -> Self {
        Self(Vec::with_capacity(count))
    }

    fn get(&self, c: GridCell) -> Option<&FlowCell> {
        self.0
            .binary_search_by_key(&c.key(), |e| e.cell.key())
            .ok()
            .map(|i| &self.0[i])
    }

    /// Exact cost to the cheapest goal in the bounded graph.
    pub fn integration_cost(&self, c: GridCell) -> Option<u64> {
        Some(self.get(c)?.cost)
    }

    /// Minimizer of forward step cost plus remaining distance, ties by `(y,x)`.
    pub fn best_neighbor(&self, c: GridCell) -> Option<GridCell> {
        self.get(c)?.next
    }

    /// True for admissible goal seeds only.
    pub fn is_goal(&self, c: GridCell) -> bool {
        self.get(c).is_some_and(|e| e.next.is_none())
    }
}

type Bounds = Option<(GridCell, GridCell)>;
struct Flood<'a> {
    seeds: &'a [GridCell],
    bounds: Bounds,
    reverse: bool,
    max_cost: u64,
}

impl Flood<'_> {
    fn run(
        &self,
        mut moves: Movement<'_>,
        scratch: &mut GridScratch,
        mut emit: impl FnMut(ReachableCell) -> Result<(), GridError>,
    ) -> Result<(), GridError> {
        scratch.reset();
        if self.bounds.is_some_and(|b| !b.0.within(b)) {
            return Err(GridError::OutOfBounds);
        }
        let inside = |c: GridCell| self.bounds.is_none_or(|b| c.within(b));
        for &seed in self.seeds {
            let access = moves.access(seed);
            if inside(seed) && (access.stoppable() || (!self.reverse && access.transit())) {
                scratch.relax(seed, 0, 0, None)?
            }
        }
        while let Some(node) = scratch.pop() {
            moves.expand(node.cell)?;
            let c = node.cell;
            let current = moves.terrain(c);
            let access = moves.access_on(c, current);
            emit(ReachableCell {
                cell: c,
                cost: node.cost,
                stoppable: access.stoppable(),
                parent: node.parent,
            })?;
            if node.cost >= self.max_cost || (!self.reverse && !access.transit()) {
                continue;
            }
            let mut cardinals = Cardinals::default();
            for (index, &(dx, dy)) in moves.grid.topology().directions().iter().enumerate() {
                moves.scan()?;
                let Some(next) = c.checked_offset(dx, dy) else {
                    continue;
                };
                if !inside(next) || !cardinals.sides(&moves, c, next) {
                    continue;
                }
                let terrain = cardinals.probe(&moves, index, next);
                let neighbor = moves.access_on(next, terrain);
                // A terminal ZOC may seed the reverse search but cannot be a predecessor.
                if !neighbor.transit() && (self.reverse || !neighbor.stoppable()) {
                    continue;
                }
                let (from, to) = if self.reverse { (next, c) } else { (c, next) };
                if let Some(cost) = moves
                    .weight(
                        from,
                        to,
                        if self.reverse {
                            current.cost
                        } else {
                            terrain.cost
                        },
                    )
                    .and_then(|w| node.cost.checked_add(w))
                    && cost <= self.max_cost
                {
                    scratch.relax(next, cost, 0, Some(c))?;
                }
            }
        }
        Ok(())
    }
}

/// Find all cells within an inclusive movement budget.
pub fn compute_reachable(
    grid: &ChunkedGrid,
    origin: GridCell,
    max_cost: u64,
    rule: &dyn GridRule,
    options: SearchOptions,
    scratch: &mut GridScratch,
) -> Result<ReachableRange, GridError> {
    let mut out = ReachableRange::with_capacity(scratch.capacity());
    compute_reachable_into(grid, origin, max_cost, rule, options, scratch, &mut out)?;
    Ok(out)
}

/// Forward flood using only caller-provided storage.
pub fn compute_reachable_into(
    grid: &ChunkedGrid,
    origin: GridCell,
    max_cost: u64,
    rule: &dyn GridRule,
    options: SearchOptions,
    scratch: &mut GridScratch,
    out: &mut ReachableRange,
) -> Result<(), GridError> {
    out.0.clear();
    Flood {
        seeds: &[origin],
        bounds: None,
        reverse: false,
        max_cost,
    }
    .run(Movement::new(grid, rule, options)?, scratch, |e| {
        push(&mut out.0, e)
    })?;
    out.0.sort_unstable_by_key(|e| e.cell.key());
    Ok(())
}

/// Reverse Dijkstra inside optional inclusive bounds. Ineligible goals are skipped.
pub fn compute_flow_field(
    grid: &ChunkedGrid,
    goals: &[GridCell],
    bounds: Bounds,
    max_cost: u64,
    rule: &dyn GridRule,
    options: SearchOptions,
    scratch: &mut GridScratch,
) -> Result<GridFlowField, GridError> {
    let mut out = GridFlowField::with_capacity(scratch.capacity());
    compute_flow_field_into(
        grid, goals, bounds, max_cost, rule, options, scratch, &mut out,
    )?;
    Ok(out)
}

/// Reverse Dijkstra with explicit fixed scratch and output buffers.
#[expect(
    clippy::too_many_arguments,
    reason = "Keep the allocating query arguments and append caller-owned output"
)]
pub fn compute_flow_field_into(
    grid: &ChunkedGrid,
    goals: &[GridCell],
    bounds: Bounds,
    max_cost: u64,
    rule: &dyn GridRule,
    options: SearchOptions,
    scratch: &mut GridScratch,
    out: &mut GridFlowField,
) -> Result<(), GridError> {
    out.0.clear();
    Flood {
        seeds: goals,
        bounds,
        reverse: true,
        max_cost,
    }
    .run(Movement::new(grid, rule, options)?, scratch, |e| {
        push(
            &mut out.0,
            FlowCell {
                cell: e.cell,
                cost: e.cost,
                next: e.parent,
            },
        )
    })?;
    out.0.sort_unstable_by_key(|e| e.cell.key());
    Ok(())
}

/// Blend nearby forward directions without modifying discrete costs. Reject
/// samples across blocked corners. Return zero at goals or outside the field.
pub fn sample_flow_direction(
    flow: &GridFlowField,
    grid: &ChunkedGrid,
    projection: GridProjection,
    world_pos: DVec2,
    area_mask: u32,
) -> Vec2 {
    if projection.validate(grid.topology()).is_err() {
        return Vec2::ZERO;
    }
    let Some(cell) = projection.world_to_cell(world_pos) else {
        return Vec2::ZERO;
    };
    let window = ChunkWindow::new(grid);
    let open = |c| window.get_cell(c).is_some_and(|v| v.is_passable(area_mask));
    let center = |c| projection.cell_center(c);
    let legal = |c, n| open(n) && sides_open(grid.topology(), c, n, open);
    let direction = |c| {
        flow.best_neighbor(c)
            .filter(|&n| legal(c, n))
            .map(|n| (center(n) - center(c)).normalize_or_zero())
    };
    let Some(fallback) = direction(cell).filter(|_| open(cell)) else {
        return Vec2::ZERO;
    };
    let mut blend = DVec2::ZERO;
    if grid.topology() == GridTopology::Hex {
        let delta = world_pos - center(cell);
        let mut remaining = 1.;
        for (dx, dy) in HEX {
            let Some(c) = cell.checked_offset(dx, dy).filter(|&c| open(c)) else {
                continue;
            };
            let offset = center(c) - center(cell);
            let w = (delta.dot(offset) / offset.dot(offset) - 0.25).max(0.);
            if let Some(v) = direction(c) {
                blend += v * w;
                remaining -= w
            }
        }
        blend += fallback * remaining.max(0.);
    } else {
        let p = projection.inverse(world_pos);
        let (x, y) = (p.x - f64::from(cell.x) - 0.5, p.y - f64::from(cell.y) - 0.5);
        let (dx, dy) = (if x < 0. { -1 } else { 1 }, if y < 0. { -1 } else { 1 });
        let (u, v) = (x.abs(), y.abs());
        for (a, b, w) in [
            (0, 0, (1. - u) * (1. - v)),
            (dx, 0, u * (1. - v)),
            (0, dy, (1. - u) * v),
            (dx, dy, u * v),
        ] {
            if a != 0
                && b != 0
                && (!cell.checked_offset(a, 0).is_some_and(open)
                    || !cell.checked_offset(0, b).is_some_and(open))
            {
                continue;
            }
            if let Some(dir) = cell
                .checked_offset(a, b)
                .filter(|&c| open(c))
                .and_then(direction)
            {
                blend += dir * w
            }
        }
    }
    let unit = blend.normalize_or_zero();
    let blended = Vec2::new(unit.x as f32, unit.y as f32);
    let exit_open = || {
        // Test the direction the caller receives, including f32 rounding.
        let ray = DVec2::new(f64::from(blended.x), f64::from(blended.y));
        let (corners, n) = projection.cell_corners(cell);
        let normals = if n == 6 { &HEX[..] } else { &SQUARE[..4] };
        let mut first = f64::INFINITY;
        let mut step = (0, 0);
        for (i, &(dx, dy)) in normals.iter().enumerate() {
            let edge = corners[(i + 1) % n] - corners[i];
            let speed = ray.perp_dot(edge);
            if speed <= 0. {
                continue;
            }
            let t = edge.perp_dot(world_pos - corners[i]).max(0.) / speed;
            if t < first {
                first = t;
                step = (dx, dy);
            } else if t == first {
                // A square vertex exits into the diagonal cell. At a hex
                // vertex the ray follows a shared edge, so use the fallback.
                if n == 6 {
                    return false;
                }
                step = (step.0 + dx, step.1 + dy);
            }
        }
        first.is_finite()
            && cell
                .checked_offset(step.0, step.1)
                .is_some_and(|next| legal(cell, next))
    };
    if unit.dot(fallback) > 0. && exit_open() {
        blended
    } else {
        Vec2::new(fallback.x as f32, fallback.y as f32)
    }
}
