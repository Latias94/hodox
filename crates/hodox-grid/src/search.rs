use crate::storage::ChunkWindow;
use crate::{
    ChunkedGrid, CornerCutting, GridCell, GridError, GridScratch, GridTopology, scratch::push,
};
use alloc::vec::Vec;

/// Dynamic access restrictions layered over terrain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CellAccess {
    /// Cannot enter.
    Blocked,
    /// May traverse and end movement here.
    Passable,
    /// May traverse, but may not end movement here.
    PassThroughOnly,
    /// May end movement here and cannot continue.
    StopOnEnter,
}

impl CellAccess {
    pub(crate) fn stoppable(self) -> bool {
        matches!(self, Self::Passable | Self::StopOnEnter)
    }
    pub(crate) fn transit(self) -> bool {
        matches!(self, Self::Passable | Self::PassThroughOnly)
    }
}

/// Terrain and agent geometry used by every step, including diagonal side tests.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct GridFilter {
    /// At least one matching bit is required in each covered cell.
    pub area_mask: u32,
    /// Side length of the square extending from the anchor toward positive x and y.
    pub footprint: u8,
}

impl Default for GridFilter {
    fn default() -> Self {
        Self {
            area_mask: u32::MAX,
            footprint: 1,
        }
    }
}

/// Stable query policy. Hooks must remain deterministic throughout one query.
pub trait GridRule {
    /// Static filter applied before invoking the dynamic access hook.
    fn filter(&self) -> GridFilter {
        GridFilter::default()
    }

    /// Additional restrictions on each covered cell.
    fn access(&self, _grid: &ChunkedGrid, _cell: GridCell) -> CellAccess {
        CellAccess::Passable
    }

    /// Directed surcharge between anchors. Edges whose total cost overflows are unusable.
    fn extra_cost(&self, _grid: &ChunkedGrid, _from: GridCell, _to: GridCell) -> u64 {
        0
    }

    /// Promise that access adds no restrictions and all surcharges are zero.
    fn is_uniform_default(&self) -> bool {
        false
    }
}

/// Static movement rule with no occupancy or directed surcharges.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AreaMaskRule(pub GridFilter);
impl GridRule for AreaMaskRule {
    fn filter(&self) -> GridFilter {
        self.0
    }

    fn access(&self, grid: &ChunkedGrid, cell: GridCell) -> CellAccess {
        if grid
            .get_cell(cell)
            .is_some_and(|c| c.is_passable(self.0.area_mask))
        {
            CellAccess::Passable
        } else {
            CellAccess::Blocked
        }
    }

    fn is_uniform_default(&self) -> bool {
        true
    }
}

/// Work limits shared by path and flood queries. Defaults are unlimited.
#[derive(Debug, Clone, Copy)]
pub struct SearchOptions {
    /// Maximum nodes removed from the frontier, including goals.
    pub max_expansions: usize,
    /// Maximum attempted neighbor steps, including failed jump probes.
    pub max_scans: usize,
    /// Keep only endpoints and direction changes in path search.
    pub smooth: bool,
}

impl Default for SearchOptions {
    fn default() -> Self {
        Self {
            max_expansions: usize::MAX,
            max_scans: usize::MAX,
            smooth: false,
        }
    }
}

/// Successful path metadata.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PathStats {
    /// Exact uncompressed directed movement cost.
    pub total_cost: u64,
    /// Nodes settled.
    pub expansions: usize,
    /// Step probes attempted.
    pub scans: usize,
}

/// A route and its cost and work counters.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GridPath {
    /// Start through goal, optionally compressed to turns.
    pub cells: Vec<GridCell>,
    /// Exact sum of step costs.
    pub total_cost: u64,
    /// Nodes settled.
    pub expansions: usize,
    /// Step probes attempted.
    pub scans: usize,
}

/// The statically passable prefix determines exactly which dynamic hooks run,
/// even when a later footprint cell fails a terrain check. Zero cost means blocked.
#[derive(Default, Clone, Copy)]
pub(crate) struct Terrain {
    pub cost: u16,
    prefix: u8,
}

/// SQUARE visits all cardinals before diagonals. A diagonal inside rectangular
/// flood bounds also has both sides inside, so neither side needs a new probe.
#[derive(Default)]
pub(crate) struct Cardinals([Terrain; 4]);
impl Cardinals {
    pub fn probe(&mut self, moves: &Movement<'_>, index: usize, next: GridCell) -> Terrain {
        let terrain = moves.terrain(next);
        if index < 4 {
            self.0[index] = terrain;
        }
        terrain
    }

    pub fn sides(&self, moves: &Movement<'_>, a: GridCell, b: GridCell) -> bool {
        sides_open(moves.grid.topology(), a, b, |side| {
            let index = if side.y < a.y {
                0
            } else if side.x > a.x {
                1
            } else if side.y > a.y {
                2
            } else {
                3
            };
            moves.access_on(side, self.0[index]) != CellAccess::Blocked
        })
    }
}

pub(crate) struct Movement<'a> {
    pub grid: &'a ChunkedGrid,
    window: ChunkWindow<'a>,
    rule: &'a dyn GridRule,
    filter: GridFilter,
    uniform: bool,
    options: SearchOptions,
    pub stats: PathStats,
}

impl<'a> Movement<'a> {
    pub fn new(
        grid: &'a ChunkedGrid,
        rule: &'a dyn GridRule,
        options: SearchOptions,
    ) -> Result<Self, GridError> {
        let filter = rule.filter();
        if !(1..=8).contains(&filter.footprint)
            || (grid.topology() == GridTopology::Hex && filter.footprint != 1)
        {
            return Err(GridError::InvalidFootprint);
        }
        Ok(Self {
            grid,
            window: ChunkWindow::new(grid),
            rule,
            filter,
            uniform: rule.is_uniform_default(),
            options,
            stats: PathStats::default(),
        })
    }

    pub fn expand(&mut self, cell: GridCell) -> Result<(), GridError> {
        if self.stats.expansions == self.options.max_expansions {
            return Err(GridError::InvalidBudget);
        }
        self.stats.expansions += 1;
        self.window.focus(cell);
        Ok(())
    }

    pub fn scan(&mut self) -> Result<(), GridError> {
        if self.stats.scans == self.options.max_scans {
            return Err(GridError::InvalidBudget);
        }
        self.stats.scans += 1;
        Ok(())
    }

    pub fn terrain(&self, anchor: GridCell) -> Terrain {
        let n = i32::from(self.filter.footprint);
        let mut terrain = Terrain::default();
        let Some(first) = self.window.anchor(anchor, self.filter.footprint) else {
            return terrain;
        };
        if !first.is_passable(self.filter.area_mask) {
            return terrain;
        }
        terrain.prefix = 1;
        if n > 1 {
            for y in 0..n {
                for x in i32::from(y == 0)..n {
                    if !anchor
                        .checked_offset(x, y)
                        .and_then(|cell| self.window.get_cell(cell))
                        .is_some_and(|v| v.is_passable(self.filter.area_mask))
                    {
                        return terrain;
                    }
                    terrain.prefix += 1;
                }
            }
        }
        terrain.cost = first.cost;
        terrain
    }

    pub fn access_on(&self, anchor: GridCell, terrain: Terrain) -> CellAccess {
        let mut result = CellAccess::Passable;
        if !self.uniform {
            let n = self.filter.footprint;
            if n == 1 && terrain.prefix == 1 {
                return self.rule.access(self.grid, anchor);
            }
            for i in 0..terrain.prefix {
                // The terrain probe already checked the entire prefix for overflow.
                let cell = GridCell::new(anchor.x + i32::from(i % n), anchor.y + i32::from(i / n));
                let access = self.rule.access(self.grid, cell);
                if access == CellAccess::Blocked {
                    return access;
                }
                if access != CellAccess::Passable {
                    if result != CellAccess::Passable && result != access {
                        return CellAccess::Blocked;
                    }
                    result = access;
                }
            }
        }
        if terrain.cost == 0 {
            CellAccess::Blocked
        } else {
            result
        }
    }

    pub fn access(&self, anchor: GridCell) -> CellAccess {
        self.access_on(anchor, self.terrain(anchor))
    }

    fn open(&self, c: GridCell) -> bool {
        self.access(c) != CellAccess::Blocked
    }

    pub fn sides(&self, a: GridCell, b: GridCell) -> bool {
        sides_open(self.grid.topology(), a, b, |cell| self.open(cell))
    }

    pub fn weight(&self, a: GridCell, b: GridCell, cost: u16) -> Option<u64> {
        let c = u64::from(cost);
        let base = if self.grid.topology() != GridTopology::Hex && a.x != b.x && a.y != b.y {
            diagonal(c)
        } else {
            c
        };
        base.checked_add(self.rule.extra_cost(self.grid, a, b))
    }
    // With strict corners a newly open side permits both a lateral step
    // and (if clear ahead) a forward diagonal. The previous side was closed.
    fn forced(&self, c: GridCell, dx: i32, dy: i32, side: i32) -> bool {
        c.checked_offset(side * dy, side * dx).is_some_and(|p| {
            self.open(p)
                && !p
                    .checked_offset(-dx, -dy)
                    .is_some_and(|prev| self.open(prev))
        })
    }

    fn jump(
        &mut self,
        mut cell: GridCell,
        goal: GridCell,
        dx: i32,
        dy: i32,
    ) -> Result<Option<GridCell>, GridError> {
        loop {
            self.scan()?;
            let Some(next) = cell.checked_offset(dx, dy) else {
                return Ok(None);
            };
            if !self.open(next) || !self.sides(cell, next) {
                return Ok(None);
            }
            cell = next;
            if cell == goal {
                return Ok(Some(cell));
            }
            if dx != 0 && dy != 0 {
                // Only the diagonal ray dispatches cardinal probes. Depth is at most two.
                if self.jump(cell, goal, dx, 0)?.is_some()
                    || self.jump(cell, goal, 0, dy)?.is_some()
                {
                    return Ok(Some(cell));
                }
            } else if self.forced(cell, dx, dy, 1) || self.forced(cell, dx, dy, -1) {
                return Ok(Some(cell));
            }
        }
    }

    fn pruned(&self, cell: GridCell, parent: Option<GridCell>, dx: i32, dy: i32) -> bool {
        let Some(p) = parent else { return false };
        let (x, y) = direction(p, cell);
        if (x, y) == (dx, dy) {
            return false;
        }
        if x != 0 && y != 0 {
            return (x, 0) != (dx, dy) && (0, y) != (dx, dy);
        }
        let side = dx * y + dy * x;
        side == 0 || x * dx + y * dy < 0 || !self.forced(cell, x, y, side)
    }
}

pub(crate) fn sides_open(
    topology: GridTopology,
    a: GridCell,
    b: GridCell,
    open: impl Fn(GridCell) -> bool,
) -> bool {
    let GridTopology::Square8 { corner_cutting } = topology else {
        return true;
    };
    if a.x == b.x || a.y == b.y {
        return true;
    }
    let x = GridCell::new(a.x, b.y);
    let y = GridCell::new(b.x, a.y);
    match corner_cutting {
        CornerCutting::Never => open(x) && open(y),
        CornerCutting::AtLeastOne => open(x) || open(y),
        CornerCutting::Always => true,
    }
}

fn direction(a: GridCell, b: GridCell) -> (i32, i32) {
    (b.x.cmp(&a.x) as i32, b.y.cmp(&a.y) as i32)
}

fn diagonal(c: u64) -> u64 {
    (14 * c + 5) / 10
}

fn heuristic(t: GridTopology, a: GridCell, b: GridCell, min: u64) -> u64 {
    match t {
        GridTopology::Square4 => min * a.manhattan_distance(b),
        GridTopology::Hex => min * a.hex_distance(b),
        GridTopology::Square8 { .. } => {
            let max = a.chebyshev_distance(b);
            let both = a.manhattan_distance(b) - max;
            // Round each step before multiplication. Rounding the whole ray
            // overestimates e.g. three diagonals on terrain of cost one.
            (max - both) * min + both * diagonal(min)
        }
    }
}

fn trace(
    scratch: &GridScratch,
    mut cell: GridCell,
    smooth: bool,
    out: &mut Vec<GridCell>,
    grow: bool,
) -> Result<(), GridError> {
    let mut emit = |c| {
        if grow {
            out.push(c);
            Ok(())
        } else {
            push(out, c)
        }
    };
    emit(cell)?;
    let mut previous = None;
    while let Some(parent) = scratch.get(cell).unwrap().parent {
        let d = direction(cell, parent);
        if smooth {
            if previous.is_some_and(|p| p != d) {
                emit(cell)?
            }
            previous = Some(d);
            cell = parent;
        } else {
            while cell != parent {
                cell = cell.checked_offset(d.0, d.1).unwrap();
                emit(cell)?
            }
        }
    }
    if smooth && previous.is_some() {
        emit(cell)?
    }
    out.reverse();
    Ok(())
}

impl ChunkedGrid {
    /// Exact A* on any supported graph. Returns `None` if no legal route exists.
    pub fn find_path_astar(
        &self,
        start: GridCell,
        goal: GridCell,
        rule: &dyn GridRule,
        options: SearchOptions,
        scratch: &mut GridScratch,
    ) -> Result<Option<GridPath>, GridError> {
        self.path(start, goal, rule, options, scratch, false)
    }

    /// A* into fixed output storage, cleared on entry.
    pub fn find_path_astar_into(
        &self,
        start: GridCell,
        goal: GridCell,
        rule: &dyn GridRule,
        options: SearchOptions,
        scratch: &mut GridScratch,
        out: &mut Vec<GridCell>,
    ) -> Result<Option<PathStats>, GridError> {
        out.clear();
        Movement::new(self, rule, options)?.search(start, goal, scratch, out, false, false)
    }

    /// Jump point search for uniform strict eight-way grids, with exact A* fallback.
    pub fn find_path_jps(
        &self,
        start: GridCell,
        goal: GridCell,
        rule: &dyn GridRule,
        options: SearchOptions,
        scratch: &mut GridScratch,
    ) -> Result<Option<GridPath>, GridError> {
        self.path(start, goal, rule, options, scratch, true)
    }

    /// Jump point search or A* fallback into fixed output storage.
    pub fn find_path_jps_into(
        &self,
        start: GridCell,
        goal: GridCell,
        rule: &dyn GridRule,
        options: SearchOptions,
        scratch: &mut GridScratch,
        out: &mut Vec<GridCell>,
    ) -> Result<Option<PathStats>, GridError> {
        out.clear();
        Movement::new(self, rule, options)?.search(start, goal, scratch, out, true, false)
    }

    fn path(
        &self,
        start: GridCell,
        goal: GridCell,
        rule: &dyn GridRule,
        options: SearchOptions,
        scratch: &mut GridScratch,
        jps: bool,
    ) -> Result<Option<GridPath>, GridError> {
        let mut cells = Vec::new();
        Ok(Movement::new(self, rule, options)?
            .search(start, goal, scratch, &mut cells, jps, true)?
            .map(|s| GridPath {
                cells,
                total_cost: s.total_cost,
                expansions: s.expansions,
                scans: s.scans,
            }))
    }
}

impl Movement<'_> {
    fn search(
        mut self,
        start: GridCell,
        goal: GridCell,
        scratch: &mut GridScratch,
        out: &mut Vec<GridCell>,
        jps: bool,
        grow: bool,
    ) -> Result<Option<PathStats>, GridError> {
        scratch.reset();
        if !self.open(start) || !self.access(goal).stoppable() {
            return Ok(None);
        }
        let Some((min, max)) = self.grid.cost_range_for_mask(self.filter.area_mask) else {
            return Ok(None);
        };
        let t = self.grid.topology();
        let jump = jps
            && min == max
            && self.uniform
            && self.filter.footprint == 1
            && matches!(
                t,
                GridTopology::Square8 {
                    corner_cutting: CornerCutting::Never
                }
            );
        let h = |c| heuristic(t, c, goal, u64::from(min));
        scratch.relax(start, 0, h(start), None)?;
        while let Some(node) = scratch.pop() {
            self.expand(node.cell)?;
            let c = node.cell;
            if c == goal {
                trace(scratch, c, self.options.smooth, out, grow)?;
                self.stats.total_cost = node.cost;
                return Ok(Some(self.stats));
            }
            if !self.access(c).transit() {
                continue;
            }
            let mut cardinals = Cardinals::default();
            for (index, &(dx, dy)) in t.directions().iter().enumerate() {
                let (next, weight) = if jump {
                    if self.pruned(c, node.parent, dx, dy) {
                        continue;
                    }
                    let Some(next) = self.jump(c, goal, dx, dy)? else {
                        continue;
                    };
                    (next, heuristic(t, c, next, u64::from(min)))
                } else {
                    self.scan()?;
                    let Some(next) = c.checked_offset(dx, dy) else {
                        continue;
                    };
                    let terrain = cardinals.probe(&self, index, next);
                    if self.access_on(next, terrain) == CellAccess::Blocked
                        || !cardinals.sides(&self, c, next)
                    {
                        continue;
                    }
                    let Some(weight) = self.weight(c, next, terrain.cost) else {
                        continue;
                    };
                    (next, weight)
                };
                if let Some(cost) = node.cost.checked_add(weight) {
                    scratch.relax(next, cost, h(next), Some(c))?
                }
            }
        }
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn octile_rounds_each_diagonal_before_scaling() {
        let topology = GridTopology::Square8 {
            corner_cutting: CornerCutting::Never,
        };
        for (cost, diagonal_step) in [(1, 1), (2, 3), (10, 14)] {
            let h = heuristic(topology, GridCell::new(0, 0), GridCell::new(5, 3), cost);
            assert_eq!(h, 2 * cost + 3 * diagonal_step);
        }
    }

    #[test]
    fn heuristic_is_consistent_for_every_rounding_residue() {
        let goal = GridCell::new(0, 0);
        for t in [
            GridTopology::Square4,
            GridTopology::Square8 {
                corner_cutting: CornerCutting::Never,
            },
            GridTopology::Hex,
        ] {
            for c in (1..=10).chain([u64::from(u16::MAX)]) {
                for x in -4..=4 {
                    for y in -4..=4 {
                        let a = GridCell::new(x, y);
                        for &(dx, dy) in t.directions() {
                            let b = GridCell::new(x + dx, y + dy);
                            let w = if t != GridTopology::Hex && dx != 0 && dy != 0 {
                                (7 * c + 2) / 5
                            } else {
                                c
                            };
                            assert!(heuristic(t, a, goal, c) <= w + heuristic(t, b, goal, c));
                        }
                    }
                }
            }
        }
    }
}
