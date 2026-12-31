use crate::{CornerCutting, GridCell, GridError, GridTopology};
use alloc::{
    collections::{BTreeMap, BTreeSet, btree_map::Entry},
    sync::Arc,
    vec,
    vec::Vec,
};

use core::cell::Cell;

/// Cost of entering ordinary terrain on a cardinal or axial step.
pub const DEFAULT_CELL_COST: u16 = 10;
/// Independent movement and visibility attributes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CellData {
    /// Physical movement barrier.
    pub blocked: bool,
    /// Occludes sight, independently of movement.
    pub opaque: bool,
    /// Entry weight. Zero blocks movement.
    pub cost: u16,
    /// Permitted terrain bits.
    pub area_mask: u32,
}

impl Default for CellData {
    fn default() -> Self {
        Self {
            blocked: false,
            opaque: false,
            cost: DEFAULT_CELL_COST,
            area_mask: u32::MAX,
        }
    }
}

impl CellData {
    /// Whether a point agent with these terrain bits can enter.
    pub fn is_passable(self, area_mask: u32) -> bool {
        !self.blocked && self.cost != 0 && self.area_mask & area_mask != 0
    }
}

/// Signed chunk address in the directory.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ChunkCoord {
    /// Chunk column.
    pub x: i32,
    /// Chunk row.
    pub y: i32,
}

impl ChunkCoord {
    /// Construct a chunk address.
    pub const fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }
    fn addressable(self, size: u16) -> [core::ops::Range<usize>; 2] {
        let (x, y) = self.base(size);
        [x, y].map(|base| {
            let local = |v: i64| (v - base).clamp(0, i64::from(size)) as usize;
            local(i64::from(i32::MIN))..local(i64::from(i32::MAX) + 1)
        })
    }
    pub(crate) fn base(self, size: u16) -> (i64, i64) {
        (
            i64::from(self.x) * i64::from(size),
            i64::from(self.y) * i64::from(size),
        )
    }
}

/// Immutable row-major chunk. All derived data travels with the shared page.
#[derive(Clone, Debug)]
pub struct GridChunk {
    size: u16,
    cells: Vec<CellData>,
    revision: u64,
    non_default_costs: u32,
    static_clearance: Vec<u8>,
    ranges: Ranges,
}

fn check_size(size: u16) -> Result<(), GridError> {
    if (1..=64).contains(&size) {
        Ok(())
    } else {
        Err(GridError::InvalidChunkSize)
    }
}

fn bits(mut mask: u32) -> impl Iterator<Item = usize> {
    core::iter::from_fn(move || {
        if mask == 0 {
            return None;
        }
        let bit = mask.trailing_zeros();
        mask &= mask - 1;
        Some(bit as usize)
    })
}

impl GridChunk {
    /// Build a validated page from exactly `size * size` cells, x varying fastest.
    pub fn new(size: u16, cells: Vec<CellData>) -> Result<Self, GridError> {
        check_size(size)?;
        if cells.len() != usize::from(size).pow(2) {
            return Err(GridError::InvalidChunkSize);
        }
        let mut chunk = Self {
            size,
            static_clearance: vec![0; cells.len()],
            cells,
            revision: 0,
            non_default_costs: 0,
            ranges: [(0, 0); 32],
        };
        chunk.rebuild();
        Ok(chunk)
    }

    /// Side length.
    pub fn size(&self) -> u16 {
        self.size
    }

    /// Last local edit revision.
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// Row-major contents.
    pub fn cells(&self) -> &[CellData] {
        &self.cells
    }

    /// Number of weights differing from the default, including zeros.
    pub fn non_default_costs(&self) -> u32 {
        self.non_default_costs
    }

    /// Optimistic square side, capped at eight. Space outside this page is
    /// treated as free. Terrain masks and cross-page obstacles require live checks.
    pub fn static_clearance(&self) -> &[u8] {
        &self.static_clearance
    }

    fn rebuild(&mut self) {
        let n = usize::from(self.size);
        self.non_default_costs = 0;
        self.ranges.fill((u16::MAX, 0));
        let mut default_areas = 0;
        for (i, c) in self.cells.iter().enumerate().rev() {
            self.non_default_costs += u32::from(c.cost != DEFAULT_CELL_COST);
            let right = i % n + 1 < n;
            let up = i + n < self.cells.len();
            let mut side = 8;
            if c.blocked || c.cost == 0 {
                side = 0
            } else {
                for (inside, next) in [(right, i + 1), (up, i + n), (right && up, i + n + 1)] {
                    if inside {
                        side = side.min(1 + self.static_clearance[next])
                    }
                }
                if c.cost == DEFAULT_CELL_COST {
                    default_areas |= c.area_mask
                } else {
                    for b in bits(c.area_mask) {
                        let (lo, hi) = &mut self.ranges[b];
                        *lo = (*lo).min(c.cost);
                        *hi = (*hi).max(c.cost);
                    }
                }
            }
            self.static_clearance[i] = side;
        }
        for b in bits(default_areas) {
            let (lo, hi) = &mut self.ranges[b];
            *lo = (*lo).min(DEFAULT_CELL_COST);
            *hi = (*hi).max(DEFAULT_CELL_COST);
        }
    }
}

type Ranges = [(u16, u16); 32];
const EMPTY: Ranges = [(u16::MAX, 0); 32];

// Each nonempty page contributes its two endpoints (including duplicates).
// Keep multiplicities so removing the last extremum never scans the directory.
#[derive(Debug, Clone)]
struct CostIndex {
    endpoints: [BTreeMap<u16, usize>; 32],
    ranges: Ranges,
}

impl CostIndex {
    fn replace(index: &mut Arc<Self>, old: &Ranges, new: &Ranges) {
        if old == new {
            return;
        }
        let index = Arc::make_mut(index);
        for (bit, counts) in index.endpoints.iter_mut().enumerate() {
            if old[bit] == new[bit] {
                continue;
            }
            let (lo, hi) = old[bit];
            if hi != 0 {
                for cost in [lo, hi] {
                    let n = counts.get_mut(&cost).unwrap();
                    *n -= 1;
                    if *n == 0 {
                        counts.remove(&cost);
                    }
                }
            }
            let (lo, hi) = new[bit];
            if hi != 0 {
                for cost in [lo, hi] {
                    *counts.entry(cost).or_default() += 1;
                }
            }
            index.ranges[bit] = match (counts.first_key_value(), counts.last_key_value()) {
                (Some((&lo, _)), Some((&hi, _))) => (lo, hi),
                _ => EMPTY[bit],
            };
        }
    }
}

type Directory = Arc<BTreeMap<ChunkCoord, Arc<GridChunk>>>;
/// Sparse resident cells. Absent chunks are opaque and impassable.
#[derive(Debug, Clone)]
pub struct ChunkedGrid {
    topology: GridTopology,
    size: u16,
    chunks: Directory,
    costs: Arc<CostIndex>,
    revision: u64,
    dirty: Arc<BTreeSet<ChunkCoord>>,
}

/// Constant-time process-local snapshot including dirty tracking and revisions.
#[derive(Debug, Clone)]
pub struct GridSnapshot(ChunkedGrid);
impl ChunkedGrid {
    /// Create an empty grid with a fixed side length of 1 through 64 per chunk.
    pub fn new(topology: GridTopology, chunk_size: u16) -> Result<Self, GridError> {
        check_size(chunk_size)?;
        Ok(Self {
            topology,
            size: chunk_size,
            chunks: Arc::default(),
            costs: Arc::new(CostIndex {
                endpoints: Default::default(),
                ranges: EMPTY,
            }),
            dirty: Arc::default(),
            revision: 0,
        })
    }

    /// Mount the rectangle `[0,width) × [0,height)` with default terrain.
    /// Partial pages have blocked, opaque padding, editable like any resident cell.
    pub fn from_dimensions(
        topology: GridTopology,
        width: i32,
        height: i32,
        chunk_size: u16,
    ) -> Result<Self, GridError> {
        let mut g = Self::new(topology, chunk_size)?;
        if width <= 0 || height <= 0 {
            return Err(GridError::OutOfBounds);
        }
        let n = i32::from(chunk_size);
        for y in 0..=(height - 1) / n {
            for x in 0..=(width - 1) / n {
                let cells = (0..n * n)
                    .map(|i| {
                        let pad = i % n >= width - x * n || i / n >= height - y * n;
                        CellData {
                            blocked: pad,
                            opaque: pad,
                            ..CellData::default()
                        }
                    })
                    .collect();
                g.mount_chunk(ChunkCoord::new(x, y), GridChunk::new(chunk_size, cells)?)?;
            }
        }
        Ok(g)
    }

    /// Movement graph.
    pub fn topology(&self) -> GridTopology {
        self.topology
    }

    /// Page side in cells.
    pub fn chunk_size(&self) -> u16 {
        self.size
    }

    /// Revision at the current rollback point.
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// Directory in canonical chunk order.
    pub fn resident_chunks(&self) -> &BTreeMap<ChunkCoord, Arc<GridChunk>> {
        &self.chunks
    }

    /// Test residency without loading a page.
    pub fn is_chunk_resident(&self, key: ChunkCoord) -> bool {
        self.chunks.contains_key(&key)
    }

    /// Addresses touched since the last clear, including evictions.
    pub fn dirty_chunks(&self) -> &BTreeSet<ChunkCoord> {
        &self.dirty
    }

    /// Reset dirty tracking.
    pub fn clear_dirty_chunks(&mut self) {
        self.dirty = Arc::default()
    }

    /// Drain dirty tracking.
    pub fn take_dirty_chunks(&mut self) -> BTreeSet<ChunkCoord> {
        Arc::unwrap_or_clone(core::mem::take(&mut self.dirty))
    }

    fn touch(&mut self, key: ChunkCoord) {
        self.revision = self.revision.saturating_add(1);
        Arc::make_mut(&mut self.dirty).insert(key);
    }

    /// Partition a cell using Euclidean division on both axes.
    pub fn cell_to_chunk_local(&self, c: GridCell) -> (ChunkCoord, u16, u16) {
        let n = i32::from(self.size);
        (
            ChunkCoord::new(c.x.div_euclid(n), c.y.div_euclid(n)),
            c.x.rem_euclid(n) as u16,
            c.y.rem_euclid(n) as u16,
        )
    }

    /// Install an existing page. Reject mismatched dimensions and unreachable addresses.
    pub fn mount_chunk(
        &mut self,
        key: ChunkCoord,
        page: impl Into<Arc<GridChunk>>,
    ) -> Result<(), GridError> {
        let mut page = page.into();
        if page.size != self.size {
            return Err(GridError::InvalidChunkSize);
        }
        let [xs, ys] = key.addressable(self.size);
        if xs.is_empty() || ys.is_empty() {
            return Err(GridError::OutOfBounds);
        }
        // Only addressable slots can be edited after mount. Canonical blocked
        // padding contributes no weights and stops the clearance recurrence.
        let n = usize::from(self.size);
        if xs.len() != n || ys.len() != n {
            let p = Arc::make_mut(&mut page);
            for (i, cell) in p.cells.iter_mut().enumerate() {
                if !xs.contains(&(i % n)) || !ys.contains(&(i / n)) {
                    *cell = CellData {
                        blocked: true,
                        opaque: true,
                        ..CellData::default()
                    };
                }
            }
            p.rebuild();
        }
        let ranges = page.ranges;
        let old = Arc::make_mut(&mut self.chunks).insert(key, page);
        CostIndex::replace(
            &mut self.costs,
            old.as_ref().map_or(&EMPTY, |p| &p.ranges),
            &ranges,
        );
        self.touch(key);
        Ok(())
    }

    /// Mount default terrain only if absent.
    pub fn ensure_chunk(&mut self, key: ChunkCoord) -> Result<(), GridError> {
        if !self.is_chunk_resident(key) {
            self.fill_chunk(key, CellData::default())?
        }
        Ok(())
    }

    /// Replace or create an entire page with one value.
    pub fn fill_chunk(&mut self, key: ChunkCoord, value: CellData) -> Result<(), GridError> {
        let mut page = GridChunk::new(self.size, vec![value; usize::from(self.size).pow(2)])?;
        page.revision = self.revision.saturating_add(1);
        self.mount_chunk(key, page)
    }

    /// Evict and return a shared page.
    pub fn unmount_chunk(&mut self, key: ChunkCoord) -> Option<Arc<GridChunk>> {
        if !self.is_chunk_resident(key) {
            return None;
        }
        self.touch(key);
        let page = Arc::make_mut(&mut self.chunks).remove(&key)?;
        CostIndex::replace(&mut self.costs, &page.ranges, &EMPTY);
        Some(page)
    }

    fn lookup(&self, c: GridCell) -> Option<(&GridChunk, usize)> {
        let (k, x, y) = self.cell_to_chunk_local(c);
        Some((self.chunks.get(&k)?, usize::from(y * self.size + x)))
    }

    /// Read a resident cell.
    pub fn get_cell(&self, c: GridCell) -> Option<CellData> {
        let (page, i) = self.lookup(c)?;
        Some(page.cells[i])
    }

    /// Replace resident cells in input order, rebuilding each touched page once.
    /// Duplicate cells use the last value. Each entry consumes one revision,
    /// exactly as with successive calls to [`Self::set_cell`]. If any cell is
    /// absent, the entire batch fails without changing the grid.
    pub fn edit_batch(
        &mut self,
        edits: impl IntoIterator<Item = (GridCell, CellData)>,
    ) -> Result<(), GridError> {
        #[derive(Default)]
        struct PageEdits {
            writes: Vec<(usize, CellData)>,
            revision: u64,
        }
        let mut groups = BTreeMap::<ChunkCoord, PageEdits>::new();
        let mut revision = self.revision;
        for (cell, data) in edits {
            let (key, x, y) = self.cell_to_chunk_local(cell);
            let group = match groups.entry(key) {
                Entry::Occupied(entry) => entry.into_mut(),
                Entry::Vacant(entry) => {
                    if !self.is_chunk_resident(key) {
                        return Err(GridError::OutOfBounds);
                    }
                    entry.insert(PageEdits::default())
                }
            };
            group.writes.push((usize::from(y * self.size + x), data));
            revision = revision.saturating_add(1);
            group.revision = revision;
        }
        for (key, group) in groups {
            Arc::make_mut(&mut self.dirty).insert(key);
            self.edit_page(key, group.revision, |cells| {
                for (index, data) in group.writes {
                    cells[index] = data;
                }
            });
        }
        self.revision = revision;
        Ok(())
    }

    fn edit_page(&mut self, key: ChunkCoord, revision: u64, edit: impl FnOnce(&mut [CellData])) {
        let page = Arc::make_mut(Arc::make_mut(&mut self.chunks).get_mut(&key).unwrap());
        let old = page.ranges;
        edit(&mut page.cells);
        page.revision = revision;
        page.rebuild();
        CostIndex::replace(&mut self.costs, &old, &page.ranges);
    }

    /// Replace one resident cell.
    pub fn set_cell(&mut self, c: GridCell, data: CellData) -> Result<(), GridError> {
        self.edit(c, c, |v| *v = data)
    }

    /// Set movement barriers in an inclusive resident rectangle.
    pub fn set_rect_blocked(
        &mut self,
        min: GridCell,
        max: GridCell,
        value: bool,
    ) -> Result<(), GridError> {
        self.edit(min, max, |v| v.blocked = value)
    }

    /// Set vision barriers in an inclusive resident rectangle.
    pub fn set_rect_opaque(
        &mut self,
        min: GridCell,
        max: GridCell,
        value: bool,
    ) -> Result<(), GridError> {
        self.edit(min, max, |v| v.opaque = value)
    }

    /// Set weights in an inclusive resident rectangle.
    pub fn set_rect_cost(
        &mut self,
        min: GridCell,
        max: GridCell,
        value: u16,
    ) -> Result<(), GridError> {
        self.edit(min, max, |v| v.cost = value)
    }

    /// Set terrain bits in an inclusive resident rectangle.
    pub fn set_rect_area_mask(
        &mut self,
        min: GridCell,
        max: GridCell,
        value: u32,
    ) -> Result<(), GridError> {
        self.edit(min, max, |v| v.area_mask = value)
    }

    fn edit(
        &mut self,
        min: GridCell,
        max: GridCell,
        f: impl Fn(&mut CellData),
    ) -> Result<(), GridError> {
        if !min.within((min, max)) {
            return Err(GridError::OutOfBounds);
        }
        let (a, x0, y0) = self.cell_to_chunk_local(min);
        let (b, x1, y1) = self.cell_to_chunk_local(max);
        let keys = (a.x..=b.x).flat_map(|x| (a.y..=b.y).map(move |y| ChunkCoord::new(x, y)));
        if !keys.clone().all(|k| self.is_chunk_resident(k)) {
            return Err(GridError::OutOfBounds);
        }
        for key in keys {
            self.touch(key);
            let size = self.size;
            let xs =
                if key.x == a.x { x0 } else { 0 }..=if key.x == b.x { x1 } else { self.size - 1 };
            let ys =
                if key.y == a.y { y0 } else { 0 }..=if key.y == b.y { y1 } else { self.size - 1 };
            self.edit_page(key, self.revision, |cells| {
                for y in ys {
                    for x in xs.clone() {
                        f(&mut cells[usize::from(y * size + x)])
                    }
                }
            });
        }
        Ok(())
    }

    /// Min and max passable entry weights in at most 32 probes, independent of residency.
    pub fn cost_range_for_mask(&self, area_mask: u32) -> Option<(u16, u16)> {
        let (mut lo, mut hi) = (u16::MAX, 0);
        for bit in bits(area_mask) {
            let range = self.costs.ranges[bit];
            lo = lo.min(range.0);
            hi = hi.max(range.1);
        }
        (hi != 0).then_some((lo, hi))
    }

    /// Share the directory, cost index and dirty set until the next write.
    pub fn capture_snapshot(&self) -> GridSnapshot {
        GridSnapshot(self.clone())
    }

    /// Restore all logical and tracking state.
    pub fn restore_snapshot(&mut self, snapshot: &GridSnapshot) {
        *self = snapshot.0.clone()
    }

    /// BLAKE3 of topology, little-endian side length and sorted pages with
    /// little-endian coordinates and row-major data for addressable cells only.
    pub fn digest(&self) -> [u8; 32] {
        let mut hash = blake3::Hasher::new();
        hash.update(&[match self.topology {
            GridTopology::Square4 => 0,
            GridTopology::Square8 { corner_cutting } => match corner_cutting {
                CornerCutting::Never => 1,
                CornerCutting::AtLeastOne => 2,
                CornerCutting::Always => 3,
            },
            GridTopology::Hex => 4,
        }]);
        hash.update(&self.size.to_le_bytes());
        for (k, p) in self.chunks.iter() {
            hash.update(&k.x.to_le_bytes());
            hash.update(&k.y.to_le_bytes());
            let [xs, ys] = k.addressable(self.size);
            for c in p
                .cells
                .chunks_exact(usize::from(self.size))
                .take(ys.end)
                .skip(ys.start)
                .flat_map(|row| &row[xs.clone()])
            {
                hash.update(&[u8::from(c.blocked), u8::from(c.opaque)]);
                hash.update(&c.cost.to_le_bytes());
                hash.update(&c.area_mask.to_le_bytes());
            }
        }
        hash.finalize().into()
    }
}

impl ChunkedGrid {
    pub(crate) fn resident_cells(
        &self,
        (x0, y0): (i64, i64),
        (x1, y1): (i64, i64),
    ) -> impl Iterator<Item = GridCell> + '_ {
        let n = i64::from(self.size);
        let column = |v: i64| {
            v.div_euclid(n)
                .clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
        };
        let start = ChunkCoord::new(column(x0), i32::MIN);
        let end = ChunkCoord::new(column(x1), i32::MAX);
        self.chunks.range(start..=end).flat_map(move |(k, _)| {
            let (x, y) = k.base(self.size);
            let xs = x.max(x0)..=(x + n - 1).min(x1);
            let ys = y.max(y0)..=(y + n - 1).min(y1);
            ys.flat_map(move |j| xs.clone().filter_map(move |i| GridCell::wide(i, j)))
        })
    }
}

/// A query owns this window. Populate slots lazily, including negative lookups,
/// so a short ray inside one chunk only visits the directory once.
pub(crate) struct ChunkWindow<'a> {
    grid: &'a ChunkedGrid,
    center: Cell<ChunkCoord>,
    loaded: Cell<u16>,
    pages: [Cell<Option<&'a GridChunk>>; 9],
}

impl<'a> ChunkWindow<'a> {
    pub fn new(grid: &'a ChunkedGrid) -> Self {
        Self {
            grid,
            center: Cell::default(),
            loaded: Cell::new(0),
            pages: [const { Cell::new(None) }; 9],
        }
    }

    pub fn topology(&self) -> GridTopology {
        self.grid.topology()
    }

    fn center_index(&self, cell: GridCell) -> Option<usize> {
        let (bx, by) = self.center.get().base(self.grid.size);
        let (x, y) = (i64::from(cell.x) - bx, i64::from(cell.y) - by);
        let n = i64::from(self.grid.size);
        ((0..n).contains(&x) && (0..n).contains(&y)).then_some((y * n + x) as usize)
    }

    /// Start an expansion with its anchor at the center of the window. The next
    /// read loads that page, leaving the eight neighbor slots lazy.
    pub fn focus(&self, anchor: GridCell) {
        if self.center_index(anchor).is_none() {
            self.loaded.set(0);
        }
    }

    fn lookup(&self, cell: GridCell) -> Option<(&'a GridChunk, usize)> {
        // Interior probes need neither Euclidean division nor a directory lookup.
        if self.loaded.get() != 0
            && let Some(i) = self.center_index(cell)
        {
            return Some((self.pages[4].get()?, i));
        }
        let center = self.center.get();
        let (key, x, y) = self.grid.cell_to_chunk_local(cell);
        let dx = i64::from(key.x) - i64::from(center.x);
        let dy = i64::from(key.y) - i64::from(center.y);
        // A footprint or jump ray can span more than three one-cell pages.
        let slot = if self.loaded.get() == 0 || dx.abs() > 1 || dy.abs() > 1 {
            self.center.set(key);
            self.loaded.set(0);
            4
        } else {
            (4 + dy * 3 + dx) as usize
        };
        if self.loaded.get() & (1 << slot) == 0 {
            self.pages[slot].set(self.grid.chunks.get(&key).map(Arc::as_ref));
            self.loaded.set(self.loaded.get() | (1 << slot));
        }
        Some((self.pages[slot].get()?, usize::from(y * self.grid.size + x)))
    }

    pub fn get_cell(&self, cell: GridCell) -> Option<CellData> {
        let (page, i) = self.lookup(cell)?;
        Some(page.cells[i])
    }

    pub fn anchor(&self, cell: GridCell, footprint: u8) -> Option<CellData> {
        let (page, i) = self.lookup(cell)?;
        (footprint == 1 || page.static_clearance[i] >= footprint).then_some(page.cells[i])
    }
}
