use super::*;
use SearchOutcome::ScratchTooSmall;
use alloc::collections::VecDeque;
use verim::DVec2;

/// Reusable query arena. No query grows these buffers after construction.
#[derive(Debug, Default)]
pub struct QueryScratch {
    pub(super) frontier: Frontier,
    pub(super) regions: Queue<RegionKey>,
    pub(super) samples: Queue<SurfaceKey>,
    pub(super) route: Vec<usize>,
    pub(super) hulls: Hulls,
}
impl QueryScratch {
    /// Reserve distinct states, regional and sampling visits, plus a bounded corridor.
    pub fn with_capacity(max_states: usize, max_corridor_len: usize) -> Self {
        Self {
            frontier: Frontier {
                states: Vec::with_capacity(max_states),
                heap: Vec::with_capacity(max_states),
                sorted: Vec::with_capacity(max_states),
            },
            regions: Queue::new(max_states),
            samples: Queue::new(max_states),
            route: Vec::with_capacity(max_corridor_len),
            hulls: Hulls {
                left_hull: VecDeque::with_capacity(max_corridor_len),
                right_hull: VecDeque::with_capacity(max_corridor_len),
                corners: Vec::with_capacity(max_corridor_len),
            },
        }
    }
}
#[derive(Debug, Default)]
pub(super) struct Queue<K> {
    pub items: Vec<(K, Option<usize>)>,
    sorted: Vec<(K, usize)>,
}
impl<K: Ord + Copy> Queue<K> {
    fn new(n: usize) -> Self {
        Self {
            items: Vec::with_capacity(n),
            sorted: Vec::with_capacity(n),
        }
    }
    pub fn clear(&mut self) {
        self.items.clear();
        self.sorted.clear();
    }
    pub fn index(&self, key: K) -> Option<usize> {
        self.sorted
            .binary_search_by_key(&key, |p| p.0)
            .ok()
            .map(|i| self.sorted[i].1)
    }
    pub fn add(&mut self, key: K, parent: Option<usize>) -> Result<(), SearchOutcome> {
        if let Err(i) = self.sorted.binary_search_by_key(&key, |p| p.0) {
            let index = self.items.len();
            push(&mut self.items, (key, parent))?;
            self.sorted.insert(i, (key, index));
        }
        Ok(())
    }
}
#[derive(Debug, Clone, Copy)]
pub(super) struct Corner {
    pub point: DVec2,
    pub index: usize,
}
#[derive(Debug, Default)]
pub(super) struct Hulls {
    pub left_hull: VecDeque<Corner>,
    pub right_hull: VecDeque<Corner>,
    pub corners: Vec<Corner>,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Arrival {
    Start,
    Portal {
        source: SurfaceKey,
        side: u8,
        interval_index: usize,
    },
    Link(OffMeshLinkId, bool),
    Goal,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct StateKey(pub SurfaceKey, pub Arrival);
#[derive(Debug, Clone, Copy)]
pub(super) struct State {
    pub key: StateKey,
    pub point: DVec3,
    pub g: f64,
    pub parent: Option<usize>,
    f: f64,
    slot: Option<usize>,
}
impl State {
    fn priority(self) -> (u64, u64, StateKey) {
        (self.f.to_bits(), self.g.to_bits(), self.key)
    }
}
/// Indexed min-heap. Decrease-key needs no duplicate entries or spare slots.
#[derive(Debug, Default)]
pub(super) struct Frontier {
    pub states: Vec<State>,
    heap: Vec<usize>,
    sorted: Vec<usize>,
}
impl Frontier {
    pub fn clear(&mut self) {
        self.states.clear();
        self.sorted.clear();
        self.heap.clear();
    }
    fn swap(&mut self, a: usize, b: usize) {
        self.heap.swap(a, b);
        self.states[self.heap[a]].slot = Some(a);
        self.states[self.heap[b]].slot = Some(b);
    }
    fn less(&self, a: usize, b: usize) -> bool {
        self.states[self.heap[a]].priority() < self.states[self.heap[b]].priority()
    }
    pub fn relax(
        &mut self,
        key: StateKey,
        point: DVec3,
        g: f64,
        h: f64,
        parent: Option<usize>,
    ) -> Result<(), SearchOutcome> {
        // An unrepresentable path cost cannot prove disconnection.
        if !g.is_finite() {
            return Err(SearchOutcome::Unknown);
        }
        let (index, slot) = match self
            .sorted
            .binary_search_by_key(&key, |&i| self.states[i].key)
        {
            Ok(i) => {
                let index = self.sorted[i];
                let prev = self.states[index];
                if g >= prev.g {
                    return Ok(());
                }
                (index, prev.slot)
            }
            Err(i) => {
                let index = self.states.len();
                if index == self.states.capacity() {
                    return Err(ScratchTooSmall);
                }
                self.sorted.insert(i, index);
                (index, None)
            }
        };
        let mut i = slot.unwrap_or_else(|| {
            self.heap.push(index);
            self.heap.len() - 1
        });
        let state = State {
            key,
            point,
            g,
            parent,
            f: g + h,
            slot: Some(i),
        };
        if index == self.states.len() {
            self.states.push(state);
        } else {
            self.states[index] = state;
        }
        while i != 0 {
            let p = (i - 1) / 2;
            if !self.less(i, p) {
                break;
            }
            self.swap(i, p);
            i = p;
        }
        Ok(())
    }
    pub fn pop(&mut self) -> Option<usize> {
        if self.heap.is_empty() {
            return None;
        }
        let index = self.heap.swap_remove(0);
        self.states[index].slot = None;
        if let Some(&root) = self.heap.first() {
            self.states[root].slot = Some(0);
        }
        let mut i = 0;
        while 2 * i + 1 < self.heap.len() {
            let mut child = 2 * i + 1;
            if child + 1 < self.heap.len() && self.less(child + 1, child) {
                child += 1;
            }
            if !self.less(child, i) {
                break;
            }
            self.swap(child, i);
            i = child;
        }
        Some(index)
    }
}
