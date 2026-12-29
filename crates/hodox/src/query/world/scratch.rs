use super::*;
use SearchOutcome::ScratchTooSmall;
use alloc::{collections::VecDeque, vec};
use core::hash::{Hash, Hasher};
use verim::DVec2;

/// Reusable query arena. No query grows these buffers after construction.
#[derive(Debug, Default)]
pub struct QueryScratch {
    pub(super) goals: Vec<Goal>,
    pub(super) samples: Queue<SurfaceKey>,
    pub(super) layer: Vec<SurfaceKey>,
    pub(super) search: SearchBuffers,
}
#[derive(Debug, Default)]
pub(super) struct SearchBuffers {
    pub frontier: Frontier,
    pub regions: Queue<RegionKey>,
    pub route: Vec<usize>,
    pub hulls: Hulls,
}
impl QueryScratch {
    /// Reserve only a face queue and its index for radius queries and sampling.
    /// Surface motion uses the caller's visit slice and needs no additional storage.
    pub fn for_sampling(max_faces: usize) -> Self {
        Self {
            layer: Vec::with_capacity(max_faces),
            samples: Queue::new(max_faces),
            ..Self::default()
        }
    }
    /// Reserve up to `max_states` arrivals, goals, regional and sampling visits,
    /// plus a bounded corridor.
    pub fn with_capacity(max_states: usize, max_corridor_len: usize) -> Self {
        Self {
            goals: Vec::with_capacity(max_states),
            samples: Queue::new(max_states),
            layer: Vec::with_capacity(max_states),
            search: SearchBuffers {
                frontier: Frontier {
                    states: Vec::with_capacity(max_states),
                    heap: Vec::with_capacity(max_states),
                    index: Index::new(max_states),
                },
                regions: Queue::new(max_states),
                route: Vec::with_capacity(max_corridor_len),
                hulls: Hulls {
                    left_hull: VecDeque::with_capacity(max_corridor_len),
                    right_hull: VecDeque::with_capacity(max_corridor_len),
                    corners: Vec::with_capacity(max_corridor_len),
                },
            },
        }
    }
}
#[derive(Debug, Clone, Copy)]
pub(super) struct Goal {
    pub index: usize,
    pub key: SurfaceKey,
    pub point: DVec3,
}

// Slots point into the dense queue/state array. Probing order never determines
// visit order or heap priority. The load factor stays at or below one half.
#[derive(Debug, Default)]
struct Index {
    slots: Vec<(u32, usize)>,
    generation: u32,
}
#[derive(Default)]
struct Fingerprint(u64);
impl Hasher for Fingerprint {
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x100000001b3);
        }
    }
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 32)
    }
}
impl Index {
    fn new(n: usize) -> Self {
        Self {
            slots: vec![(0, 0); n * 2],
            generation: 1,
        }
    }
    fn clear(&mut self) {
        self.generation = self.generation.wrapping_add(1);
        if self.generation == 0 {
            self.slots.fill((0, 0));
            self.generation = 1;
        }
    }
    // Occupied dense index or vacant hash slot. Empty tables are read-only.
    fn probe<K: Hash + Eq>(&self, key: K, at: impl Fn(usize) -> K) -> Result<usize, usize> {
        if self.slots.is_empty() {
            return Err(0);
        }
        let mut hash = Fingerprint::default();
        key.hash(&mut hash);
        let mut slot = hash.finish() as usize % self.slots.len();
        loop {
            let (generation, index) = self.slots[slot];
            if generation != self.generation {
                return Err(slot);
            }
            if at(index) == key {
                return Ok(index);
            }
            slot = (slot + 1) % self.slots.len();
        }
    }
    fn insert(&mut self, slot: usize, index: usize) {
        self.slots[slot] = (self.generation, index);
    }
}
#[derive(Debug, Default)]
pub(super) struct Queue<K> {
    pub items: Vec<(K, Option<usize>)>,
    index: Index,
}
impl<K: Hash + Eq + Copy> Queue<K> {
    fn new(n: usize) -> Self {
        Self {
            items: Vec::with_capacity(n),
            index: Index::new(n),
        }
    }
    pub fn clear(&mut self) {
        self.items.clear();
        self.index.clear();
    }
    pub fn index(&self, key: K) -> Option<usize> {
        self.index.probe(key, |i| self.items[i].0).ok()
    }
    pub fn add(&mut self, key: K, parent: Option<usize>) -> Result<(), SearchOutcome> {
        if let Err(slot) = self.index.probe(key, |i| self.items[i].0) {
            let index = self.items.len();
            push(&mut self.items, (key, parent))?;
            self.index.insert(slot, index);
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
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(super) enum Arrival {
    Start,
    Portal {
        source: SurfaceKey,
        side: u8,
        interval_index: usize,
    },
    Link(LinkCrossingKey),
    Goal(usize),
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(super) struct StateKey(pub SurfaceKey, pub Arrival);
// Non-overlapping expansion. Compare the signed residual even when both
// leading words round to the same binary64 value.
#[derive(Debug, Clone, Copy, Default, PartialEq, PartialOrd)]
pub(super) struct CompensatedCost {
    hi: f64,
    lo: f64,
}
impl CompensatedCost {
    fn two_sum(a: f64, b: f64) -> Self {
        let hi = a + b;
        let v = hi - a;
        let lo = (a - (hi - v)) + (b - v);
        Self { hi, lo }
    }
    pub fn add(self, edge: f64) -> Self {
        let sum = Self::two_sum(self.hi, edge);
        let tail = Self::two_sum(self.lo, sum.lo);
        let normalized = Self::two_sum(sum.hi, tail.hi);
        Self::two_sum(normalized.hi, normalized.lo + tail.lo)
    }
    pub fn value(self) -> f64 {
        crate::math::canonicalize_f64(self.hi + self.lo)
    }
    pub fn needs_dijkstra(self) -> bool {
        self.hi >= 1e30
    }
    fn estimate(self, h: f64) -> Self {
        // Do not let the heuristic outrun increments lost even in the residual.
        let residual = self.lo.abs();
        if self.needs_dijkstra() || h <= residual.next_up() - residual {
            return self;
        }
        let estimate = self.add(h);
        if estimate.hi.is_finite() {
            estimate
        } else {
            self
        }
    }
}
#[derive(Debug, Clone, Copy)]
pub(super) struct State {
    pub key: StateKey,
    pub point: DVec3,
    pub g: CompensatedCost,
    pub parent: Option<usize>,
    f: CompensatedCost,
    slot: Option<usize>,
}
impl State {
    fn priority(self) -> (CompensatedCost, CompensatedCost, Option<usize>, StateKey) {
        // Settle every equal-cost nonterminal first, including zero-length hops.
        let goal = match self.key.1 {
            Arrival::Goal(i) => Some(i),
            _ => None,
        };
        (self.f, self.g, goal, self.key)
    }
}
/// Indexed min-heap. Decrease-key needs no duplicate entries or spare slots.
#[derive(Debug, Default)]
pub(super) struct Frontier {
    pub states: Vec<State>,
    heap: Vec<usize>,
    index: Index,
}
impl Frontier {
    pub fn clear(&mut self) {
        self.states.clear();
        self.index.clear();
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
        g: CompensatedCost,
        h: f64,
        parent: Option<usize>,
    ) -> Result<(), SearchOutcome> {
        // An unrepresentable path cost cannot prove disconnection.
        if !g.value().is_finite() {
            return Err(SearchOutcome::Unknown);
        }
        let (index, slot) = match self.index.probe(key, |i| self.states[i].key) {
            Ok(index) => {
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
                self.index.insert(i, index);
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
            f: g.estimate(h),
            slot: Some(i),
        };
        if index == self.states.len() {
            self.states.push(state);
        } else {
            let old = core::mem::replace(&mut self.states[index], state);
            // A cheaper arrival can re-enable the heuristic, raising f.
            if slot.is_some() && state.f > old.f {
                self.sift_down(i);
                return Ok(());
            }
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
        self.sift_down(0);
        Some(index)
    }
    fn sift_down(&mut self, mut i: usize) {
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
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn residual_breaks_rounded_ties_and_disables_unreliable_estimates() {
        let _guard = crate::prelude::DeterministicFpGuard::enter();
        let g = CompensatedCost::default().add((1_u64 << 53) as f64);
        let next = g.add(1.);
        assert_eq!(g.value(), next.value());
        assert!(g < next && next < next.add(1.));
        assert_eq!(next.estimate(f64::EPSILON), next);
        let huge = g.add(1e31);
        assert_eq!(huge.estimate(1e30), huge);
    }
}
