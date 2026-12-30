use crate::{GridCell, GridError, vision::Row};
use alloc::{vec, vec::Vec};

pub(crate) fn push<T>(out: &mut Vec<T>, item: T) -> Result<(), GridError> {
    if out.len() == out.capacity() {
        return Err(GridError::ScratchTooSmall);
    }
    out.push(item);
    Ok(())
}

const EMPTY: usize = usize::MAX;
#[derive(Debug, Clone, Copy)]
pub(crate) struct Node {
    pub cell: GridCell,
    pub cost: u64,
    pub parent: Option<GridCell>,
    h: u64,
    slot: usize,
    position: usize,
}

impl Node {
    fn key(self) -> (u128, u64, (i32, i32)) {
        (
            u128::from(self.cost) + u128::from(self.h),
            self.h,
            self.cell.key(),
        )
    }
}

/// Reusable fixed-capacity query memory. Size for discovered cells (including
/// the frontier), pending shadow rows or local boundary cells, whichever is largest.
#[derive(Debug)]
pub struct GridScratch {
    // Each touched node remembers its probe slot for sparse clearing.
    slots: Vec<usize>,
    nodes: Vec<Node>,
    heap: Vec<usize>,
    pub(crate) rows: Vec<Row>,
    pub(crate) boundary: Vec<GridCell>,
}

impl GridScratch {
    /// Allocate once for up to `max_nodes` distinct cells.
    pub fn with_capacity(max_nodes: usize) -> Self {
        Self {
            slots: vec![EMPTY; (max_nodes * 2).next_power_of_two()],
            nodes: Vec::with_capacity(max_nodes),
            heap: Vec::with_capacity(max_nodes),
            rows: Vec::with_capacity(max_nodes),
            boundary: Vec::with_capacity(max_nodes),
        }
    }

    /// Maximum number of distinct discovered nodes.
    pub fn capacity(&self) -> usize {
        self.nodes.capacity()
    }
    pub(crate) fn reset(&mut self) {
        for node in self.nodes.drain(..) {
            self.slots[node.slot] = EMPTY
        }
        self.heap.clear()
    }

    fn slot(&self, c: GridCell) -> usize {
        let mask = self.slots.len() - 1;
        let mut z = ((c.x as u64) << 32) | u64::from(c.y as u32);
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        let mut i = (z ^ (z >> 31)) as usize & mask;
        while self.slots[i] != EMPTY && self.nodes[self.slots[i]].cell != c {
            i = (i + 1) & mask
        }
        i
    }
    pub(crate) fn get(&self, c: GridCell) -> Option<&Node> {
        self.nodes.get(self.slots[self.slot(c)])
    }

    fn less(&self, i: usize, j: usize) -> bool {
        self.nodes[self.heap[i]].key() < self.nodes[self.heap[j]].key()
    }

    fn swap(&mut self, i: usize, j: usize) {
        self.heap.swap(i, j);
        self.nodes[self.heap[i]].position = i;
        self.nodes[self.heap[j]].position = j;
    }
    pub(crate) fn relax(
        &mut self,
        cell: GridCell,
        cost: u64,
        h: u64,
        parent: Option<GridCell>,
    ) -> Result<(), GridError> {
        let slot = self.slot(cell);
        let id = self.slots[slot];
        let mut pos = if id == EMPTY {
            let id = self.nodes.len();
            let position = self.heap.len();
            push(
                &mut self.nodes,
                Node {
                    cell,
                    cost,
                    h,
                    parent,
                    slot,
                    position,
                },
            )?;
            self.slots[slot] = id;
            self.heap.push(id);
            position
        } else {
            let node = &mut self.nodes[id];
            if node.position == EMPTY || cost > node.cost {
                return Ok(());
            }
            if cost == node.cost {
                if parent.map(GridCell::key) < node.parent.map(GridCell::key) {
                    node.parent = parent
                }
                return Ok(());
            }
            node.cost = cost;
            node.parent = parent;
            node.position
        };
        while pos > 0 {
            let p = (pos - 1) / 2;
            if !self.less(pos, p) {
                break;
            }
            self.swap(pos, p);
            pos = p
        }
        Ok(())
    }
    pub(crate) fn pop(&mut self) -> Option<Node> {
        if self.heap.is_empty() {
            return None;
        }
        let id = self.heap.swap_remove(0);
        self.nodes[id].position = EMPTY;
        if !self.heap.is_empty() {
            let mut pos = 0;
            self.nodes[self.heap[0]].position = 0;
            while pos * 2 + 1 < self.heap.len() {
                let mut child = pos * 2 + 1;
                if child + 1 < self.heap.len() && self.less(child + 1, child) {
                    child += 1
                }
                if !self.less(child, pos) {
                    break;
                }
                self.swap(pos, child);
                pos = child;
            }
        }
        Some(self.nodes[id])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decrease_key_never_duplicates_frontier_entries() {
        let mut scratch = GridScratch::with_capacity(128);
        for round in 0..4 {
            scratch.reset();
            for x in -64..64 {
                let cell = GridCell::new(x, round);
                scratch.relax(cell, u64::MAX, 5, None).unwrap();
            }
            for x in (-64i32..64).rev() {
                scratch
                    .relax(
                        GridCell::new(x, round),
                        u64::from(x.unsigned_abs()),
                        5,
                        None,
                    )
                    .unwrap();
            }
            let mut last = None;
            for _ in 0..128 {
                let key = scratch.pop().unwrap().key();
                assert!(last.is_none_or(|prev| prev < key));
                last = Some(key);
            }
            assert!(scratch.pop().is_none());
        }
    }
}
