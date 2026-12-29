use crate::{AvoidAgentInput, AvoidNeighbor, PassiveObstacle, WallSegment};
use alloc::vec::Vec;
use verim::DVec2;

const END: usize = usize::MAX;

#[derive(Debug, Default)]
pub(super) struct Grid {
    heads: Vec<usize>,
    entries: Vec<Entry>,
}

#[derive(Debug)]
struct Entry {
    cell: [i64; 2],
    next: usize,
}

fn bucket([x, y]: [i64; 2], count: usize) -> usize {
    let hash = (x as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15)
        ^ (y as u64).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    ((hash ^ (hash >> 32)) as usize) % count
}

// Saturate distant cells symmetrically, leaving room for the stencil. Collapsing
// keys can only bring cells closer. The narrow phase still checks actual distance.
fn cell(x: f64) -> i64 {
    let integer = x as i64;
    let floor = integer.saturating_sub(i64::from(x < integer as f64));
    floor.clamp(i64::MIN + 1, i64::MAX - 1)
}

pub(super) fn reach(a: &AvoidNeighbor, horizon: f64) -> f64 {
    let speed = f64::from(a.max_speed).max(DVec2::from(a.velocity).length());
    f64::from(a.radius) + horizon * speed
}

impl Grid {
    pub fn reserve_for(&mut self, agents: usize) {
        crate::reserve(&mut self.heads, agents);
        crate::reserve(&mut self.entries, agents);
    }

    pub fn capacity(&self) -> usize {
        self.entries.capacity().min(self.heads.capacity())
    }

    pub fn build(&mut self, agents: &[AvoidAgentInput]) {
        self.heads.clear();
        self.heads.resize(agents.len(), END);
        self.entries.clear();
        if agents.is_empty() {
            return;
        }
        // A one-way peer can be projected over the owner's longer horizon.
        let horizon = agents
            .iter()
            .map(|a| f64::from(a.agent.horizon))
            .fold(0.0, f64::max);
        let max_reach = agents
            .iter()
            .map(|a| reach(&a.agent, horizon))
            .fold(0.0, f64::max);
        // Distance subtraction can round down across zero, e.g. 1 - (-1e-17).
        // Pad before rounding up to a power of two so the 3x3 stencil still
        // includes such ties. Scaling binary32 positions then stays exact.
        let diameter = 2.0 * max_reach * (1.0 + 8.0 * f64::EPSILON);
        let mask = (1_u64 << 52) - 1;
        let width = f64::from_bits((diameter.to_bits() + mask) & !mask);
        for (i, input) in agents.iter().enumerate() {
            let p = input.agent.position;
            let key = [p.x, p.y].map(|x| cell(f64::from(x) / width));
            let slot = bucket(key, self.heads.len());
            self.entries.push(Entry {
                cell: key,
                next: self.heads[slot],
            });
            self.heads[slot] = i;
        }
    }

    pub fn candidates(&self, i: usize, out: &mut Vec<usize>) {
        out.clear();
        let [x, y] = self.entries[i].cell;
        for dx in -1..=1 {
            for dy in -1..=1 {
                let key = [x + dx, y + dy];
                let mut j = self.heads[bucket(key, self.heads.len())];
                while j != END {
                    let entry = &self.entries[j];
                    if i != j && entry.cell == key {
                        out.push(j);
                    }
                    j = entry.next;
                }
            }
        }
    }
}

fn float_key(x: f32) -> u32 {
    let x = verim::canonicalize_zero_f32(x);
    let bits = x.to_bits();
    if bits & 0x8000_0000 != 0 {
        !bits
    } else {
        bits ^ 0x8000_0000
    }
}

pub(super) fn obstacle_order(o: &PassiveObstacle) -> (u32, u32, u32, u32, u32, u32, u32, u32) {
    (
        float_key(o.position.x),
        float_key(o.position.y),
        float_key(o.velocity.x),
        float_key(o.velocity.y),
        float_key(o.radius),
        float_key(o.height_span[0]),
        float_key(o.height_span[1]),
        0,
    )
}
pub(super) fn wall_order(w: &WallSegment) -> (u32, u32, u32, u32, u32, u32, u32, u32) {
    // Reversal changes the fallback normal for a center on the wall.
    let [a, b] = w.ends;
    (
        float_key(a.x),
        float_key(a.y),
        float_key(b.x),
        float_key(b.y),
        float_key(w.height_span[0]),
        float_key(w.height_span[1]),
        match w.clearance {
            crate::WallClearanceConvention::SolidBoundary => 0,
            crate::WallClearanceConvention::ErodedAgentCenter => 1,
        },
        0,
    )
}
