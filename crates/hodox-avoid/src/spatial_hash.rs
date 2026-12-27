use crate::{AvoidAgentInput, PassiveObstacle, WallSegment, overlaps};
use alloc::{vec, vec::Vec};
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
    reach: f64,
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

fn reach(a: &AvoidAgentInput, horizon: f64) -> f64 {
    let speed = f64::from(a.max_speed).max(DVec2::from(a.velocity).length());
    f64::from(a.radius) + horizon * speed
}

impl Grid {
    pub fn new(capacity: usize) -> Self {
        Self {
            heads: vec![END; capacity],
            entries: Vec::with_capacity(capacity),
        }
    }

    pub fn build(&mut self, agents: &[AvoidAgentInput], horizon: f64) {
        self.heads.fill(END);
        self.entries.clear();
        if agents.is_empty() {
            return;
        }
        let max_reach = agents.iter().map(|a| reach(a, horizon)).fold(0.0, f64::max);
        // Round twice the maximum swept radius up to a power of two. Scaling
        // binary32 positions by this width is exact in binary64, even at seams.
        let diameter = 2.0 * max_reach;
        let mask = (1_u64 << 52) - 1;
        let width = f64::from_bits((diameter.to_bits() + mask) & !mask);
        for (i, agent) in agents.iter().enumerate() {
            let key = [agent.position.x, agent.position.y].map(|x| cell(f64::from(x) / width));
            let slot = bucket(key, self.heads.len());
            self.entries.push(Entry {
                cell: key,
                next: self.heads[slot],
                reach: reach(agent, horizon),
            });
            self.heads[slot] = i;
        }
    }

    pub fn capacity(&self) -> usize {
        self.entries.capacity()
    }

    pub fn neighbors(&self, agents: &[AvoidAgentInput], i: usize, out: &mut Vec<usize>) {
        out.clear();
        self.visit_neighbors(agents, i, |j| out.push(j));
        out.sort_unstable_by_key(|&j| agents[j].id);
    }

    pub fn neighbor_count(&self, agents: &[AvoidAgentInput], i: usize) -> usize {
        let mut count = 0;
        self.visit_neighbors(agents, i, |_| count += 1);
        count
    }

    fn visit_neighbors<F: FnMut(usize)>(&self, agents: &[AvoidAgentInput], i: usize, mut visit: F) {
        let a = &agents[i];
        let [x, y] = self.entries[i].cell;
        for dx in -1..=1 {
            for dy in -1..=1 {
                let key = [x + dx, y + dy];
                let mut j = self.heads[bucket(key, self.heads.len())];
                while j != END {
                    let entry = &self.entries[j];
                    let b = &agents[j];
                    if i != j && entry.cell == key && overlaps(a.height_span, b.height_span) {
                        let d = DVec2::from(b.position) - DVec2::from(a.position);
                        let limit = self.entries[i].reach + entry.reach;
                        if d.dot(d) <= limit * limit {
                            visit(j);
                        }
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
    let (a, b) = if (float_key(w.ends[0].x), float_key(w.ends[0].y))
        <= (float_key(w.ends[1].x), float_key(w.ends[1].y))
    {
        (w.ends[0], w.ends[1])
    } else {
        (w.ends[1], w.ends[0])
    };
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
