use crate::{AvoidAgentInput, AvoidNeighbor};
use alloc::vec::Vec;
use verim::DVec2;

// The stencil leaves i64::MIN unused, even for saturated positions.
const OUTLIER: [i64; 2] = [i64::MIN; 2];

#[derive(Debug, Default)]
pub(super) struct Grid {
    cells: Vec<[i64; 2]>,
    cell_offsets: Vec<usize>,
    agent_indices: Vec<usize>,
}

fn bucket([x, y]: [i64; 2], count: usize) -> usize {
    let hash = (x as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15)
        ^ (y as u64).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    // Map the full hash into [0, count) without integer division.
    ((u128::from(hash) * count as u128) >> 64) as usize
}

// Saturate distant cells, leaving room for the stencil and sentinel. Collapsing
// keys can only bring cells closer. The narrow phase still checks actual distance.
fn cell(x: f64) -> i64 {
    let integer = x as i64;
    let floor = integer.saturating_sub(i64::from(x < integer as f64));
    floor.clamp(i64::MIN + 2, i64::MAX - 1)
}

pub(super) fn effective_speed(a: &AvoidNeighbor) -> f64 {
    f64::from(a.max_speed).max(DVec2::from(a.velocity).length())
}

pub(super) fn reach(a: &AvoidNeighbor, horizon: f64, speed: f64) -> f64 {
    f64::from(a.radius) + horizon * speed
}

// Only split off a sparse tail if it more than doubles the grid scale. Use
// the as-yet empty CSR payload for selection, leaving ID order untouched.
fn compact_max(indices: &mut [usize], value: impl Fn(usize) -> f64) -> f64 {
    let tail = indices.len() / 32;
    let (min, max) = indices
        .iter()
        .map(|&i| value(i))
        .fold((f64::MAX, 0.0_f64), |(lo, hi), x| (lo.min(x), hi.max(x)));
    if tail == 0 || max <= 2.0 * min {
        return max;
    }
    let k = indices.len() - tail - 1;
    let (_, pivot, _) = indices.select_nth_unstable_by(k, |&i, &j| value(i).total_cmp(&value(j)));
    let cutoff = value(*pivot);
    if max > 2.0 * cutoff { cutoff } else { max }
}

impl Grid {
    pub fn reserve_for(&mut self, agents: usize) {
        crate::reserve(&mut self.cells, agents);
        if agents > 0 {
            crate::reserve(&mut self.cell_offsets, agents + 2);
        }
        crate::reserve(&mut self.agent_indices, agents);
    }

    pub fn capacity(&self) -> usize {
        self.cells
            .capacity()
            .min(self.cell_offsets.capacity().saturating_sub(2))
            .min(self.agent_indices.capacity())
    }

    pub fn build(&mut self, agents: &[AvoidAgentInput], order: &[usize], speeds: &[f64]) {
        let n = agents.len();
        self.cells.clear();
        self.cell_offsets.clear();
        self.agent_indices.clear();
        if n == 0 {
            return;
        }
        self.agent_indices.extend(0..n);
        // For two grid members even a one-way horizon is <= horizon. Any
        // exception to either bound goes into bucket n, tested against all.
        let horizon = compact_max(&mut self.agent_indices, |i| {
            f64::from(agents[i].agent.horizon)
        });
        let extent = |i: usize| reach(&agents[i].agent, horizon, speeds[i]);
        let max_reach = compact_max(&mut self.agent_indices, extent);
        // Distance subtraction can round down across zero, e.g. 1 - (-1e-17).
        // Pad before rounding up to a power of two so the 3x3 stencil still
        // includes such ties. Scaling binary32 positions then stays exact.
        let diameter = 2.0 * max_reach * (1.0 + 8.0 * f64::EPSILON);
        let mask = (1_u64 << 52) - 1;
        let width = f64::from_bits((diameter.to_bits() + mask) & !mask);
        self.cell_offsets.resize(n + 2, 0);
        let slot = |key| if key == OUTLIER { n } else { bucket(key, n) };
        for (i, input) in agents.iter().enumerate() {
            let a = &input.agent;
            let key = if f64::from(a.horizon) > horizon || extent(i) > max_reach {
                OUTLIER
            } else {
                [a.position.x, a.position.y].map(|x| cell(f64::from(x) / width))
            };
            self.cells.push(key);
            self.cell_offsets[slot(key)] += 1;
        }
        // Counts -> exclusive ends -> starts. Reverse scatter keeps every
        // slice in ascending ID order without a separate cursor array.
        let mut end = 0;
        for offset in &mut self.cell_offsets {
            end += *offset;
            *offset = end;
        }
        for &i in order.iter().rev() {
            let cursor = &mut self.cell_offsets[slot(self.cells[i])];
            *cursor -= 1;
            self.agent_indices[*cursor] = i;
        }
    }

    pub fn candidates(&self, i: usize, order: &[usize], mut visit: impl FnMut(usize)) {
        let [x, y] = self.cells[i];
        if self.cells[i] == OUTLIER {
            for &j in order {
                if i != j {
                    visit(j);
                }
            }
            return;
        }
        let n = self.cells.len();
        for dx in -1..=1 {
            for dy in -1..=1 {
                let key = [x + dx, y + dy];
                let slot = bucket(key, n);
                let range = self.cell_offsets[slot]..self.cell_offsets[slot + 1];
                for &j in &self.agent_indices[range] {
                    if i != j && self.cells[j] == key {
                        visit(j);
                    }
                }
            }
        }
        for &j in &self.agent_indices[self.cell_offsets[n]..] {
            visit(j);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::AvoidAgentId;
    use verim::Vec2;

    #[test]
    fn saturated_stencil_excludes_outlier() {
        let low = cell(-f64::MAX);
        for dx in -1..=1 {
            for dy in -1..=1 {
                assert_ne!([low + dx, low + dy], OUTLIER);
            }
        }
    }

    #[test]
    fn sparse_outliers_are_visible_in_both_directions_without_inflating_the_grid() {
        const N: usize = 200;
        let agents: [_; N] = core::array::from_fn(|i| {
            let horizon = if i == 9 { 65536.0 } else { 1.0 };
            let velocity = if i == 15 {
                -Vec2::X * 8192.0
            } else {
                Vec2::ZERO
            };
            AvoidAgentInput::new(
                AvoidAgentId((N - i) as u64),
                Vec2::X * (16 * i) as f32,
                0.25,
                1.0,
                horizon,
            )
            .velocity(velocity)
        });
        let order: Vec<_> = (0..N).rev().collect();
        let speeds = agents.map(|a| effective_speed(&a.agent));
        let mut grid = Grid::default();
        grid.reserve_for(N);
        grid.build(&agents, &order, &speeds);
        for range in grid.cell_offsets.windows(2) {
            assert!(
                grid.agent_indices[range[0]..range[1]].is_sorted_by_key(|&j| agents[j].agent.id)
            );
        }
        for i in 0..N {
            let mut candidates = Vec::new();
            grid.candidates(i, &order, |j| candidates.push(j));
            if i == 9 || i == 15 {
                assert!(
                    candidates
                        .into_iter()
                        .eq(order.iter().copied().filter(|&j| j != i))
                );
            } else {
                assert_eq!(candidates, [15, 9]);
            }
        }
    }
}
