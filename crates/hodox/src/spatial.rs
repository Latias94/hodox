//! Deterministic, flat AABB index used by immutable surface tiles.
//!
//! An [`Aabb`] intersection supplies candidates. Surface queries still check
//! exact geometry, masks and the active profile. Use [`Bvh::visit`] when a
//! caller needs to filter candidates without collecting a temporary list.

use alloc::vec::Vec;

/// An axis-aligned box in the tile's projected coordinate space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb<const N: usize> {
    /// Minimum coordinates.
    pub min: [f64; N],
    /// Maximum coordinates.
    pub max: [f64; N],
}

impl<const N: usize> Aabb<N> {
    /// Create an invalid empty box for incremental expansion.
    pub const fn empty() -> Self {
        Self {
            min: [f64::INFINITY; N],
            max: [f64::NEG_INFINITY; N],
        }
    }

    /// Expand this box to include another box.
    pub fn include(&mut self, other: Self) {
        for i in 0..N {
            self.min[i] = self.min[i].min(other.min[i]);
            self.max[i] = self.max[i].max(other.max[i]);
        }
    }

    // Allow for rounded interpolation at the box boundary. Bias the sum down
    // as well: the incumbent may use a power-of-two rescaled dot product.
    pub(crate) fn lower_sq(&self, point: [f64; N]) -> f64 {
        let mut sum = 0.;
        for (axis, p) in point.into_iter().enumerate() {
            let (lo, hi) = (self.min[axis], self.max[axis]);
            let gap = (lo - p).max(p - hi);
            if gap > 0. {
                let margin = lo.abs().max(hi.abs()) * (8. * f64::EPSILON);
                let d = (gap - margin).max(0.);
                sum += d * d;
            }
        }
        if sum < f64::MIN_POSITIVE {
            0.
        } else {
            sum * (1. - (N as f64 + 8.) * f64::EPSILON)
        }
    }

    /// Test overlap with an inclusive query box.
    pub fn overlaps(self, min: [f64; N], max: [f64; N]) -> bool {
        (0..N).all(|i| self.max[i] >= min[i] && self.min[i] <= max[i])
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Node<const N: usize> {
    bounds: Aabb<N>,
    kind: Branch,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Branch {
    Face(u32),
    Split(u32, u32),
}

/// Failure to construct a deterministic [`Bvh`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpatialIndexError {
    /// Coordinate dimension `N` must be positive.
    ZeroDimension,
    /// At least one input box had non-finite or inverted coordinates.
    InvalidBounds,
    /// Tree node count cannot be represented with `u32` indices.
    TooManyEntries,
}

/// Median-split tree with a single triangle per leaf.
#[derive(Debug, Clone, PartialEq)]
pub struct Bvh<const N: usize>(Vec<Node<N>>);

impl<const N: usize> Bvh<N> {
    /// Validate finite ordered bounds and build a deterministic flat BVH.
    pub fn try_build(boxes: &[Aabb<N>]) -> Result<Self, SpatialIndexError> {
        if N == 0 {
            return Err(SpatialIndexError::ZeroDimension);
        }
        if boxes.is_empty() {
            return Ok(Self(Vec::new()));
        }
        let max_entries = (u32::MAX as usize) / 2;
        if boxes.len() > max_entries {
            return Err(SpatialIndexError::TooManyEntries);
        }
        let mut clean = Vec::with_capacity(boxes.len());
        for b in boxes {
            let mut min = [0.0; N];
            let mut max = [0.0; N];
            for i in 0..N {
                if !b.min[i].is_finite() || !b.max[i].is_finite() || b.min[i] > b.max[i] {
                    return Err(SpatialIndexError::InvalidBounds);
                }
                min[i] = crate::math::canonicalize_f64(b.min[i]);
                max[i] = crate::math::canonicalize_f64(b.max[i]);
            }
            clean.push(Aabb { min, max });
        }
        Ok(Self::build(&clean))
    }

    /// Bounding box enclosing every indexed entry, or an empty box when empty.
    pub fn bounds(&self) -> Aabb<N> {
        self.0.last().map_or(Aabb::empty(), |node| node.bounds)
    }
    pub(crate) fn build(boxes: &[Aabb<N>]) -> Self {
        if boxes.is_empty() {
            return Self(Vec::new());
        }
        let mut order: Vec<_> = (0..boxes.len() as u32).collect();
        let mut tree = Self(Vec::with_capacity(boxes.len() * 2 - 1));
        tree.split(boxes, &mut order);
        tree
    }

    fn split(&mut self, boxes: &[Aabb<N>], order: &mut [u32]) -> u32 {
        let mut bounds = Aabb::empty();
        for &face in order.iter() {
            bounds.include(boxes[face as usize]);
        }
        let kind = if order.len() == 1 {
            Branch::Face(order[0])
        } else {
            let width = |i: usize| bounds.max[i] - bounds.min[i];
            let axis = (0..N)
                .max_by(|&a, &b| width(a).total_cmp(&width(b)))
                .unwrap();
            let center = |i: u32| {
                let b = boxes[i as usize];
                b.min[axis] * 0.5 + b.max[axis] * 0.5
            };
            let mid = order.len() / 2;
            order.select_nth_unstable_by(mid, |&a, &b| {
                center(a).total_cmp(&center(b)).then(a.cmp(&b))
            });
            let (left, right) = order.split_at_mut(mid);
            Branch::Split(self.split(boxes, left), self.split(boxes, right))
        };
        let index = self.0.len() as u32;
        self.0.push(Node { bounds, kind });
        index
    }

    /// Visit overlapping leaves near-first. Return the tightened squared distance
    /// from the visitor, or infinity for a rejected leaf. Equal bounds stay live.
    pub fn visit_nearest(
        &self,
        point: [f64; N],
        min: [f64; N],
        max: [f64; N],
        mut best_sq: f64,
        mut visit: impl FnMut(u32) -> f64,
    ) {
        let Some(root) = self.0.last() else {
            return;
        };
        if !root.bounds.overlaps(min, max) {
            return;
        }
        // Median splits limit the number of deferred siblings to 31.
        let mut stack = [(0u32, 0.); 32];
        stack[0] = ((self.0.len() - 1) as u32, root.bounds.lower_sq(point));
        let mut top = 1;
        while top > 0 {
            top -= 1;
            let (index, lb) = stack[top];
            if lb > best_sq {
                continue;
            }
            match self.0[index as usize].kind {
                Branch::Face(i) => best_sq = best_sq.min(visit(i)),
                Branch::Split(a, b) => {
                    let mark = top;
                    for child in [b, a] {
                        let bounds = self.0[child as usize].bounds;
                        if !bounds.overlaps(min, max) {
                            continue;
                        }
                        let d = bounds.lower_sq(point);
                        if d > best_sq {
                            continue;
                        }
                        stack[top] = (child, d);
                        top += 1;
                    }
                    if top == mark + 2 && stack[mark].1 < stack[mark + 1].1 {
                        stack.swap(mark, mark + 1);
                    }
                }
            }
        }
    }

    /// Visit overlapping faces in deterministic tree order.
    pub fn visit(&self, min: [f64; N], max: [f64; N], mut visitor: impl FnMut(u32)) {
        if self.0.is_empty() {
            return;
        }
        // Median splits and u32 face indices bound the stack to 33 entries.
        let mut stack = [0u32; 64];
        stack[0] = (self.0.len() - 1) as u32;
        let mut top = 1;
        while top > 0 {
            top -= 1;
            let node = self.0[stack[top] as usize];
            if !node.bounds.overlaps(min, max) {
                continue;
            }
            match node.kind {
                Branch::Face(face) => visitor(face),
                Branch::Split(left, right) => {
                    stack[top] = right;
                    stack[top + 1] = left;
                    top += 2;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearest_keeps_equal_bounds_and_skips_strictly_farther_leaves() {
        let tree = Bvh::try_build(&[-20., -1., 1., 12., 100.].map(|x| Aabb { min: [x], max: [x] }))
            .unwrap();
        let mut visited = Vec::new();
        tree.visit_nearest([0.], [-100.], [100.], f64::INFINITY, |i| {
            visited.push(i);
            1.
        });
        visited.sort_unstable();
        assert_eq!(visited, [1, 2]);
        visited.clear();
        tree.visit_nearest([0.], [1.], [12.], 1., |i| {
            visited.push(i);
            1.
        });
        assert_eq!(visited, [2]);
    }
}
