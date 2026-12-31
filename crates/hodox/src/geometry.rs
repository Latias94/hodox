//! Exact planar segment splitting with verified binary64 embedding.
//!
//! Computes proper crossings, endpoint-on-interior touches, and collinear
//! overlaps in exact rational arithmetic before rounding each deduplicated
//! intersection vertex once and verifying that no distinct exact vertices
//! collapse or introduce spurious crossings in `f64`.

use crate::{
    carve::{CarveError, rational::ExactRat},
    math::{canonicalize_f64, orient},
    spatial::{Aabb, Bvh},
};
use alloc::{
    collections::{BTreeMap, BTreeSet},
    vec,
    vec::Vec,
};
use core::cmp::Ordering;
use verim::DVec2;

/// Deterministic resource limits for [`split_segments_2d`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IntersectionLimits {
    /// Maximum 64-bit limbs in any intermediate exact integer.
    pub max_limbs: usize,
    /// Maximum unique output vertices.
    pub max_vertices: usize,
    /// Maximum total sub-segment chains across all input segments.
    pub max_subdivisions: usize,
}

impl Default for IntersectionLimits {
    fn default() -> Self {
        Self {
            max_limbs: 64,
            max_vertices: 1 << 18,
            max_subdivisions: 1 << 19,
        }
    }
}

/// Failure during exact planar segment splitting or binary64 verification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntersectionError {
    /// An input segment has non-finite coordinates or zero length.
    InvalidSegment,
    /// Exact integer limbs or output counts exceeded [`IntersectionLimits`].
    BudgetExceeded,
    /// Distinct exact intersections collapsed or inverted topology in `f64`.
    PrecisionLoss,
}

impl From<CarveError> for IntersectionError {
    fn from(value: CarveError) -> Self {
        match value {
            CarveError::BudgetExceeded => Self::BudgetExceeded,
            CarveError::PrecisionLoss => Self::PrecisionLoss,
            CarveError::InvalidPolygon | CarveError::InvalidObstacle | CarveError::InvalidSeam => {
                Self::InvalidSegment
            }
        }
    }
}

/// Canonical vertex table and ordered vertex chains for every input segment.
#[derive(Debug, Clone, PartialEq)]
pub struct SegmentArrangement {
    /// Deduplicated binary64 coordinates sorted by exact rational `(x, y)`.
    pub vertices: Vec<[f64; 2]>,
    /// For each input segment `i`, the ordered vertex indices from start to end (`len >= 2`).
    pub segments: Vec<Vec<u32>>,
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct ExactPoint {
    x: ExactRat,
    y: ExactRat,
}

// In-place max-heap. An exact comparison can exhaust its limb budget at
// any step, so never substitute a tie and continue with an invalid order.
pub(crate) fn try_sort_by<T, E>(
    slice: &mut [T],
    mut cmp: impl FnMut(&T, &T) -> Result<Ordering, E>,
) -> Result<(), E> {
    let mut sift = |heap: &mut [T], mut root: usize| {
        while root < heap.len() / 2 {
            let mut child = 2 * root + 1;
            if child + 1 < heap.len() && cmp(&heap[child], &heap[child + 1])?.is_lt() {
                child += 1;
            }
            if !cmp(&heap[root], &heap[child])?.is_lt() {
                break;
            }
            heap.swap(root, child);
            root = child;
        }
        Ok(())
    };
    for root in (0..slice.len() / 2).rev() {
        sift(slice, root)?;
    }
    for end in (1..slice.len()).rev() {
        slice.swap(0, end);
        sift(&mut slice[..end], 0)?;
    }
    Ok(())
}

fn cmp_point(a: &ExactPoint, b: &ExactPoint, limit: usize) -> Result<Ordering, IntersectionError> {
    let ox = a.x.compare(&b.x, limit)?;
    if ox.is_eq() {
        Ok(a.y.compare(&b.y, limit)?)
    } else {
        Ok(ox)
    }
}

fn rat_point(p: [f64; 2], limit: usize) -> Result<ExactPoint, IntersectionError> {
    Ok(ExactPoint {
        x: ExactRat::from_f64(p[0], limit)?,
        y: ExactRat::from_f64(p[1], limit)?,
    })
}

fn cross(
    ax: &ExactRat,
    ay: &ExactRat,
    bx: &ExactRat,
    by: &ExactRat,
    limit: usize,
) -> Result<ExactRat, IntersectionError> {
    let lhs = ax.mul(by, limit)?;
    let rhs = ay.mul(bx, limit)?;
    Ok(lhs.sub(&rhs, limit)?)
}

fn zero_one(limit: usize) -> Result<(ExactRat, ExactRat), IntersectionError> {
    Ok((ExactRat::word(0, limit)?, ExactRat::word(1, limit)?))
}

fn in_unit(
    t: &ExactRat,
    zero: &ExactRat,
    one: &ExactRat,
    limit: usize,
) -> Result<bool, IntersectionError> {
    Ok(t.compare(zero, limit)?.is_ge() && t.compare(one, limit)?.is_le())
}

fn eval_point(
    a: &ExactPoint,
    dx: &ExactRat,
    dy: &ExactRat,
    t: &ExactRat,
    limit: usize,
) -> Result<ExactPoint, IntersectionError> {
    Ok(ExactPoint {
        x: a.x.add(&dx.mul(t, limit)?, limit)?,
        y: a.y.add(&dy.mul(t, limit)?, limit)?,
    })
}

fn f64_key(p: [f64; 2]) -> [u64; 2] {
    [
        canonicalize_f64(p[0]).to_bits(),
        canonicalize_f64(p[1]).to_bits(),
    ]
}

fn on_box(a: [f64; 2], b: [f64; 2], p: [f64; 2]) -> bool {
    (0..2).all(|k| p[k] >= a[k].min(b[k]) && p[k] <= a[k].max(b[k]))
}

fn segments_improperly_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let shared = a == c || a == d || b == c || b == d;
    let [pa, pb, pc, pd] = [a, b, c, d].map(DVec2::from_array);
    let o1 = orient(pa, pb, pc);
    let o2 = orient(pa, pb, pd);
    let o3 = orient(pc, pd, pa);
    let o4 = orient(pc, pd, pb);
    if shared {
        // Two edges sharing an endpoint are valid unless collinear and overlapping.
        if o1 == 0.0 && o2 == 0.0 {
            let other_c = if c == a || c == b { d } else { c };
            let other_a = if a == c || a == d { b } else { a };
            return (other_c != a && other_c != b && on_box(a, b, other_c))
                || (other_a != c && other_a != d && on_box(c, d, other_a));
        }
        return false;
    }
    if (o1 > 0.0 && o2 < 0.0 || o1 < 0.0 && o2 > 0.0)
        && (o3 > 0.0 && o4 < 0.0 || o3 < 0.0 && o4 > 0.0)
    {
        return true;
    }
    (o1 == 0.0 && on_box(a, b, c))
        || (o2 == 0.0 && on_box(a, b, d))
        || (o3 == 0.0 && on_box(c, d, a))
        || (o4 == 0.0 && on_box(c, d, b))
}

// ExactRat's structural order is sufficient for interning reduced rationals.
// Only the final vertex numbering needs numerical order.
struct Splits {
    limits: IntersectionLimits,
    points: BTreeMap<ExactPoint, usize>,
    chains: Vec<BTreeSet<usize>>,
    copies: Vec<usize>,
    remaining: usize,
}
impl Splits {
    fn intern(&mut self, point: &ExactPoint) -> Result<usize, IntersectionError> {
        if let Some(&id) = self.points.get(point) {
            return Ok(id);
        }
        let id = self.points.len();
        if id >= self.limits.max_vertices || u32::try_from(id).is_err() {
            return Err(IntersectionError::BudgetExceeded);
        }
        self.points.insert(point.clone(), id);
        Ok(id)
    }
    fn split(&mut self, segment: usize, point: &ExactPoint) -> Result<(), IntersectionError> {
        // On a nondegenerate segment the point uniquely identifies t.
        if self
            .points
            .get(point)
            .is_some_and(|id| self.chains[segment].contains(id))
        {
            return Ok(());
        }
        self.remaining = self
            .remaining
            .checked_sub(self.copies[segment])
            .ok_or(IntersectionError::BudgetExceeded)?;
        let id = self.intern(point)?;
        self.chains[segment].insert(id);
        Ok(())
    }
}

// Check each vertex fan over real outgoing atomic edges only. Straight 180°
// continuations through non-dyadic rational intersections (such as 4/3) may
// bend by <= 0.5 ULP after once-rounding, so opposite continuation rays are not
// forced to stay strictly collinear; instead we verify:
// 1. No two distinct real outgoing edges collapse onto the same rounded ray.
// 2. The rounded CCW cyclic order around the vertex equals the exact cyclic order.
// 3. Every adjacent non-collinear pair in the cycle preserves its exact turn sign.
struct Ray {
    x: ExactRat,
    y: ExactRat,
    exact_lower: bool,
    rounded_lower: bool,
    point: DVec2,
}
impl Ray {
    fn rounded_order(&self, other: &Self, origin: DVec2) -> Ordering {
        self.rounded_lower.cmp(&other.rounded_lower).then_with(|| {
            let turn = crate::math::orient_sign(origin, self.point, other.point);
            0.cmp(&turn)
        })
    }
    fn exact_order(&self, other: &Self, limit: usize) -> Result<Ordering, IntersectionError> {
        if self.exact_lower != other.exact_lower {
            return Ok(self.exact_lower.cmp(&other.exact_lower));
        }
        let turn = cross(&self.x, &self.y, &other.x, &other.y, limit)?.sign();
        Ok(0.cmp(&turn))
    }
}

fn verify_fans(
    points: &[ExactPoint],
    vertices: &[[f64; 2]],
    edges: &BTreeSet<[u32; 2]>,
    limit: usize,
) -> Result<(), IntersectionError> {
    let mut fans = vec![Vec::new(); points.len()];
    for &[a, b] in edges {
        fans[a as usize].push(b as usize);
        fans[b as usize].push(a as usize);
    }
    for (i, neighbors) in fans.iter().enumerate().filter(|(_, v)| v.len() >= 2) {
        let o = &points[i];
        let origin = DVec2::from_array(vertices[i]);
        let mut rays = Vec::with_capacity(neighbors.len());
        for &j in neighbors {
            let x = points[j].x.sub(&o.x, limit)?;
            let y = points[j].y.sub(&o.y, limit)?;
            let exact_lower = y.sign() < 0 || (y.sign() == 0 && x.sign() < 0);
            let point = DVec2::from_array(vertices[j]);
            if point == origin {
                return Err(IntersectionError::PrecisionLoss);
            }
            let rounded_lower = point.y < origin.y || (point.y == origin.y && point.x < origin.x);
            rays.push(Ray {
                x,
                y,
                exact_lower,
                rounded_lower,
                point,
            });
        }
        rays.sort_unstable_by(|a, b| a.rounded_order(b, origin));
        let mut wraps = 0;
        for (a, b) in rays.iter().zip(rays.iter().cycle().skip(1)) {
            if a.rounded_order(b, origin).is_eq() {
                return Err(IntersectionError::PrecisionLoss);
            }
            let exact_turn = cross(&a.x, &a.y, &b.x, &b.y, limit)?.sign();
            if exact_turn != 0 && crate::math::orient_sign(origin, a.point, b.point) != exact_turn {
                return Err(IntersectionError::PrecisionLoss);
            }
            let order = a.exact_order(b, limit)?;
            if order.is_eq() {
                return Err(IntersectionError::PrecisionLoss);
            }
            wraps += usize::from(order.is_gt());
        }
        if wraps != 1 {
            return Err(IntersectionError::PrecisionLoss);
        }
    }
    Ok(())
}

/// Split finite 2D segments at all exact intersections, touches and collinear overlaps.
pub fn split_segments_2d(
    segments: &[[[f64; 2]; 2]],
    limits: IntersectionLimits,
) -> Result<SegmentArrangement, IntersectionError> {
    if limits.max_limbs == 0 {
        return Err(IntersectionError::BudgetExceeded);
    }
    if segments.is_empty() {
        return Ok(SegmentArrangement {
            vertices: Vec::new(),
            segments: Vec::new(),
        });
    }
    let limit = limits.max_limbs;
    let (zero, one) = zero_one(limit)?;
    let mut splits = Splits {
        limits,
        points: BTreeMap::new(),
        chains: Vec::new(),
        copies: Vec::new(),
        remaining: limits
            .max_subdivisions
            .checked_sub(segments.len())
            .ok_or(IntersectionError::BudgetExceeded)?,
    };
    let mut unique = BTreeMap::new();
    let mut inputs = Vec::with_capacity(segments.len());
    let mut clean = Vec::new();
    let mut boxes = Vec::new();
    let mut exact = Vec::new();
    for &seg in segments {
        let a = [canonicalize_f64(seg[0][0]), canonicalize_f64(seg[0][1])];
        let b = [canonicalize_f64(seg[1][0]), canonicalize_f64(seg[1][1])];
        if !a[0].is_finite()
            || !a[1].is_finite()
            || !b[0].is_finite()
            || !b[1].is_finite()
            || a == b
        {
            return Err(IntersectionError::InvalidSegment);
        }
        let reverse = b < a;
        let [a, b] = if reverse { [b, a] } else { [a, b] };
        let id = *unique
            .entry([f64_key(a), f64_key(b)])
            .or_insert(clean.len());
        inputs.push((id, reverse));
        if id < clean.len() {
            splits.copies[id] += 1;
            continue;
        }
        let ea = rat_point(a, limit)?;
        let eb = rat_point(b, limit)?;
        let ends = [splits.intern(&ea)?, splits.intern(&eb)?];
        splits.chains.push(BTreeSet::from(ends));
        splits.copies.push(1);
        clean.push([a, b]);
        boxes.push(Aabb {
            min: [a[0].min(b[0]), a[1].min(b[1])],
            max: [a[0].max(b[0]), a[1].max(b[1])],
        });
        let dx = eb.x.sub(&ea.x, limit)?;
        let dy = eb.y.sub(&ea.y, limit)?;
        exact.push((ea, eb, dx, dy));
    }

    let bvh = Bvh::try_build(&boxes).map_err(|_| IntersectionError::InvalidSegment)?;
    let mut pairs = Vec::new();
    for (i, b) in boxes.iter().enumerate() {
        pairs.clear();
        bvh.visit(b.min, b.max, |j| {
            let j = j as usize;
            if j > i {
                pairs.push(j);
            }
        });
        pairs.sort_unstable();
        for &j in &pairs {
            let [a, b] = clean[i].map(DVec2::from_array);
            let [c, d] = clean[j].map(DVec2::from_array);
            let same_side = |u: f64, v: f64| u > 0. && v > 0. || u < 0. && v < 0.;
            if same_side(orient(a, b, c), orient(a, b, d))
                || same_side(orient(c, d, a), orient(c, d, b))
            {
                continue;
            }
            let (a1, b1, d1x, d1y) = &exact[i];
            let (a2, b2, d2x, d2y) = &exact[j];
            let denom = cross(d1x, d1y, d2x, d2y, limit)?;
            let qx = a2.x.sub(&a1.x, limit)?;
            let qy = a2.y.sub(&a1.y, limit)?;
            if denom.sign() != 0 {
                let t = cross(&qx, &qy, d2x, d2y, limit)?.div(&denom, limit)?;
                let u = cross(&qx, &qy, d1x, d1y, limit)?.div(&denom, limit)?;
                if in_unit(&t, &zero, &one, limit)? && in_unit(&u, &zero, &one, limit)? {
                    let pt = eval_point(a1, d1x, d1y, &t, limit)?;
                    splits.split(i, &pt)?;
                    splits.split(j, &pt)?;
                }
            } else if cross(&qx, &qy, d1x, d1y, limit)?.sign() == 0 {
                // Collinear: project endpoints of j onto i and vice versa.
                let use_x_i = d1x.sign() != 0;
                for p in [a2, b2] {
                    let t = if use_x_i {
                        p.x.sub(&a1.x, limit)?.div(d1x, limit)?
                    } else {
                        p.y.sub(&a1.y, limit)?.div(d1y, limit)?
                    };
                    if in_unit(&t, &zero, &one, limit)? {
                        splits.split(i, p)?;
                    }
                }
                let use_x_j = d2x.sign() != 0;
                for p in [a1, b1] {
                    let u = if use_x_j {
                        p.x.sub(&a2.x, limit)?.div(d2x, limit)?
                    } else {
                        p.y.sub(&a2.y, limit)?.div(d2y, limit)?
                    };
                    if in_unit(&u, &zero, &one, limit)? {
                        splits.split(j, p)?;
                    }
                }
            }
        }
    }

    let mut indexed: Vec<_> = splits.points.into_iter().collect();
    try_sort_by(&mut indexed, |(a, _), (b, _)| cmp_point(a, b, limit))?;
    let mut ids = vec![0; indexed.len()];
    let mut all_points = Vec::with_capacity(indexed.len());
    for (point, old) in indexed {
        ids[old] = all_points.len() as u32;
        all_points.push(point);
    }

    // Round each exact point once to binary64 and verify no two distinct exact points collapse.
    let mut vertices = Vec::with_capacity(all_points.len());
    let mut seen_f64 = BTreeMap::new();
    for (idx, pt) in all_points.iter().enumerate() {
        let rx = canonicalize_f64(pt.x.round(limit)?.nearest);
        let ry = canonicalize_f64(pt.y.round(limit)?.nearest);
        if !rx.is_finite() || !ry.is_finite() {
            return Err(IntersectionError::PrecisionLoss);
        }
        let coords = [rx, ry];
        if seen_f64.insert(f64_key(coords), idx as u32).is_some() {
            return Err(IntersectionError::PrecisionLoss);
        }
        vertices.push(coords);
    }

    let mut chains = Vec::with_capacity(clean.len());
    let mut atomic_edges = BTreeSet::new();
    for (seg_idx, list) in splits.chains.into_iter().enumerate() {
        // Canonical segments increase in exact lexicographic vertex order.
        let mut chain: Vec<_> = list.into_iter().map(|id| ids[id]).collect();
        chain.sort_unstable();
        // Verify monotonic ordering along parent segment's dominant axis in f64.
        let [sa, sb] = clean[seg_idx];
        let axis = usize::from((sb[1] - sa[1]).abs() > (sb[0] - sa[0]).abs());
        let dir = sb[axis] - sa[axis];
        for edge in chain.windows(2) {
            let p0 = vertices[edge[0] as usize];
            let p1 = vertices[edge[1] as usize];
            let step = p1[axis] - p0[axis];
            if (dir > 0.0 && step <= 0.0) || (dir < 0.0 && step >= 0.0) {
                return Err(IntersectionError::PrecisionLoss);
            }
            atomic_edges.insert([edge[0], edge[1]]);
        }
        chains.push(chain);
    }
    verify_fans(&all_points, &vertices, &atomic_edges, limit)?;

    // Verify no rounding-induced crossings between distinct atomic edges.
    let edge_list: Vec<[u32; 2]> = atomic_edges.into_iter().collect();
    let edge_boxes: Vec<Aabb<2>> = edge_list
        .iter()
        .map(|&[u, v]| {
            let a = vertices[u as usize];
            let b = vertices[v as usize];
            Aabb {
                min: [a[0].min(b[0]), a[1].min(b[1])],
                max: [a[0].max(b[0]), a[1].max(b[1])],
            }
        })
        .collect();
    let edge_bvh = Bvh::try_build(&edge_boxes).map_err(|_| IntersectionError::PrecisionLoss)?;
    let mut bad_crossing = false;
    for (i, eb) in edge_boxes.iter().enumerate() {
        let [u, v] = edge_list[i];
        let a = vertices[u as usize];
        let b = vertices[v as usize];
        edge_bvh.visit(eb.min, eb.max, |j| {
            let j = j as usize;
            if j <= i || bad_crossing {
                return;
            }
            let [w, z] = edge_list[j];
            if segments_improperly_intersect(a, b, vertices[w as usize], vertices[z as usize]) {
                bad_crossing = true;
            }
        });
        if bad_crossing {
            return Err(IntersectionError::PrecisionLoss);
        }
    }

    Ok(SegmentArrangement {
        vertices,
        segments: inputs
            .into_iter()
            .map(|(i, reverse)| {
                let mut chain = chains[i].clone();
                if reverse {
                    chain.reverse();
                }
                chain
            })
            .collect(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fallible_sort_stops_on_the_first_failure() {
        let mut calls = 0;
        let mut values = [3, 0, 1, 1, 2];
        let result = try_sort_by(&mut values, |a, b| {
            calls += 1;
            if calls == 2 { Err(()) } else { Ok(a.cmp(b)) }
        });
        assert_eq!(result, Err(()));
        assert_eq!(calls, 2);
        try_sort_by(&mut values, |a, b| Ok::<_, ()>(a.cmp(b))).unwrap();
        assert_eq!(values, [0, 1, 1, 2, 3]);
    }

    #[test]
    fn rounded_intersection_must_preserve_cyclic_order() {
        let o = (1u64 << 52) as f64 + 32.;
        let p = |x, y| [o + x, o + y];
        let input = [[p(1., 0.), p(-2., 2.)], [p(3., -1.), p(-10., 6.)]];
        assert_eq!(
            split_segments_2d(&input, IntersectionLimits::default()),
            Err(IntersectionError::PrecisionLoss)
        );
    }

    #[test]
    fn duplicate_segments_share_exact_work_and_keep_input_direction() {
        let mut input = vec![[[0., 0.], [3., 0.]]; 2000];
        input[1].reverse();
        let mut limits = IntersectionLimits {
            max_vertices: 2,
            max_subdivisions: 2000,
            ..Default::default()
        };
        let out = split_segments_2d(&input, limits).unwrap();
        assert_eq!(out.segments.len(), 2000);
        assert_eq!(out.segments[0], [0, 1]);
        assert_eq!(out.segments[1], [1, 0]);
        input.push([[1., 0.], [2., 0.]]);
        limits.max_vertices = 4;
        limits.max_subdivisions = 6000;
        assert_eq!(
            split_segments_2d(&input, limits),
            Err(IntersectionError::BudgetExceeded)
        );
        limits.max_subdivisions = 6001;
        limits.max_vertices = 3;
        assert_eq!(
            split_segments_2d(&input, limits),
            Err(IntersectionError::BudgetExceeded)
        );
        limits.max_vertices = 4;
        assert_eq!(
            split_segments_2d(&input, limits).unwrap().segments[1],
            [3, 2, 1, 0]
        );
    }

    #[test]
    fn splits_proper_crossing_t_junction_and_collinear_overlap() {
        let segs = [
            [[0.0, 0.0], [2.0, 2.0]],
            [[0.0, 2.0], [2.0, 0.0]],
            [[1.0, 0.0], [1.0, 1.0]],
            [[0.0, 0.0], [3.0, 0.0]],
            [[1.0, 0.0], [4.0, 0.0]],
        ];
        let arr = split_segments_2d(&segs, IntersectionLimits::default()).unwrap();
        assert!(arr.vertices.contains(&[1.0, 1.0]));
        assert_eq!(arr.segments[0].len(), 3);
        assert_eq!(arr.segments[1].len(), 3);
        assert_eq!(arr.segments[2].len(), 2);
        // [0,0]->[3,0] hits (0,0), (1,0), (2,0), (3,0).
        assert_eq!(arr.segments[3].len(), 4);
        assert_eq!(arr.segments[4].len(), 4);
        assert_eq!(arr.segments[0][1], arr.segments[1][1]);
        assert_eq!(arr.segments[0][1], arr.segments[2][1]);
    }

    #[test]
    fn non_dyadic_rational_crossings_and_concurrent_lines_succeed() {
        // Three dyadic-endpoint segments meeting concurrently at exact (4/3, 4/3):
        // y = x, y = 4 - 2x, and y = 4x - 4.
        let input = [
            [[0.0, 0.0], [3.0, 3.0]],
            [[0.0, 4.0], [2.0, 0.0]],
            [[1.0, 0.0], [1.5, 2.0]],
        ];
        let arr = split_segments_2d(&input, IntersectionLimits::default()).unwrap();
        assert_eq!(arr.segments[0].len(), 3);
        assert_eq!(arr.segments[1].len(), 3);
        assert_eq!(arr.segments[2].len(), 3);
        assert_eq!(arr.segments[0][1], arr.segments[1][1]);
        assert_eq!(arr.segments[0][1], arr.segments[2][1]);
    }

    #[test]
    fn detects_precision_loss_when_distinct_intersections_collapse_in_f64() {
        // Line 0 passes through (1,1); Line 1 is x=1; Line 2 crosses x=1 at y = 1 + eps/3
        // which is distinct in Q but rounds to (1.0, 1.0) in f64.
        let collapse = [
            [[0.0, 0.0], [2.0, 2.0]],
            [[1.0, 0.0], [1.0, 2.0]],
            [[0.0, 1.0], [3.0, 1.0 + f64::EPSILON]],
        ];
        assert_eq!(
            split_segments_2d(&collapse, IntersectionLimits::default()),
            Err(IntersectionError::PrecisionLoss)
        );
    }
}
