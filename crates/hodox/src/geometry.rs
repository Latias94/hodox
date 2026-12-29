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

#[derive(Clone, Debug, PartialEq, Eq)]
struct ExactPoint {
    x: ExactRat,
    y: ExactRat,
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
    let mut clean = Vec::with_capacity(segments.len());
    let mut boxes = Vec::with_capacity(segments.len());
    let mut exact = Vec::with_capacity(segments.len());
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
        clean.push([a, b]);
        boxes.push(Aabb {
            min: [a[0].min(b[0]), a[1].min(b[1])],
            max: [a[0].max(b[0]), a[1].max(b[1])],
        });
        let ea = rat_point(a, limit)?;
        let eb = rat_point(b, limit)?;
        let dx = eb.x.sub(&ea.x, limit)?;
        let dy = eb.y.sub(&ea.y, limit)?;
        exact.push((ea, eb, dx, dy));
    }

    let bvh = Bvh::try_build(&boxes).map_err(|_| IntersectionError::InvalidSegment)?;
    let mut splits: Vec<Vec<(ExactRat, ExactPoint)>> = exact
        .iter()
        .map(|(a, b, _, _)| vec![(zero.clone(), a.clone()), (one.clone(), b.clone())])
        .collect();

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
                    splits[i].push((t, pt.clone()));
                    splits[j].push((u, pt));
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
                        splits[i].push((t, p.clone()));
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
                        splits[j].push((u, p.clone()));
                    }
                }
            }
        }
    }

    // Collect and sort all unique exact points deterministically.
    let mut all_points: Vec<ExactPoint> = splits
        .iter()
        .flat_map(|list| list.iter().map(|(_, p)| p.clone()))
        .collect();
    let mut cmp_err: Option<IntersectionError> = None;
    all_points.sort_by(|a, b| match cmp_point(a, b, limit) {
        Ok(ord) => ord,
        Err(e) => {
            cmp_err = Some(e);
            Ordering::Equal
        }
    });
    if let Some(err) = cmp_err {
        return Err(err);
    }
    all_points.dedup();
    if all_points.len() > limits.max_vertices {
        return Err(IntersectionError::BudgetExceeded);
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

    let lookup = |pt: &ExactPoint| -> Result<u32, IntersectionError> {
        let mut lo = 0usize;
        let mut hi = all_points.len();
        while lo < hi {
            let mid = lo + (hi - lo) / 2;
            match cmp_point(&all_points[mid], pt, limit)? {
                Ordering::Less => lo = mid + 1,
                Ordering::Greater => hi = mid,
                Ordering::Equal => return Ok(mid as u32),
            }
        }
        Err(IntersectionError::PrecisionLoss)
    };

    let mut out_segments = Vec::with_capacity(segments.len());
    let mut total_subdivisions = 0usize;
    let mut atomic_edges: BTreeSet<[u32; 2]> = BTreeSet::new();
    for (seg_idx, list) in splits.into_iter().enumerate() {
        let mut ordered = list;
        ordered.sort_by(|a, b| match a.0.compare(&b.0, limit) {
            Ok(ord) => ord,
            Err(e) => {
                cmp_err = Some(e.into());
                Ordering::Equal
            }
        });
        if let Some(err) = cmp_err {
            return Err(err);
        }
        let mut chain = Vec::with_capacity(ordered.len());
        for (_, pt) in ordered {
            let id = lookup(&pt)?;
            if chain.last().copied() != Some(id) {
                chain.push(id);
            }
        }
        if chain.len() < 2 {
            return Err(IntersectionError::PrecisionLoss);
        }
        total_subdivisions = total_subdivisions.saturating_add(chain.len() - 1);
        if total_subdivisions > limits.max_subdivisions {
            return Err(IntersectionError::BudgetExceeded);
        }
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
            let key = if edge[0] < edge[1] {
                [edge[0], edge[1]]
            } else {
                [edge[1], edge[0]]
            };
            atomic_edges.insert(key);
        }
        out_segments.push(chain);
    }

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
        segments: out_segments,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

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
