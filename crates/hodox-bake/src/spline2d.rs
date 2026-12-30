//! Convert sampled curves to simple rings or unions of convex stroke pieces.
use crate::{BakeError, Contour2d, WalkableDomain2d, arrangement::canonical_ring, zero};
use hodox_cook::{DVec2, hodox::geometry::IntersectionLimits, orient_2d};
use std::collections::BTreeSet;

type Point = [f64; 2];

fn samples(points: &[Point]) -> Result<Vec<Point>, BakeError> {
    if !points.iter().flatten().all(|v| v.is_finite()) {
        return Err(BakeError::InvalidSurface);
    }
    let mut result: Vec<_> = points.iter().map(|p| p.map(zero)).collect();
    result.dedup();
    Ok(result)
}

fn distance(p: Point, a: Point, b: Point) -> f64 {
    let [p, a, b] = [p, a, b].map(DVec2::from_array);
    let d = b - a;
    let v = p - a;
    let t = if a == b {
        0.
    } else {
        (v.dot(d) / d.dot(d)).clamp(0., 1.)
    };
    (v - d * t).length()
}

/// Validate and canonicalize a sampled closed curve, optionally simplifying
/// both arcs with Ramer–Douglas–Peucker in world units. Adjacent duplicates
/// and repeated closure are removed. If simplification would break simplicity
/// or collapse the ring, the original validated ring is retained.
///
/// ```
/// use hodox_bake::{contour_from_closed_polyline, WalkableDomain2d};
/// let ring = contour_from_closed_polyline(&[[0.,0.],[1.,0.01],[2.,0.],
///     [2.,2.],[0.,2.],[0.,0.]], 0.02).unwrap();
/// assert_eq!(WalkableDomain2d::new(ring).outer.len(), 4);
/// ```
pub fn contour_from_closed_polyline(
    points: &[Point],
    simplify_tolerance: f64,
) -> Result<Contour2d, BakeError> {
    if !simplify_tolerance.is_finite() || simplify_tolerance < 0. {
        return Err(BakeError::InvalidSettings);
    }
    let ring = canonical_ring(&samples(points)?)?;
    if simplify_tolerance == 0. {
        return Ok(ring);
    }
    // Anchor the two open chains at the canonical start and its farthest
    // sample. Use the first maximal deviation in canonical order for ties.
    let n = ring.len();
    let mut keep = vec![false; n];
    keep[0] = true;
    let mut stack = vec![(0, n)];
    while let Some((lo, hi)) = stack.pop() {
        let mut best = if hi - lo == n { 0. } else { simplify_tolerance };
        let mut split = None;
        for i in lo + 1..hi {
            let deviation = distance(ring[i], ring[lo], ring[hi % n]);
            if !deviation.is_finite() {
                return Err(BakeError::PrecisionLoss);
            }
            if deviation > best {
                best = deviation;
                split = Some(i);
            }
        }
        if let Some(mid) = split {
            keep[mid] = true;
            stack.extend([(lo, mid), (mid, hi)]);
        }
    }
    let simplified: Vec<_> = ring
        .iter()
        .zip(keep)
        .filter_map(|(&p, k)| k.then_some(p))
        .collect();
    match canonical_ring(&simplified) {
        Err(BakeError::InvalidConstraint | BakeError::InvalidSurface) => Ok(ring),
        result => result,
    }
}

fn convex(mut ring: Contour2d) -> Result<WalkableDomain2d, BakeError> {
    for p in &mut ring {
        *p = p.map(zero);
    }
    let n = ring.len();
    if !ring.iter().flatten().all(|v| v.is_finite())
        || (0..n).any(|i| {
            let turn = orient_2d([ring[i], ring[(i + 1) % n], ring[(i + 2) % n]]);
            !turn.is_finite() || turn <= 0.
        })
    {
        return Err(BakeError::PrecisionLoss);
    }
    Ok(WalkableDomain2d::new(ring))
}

/// Stroke an open, folded or closed path with one rectangle per nonzero
/// segment and a regular disk at each distinct sample. `cap_segments` is the
/// number of sides per disk (at least three). Repeat the first point to close
/// a loop. The arrangement unions these domains and preserves enclosed holes.
///
/// ```
/// use hodox_bake::{domains_from_stroked_polyline, RawSurface2d, bake_surface_2d};
/// let pieces = domains_from_stroked_polyline(&[[0.,0.],[3.,0.],[3.,2.]], 0.25, 12).unwrap();
/// let mesh = bake_surface_2d(&RawSurface2d::from_domains(pieces)).unwrap();
/// assert!(!mesh.triangles.is_empty());
/// ```
pub fn domains_from_stroked_polyline(
    points: &[Point],
    half_width: f64,
    cap_segments: usize,
) -> Result<Vec<WalkableDomain2d>, BakeError> {
    if !half_width.is_finite() || half_width <= 0. || cap_segments < 3 {
        return Err(BakeError::InvalidSettings);
    }
    let path = samples(points)?;
    if path.len() < 2 {
        return Err(BakeError::InvalidSurface);
    }
    let centers: BTreeSet<_> = path.iter().map(|p| p.map(f64::to_bits)).collect();
    let limit = IntersectionLimits::default().max_subdivisions;
    if centers
        .len()
        .saturating_mul(cap_segments)
        .saturating_add((path.len() - 1).saturating_mul(4))
        > limit
    {
        return Err(BakeError::BudgetExceeded);
    }
    let mut domains = Vec::new();
    for pair in path.windows(2) {
        let a = DVec2::from_array(pair[0]);
        let b = DVec2::from_array(pair[1]);
        let d = b - a;
        let offset = DVec2::new(-d.y, d.x) / d.length() * half_width;
        domains.push(convex(
            [a - offset, b - offset, b + offset, a + offset]
                .map(DVec2::to_array)
                .to_vec(),
        )?);
    }
    // Offset the polygon phase from the axes to avoid almost-tangent
    // intersections between sampled circle extrema and straight walls.
    let offsets: Vec<_> = (0..cap_segments)
        .map(|i| {
            let angle = core::f64::consts::TAU
                * ((i as f64 + core::f64::consts::FRAC_1_PI) / cap_segments as f64);
            let (s, c) = hodox_cook::hodox::verim::sin_cos(angle as f32);
            let direction = DVec2::new(f64::from(c), f64::from(s));
            direction / direction.length() * half_width
        })
        .collect();
    for bits in centers {
        let center = DVec2::from_array(bits.map(f64::from_bits));
        domains.push(convex(
            offsets.iter().map(|&v| (center + v).to_array()).collect(),
        )?);
    }
    Ok(domains)
}
