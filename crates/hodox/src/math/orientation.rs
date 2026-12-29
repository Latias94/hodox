//! Filtered orientation for finite binary64 coordinates. The sign determines
//! incidence. Ratios and interval decisions use separate predicates.
use verim::{DVec2, DVec3};

/// Exact orientation sign of three finite binary64 points.
pub fn orient_sign(a: DVec2, b: DVec2, c: DVec2) -> i8 {
    let d = orient(a, b, c);
    i8::from(d > 0.) - i8::from(d < 0.)
}

/// Signed double area with exact sign for finite coordinates. Nonzero
/// magnitudes below binary64 range saturate at the smallest subnormal.
pub fn orient_2d(points: [[f64; 2]; 3]) -> f64 {
    let [a, b, c] = points.map(DVec2::from_array);
    orient(a, b, c)
}

fn estimate([a, b, c]: [DVec2; 3]) -> (f64, f64) {
    let u = b - a;
    let v = c - a;
    let left = u.x * v.y;
    let right = u.y * v.x;
    let det = left - right;
    // Bound rounding in two differences, a product and the final subtraction.
    let error = (left.abs() + right.abs()) * (4. * f64::EPSILON);
    (det, error)
}

pub(crate) fn orient(a: DVec2, b: DVec2, c: DVec2) -> f64 {
    let (det, error) = estimate([a, b, c]);
    if det.abs() > error && det.abs() >= f64::MIN_POSITIVE {
        return det;
    }
    if a == c || b == c || a == b {
        return 0.;
    }
    let (leading, exponent) = exact([a, b, c]);
    if leading == 0. {
        return 0.;
    }
    // Preserve incidence even below the smallest binary64 magnitude.
    scaled(leading.abs(), exponent)
        .max(f64::from_bits(1))
        .copysign(leading)
}

// Every finite coordinate is a signed integer times 2^(shift - 1074).
fn parts(v: f64) -> (u128, usize) {
    let bits = v.abs().to_bits();
    let exp = (bits >> 52) as usize;
    let mantissa = (bits & ((1 << 52) - 1)) | (u64::from(exp != 0) << 52);
    (mantissa.into(), exp.saturating_sub(1))
}

// Six 106-bit products span at most 4199 bits including carries. Signed
// accumulators let us align the terms first and propagate carries once.
#[cold]
fn exact([a, b, c]: [DVec2; 3]) -> (f64, i32) {
    let mut words = [0i128; 66];
    for (x, y) in [
        (a.x, b.y),
        (b.x, c.y),
        (c.x, a.y),
        (-a.y, b.x),
        (-b.y, c.x),
        (-c.y, a.x),
    ] {
        let (mx, sx) = parts(x);
        let (my, sy) = parts(y);
        let product = mx * my;
        let shift = (sx + sy) % 64;
        let index = (sx + sy) / 64;
        let sign = if x.is_sign_negative() == y.is_sign_negative() {
            1
        } else {
            -1
        };
        let low = product << shift;
        let high = if shift == 0 {
            0
        } else {
            product >> (128 - shift)
        };
        for (i, part) in [low as u64, (low >> 64) as u64, high as u64]
            .into_iter()
            .enumerate()
        {
            words[index + i] += sign * i128::from(part);
        }
    }
    for i in 0..65 {
        words[i + 1] += words[i] >> 64;
        words[i] &= u64::MAX as i128;
    }
    let negative = words[65] < 0;
    if negative {
        let mut carry = 0;
        for w in &mut words {
            let v = carry - *w;
            *w = v & u64::MAX as i128;
            carry = v >> 64;
        }
    }
    let Some(i) = words.iter().rposition(|&w| w != 0) else {
        return (0., 0);
    };
    let leading = words[i] as f64
        + if i > 0 {
            words[i - 1] as f64 / 18446744073709551616.
        } else {
            0.
        };
    (
        if negative { -leading } else { leading },
        64 * i as i32 - 2148,
    )
}

fn power(e: i32) -> f64 {
    f64::from_bits(((e + 1023) as u64) << 52)
}

// Split a power outside the normal exponent range. The significand may
// compensate for it, so a large exponent by itself does not imply overflow.
pub(crate) fn scaled(mut value: f64, mut exp: i32) -> f64 {
    while exp > 1023 {
        value *= power(1023);
        exp -= 1023;
    }
    while exp < -1022 {
        value *= power(-1022);
        exp += 1022;
    }
    value * power(exp)
}

// Apply the same power of two to both differences, scaling before
// subtraction so that orient can still recover low bits at large offsets.
/// Cofactors of a triangle normal with a common power-of-two scale.
pub fn normal_cofactors(points: [DVec3; 3]) -> DVec3 {
    let [a, b, c] = points;
    let d = (b - a).abs().max((c - a).abs());
    let span = d.x.max(d.y).max(d.z);
    let exponent = ((span.to_bits() >> 52) as i32 - 1023).clamp(-1023, 1022);
    let factor = power(-exponent);
    let normalized = points.map(|p| p * factor);
    let minors = |p: [DVec3; 3]| {
        [(1, 2), (2, 0), (0, 1)]
            .map(|(i, j)| p.map(|v| DVec2::new(v.to_array()[i], v.to_array()[j])))
    };
    if normalized
        .iter()
        .zip(points)
        .all(|(p, q)| p.is_finite() && *p / factor == q)
    {
        let n = minors(normalized).map(|[a, b, c]| orient(a, b, c));
        if n.iter().all(|v| *v == 0. || v.is_normal()) {
            return DVec3::from_array(n);
        }
    }
    // Mixed exponents or cancellation can still leave subnormal minors.
    // Align their exact leading words before rounding any component.
    let terms = minors(points).map(exact);
    let base = terms
        .iter()
        .filter(|t| t.0 != 0.)
        .map(|t| t.1)
        .max()
        .unwrap_or(0);
    DVec3::from_array(terms.map(|(v, e)| if v == 0. { 0. } else { scaled(v, e - base) }))
}

#[cfg(any(feature = "2d", feature = "3d"))]
mod comparisons {
    use super::*;
    use core::cmp::Ordering;

    /// Align both determinants before narrowing. Signs alone cannot supply
    /// interpolation weights when either magnitude saturates.
    pub(crate) fn determinant_pair(a: [DVec2; 3], b: [DVec2; 3]) -> [f64; 2] {
        let approx = [a, b].map(estimate);
        // An estimate can certify a sign while losing most of the bits
        // needed for interpolation. Bound relative error here as well.
        if approx
            .iter()
            .all(|&(v, e)| v.is_normal() && e <= (32. * f64::EPSILON) * v.abs())
        {
            return approx.map(|(v, _)| v);
        }
        let terms = [a, b].map(exact);
        let base = terms
            .iter()
            .filter(|t| t.0 != 0.)
            .map(|t| t.1)
            .max()
            .unwrap_or(0);
        terms.map(|(v, e)| scaled(v, e - base))
    }

    // Use double areas throughout so halving cannot erase the smallest triangle.
    pub(crate) fn area_weight(points: [DVec2; 3], area: f64) -> (f64, i32) {
        if area.is_normal() {
            let e = (area.to_bits() >> 52) as i32 - 1023;
            (area * power(-e), e)
        } else {
            let (v, e) = exact(points);
            (v.abs(), e)
        }
    }

    /// Locate a collinear point without rounding its parameter. Intersect the
    /// segment with a coordinate line through the point on a nonconstant axis.
    pub(crate) fn collinear_interval(
        a: DVec2,
        b: DVec2,
        p: DVec2,
        spans: &[[f64; 2]],
    ) -> Option<usize> {
        if p.min(a.min(b)) != a.min(b) || p.max(a.max(b)) != a.max(b) || orient(a, b, p) != 0. {
            return None;
        }
        let (from, to) = if a.x != b.x {
            (DVec2::new(p.x, 0.), DVec2::new(p.x, 1.))
        } else {
            (DVec2::new(0., p.y), DVec2::new(1., p.y))
        };
        let cmp = |t: f64| {
            if p == a {
                0f64.partial_cmp(&t).expect("finite span")
            } else if p == b {
                1f64.partial_cmp(&t).expect("finite span")
            } else {
                compare_intersection_parameter(from, to, a, b, t)
            }
        };
        let i = spans.partition_point(|s| cmp(s[1]).is_gt());
        spans.get(i).filter(|s| cmp(s[0]).is_ge()).map(|_| i)
    }

    // A and B strictly straddle the directed ray. The zero of
    // D(t) = D(a) + t D(b) - t D(a) lies above the threshold iff D(t)
    // still has D(a)'s sign. Keep 1-t out of the exact expansion.
    pub(crate) fn compare_intersection_parameter(
        from: DVec2,
        to: DVec2,
        a: DVec2,
        b: DVec2,
        threshold: f64,
    ) -> Ordering {
        if threshold == 0. {
            return Ordering::Greater;
        }
        if threshold == 1. {
            return Ordering::Less;
        }
        let (x, ex) = estimate([from, to, a]);
        let (y, ey) = estimate([from, to, b]);
        let d = x + threshold * (y - x);
        // For t in [0,1], input error is bounded by ex+ey. Cover the three
        // rounded operations plus absolute error from subnormal arithmetic.
        let error = ex + ey + 8. * f64::EPSILON * (x.abs() + y.abs()) + 16. * f64::from_bits(1);
        let sign = if d.abs() > error {
            if d > 0. { 1 } else { -1 }
        } else {
            exact_threshold(from, to, a, b, threshold)
        };
        (sign * orient_sign(from, to, a)).cmp(&0)
    }

    #[cold]
    fn exact_threshold(from: DVec2, to: DVec2, a: DVec2, b: DVec2, threshold: f64) -> i8 {
        let mut words = [0i128; 100];
        for (p, k) in [(a, 1.), (a, -threshold), (b, threshold)] {
            for (u, v) in [(from, to), (to, p), (p, from)] {
                triple(&mut words, u.x, v.y, k);
                triple(&mut words, -u.y, v.x, k);
            }
        }
        accumulator_sign(words)
    }

    // Add x*y*z to a signed fixed-point accumulator with unit 2^-3222.
    // Each product uses at most 159 significant bits. Even summing all 24
    // determinant terms needs fewer than 6304 bits, including the sign.
    fn triple(words: &mut [i128; 100], x: f64, y: f64, z: f64) {
        let (a, i) = parts(x);
        let (b, j) = parts(y);
        let (c, k) = parts(z);
        let ab = a * b;
        let low = (ab as u64 as u128) * c;
        let high = (ab >> 64) * c + (low >> 64);
        let sign = if x.is_sign_negative() ^ y.is_sign_negative() ^ z.is_sign_negative() {
            -1
        } else {
            1
        };
        let shift = (i + j + k) % 64;
        let offset = (i + j + k) / 64;
        for (index, limb) in [low as u64, high as u64, (high >> 64) as u64]
            .into_iter()
            .enumerate()
        {
            let v = u128::from(limb) << shift;
            words[offset + index] += sign * i128::from(v as u64);
            words[offset + index + 1] += sign * i128::from((v >> 64) as u64);
        }
    }

    /// Exact side of a plane for finite inputs. Expand the affine determinant
    /// by its column of ones to avoid subtracting coordinates in binary64.
    pub(crate) fn plane_side([a, b, c]: [verim::DVec3; 3], p: verim::DVec3) -> i8 {
        let mut words = [0i128; 100];
        for [u, v, w] in [[b, c, p], [c, a, p], [a, b, p], [b, a, c]] {
            for [x, y, z] in [[u, v, w], [v, w, u], [w, u, v]] {
                triple(&mut words, x.x, y.y, z.z);
                triple(&mut words, -x.x, z.y, y.z);
            }
        }
        accumulator_sign(words)
    }
    fn accumulator_sign(mut words: [i128; 100]) -> i8 {
        for i in 0..99 {
            words[i + 1] += words[i] >> 64;
            words[i] &= i128::from(u64::MAX);
        }
        if words[99] < 0 {
            -1
        } else {
            i8::from(words.iter().any(|&x| x != 0))
        }
    }
}
#[cfg(any(feature = "2d", feature = "3d"))]
pub(crate) use comparisons::*;
