//! Filtered orientation for finite binary64 coordinates. The sign determines
//! incidence. The magnitude supplies the interpolation weight.
use verim::{DVec2, DVec3};

pub(crate) fn orient(a: DVec2, b: DVec2, c: DVec2) -> f64 {
    let u = b - a;
    let v = c - a;
    let left = u.x * v.y;
    let right = u.y * v.x;
    let det = left - right;
    // Bound rounding in two differences, a product and the final subtraction.
    let error = (left.abs() + right.abs()) * (4. * f64::EPSILON);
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

fn scaled(value: f64, exp: i32) -> f64 {
    if exp > 1023 {
        f64::INFINITY
    } else if exp < -1152 {
        0.
    } else {
        value * power(exp / 2) * power(exp - exp / 2)
    }
}

// Apply the same power of two to both differences, scaling before
// subtraction so that orient can still recover low bits at large offsets.
pub(crate) fn normal_cofactors(points: [DVec3; 3]) -> DVec3 {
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
