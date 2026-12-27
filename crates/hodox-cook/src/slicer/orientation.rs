//! Mirrors the runtime private predicate for feature-independent cooking.
//! Filtered orientation for finite binary64 coordinates. The sign determines
//! incidence. The magnitude supplies the interpolation weight.
use verim::DVec2;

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
    exact(a, b, c)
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
fn exact(a: DVec2, b: DVec2, c: DVec2) -> f64 {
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
        return 0.;
    };
    // Scale in two steps to keep the power of two representable. Preserve
    // the exact sign even if the nonzero determinant underflows binary64.
    let leading = words[i] as f64
        + if i > 0 {
            words[i - 1] as f64 / 18446744073709551616.
        } else {
            0.
        };
    let exp = 64 * i as i32 - 2148;
    let scale = |e: i32| f64::from_bits(((e + 1023) as u64) << 52);
    let magnitude = if exp < -1152 {
        0.
    } else {
        leading * scale(exp / 2) * scale(exp - exp / 2)
    };
    let value = magnitude.max(f64::from_bits(1));
    if negative { -value } else { value }
}
