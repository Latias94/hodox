//! Mirrors the runtime private predicate for feature-independent cooking.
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
    let (leading, exp) = exact([a, b, c]).leading();
    if leading == 0. {
        return 0.;
    }
    // Orientation predicates require a nonzero sign even below binary64.
    scaled(leading.abs(), exp)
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
fn exact(triangle: [DVec2; 3]) -> Accumulator {
    let mut sum = Accumulator([0; 66]);
    sum.add(triangle);
    sum
}

pub(super) struct Accumulator([i128; 66]);
impl Accumulator {
    pub(super) fn add(&mut self, [a, b, c]: [DVec2; 3]) {
        let words = &mut self.0;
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
    }
    fn leading(self) -> (f64, i32) {
        let mut words = self.0;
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
        let exp = 64 * i as i32 - 2148;
        (if negative { -leading } else { leading }, exp)
    }

    pub(super) fn new([a, b, c]: [DVec2; 3]) -> Self {
        exact([a, c, b])
    }

    // Sum emitted triangles minus their parent exactly, including underflow
    // and cancellation. Non-dyadic cuts can round, so bound only the final
    // area residual relative to the parent, never individual cut incidence.
    pub(super) fn conserved(self, parent: [DVec2; 3]) -> bool {
        let (error, exp) = self.leading();
        if error == 0. {
            return true;
        }
        let (value, base) = exact(parent).leading();
        scaled(error.abs(), exp - base) <= value.abs() * (64. * f64::EPSILON)
    }
}

fn power(e: i32) -> f64 {
    f64::from_bits(((e + 1023) as u64) << 52)
}
fn scaled(value: f64, exp: i32) -> f64 {
    if exp < -1152 {
        0.
    } else if exp > 1023 {
        f64::INFINITY
    } else {
        value * power(exp / 2) * power(exp - exp / 2)
    }
}

// Scale both differences by the same exact power of two. Scale the input
// points first so orient can still recover the low bits of each subtraction.
pub(super) fn normal(points: [[f64; 3]; 3]) -> DVec3 {
    let [a, b, c] = points.map(DVec3::from_array);
    let d = (b - a).abs().max((c - a).abs());
    let span = d.x.max(d.y).max(d.z);
    let exponent = ((span.to_bits() >> 52) as i32 - 1023).clamp(-1023, 1022);
    let factor = power(-exponent);
    let scaled_points = points.map(|p| p.map(|v| v * factor));
    let minors =
        |p: [[f64; 3]; 3]| [(1, 2), (2, 0), (0, 1)].map(|(i, j)| p.map(|v| DVec2::new(v[i], v[j])));
    if scaled_points
        .iter()
        .flatten()
        .zip(points.iter().flatten())
        .all(|(x, y)| x.is_finite() && x / factor == *y)
    {
        let n = minors(scaled_points).map(|[a, b, c]| orient(a, b, c));
        if n.iter().all(|x| *x == 0. || x.is_normal()) {
            return DVec3::from_array(n);
        }
    }
    // Mixed exponents may not fit a single coordinate scale. Align the
    // exact cofactors before narrowing, without the predicate's sign floor.
    let terms = minors(points).map(|m| exact(m).leading());
    let base = terms
        .iter()
        .filter(|t| t.0 != 0.)
        .map(|t| t.1)
        .max()
        .unwrap_or(0);
    DVec3::from_array(terms.map(|(v, e)| if v == 0. { 0. } else { scaled(v, e - base) }))
}
