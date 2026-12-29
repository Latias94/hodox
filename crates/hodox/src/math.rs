//! Deterministic scalar operations. Tiny finite coordinates retain their bits.
//!
//! Use [`canonicalize_f64`] at serialization boundaries and
//! [`is_canonical_finite_f64`] when validating incoming coordinates. The host
//! sets the worker's floating-point environment via [`crate::prelude::DeterministicFpGuard`].

pub use verim::{sqrt_f32, sqrt_f64};

/// Canonical positive zero and quiet NaN, preserving infinities for validation.
pub fn canonicalize_f32(value: f32) -> f32 {
    if value.is_nan() {
        f32::NAN
    } else {
        verim::canonicalize_zero_f32(value)
    }
}

/// Binary64 counterpart to [`canonicalize_f32`].
pub fn canonicalize_f64(value: f64) -> f64 {
    if value.is_nan() {
        f64::NAN
    } else {
        verim::canonicalize_zero_f64(value)
    }
}

/// True for every finite binary32 value except negative zero.
pub fn is_canonical_finite_f32(value: f32) -> bool {
    value.is_finite() && value.to_bits() != (-0.0f32).to_bits()
}

/// True for every finite binary64 value except negative zero.
pub fn is_canonical_finite_f64(value: f64) -> bool {
    value.is_finite() && value.to_bits() != (-0.0f64).to_bits()
}

/// Signed double area. `None` requests a wider predicate on intermediate overflow.
pub fn orient2d_i128(a: [i64; 2], b: [i64; 2], c: [i64; 2]) -> Option<i128> {
    let delta = |p: [i64; 2], i: usize| i128::from(p[i]) - i128::from(a[i]);
    delta(b, 0)
        .checked_mul(delta(c, 1))?
        .checked_sub(delta(b, 1).checked_mul(delta(c, 0))?)
}

mod orientation;
#[cfg(any(feature = "2d", feature = "3d"))]
pub(crate) use orientation::{
    area_weight, collinear_interval, compare_intersection_parameter, determinant_pair, orient,
    plane_side, scaled,
};
pub use orientation::{normal_cofactors, orient_2d, orient_sign};
#[cfg(any(feature = "2d", feature = "3d"))]
mod scaled;
#[cfg(any(feature = "2d", feature = "3d"))]
pub(crate) use scaled::*;
use verim::DVec3;

// verim's trigonometry is binary32. Resolve close comparisons in binary64
// using the smaller angle, so near-horizontal slopes retain their sine.
/// Compare a face normal to an inclination limit in radians. `min_cos` is
/// the precomputed cosine of the limit for the binary32 fast path.
pub fn exceeds_slope(n: DVec3, limit: f64, min_cos: f64) -> bool {
    use core::f64::consts::{FRAC_PI_2, FRAC_PI_4};
    if limit >= FRAC_PI_2 {
        return false;
    }
    let length = sqrt_f64(n.dot(n));
    let cos = n.y.abs() / length;
    if (cos - min_cos).abs() > 8. * f64::from(f32::EPSILON) {
        return cos < min_cos;
    }
    // On [0, pi/4] the omitted degree-21 term is below 2e-22.
    let sine = |x: f64| {
        let mut sum = 1.;
        for i in (1..=9).rev() {
            sum = 1. - x * x * sum / f64::from(2 * i * (2 * i + 1));
        }
        x * sum
    };
    if limit <= FRAC_PI_4 {
        let scale = n.x.abs().max(n.z.abs());
        if scale == 0. {
            return false;
        }
        let (x, z) = (n.x / scale, n.z / scale);
        scale * sqrt_f64(x * x + z * z) / length > sine(limit)
    } else {
        // Low part of pi/2 after subtracting the binary64 constant.
        cos < sine((FRAC_PI_2 - limit) + 6.123233995736766e-17)
    }
}
