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

#[cfg(any(feature = "2d", feature = "3d"))]
mod orientation;
#[cfg(any(feature = "2d", feature = "3d"))]
pub(crate) use orientation::{normal_cofactors, orient, plane_side};
