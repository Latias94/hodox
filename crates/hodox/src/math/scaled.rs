//! Rescale differences before taking dot products. Keep the exponent
//! separate until the final ratio, including when subtraction overflows.
use super::{scaled, sqrt_f64};
use core::cmp::Ordering;
use verim::{DVec2, DVec3};

pub(crate) fn flat(v: DVec2) -> DVec3 {
    DVec3::new(v.x, 0., v.y)
}

fn normalized(v: DVec3) -> (DVec3, i32) {
    let largest = v.x.abs().max(v.y.abs()).max(v.z.abs());
    let e = ((largest.to_bits() >> 52) as i32 - 1023).clamp(-1023, 1023);
    (v * scaled(1., -e), e)
}
fn delta(b: DVec3, a: DVec3) -> (DVec3, i32) {
    let v = b - a;
    if v.is_finite() {
        normalized(v)
    } else {
        let (v, e) = normalized(b * 0.5 - a * 0.5);
        (v, e + 1)
    }
}

/// Unclamped parameter on the supporting line. A collapsed segment owns its start.
pub(crate) fn project_segment(p: DVec3, a: DVec3, b: DVec3) -> f64 {
    if a == b || p == a {
        return 0.;
    }
    if p == b {
        return 1.;
    }
    let (d, de) = delta(b, a);
    let (v, ve) = delta(p, a);
    scaled(v.dot(d) / d.dot(d), ve - de)
}

pub(crate) fn plane_foot(p: DVec3, a: DVec3, n: DVec3) -> DVec3 {
    let (v, e) = delta(p, a);
    let offset = n * (v.dot(n) / n.dot(n));
    p - DVec3::from_array(offset.to_array().map(|x| scaled(x, e)))
}

pub(crate) fn distance_cmp(a: DVec3, b: DVec3) -> Ordering {
    let largest = a.abs().max(b.abs());
    let scale = largest.x.max(largest.y).max(largest.z);
    if scale == 0. {
        return Ordering::Equal;
    }
    if !scale.is_finite() {
        return b.is_finite().cmp(&a.is_finite());
    }
    let e = (scale.to_bits() >> 52) as i32 - 1023;
    let factor = scaled(1., -e);
    let (u, v) = (a * factor, b * factor);
    u.dot(u).total_cmp(&v.dot(v))
}

pub(crate) fn safe_normal(a: DVec2, b: DVec2) -> DVec3 {
    let (d, _) = delta(flat(b), flat(a));
    DVec3::new(d.z, 0., -d.x) / sqrt_f64(d.dot(d))
}

/// Fraction between opposite signed distances, without overflowing their span.
pub(crate) fn safe_ratio(a: f64, b: f64) -> f64 {
    let span = a - b;
    if span.is_finite() {
        a / span
    } else {
        (a * 0.5) / (a * 0.5 - b * 0.5)
    }
}

pub(crate) fn interpolate(a: DVec3, b: DVec3, t: f64) -> DVec3 {
    if t == 0. {
        return a;
    }
    if t == 1. {
        return b;
    }
    let d = b - a;
    if !d.is_finite() {
        a * (1. - t) + b * t
    } else if t <= 0.5 {
        a + d * t
    } else {
        b - d * (1. - t)
    }
}
