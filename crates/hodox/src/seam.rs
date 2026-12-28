//! Single-owner border connectivity and piecewise-linear step tests.
//!
//! Record [`SeamProvenance`] when slicing. Store both height profiles in the
//! same parameter direction and evaluate [`CanonicalSeam::admissible_intervals`]
//! for the active agent. A narrow open span does not admit the entire border.

use crate::identity::{AgentProfile, SurfaceSheetId};
use crate::math::canonicalize_f64;
use alloc::vec::Vec;

/// Evidence carried through slicing from the source surface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SeamProvenance {
    /// Geometric contact alone leaves a wall.
    None,
    /// Shared source edge identity.
    SharedSourceEdge(u64),
    /// One source face split across tiles.
    ContinuousSourceFace(u64),
    /// Authored connection between two borders.
    ExplicitBorderContract(u64),
}

/// Increasing normalized parameter and height pairs covering the entire border.
#[derive(Debug, Clone, PartialEq)]
pub struct SeamHeightProfile(Vec<(f64, f64)>);
impl SeamHeightProfile {
    /// A level border over the full parameter interval. Returns `None` for non-finite heights.
    pub fn flat(height: f64) -> Option<Self> {
        Self::new(alloc::vec![(0., height), (1., height)])
    }

    /// Validate finite samples, strict ordering and exact domain coverage.
    pub fn new(mut knots: Vec<(f64, f64)>) -> Option<Self> {
        if knots.first()?.0 != 0.0
            || knots.last()?.0 != 1.0
            || !knots.iter().all(|(t, h)| t.is_finite() && h.is_finite())
            || !knots.windows(2).all(|p| p[0].0 < p[1].0)
        {
            return None;
        }
        for (t, h) in &mut knots {
            *t = canonicalize_f64(*t);
            *h = canonicalize_f64(*h);
        }
        Some(Self(knots))
    }

    /// Evaluate a normalized parameter inside the closed domain.
    pub fn height(&self, t: f64) -> Option<f64> {
        if !(0.0..=1.0).contains(&t) {
            return None;
        }
        let i = self.0.partition_point(|k| k.0 < t);
        let (b, y) = self.0[i];
        if b == t {
            return Some(y);
        }
        let (a, x) = self.0[i - 1];
        let f = (t - a) / (b - a);
        let h = x * (1.0 - f) + y * f;
        h.is_finite().then_some(h)
    }

    /// Extrema of `other - self` occur at the union of knots and interval ends.
    pub fn delta_bounds(&self, other: &Self, interval: [f64; 2]) -> Option<[f64; 2]> {
        let [a, b] = interval;
        if a == b {
            return None;
        }
        let mut low = f64::INFINITY;
        let mut high = f64::NEG_INFINITY;
        let interior = self
            .0
            .iter()
            .chain(&other.0)
            .map(|p| p.0)
            .filter(|&t| a.min(b) < t && t < a.max(b));
        for t in interval.into_iter().chain(interior) {
            let d = other.height(t)? - self.height(t)?;
            if !d.is_finite() {
                return None;
            }
            low = low.min(d);
            high = high.max(d);
        }
        Some([low, high])
    }
}

/// Shared seam with both sides expressed in the same border parameterization.
#[derive(Debug, Clone, PartialEq)]
pub struct CanonicalSeam {
    /// Canonical border identity.
    pub border: u64,
    /// Directed normalized endpoints.
    pub interval: [f64; 2],
    /// Source sheet shared by the connected span.
    pub sheet: SurfaceSheetId,
    /// Source connectivity evidence.
    pub provenance: SeamProvenance,
    /// Departure surface height.
    pub outgoing: SeamHeightProfile,
    /// Arrival surface height.
    pub incoming: SeamHeightProfile,
}

impl CanonicalSeam {
    /// Whether any positive-width part of the seam admits a crossing.
    pub fn admits(&self, profile: AgentProfile) -> bool {
        self.admits_direction(profile, false)
    }
}

/// One border record referenced by two boundary half-edges.
/// Parameters run along edge A. Edge B has the opposite winding.
#[derive(Debug, Clone, PartialEq)]
pub struct SeamBinding {
    /// Departure tile in the canonical direction.
    pub tile_a: crate::identity::TileCoord,
    /// Face and side on A.
    pub edge_a: (u32, u8),
    /// Arrival tile in the canonical direction.
    pub tile_b: crate::identity::TileCoord,
    /// Face and side on B.
    pub edge_b: (u32, u8),
    /// Shared connectivity evidence and height samples.
    pub seam: CanonicalSeam,
}

impl SeamHeightProfile {
    /// Ordered parameter/height samples.
    pub fn knots(&self) -> &[(f64, f64)] {
        &self.0
    }
}

impl CanonicalSeam {
    /// Directed span and departure/arrival profiles in the shared parameterization.
    pub fn directed(&self, reverse: bool) -> ([f64; 2], &SeamHeightProfile, &SeamHeightProfile) {
        let [a, b] = self.interval;
        if reverse {
            ([b, a], &self.incoming, &self.outgoing)
        } else {
            ([a, b], &self.outgoing, &self.incoming)
        }
    }
    /// Whether a directed crossing exists. Published queries use cached intervals.
    pub fn admits_direction(&self, profile: AgentProfile, reverse: bool) -> bool {
        self.spans(profile, reverse).next().is_some()
    }

    /// Maximal positive-width spans in increasing owner parameter order, in either direction.
    pub fn admissible_intervals(&self, profile: AgentProfile, reverse: bool) -> Vec<[f64; 2]> {
        let mut result: Vec<[f64; 2]> = Vec::new();
        for [a, b] in self.spans(profile, reverse) {
            if let Some(last) = result.last_mut()
                && last[1] == a
            {
                last[1] = b;
            } else {
                result.push([a, b]);
            }
        }
        result
    }

    fn spans(&self, profile: AgentProfile, reverse: bool) -> impl Iterator<Item = [f64; 2]> + '_ {
        let ([a, b], from, to) = self.directed(reverse);
        let mut start = a.min(b);
        let end = a.max(b);
        let mut i = from.0.partition_point(|k| k.0 <= start);
        let mut j = to.0.partition_point(|k| k.0 <= start);
        core::iter::from_fn(move || {
            if self.provenance == SeamProvenance::None || !(0.0..=1.).contains(&start) || end > 1. {
                return None;
            }
            while start < end {
                let left = start;
                let x = from.0[i].0;
                let y = to.0[j].0;
                start = end.min(x).min(y);
                i += usize::from(x == start);
                j += usize::from(y == start);
                let delta = |t| Some(to.height(t)? - from.height(t)?);
                let values = [delta(left)?, delta(start)?];
                if let Some(span) = climb_span([left, start], values, profile.max_climb()) {
                    return Some(span);
                }
            }
            None
        })
    }
}

// Clip one affine difference to the closed band [-limit, limit]. Use the
// owner origin for every crossing, even when traversing in reverse.
pub(crate) fn climb_span([a, b]: [f64; 2], [x, y]: [f64; 2], limit: f64) -> Option<[f64; 2]> {
    if !x.is_finite() || !y.is_finite() || x.min(y) > limit || x.max(y) < -limit {
        return None;
    }
    let crossing = |value: f64| {
        let bound = limit.copysign(value);
        let (l, r) = ((bound - x).abs(), (bound - y).abs());
        let fraction = if (l + r).is_finite() {
            l / (l + r)
        } else {
            let scale = x.abs().max(y.abs());
            (bound / scale - x / scale) / (y / scale - x / scale)
        };
        if fraction == 1. {
            b
        } else {
            a + (b - a) * fraction
        }
    };
    let lo = if x.abs() > limit { crossing(x) } else { a };
    let hi = if y.abs() > limit { crossing(y) } else { b };
    (lo < hi).then_some([lo, hi])
}
