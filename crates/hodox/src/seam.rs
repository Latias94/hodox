//! Single-owner border connectivity and piecewise-linear step tests.

use crate::identity::{AgentProfile, SurfaceSheetId};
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
    /// Validate finite samples, strict ordering and exact domain coverage.
    pub fn new(knots: Vec<(f64, f64)>) -> Option<Self> {
        if knots.first()?.0 != 0.0
            || knots.last()?.0 != 1.0
            || !knots.iter().all(|(t, h)| t.is_finite() && h.is_finite())
            || !knots.windows(2).all(|p| p[0].0 < p[1].0)
        {
            return None;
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
    /// Require source connectivity and legal step magnitude across the entire span.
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
    /// Evaluate the entire directed interval, including knots on either side.
    pub fn admits_direction(&self, profile: AgentProfile, reverse: bool) -> bool {
        let (span, from, to) = self.directed(reverse);
        self.provenance != SeamProvenance::None
            && from
                .delta_bounds(to, span)
                .is_some_and(|[lo, hi]| lo >= -profile.max_climb() && hi <= profile.max_climb())
    }
}
