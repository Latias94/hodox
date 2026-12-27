//! Triangle/AABB separating axes. No constructed intersection coordinates.
use crate::math::{orient, plane_side};
use verim::{DVec2, DVec3};

// Project along a box edge. Each triangle edge supplies one separating
// axis. For a line projection the rectangle must straddle the line.
fn projected(tri: [DVec2; 3], lo: DVec2, hi: DVec2, strict: bool) -> bool {
    let corners = [lo, hi, DVec2::new(lo.x, hi.y), DVec2::new(hi.x, lo.y)];
    let winding = orient(tri[0], tri[1], tri[2]);
    for i in 0..3 {
        let (a, b) = (tri[i], tri[(i + 1) % 3]);
        if a == b {
            continue;
        }
        let sides = corners.map(|p| orient(a, b, p));
        let positive = sides.iter().any(|&v| v > 0. || (!strict && v == 0.));
        let negative = sides.iter().any(|&v| v < 0. || (!strict && v == 0.));
        if (winding >= 0. && !positive) || (winding <= 0. && !negative) {
            return false;
        }
    }
    true
}

// Closed overlap for coverage. Positive projected area for intrusion, so a
// replacement may end exactly on a cut. A flat sheet coincident with a Y
// limit has positive area and must still be rejected.
pub(super) fn intersects(tri: [DVec3; 3], lo: DVec3, hi: DVec3, strict: bool) -> bool {
    if !lo.is_finite() || !hi.is_finite() {
        return true;
    }
    let [a, b, c] = tri;
    let min = a.min(b).min(c).to_array();
    let max = a.max(b).max(c).to_array();
    let (lo, hi) = (lo.to_array(), hi.to_array());
    let coords = tri.map(DVec3::to_array);
    for i in 0..3 {
        if max[i] < lo[i] || min[i] > hi[i] {
            return false;
        }
        if strict && min[i] != max[i] && (max[i] == lo[i] || min[i] == hi[i] || lo[i] == hi[i]) {
            return false;
        }
    }
    let project = |i: usize, j: usize| {
        let pair = |p: [f64; 3]| DVec2::new(p[i], p[j]);
        projected(coords.map(pair), pair(lo), pair(hi), strict)
    };
    if !project(0, 2) {
        return false;
    }
    if min[1] == max[1] {
        return true;
    }
    if !project(0, 1) || !project(1, 2) {
        return false;
    }
    // The last axis is the face normal. Select its two support corners
    // using exact minor signs, including for nearly vertical ramps.
    let mut low = lo;
    let mut high = hi;
    for i in 0..3 {
        let [u, v, w] = coords.map(|p| DVec2::new(p[(i + 1) % 3], p[(i + 2) % 3]));
        if orient(u, v, w) < 0. {
            core::mem::swap(&mut low[i], &mut high[i]);
        }
    }
    let (l, h) = (
        plane_side(tri, DVec3::from_array(low)),
        plane_side(tri, DVec3::from_array(high)),
    );
    if strict {
        l < 0 && h > 0
    } else {
        l <= 0 && h >= 0
    }
}
