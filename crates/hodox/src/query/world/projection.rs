use super::*;
use core::borrow::Borrow;
use verim::{DVec2, DVec3};

/// Closest admitted point in the view's local frame.
#[derive(Debug, Clone, PartialEq)]
pub struct SurfaceProjection<V> {
    /// Stable face identity.
    pub key: SurfaceKey,
    /// Physical indices scoped to the queried view.
    pub poly: ViewPoly,
    /// Surface position in local coordinates.
    pub point: V,
    /// Squared Euclidean distance from the input.
    pub distance_squared: f64,
    /// Traversal area of the selected face.
    pub area: NavAreaId,
}
/// Planar surface projection.
#[cfg(feature = "2d")]
pub type SurfaceProjection2d = SurfaceProjection<DVec2>;
/// Spatial surface projection.
#[cfg(feature = "3d")]
pub type SurfaceProjection3d = SurfaceProjection<DVec3>;

pub(super) struct Anchor<V> {
    pub key: SurfaceKey,
    pub point: V,
    pub distance_squared: f64,
    pub slot: u32,
    pub face: u32,
    area: NavAreaId,
    cost: f64,
}

fn horizontal(p: DVec3) -> DVec2 {
    DVec2::new(p.x, p.z)
}
fn inside(p: DVec3, tri: [DVec3; 3]) -> bool {
    (0..3).all(|i| {
        let a = horizontal(tri[i]);
        let b = horizontal(tri[(i + 1) % 3]);
        crate::math::orient(a, b, horizontal(p)) >= 0.
    })
}
fn contains(lo: DVec3, hi: DVec3, p: DVec3) -> bool {
    p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y && p.z >= lo.z && p.z <= hi.z
}

// Clip only when the perpendicular foot misses. Each clipping plane adds at
// most one vertex to the convex polygon, so six planes need at most nine.
pub(super) fn closest(p: DVec3, tri: [DVec3; 3], n: DVec3, lo: DVec3, hi: DVec3) -> Option<DVec3> {
    let [a, b, c] = tri;
    if a.y == b.y && b.y == c.y && inside(p, tri) {
        return Some(DVec3::new(p.x, a.y, p.z));
    }
    let mut foot = p - n * ((p - a).dot(n) / n.dot(n));
    if foot.is_finite() && inside(foot, tri) {
        foot.y = elevation(tri, horizontal(foot));
        if contains(lo, hi, foot) {
            return Some(foot);
        }
    }
    let mut poly = [DVec3::ZERO; 9];
    poly[..3].copy_from_slice(&tri);
    let mut len = 3;
    for axis in 0..3 {
        for (bound, lower) in [(lo.to_array()[axis], true), (hi.to_array()[axis], false)] {
            let input = poly;
            let count = len;
            let mut prev = input[count - 1];
            len = 0;
            for &next in &input[..count] {
                let a = prev.to_array()[axis] - bound;
                let b = next.to_array()[axis] - bound;
                if (a < 0. && b > 0.) || (a > 0. && b < 0.) {
                    let mut q = (prev + (next - prev) * (a / (a - b))).to_array();
                    q[axis] = bound;
                    poly[len] = DVec3::from_array(q);
                    len += 1;
                }
                if b == 0. || (b > 0.) == lower {
                    poly[len] = next;
                    len += 1;
                }
                prev = next;
            }
            if len == 0 {
                return None;
            }
        }
    }
    let mut result = poly[0];
    let mut best = f64::INFINITY;
    for i in 0..len {
        let mut a = poly[i];
        let mut b = poly[(i + 1) % len];
        // Both owners of a shared edge evaluate its projection in the same order.
        if b.to_array() < a.to_array() {
            core::mem::swap(&mut a, &mut b);
        }
        let d = b - a;
        let t = (p - a).dot(d) / d.dot(d);
        let q = if t >= 1. {
            b
        } else if t > 0. {
            a + d * t
        } else {
            a
        };
        let distance = (q - p).dot(q - p);
        if distance < best {
            result = q;
            best = distance;
        }
    }
    Some(result)
}

impl<V: SurfacePoint> NavSnapshot<V> {
    pub(super) fn nearest(
        &self,
        point: V,
        extents: V,
        filter: Option<&NavQueryFilter>,
        vertical: bool,
    ) -> Option<Anchor<V>> {
        let p = point.xyz();
        let e = extents.xyz();
        if !p.is_finite() || !e.is_finite() || e.to_array().iter().any(|&v| v < 0.) {
            return None;
        }
        let (lo, hi) = (p - e, p + e);
        let mut best: Option<Anchor<V>> = None;
        for (slot, (&coord, tile)) in self.tiles.iter().enumerate() {
            if filter.is_some_and(|f| f.profile != tile.profile()) {
                continue;
            }
            tile.visit_candidates(V::from_xyz(lo), V::from_xyz(hi), |face| {
                let area = tile.areas()[face as usize];
                if filter.is_some_and(|f| !f.areas.contains(area)) {
                    return;
                }
                let tri = tile.points(face).map(V::xyz);
                let candidate = if vertical {
                    if !inside(p, tri) {
                        return;
                    }
                    tile.height_at(face, p.x, p.z)
                        .map(|y| DVec3::new(p.x, y, p.z))
                } else {
                    closest(p, tri, tile.normal(face), lo, hi)
                };
                let Some(q) = candidate.filter(|&q| contains(lo, hi, q)) else {
                    return;
                };
                let d = (q - p).dot(q - p);
                let cost = filter.map_or(tile.cooked_costs()[area.index()], |f| {
                    f.effective_cost(area, tile.cooked_costs())
                });
                let key = tile.key(coord, face);
                if d.is_finite()
                    && best
                        .as_ref()
                        .is_none_or(|b| (d, cost, key) < (b.distance_squared, b.cost, b.key))
                {
                    best = Some(Anchor {
                        key,
                        point: V::from_xyz(q),
                        distance_squared: d,
                        slot: slot as u32,
                        face,
                        area,
                        cost,
                    });
                }
            });
        }
        best
    }
}
impl<V: SurfacePoint> NavQuery<'_, V> {
    /// Find the closest point within inclusive local half-extents. Ties use cost then logical key.
    pub fn nearest_surface(
        &self,
        point: V,
        extents: V,
        filter: impl Borrow<NavQueryFilter>,
    ) -> Option<SurfaceProjection<V>> {
        let hit = self
            .0
            .root
            .nearest(point, extents, Some(filter.borrow()), false)?;
        Some(SurfaceProjection {
            key: hit.key,
            poly: self.0.bind(hit.slot, hit.face),
            point: hit.point,
            distance_squared: hit.distance_squared,
            area: hit.area,
        })
    }
}
