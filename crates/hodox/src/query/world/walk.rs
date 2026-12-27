use super::*;
use crate::{
    hash::CanonicalHasher,
    math::{orient, sqrt_f64},
    query::NavRaycastOutcome,
};
use core::borrow::Borrow;
use verim::{DVec2, DVec3};

/// Result of tracing a horizontal segment on connected sheets in the local frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavRaycastResult<V> {
    /// How the trace ended.
    pub outcome: NavRaycastOutcome,
    /// Last position on the surface, or the input start for `NoSurface`.
    pub position: V,
    /// Outward horizontal wall normal, zero for non-hits.
    pub normal: V,
    /// Fraction of the segment traversed.
    pub t: f64,
    /// Final face, if the start was admitted.
    pub last: Option<SurfaceKey>,
}
/// Planar trace result.
#[cfg(feature = "2d")]
pub type NavRaycastResult2d = NavRaycastResult<verim::DVec2>;
/// Spatial trace result.
#[cfg(feature = "3d")]
pub type NavRaycastResult3d = NavRaycastResult<DVec3>;

/// Caller storage cannot hold all matching segments.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueryCapacityError;

/// Directed wall with traversable space on the left in XY or XZ.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavWallSegment<V> {
    /// Stable identity of this boundary fragment.
    pub wall_id: u64,
    /// Incident walkable face.
    pub key: SurfaceKey,
    /// Side in normalized face winding.
    pub edge: u8,
    /// Directed endpoints in local coordinates.
    pub ends: [V; 2],
    /// Horizontal blocking normal pointing out of the face.
    pub normal: V,
    /// Minimum and maximum endpoint elevation.
    pub height_span: [f64; 2],
    /// Whether the producer already applied the radius.
    pub clearance: WallClearanceConvention,
    fragment: u8,
}
impl<V: Default> Default for NavWallSegment<V> {
    fn default() -> Self {
        Self {
            wall_id: 0,
            key: SurfaceKey::default(),
            edge: 0,
            ends: [V::default(), V::default()],
            normal: V::default(),
            height_span: [0.; 2],
            clearance: WallClearanceConvention::SolidBoundary,
            fragment: 0,
        }
    }
}
/// Planar boundary fragment.
#[cfg(feature = "2d")]
pub type NavWallSegment2d = NavWallSegment<verim::DVec2>;
/// Spatial boundary fragment.
#[cfg(feature = "3d")]
pub type NavWallSegment3d = NavWallSegment<DVec3>;

fn normal<V: SurfacePoint>(a: V, b: V) -> V {
    let d = b.plane() - a.plane();
    let n = DVec3::new(d.y, 0., -d.x) / d.x.abs().max(d.y.abs());
    V::from_xyz(n / sqrt_f64(n.dot(n)))
}

fn intersects(a: DVec3, b: DVec3, min: DVec3, max: DVec3) -> bool {
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    for i in 0..3 {
        let p = a.to_array()[i];
        let d = b.to_array()[i] - p;
        let (l, h) = (min.to_array()[i], max.to_array()[i]);
        if d == 0. {
            if p < l || p > h {
                return false;
            }
        } else {
            let u = (l - p) / d;
            let v = (h - p) / d;
            lo = lo.max(u.min(v));
            hi = hi.min(u.max(v));
        }
    }
    lo <= hi
}
fn wall_id(key: SurfaceKey, edge: u8, fragment: u8) -> u64 {
    let mut h = CanonicalHasher::new("hodox.wall.v1");
    h.key(key);
    h.field(&[edge, fragment]);
    u64::from_le_bytes(*h.finish().first_chunk().unwrap())
}

impl<V: SurfacePoint> NavSnapshot<V> {
    // At a vertex, the incident faces form a ring or an open fan. Explore
    // both directions from the current face, crossing only admitted edges
    // that contain the vertex. Coincident disconnected fans stay separate.
    fn vertex_exit(
        &self,
        start: SurfaceKey,
        vertex: DVec2,
        target: DVec2,
        f: &NavQueryFilter,
    ) -> Result<SurfaceKey, (SurfaceKey, usize)> {
        let mut best = None;
        let mut wall = None;
        for clockwise in [true, false] {
            let mut key = start;
            for _ in 0..self.face_count {
                let tile = &self.tiles[&key.tile];
                let points = tile.points(key.face.0 as u32).map(V::plane);
                let i = points
                    .iter()
                    .position(|&p| p == vertex)
                    .expect("validated reciprocal vertex");
                let left = orient(vertex, points[(i + 1) % 3], target);
                let right = orient(points[(i + 2) % 3], vertex, target);
                if left >= 0. && right >= 0. {
                    best = Some(best.map_or(key, |old: SurfaceKey| old.min(key)));
                    break;
                }
                let (side, u) = if clockwise {
                    (i, 0.)
                } else {
                    ((i + 2) % 3, 1.)
                };
                let portal = self
                    .portal(key, side as u8, f)
                    .filter(|(_, [lo, hi])| *lo <= u && u <= *hi);
                let Some((next, _)) = portal else {
                    let candidate = (key, side);
                    if wall.is_none_or(|prior| candidate < prior) {
                        wall = Some(candidate);
                    }
                    break;
                };
                if next == start {
                    break;
                }
                key = next;
            }
        }
        best.ok_or_else(|| wall.expect("a closed fan covers every direction"))
    }

    // The same directed interval determines ray exits and residual wall fragments.
    pub(super) fn portal(
        &self,
        key: SurfaceKey,
        side: u8,
        f: &NavQueryFilter,
    ) -> Option<(SurfaceKey, [f64; 2])> {
        let face = key.face.0 as u32;
        let edge = (key.tile, (face, side));
        let t = &self.tiles[&key.tile];
        let (coord, other, span) = if let Some(p) = t.opposite()[face as usize][side as usize] {
            (key.tile, p / 3, [0., 1.])
        } else {
            let border = self.borders.get(&edge)?;
            if !border.step_ok {
                return None;
            }
            let binding = &self.seams[&border.id];
            let reverse = key.tile == binding.tile_b;
            let s = &binding.seam;
            if !s.admits_direction(f.profile, reverse) {
                return None;
            }
            let [a, b] = s.interval;
            if reverse {
                (binding.tile_a, binding.edge_a.0, [1. - b, 1. - a])
            } else {
                (binding.tile_b, binding.edge_b.0, [a, b])
            }
        };
        let dest = &self.tiles[&coord];
        if dest.profile() != f.profile || !f.areas.contains(dest.areas()[other as usize]) {
            return None;
        }
        let [a, b] = span;
        Some((dest.key(coord, other), [a.min(b), a.max(b)]))
    }
}
impl<V: SurfacePoint> NavQuery<'_, V> {
    /// Extract whole intersecting wall fragments in key and side order. Ignore output on error.
    pub fn collect_wall_segments(
        &self,
        bounds_min: V,
        bounds_max: V,
        filter: impl Borrow<NavQueryFilter>,
        out: &mut [NavWallSegment<V>],
    ) -> Result<usize, QueryCapacityError> {
        let f = filter.borrow();
        let (min, max) = (bounds_min.xyz(), bounds_max.xyz());
        if !min.is_finite()
            || !max.is_finite()
            || min
                .to_array()
                .iter()
                .zip(max.to_array())
                .any(|(&l, h)| l > h)
        {
            return Ok(0);
        }
        let root = &self.0.root;
        let mut count = 0;
        for (&coord, tile) in &root.tiles {
            if tile.profile() != f.profile {
                continue;
            }
            tile.visit_candidates(bounds_min, bounds_max, |face| {
                if count > out.len() || !f.areas.contains(tile.areas()[face as usize]) {
                    return;
                }
                let key = tile.key(coord, face);
                let points = tile.points(face);
                for edge in 0..3u8 {
                    let a = points[edge as usize];
                    let b = points[(edge as usize + 1) % 3];
                    let [l, h] = root.portal(key, edge, f).map_or([1., 1.], |(_, span)| span);
                    let at = |t| {
                        if t == 0. {
                            a.xyz()
                        } else if t == 1. {
                            b.xyz()
                        } else {
                            a.xyz() + (b.xyz() - a.xyz()) * t
                        }
                    };
                    for (fragment, start, end) in [(0, 0., l), (1, h, 1.)] {
                        if start >= end {
                            continue;
                        }
                        let (p, q) = (at(start), at(end));
                        if !intersects(p, q, min, max) {
                            continue;
                        }
                        let Some(slot) = out.get_mut(count) else {
                            count += 1;
                            return;
                        };
                        *slot = NavWallSegment {
                            wall_id: wall_id(key, edge, fragment),
                            key,
                            edge,
                            fragment,
                            ends: [V::from_xyz(p), V::from_xyz(q)],
                            normal: normal(a, b),
                            height_span: [p.y.min(q.y), p.y.max(q.y)],
                            clearance: tile.wall_convention(),
                        };
                        count += 1;
                    }
                }
            });
            if count > out.len() {
                return Err(QueryCapacityError);
            }
        }
        out[..count].sort_unstable_by_key(|w| (w.key, w.edge, w.fragment));
        Ok(count)
    }

    /// Follow the projected segment on the start sheet. Only continuous portals can change faces.
    /// The start must be vertically within `max_climb`. The end elevation follows the surface.
    pub fn nav_raycast(
        &self,
        start: V,
        end: V,
        filter: impl Borrow<NavQueryFilter>,
    ) -> NavRaycastResult<V> {
        use NavRaycastOutcome::*;
        let f = filter.borrow();
        let root = &self.0.root;
        let mut result = NavRaycastResult {
            outcome: NoSurface,
            position: start,
            normal: V::default(),
            t: 0.,
            last: None,
        };
        let extents = V::from_xyz(DVec3::new(0., f.profile.max_climb(), 0.));
        if !end.xyz().is_finite() {
            return result;
        }
        let Some(anchor) = root.nearest(start, extents, Some(f), true) else {
            return result;
        };
        let mut key = anchor.key;
        let (from, to) = (start.plane(), end.plane());
        let dir = to - from;
        // Convex faces have a single ray interval. Vertex fans may consume several
        // portals at the same t, but a non-overlapping walk cannot revisit a face.
        for _ in 0..root.face_count {
            let tile = &root.tiles[&key.tile];
            let face = key.face.0 as u32;
            let points = tile.points(face);
            result.last = Some(key);
            let mut exit = None;
            for side in 0..3u8 {
                let a = points[side as usize];
                let b = points[(side as usize + 1) % 3];
                let finish = orient(a.plane(), b.plane(), to);
                if finish >= 0. {
                    continue;
                }
                let left = orient(from, to, a.plane());
                let right = orient(from, to, b.plane());
                if left > 0. || right < 0. || left == right {
                    continue;
                }
                let initial = orient(a.plane(), b.plane(), from);
                let t = (initial / (initial - finish)).clamp(result.t, 1.);
                let u = -left / (right - left);
                let next = if left == 0. || right == 0. {
                    let vertex = if left == 0. { a } else { b };
                    match root.vertex_exit(key, vertex.plane(), to, f) {
                        Ok(destination) => Some(destination),
                        Err((last, index)) => {
                            let incident = root.tiles[&last.tile].points(last.face.0 as u32);
                            result.outcome = Hit;
                            result.last = Some(last);
                            result.position = incident
                                .into_iter()
                                .find(|v| v.plane() == vertex.plane())
                                .unwrap();
                            result.normal = normal(incident[index], incident[(index + 1) % 3]);
                            result.t = t;
                            return result;
                        }
                    }
                } else {
                    root.portal(key, side, f)
                        .and_then(|(dest, [lo, hi])| (lo <= u && u <= hi).then_some(dest))
                };
                exit = Some((t, normal(a, b), next));
                break;
            }
            let (t, n, next) = exit.unwrap_or((1., V::default(), None));
            let p = if t == 1. { to } else { from + dir * t };
            let y = tile
                .height_at(face, p.x, p.y)
                .unwrap_or(result.position.xyz().y);
            result.position = V::from_xyz(DVec3::new(p.x, y, p.y));
            result.t = t;
            result.normal = n;
            result.outcome = if exit.is_some() { Hit } else { Clear };
            let Some(dest) = next else {
                return result;
            };
            key = dest;
        }
        result
    }
}
