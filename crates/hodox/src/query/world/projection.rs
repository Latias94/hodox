use super::*;
use crate::math::{
    distance_cmp, flat, interpolate, orient, plane_foot, project_segment, safe_ratio,
};
use core::borrow::Borrow;
use verim::{DVec2, DVec3};

/// A point on a specific logical face. Use world coordinates unless the
/// query explicitly takes an island-local frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceLocation<V> {
    /// Persistent topological identity, including the island occupant.
    pub key: SurfaceKey,
    /// Position in the query frame.
    pub point: V,
}
/// Planar surface location.
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type SurfaceLocation2d = SurfaceLocation<DVec2>;
/// Spatial surface location.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type SurfaceLocation3d = SurfaceLocation<DVec3>;

/// Closest admitted point in the query frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceProjection<V> {
    /// Stable face identity.
    pub key: SurfaceKey,
    /// Position in world coordinates, or local coordinates for an island query.
    pub point: V,
    /// Squared Euclidean distance from the input.
    pub distance_squared: f64,
    /// Traversal area of the selected face.
    pub area: NavAreaId,
}
impl<V: Copy> SurfaceProjection<V> {
    /// Retain the logical identity and point in the same frame.
    pub fn location(&self) -> SurfaceLocation<V> {
        self.into()
    }
}
impl<V: Copy> From<&SurfaceProjection<V>> for SurfaceLocation<V> {
    fn from(hit: &SurfaceProjection<V>) -> Self {
        Self {
            key: hit.key,
            point: hit.point,
        }
    }
}
/// Planar surface projection.
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type SurfaceProjection2d = SurfaceProjection<DVec2>;
/// Spatial surface projection.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type SurfaceProjection3d = SurfaceProjection<DVec3>;

pub(super) struct Anchor<V> {
    pub key: SurfaceKey,
    pub point: V,
    pub distance_squared: f64,
    pub offset: DVec3,
    area: NavAreaId,
    cost: f64,
}

fn horizontal(p: DVec3) -> DVec2 {
    DVec2::new(p.x, p.z)
}
fn inside_2d(p: DVec2, tri: [DVec2; 3]) -> bool {
    p.is_finite() && (0..3).all(|i| orient(tri[i], tri[(i + 1) % 3], p) >= 0.)
}
fn inside(p: DVec3, tri: [DVec3; 3]) -> bool {
    inside_2d(horizontal(p), tri.map(horizontal))
}

// A rounded convex combination can lie outside a sliver. Test every edge
// with the same predicate as admission, without widening the face.
pub(super) fn inward(p: DVec2, tri: [DVec2; 3]) -> impl Iterator<Item = DVec2> {
    let [a, b, c] = tri;
    let mean = |a: DVec2, b: DVec2, c: DVec2| a + ((b - a) + (c - a)) / 3.;
    let mut center = mean(a, b, c);
    if !center.is_finite() {
        center = mean(a * 0.25, b * 0.25, c * 0.25) * 4.;
    }
    core::iter::successors(Some(f64::EPSILON), |&t| (t < 1.).then_some(t * 4.))
        .map(move |t| horizontal(interpolate(flat(p), flat(center), t)))
        .filter(move |&q| inside_2d(q, tri))
}

fn edge_foot(p: DVec2, mut a: DVec2, mut b: DVec2) -> DVec2 {
    if b.to_array() < a.to_array() {
        core::mem::swap(&mut a, &mut b);
    }
    let t = project_segment(flat(p), flat(a), flat(b)).clamp(0., 1.);
    horizontal(interpolate(flat(a), flat(b), t))
}

fn repair(q: DVec2, tri: [DVec2; 3], side: usize) -> DVec2 {
    if inside_2d(q, tri) {
        return q;
    }
    // A rounded centroid need not be inside a triangle one ULP wide.
    inward(q, tri).next().unwrap_or_else(|| {
        let a = tri[side];
        let b = tri[(side + 1) % 3];
        if distance_cmp(flat(q - a), flat(q - b)).is_le() {
            a
        } else {
            b
        }
    })
}

pub(super) fn on_face(p: DVec2, tri: [DVec2; 3], wall: Option<usize>) -> DVec2 {
    if inside_2d(p, tri) {
        return p;
    }
    let i = wall.unwrap_or_else(|| {
        (0..3)
            .find(|&i| orient(tri[i], tri[(i + 1) % 3], p) < 0.)
            .unwrap_or(0)
    });
    repair(edge_foot(p, tri[i], tri[(i + 1) % 3]), tri, i)
}
pub(super) fn lift<V: SurfacePoint>(tile: &NavTile<V>, face: u32, p: DVec2) -> DVec3 {
    let p = on_face(p, tile.points(face).map(V::plane), None);
    let y = tile
        .height_at(face, p.x, p.y)
        .expect("finite height on a validated face");
    DVec3::new(p.x, y, p.y)
}
fn contains(lo: DVec3, hi: DVec3, p: DVec3) -> bool {
    p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y && p.z >= lo.z && p.z <= hi.z
}

// Clip only when the perpendicular foot misses. Each clipping plane adds at
// most one vertex to the convex polygon, so six planes need at most nine.
pub(super) fn closest(p: DVec3, tri: [DVec3; 3], n: DVec3, lo: DVec3, hi: DVec3) -> Option<DVec3> {
    let [a, b, c] = tri;
    if a.y == b.y && b.y == c.y && inside(p, tri) {
        let q = DVec3::new(p.x, a.y, p.z);
        return contains(lo, hi, q).then_some(q);
    }
    let mut foot = plane_foot(p, a, n);
    if foot.is_finite() && inside(foot, tri) {
        foot.y = elevation(tri, horizontal(foot));
        if contains(lo, hi, foot) {
            return Some(foot);
        }
    }
    let (poly, len) = clip_box(tri, lo, hi)?;
    let mut result = None;
    let lift = |q: DVec3| {
        if !inside(q, tri) {
            return None;
        }
        let q = DVec3::new(q.x, elevation(tri, horizontal(q)), q.z);
        contains(lo, hi, q).then_some(q)
    };
    for i in 0..len {
        let mut a = poly[i];
        let mut b = poly[(i + 1) % len];
        // Both owners of a shared edge evaluate its projection in the same order.
        if b.to_array() < a.to_array() {
            core::mem::swap(&mut a, &mut b);
        }
        let t = project_segment(p, a, b).clamp(0., 1.);
        let q = interpolate(a, b, t);
        let mut consider = |v| {
            if result.is_none_or(|old| distance_cmp(v - p, old - p).is_lt()) {
                result = Some(v);
            }
        };
        if let Some(v) = lift(q) {
            consider(v);
            continue;
        }
        // Move toward clipped vertices, preserving singleton box axes. A
        // rounded clip vertex can itself fall just outside the triangle.
        for &target in &poly[..len] {
            let mut step = f64::EPSILON;
            while step <= 1. {
                if let Some(v) = lift(interpolate(q, target, step)) {
                    consider(v);
                    break;
                }
                step *= 4.;
            }
        }
    }
    result
}

// Construct coordinates only for closest-point queries, never safety decisions.
pub(super) fn clip_box(tri: [DVec3; 3], lo: DVec3, hi: DVec3) -> Option<([DVec3; 9], usize)> {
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
                    let t = if a.is_finite() && b.is_finite() {
                        safe_ratio(a, b)
                    } else {
                        safe_ratio(
                            prev.to_array()[axis] * 0.5 - bound * 0.5,
                            next.to_array()[axis] * 0.5 - bound * 0.5,
                        )
                    };
                    let mut q = interpolate(prev, next, t).to_array();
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
    Some((poly, len))
}

// Keep exact containment for identity and island-local queries. Otherwise
// project to the nearest edge within the transform's rounding envelope.
pub(super) fn horizontal_foot(p: DVec2, tri: [DVec2; 3], error: f64) -> Option<DVec2> {
    if inside_2d(p, tri) {
        return Some(p);
    }
    if error == 0. {
        return None;
    }
    let mut best = None;
    let mut distance = DVec3::splat(f64::INFINITY);
    for i in 0..3 {
        let q = edge_foot(p, tri[i], tri[(i + 1) % 3]);
        let v = q - p;
        if v.x.abs().max(v.y.abs()) <= error && distance_cmp(flat(v), distance).is_lt() {
            best = Some((q, i));
            distance = flat(v);
        }
    }
    let (q, i) = best?;
    let q = repair(q, tri, i);
    let v = q - p;
    (v.x.abs().max(v.y.abs()) <= error).then_some(q)
}

impl<V: SurfacePoint> NavSnapshot<V> {
    pub(super) fn nearest(
        &self,
        point: V,
        extents: V,
        filter: Option<&NavQueryFilter>,
        vertical: bool,
        local: Option<IslandId>,
    ) -> Option<Anchor<V>> {
        let input = point.xyz();
        let e = extents.xyz();
        if !input.is_finite() || !e.is_finite() || e.to_array().iter().any(|&v| v < 0.) {
            return None;
        }

        let mut best: Option<Anchor<V>> = None;
        let best_sq = core::cell::Cell::new(f64::INFINITY);
        let frame = |id| {
            let (pose, p, extent, error) = if local.is_some() {
                (IslandPose::default(), input, e, DVec3::ZERO)
            } else {
                let pose = self.frame(id);
                let error = pose.roundtrip_extents(point);
                (
                    pose,
                    pose.world_to_local(point).xyz(),
                    pose.local_extents(e) + error,
                    error,
                )
            };
            (p - extent, p + extent, p, (pose, p, extent, error))
        };
        let mut visit =
            |coord: TileKey,
             tile: &NavTile<V>,
             (pose, p, extent, error): (IslandPose<V>, DVec3, DVec3, DVec3)| {
                if filter.is_some_and(|f| f.profile != tile.profile())
                    || !p.is_finite()
                    || !error.is_finite()
                {
                    return;
                }
                let (lo, hi) = (p - extent, p + extent);
                tile.visit_nearest(p, lo, hi, best_sq.get(), |face| {
                    let area = if filter.is_some() {
                        self.effective_area_by_index(coord, face)
                    } else {
                        tile.areas()[face as usize]
                    };
                    // Unfiltered lookups bind immutable link anchors. Admission is checked later.
                    if filter.is_some_and(|f| self.masked(coord, face) || !f.areas.contains(area)) {
                        return f64::INFINITY;
                    }
                    let tri = tile.points(face).map(V::xyz);
                    // A singleton box must reproduce the ray's lift exactly.
                    // Orthogonal projection can round even an on-plane point away.
                    let candidate = if vertical || e == DVec3::ZERO {
                        horizontal_foot(horizontal(p), tri.map(horizontal), error.x).and_then(|q| {
                            tile.height_at(face, q.x, q.y)
                                .map(|y| DVec3::new(q.x, y, q.y))
                        })
                    } else if pose.yaw_rad == 0. {
                        closest(p, tri, tile.normal(face), lo, hi)
                    } else {
                        // Clip in query-aligned axes about the local query point. The
                        // enclosing local AABB alone would admit corners outside it.
                        let rotate = |v| pose.local_dir_to_world(V::from_xyz(v)).xyz();
                        let n = tile.normal(face);
                        let normal = if !V::HAS_ELEVATION { n } else { rotate(n) };
                        let expanded = e + error;
                        closest(
                            DVec3::ZERO,
                            tri.map(|x| rotate(x - p)),
                            normal,
                            -expanded,
                            expanded,
                        )
                        .filter(|&q| contains(-expanded, expanded, q))
                        .and_then(|q| {
                            let local = p + pose.world_dir_to_local(V::from_xyz(q)).xyz();
                            let xz = on_face(horizontal(local), tri.map(horizontal), None);
                            let y = tile.height_at(face, xz.x, xz.y)?;
                            let lifted = DVec3::new(xz.x, y, xz.y);
                            contains(-expanded, expanded, rotate(lifted - p)).then_some(lifted)
                        })
                    };
                    let Some(q) = candidate.filter(|&q| contains(lo, hi, q)) else {
                        return f64::INFINITY;
                    };
                    let d = (q - p).dot(q - p);
                    let cost = filter.map_or(0., |f| f.effective_cost(area, tile.cooked_costs()));
                    let key = SurfaceKey {
                        island: coord.0,
                        incarnation: self.islands[&coord.0].incarnation,
                        ..tile.key(coord.1, face)
                    };
                    let offset = q - p;
                    if best.as_ref().is_none_or(|b| {
                        distance_cmp(offset, b.offset)
                            .then_with(|| cost.total_cmp(&b.cost))
                            .then(key.cmp(&b.key))
                            .is_lt()
                    }) {
                        best_sq.set(d);
                        best = Some(Anchor {
                            offset,
                            key,
                            point: V::from_xyz(q),
                            distance_squared: d,
                            area,
                            cost,
                        });
                    }
                    best_sq.get()
                });
            };
        if filter.is_some() {
            self.tiles.visit_nearest(local, frame, &best_sq, visit);
        } else {
            self.tiles
                .visit_nearest(local, frame, &best_sq, |key, tile, state| {
                    if !self.overlay_bases.contains_key(&key) {
                        visit(key, tile, state);
                    }
                });
            self.overlay_bases
                .visit_nearest(local, frame, &best_sq, visit);
        }
        best
    }
}
impl<V: SurfacePoint> NavQuery<'_, V> {
    // Return owner-local coordinates for tracing and planning. Never feed an
    // untrusted key to the fast indexed paths before checking both owners.
    pub(super) fn local_location(
        &self,
        location: SurfaceLocation<V>,
        local: Option<IslandId>,
        f: &NavQueryFilter,
    ) -> Option<SurfaceLocation<V>> {
        let root = &self.0.root;
        let SurfaceLocation { key, point } = location;
        let island = root.islands.get(&key.island)?;
        if island.incarnation != key.incarnation
            || local.is_some_and(|id| id != key.island)
            || !point.xyz().is_finite()
        {
            return None;
        }
        let tile = root.tiles.get(&key.tile_key())?;
        let face = tile.resolve_face(key)?;
        if !root.allowed(key, f) {
            return None;
        }
        let pose = if local.is_some() {
            IslandPose::default()
        } else {
            island.pose
        };
        let p = pose.world_to_local(point);
        let (h, v) = pose.roundtrip_error_bound(point);
        if !p.xyz().is_finite() || !h.is_finite() || !v.is_finite() {
            return None;
        }
        let q = horizontal_foot(p.plane(), tile.points(face).map(V::plane), h)?;
        let y = tile.height_at(face, q.x, q.y)?;
        if (p.xyz().y - y).abs() > f.profile.max_climb() + v {
            return None;
        }
        Some(SurfaceLocation {
            key,
            point: V::from_xyz(DVec3::new(q.x, y, q.y)),
        })
    }
    /// Validate the occupant, logical face, mask, profile and area before
    /// lifting a world point within the profile's climb limit.
    pub fn validate_location(
        &self,
        location: SurfaceLocation<V>,
        filter: impl Borrow<NavQueryFilter>,
    ) -> Option<SurfaceLocation<V>> {
        let mut hit = self.local_location(location, None, filter.borrow())?;
        hit.point = self.0.root.frame(hit.key.island).local_to_world(hit.point);
        hit.point.xyz().is_finite().then_some(hit)
    }
    /// Query one island using local coordinates and return a local point.
    /// No transform tolerance is applied.
    pub fn nearest_surface_on_island(
        &self,
        island: IslandId,
        point: V,
        extents: V,
        filter: impl Borrow<NavQueryFilter>,
    ) -> Option<SurfaceProjection<V>> {
        let hit =
            self.0
                .root
                .nearest(point, extents, Some(filter.borrow()), false, Some(island))?;
        Some(SurfaceProjection {
            key: hit.key,
            point: hit.point,
            distance_squared: hit.distance_squared,
            area: hit.area,
        })
    }
    /// Find the closest point within inclusive world half-extents. Ties use cost then logical key.
    pub fn nearest_surface(
        &self,
        point: V,
        extents: V,
        filter: impl Borrow<NavQueryFilter>,
    ) -> Option<SurfaceProjection<V>> {
        let hit = self
            .0
            .root
            .nearest(point, extents, Some(filter.borrow()), false, None)?;
        Some(SurfaceProjection {
            key: hit.key,
            point: self.0.root.frame(hit.key.island).local_to_world(hit.point),
            distance_squared: hit.distance_squared,
            area: hit.area,
        })
    }
}

impl<V: SurfacePoint> NavQuery<'_, V> {
    /// Collect the admitted fan of the closest world projection, in logical
    /// order. Follow only reciprocal openings containing the winning point.
    /// Area exclusions omit individual faces without splitting a vertex fan.
    /// Ignore the output on capacity failure.
    pub fn collect_incident_surfaces(
        &self,
        point: V,
        search_extents: V,
        filter: impl Borrow<NavQueryFilter>,
        out: &mut [SurfaceProjection<V>],
    ) -> Result<usize, QueryCapacityError> {
        let f = filter.borrow();
        let root = &self.0.root;
        let Some(hit) = root.nearest(point, search_extents, Some(f), false, None) else {
            return Ok(0);
        };
        let p = hit.point.plane();
        let world = root.frame(hit.key.island).local_to_world(hit.point);
        let mut count = 0;
        let mut record = |key: SurfaceKey| -> Result<(), QueryCapacityError> {
            if root.allowed(key, f) {
                *out.get_mut(count).ok_or(QueryCapacityError)? = SurfaceProjection {
                    key,
                    point: world,
                    distance_squared: hit.distance_squared,
                    area: self.0.effective_area(key).unwrap(),
                };
                count += 1;
            }
            Ok(())
        };
        record(hit.key)?;
        // The incident graph has degree at most two. Walk each arm of an
        // open fan, or stop after a single circuit of a closed one.
        let all = NavQueryFilter::all(f.profile);
        let mut closed = false;
        for initial in 0..3 {
            let mut key = hit.key;
            let mut prev = None;
            for _ in 0..root.face_count {
                let tile = &root.tiles[&key.tile_key()];
                let tri = tile.points(tile.index(key)).map(V::plane);
                let next = (0..3).find_map(|side| {
                    if prev.is_none() && side != initial {
                        return None;
                    }
                    let (a, b) = (tri[side], tri[(side + 1) % 3]);
                    let portal = root.portal(key, side as u8, &all)?;
                    if Some(portal.dest) == prev || !portal.admits_point(a, b, p) {
                        return None;
                    }
                    let other = &root.tiles[&portal.dest.tile_key()];
                    let y = other.height_at(other.index(portal.dest), p.x, p.y)?;
                    (y == hit.point.xyz().y).then_some(portal.dest)
                });
                let Some(dest) = next else { break };
                if dest == hit.key {
                    closed = true;
                    break;
                }
                record(dest)?;
                prev = Some(key);
                key = dest;
            }
            if closed {
                break;
            }
        }
        out[..count].sort_unstable_by_key(|h| h.key);
        Ok(count)
    }
}
