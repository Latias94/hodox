use super::*;
use crate::{
    hash::CanonicalHasher,
    math::{orient, sqrt_f64},
    query::NavRaycastOutcome,
};
use core::borrow::Borrow;
use verim::{DVec2, DVec3};

/// Trace on connected sheets in the input frame (world or island-local).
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
///
/// Keep [`Self::clearance`] with each fragment. For a local avoidance batch,
/// pair [`Self::rebased_ends_f32`] with [`Self::rebased_height_span_f32`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NavWallSegment<V> {
    /// Stable identity of this boundary fragment.
    pub wall_id: u64,
    /// Incident walkable face.
    pub key: SurfaceKey,
    /// Side in normalized face winding.
    pub edge: u8,
    /// Endpoints in the collection frame (world or island-local).
    pub ends: [V; 2],
    /// Horizontal blocking normal pointing out of the face.
    pub normal: V,
    /// Minimum and maximum endpoint elevation.
    pub height_span: [f64; 2],
    /// Whether the producer already applied the radius.
    pub clearance: WallClearanceConvention,
    fragment: usize,
}
impl<V: SurfacePoint> NavWallSegment<V> {
    /// Subtract the avoidance batch origin in binary64 before narrowing XY or XZ.
    pub fn rebased_ends_f32(&self, batch_origin: V) -> [verim::Vec2; 2] {
        let origin = batch_origin.plane();
        self.ends.map(|p| {
            let offset = p.plane() - origin;
            let narrow = |v: f64| crate::math::canonicalize_f32(v as f32);
            verim::Vec2::new(narrow(offset.x), narrow(offset.y))
        })
    }
    /// Rebase endpoint elevations in binary64 in the same frame as the batch.
    pub fn rebased_height_span_f32(&self, batch_origin_y: f64) -> [f32; 2] {
        self.height_span
            .map(|y| crate::math::canonicalize_f32((y - batch_origin_y) as f32))
    }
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
fn wall_id(key: SurfaceKey, edge: u8, fragment: usize) -> u64 {
    let mut h = CanonicalHasher::new("hodox.wall.v1");
    h.key(key);
    h.field(&[edge]);
    h.field(&(fragment as u64).to_le_bytes());
    u64::from_le_bytes(*h.finish().first_chunk().unwrap())
}

#[derive(Clone, Copy)]
pub(super) struct Portal<'a> {
    pub dest: SurfaceKey,
    pub intervals: &'a [[f64; 2]],
    pub reverse: bool,
    pub border: Option<(PortalId, u8)>,
}
impl Portal<'_> {
    fn contains(&self, t: f64) -> bool {
        let i = self.intervals.partition_point(|span| span[1] < t);
        self.intervals.get(i).is_some_and(|span| span[0] <= t)
    }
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
                let tile = &self.tiles[&key.tile_key()];
                let points = tile.points(tile.index(key)).map(V::plane);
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
                let side = if clockwise { i } else { (i + 2) % 3 };
                let portal = self
                    .portal(key, side as u8, f)
                    .filter(|p| p.contains(if clockwise == p.reverse { 1. } else { 0. }));
                let Some(portal) = portal else {
                    let candidate = (key, side);
                    let leaving = if clockwise { left } else { right } < 0.;
                    if leaving && wall.is_none_or(|prior| candidate < prior) {
                        wall = Some(candidate);
                    }
                    break;
                };
                let next = portal.dest;
                if next == start {
                    break;
                }
                key = next;
            }
        }
        best.ok_or_else(|| wall.expect("a closed fan covers every direction"))
    }

    // Read one canonical span list for the regional graph, search, rays and walls.
    pub(super) fn portal(
        &self,
        key: SurfaceKey,
        side: u8,
        f: &NavQueryFilter,
    ) -> Option<Portal<'_>> {
        let tile = &self.tiles[&key.tile_key()];
        let face = tile.index(key);
        if self.masked(key.tile_key(), face) {
            return None;
        }
        let portal = if let Some(p) = tile.opposite()[face as usize][side as usize] {
            Portal {
                dest: self.key(key.tile_key(), p / 3),
                intervals: &[[0., 1.]],
                reverse: false,
                border: None,
            }
        } else {
            let border = self.borders.get(&(key.tile_key(), (face, side)))?;
            if border.intervals.is_empty() {
                return None;
            }
            if border.masked {
                return None;
            }
            let (coord, (other, other_side)) = border.other;
            Portal {
                dest: self.key(coord, other),
                intervals: &border.intervals,
                reverse: border.reverse,
                border: Some((PortalId::segment(border), other_side)),
            }
        };
        self.allowed(portal.dest, f).then_some(portal)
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
        self.walls(None, bounds_min, bounds_max, filter.borrow(), out)
    }
    /// Collect only the specified island's walls, with local bounds and output.
    pub fn collect_wall_segments_on_island(
        &self,
        island: IslandId,
        bounds_min: V,
        bounds_max: V,
        filter: impl Borrow<NavQueryFilter>,
        out: &mut [NavWallSegment<V>],
    ) -> Result<usize, QueryCapacityError> {
        self.walls(Some(island), bounds_min, bounds_max, filter.borrow(), out)
    }
    fn walls(
        &self,
        local: Option<IslandId>,
        bounds_min: V,
        bounds_max: V,
        f: &NavQueryFilter,
        out: &mut [NavWallSegment<V>],
    ) -> Result<usize, QueryCapacityError> {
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
        let complete = root.tiles.visit(
            local,
            |id| {
                let pose = if local.is_some() {
                    IslandPose::default()
                } else {
                    root.frame(id)
                };
                let (lo, hi) = if pose.yaw_rad == 0. {
                    (
                        pose.world_to_local(bounds_min),
                        pose.world_to_local(bounds_max),
                    )
                } else {
                    let a = pose.world_to_local(bounds_min).xyz();
                    let b = pose.world_to_local(bounds_max).xyz();
                    let center = a * 0.5 + b * 0.5;
                    let extent = pose.local_extents(max * 0.5 - min * 0.5);
                    (V::from_xyz(center - extent), V::from_xyz(center + extent))
                };
                (lo.xyz(), hi.xyz(), (pose, lo, hi))
            },
            |_, coord, tile, (pose, lo, hi)| {
                if tile.profile() != f.profile {
                    return true;
                }
                tile.visit_candidates(lo, hi, |face| {
                    if count > out.len()
                        || root.masked(coord, face)
                        || !f.areas.contains(tile.areas()[face as usize])
                    {
                        return;
                    }
                    let key = root.key(coord, face);
                    let points = tile.points(face);
                    for edge in 0..3u8 {
                        let a = points[edge as usize];
                        let b = points[(edge as usize + 1) % 3];
                        let portal = root.portal(key, edge, f);
                        let reverse = portal.is_some_and(|p| p.reverse);
                        let spans = portal.map_or(&[][..], |p| p.intervals);
                        let [u, v] = if reverse {
                            [b.xyz(), a.xyz()]
                        } else {
                            [a.xyz(), b.xyz()]
                        };
                        let at = |t| u * (1. - t) + v * t;
                        for fragment in 0..=spans.len() {
                            let i = if reverse {
                                spans.len() - fragment
                            } else {
                                fragment
                            };
                            let start = if i == 0 { 0. } else { spans[i - 1][1] };
                            let end = spans.get(i).map_or(1., |s| s[0]);
                            if start >= end {
                                continue;
                            }
                            let (p, q) = if reverse {
                                (at(end), at(start))
                            } else {
                                (at(start), at(end))
                            };
                            let [p, q] = [p, q].map(|v| pose.local_to_world(V::from_xyz(v)).xyz());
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
                                normal: pose.local_dir_to_world(normal(a, b)),
                                height_span: [p.y.min(q.y), p.y.max(q.y)],
                                clearance: tile.edge_clearance(face, edge),
                            };
                            count += 1;
                        }
                    }
                });
                count <= out.len()
            },
        );
        if !complete {
            return Err(QueryCapacityError);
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
        self.ray(None, start, end, filter.borrow())
    }
    /// Trace a local segment on one island, returning local position and normal.
    pub fn nav_raycast_on_island(
        &self,
        island: IslandId,
        start: V,
        end: V,
        filter: impl Borrow<NavQueryFilter>,
    ) -> NavRaycastResult<V> {
        self.ray(Some(island), start, end, filter.borrow())
    }
    fn ray(
        &self,
        local: Option<IslandId>,
        start: V,
        end: V,
        f: &NavQueryFilter,
    ) -> NavRaycastResult<V> {
        use NavRaycastOutcome::*;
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
        let Some(anchor) = root.nearest(start, extents, Some(f), true, local) else {
            return result;
        };
        let pose = if local.is_some() {
            IslandPose::default()
        } else {
            root.frame(anchor.key.island)
        };
        result.position = anchor.point;
        let mut hit = self.trace(
            anchor.key,
            anchor.point,
            pose.world_to_local(end),
            pose.roundtrip_error_bound(end),
            f,
            result,
        );
        hit.position = pose.local_to_world(hit.position);
        hit.normal = pose.local_dir_to_world(hit.normal);
        hit
    }
    fn trace(
        &self,
        mut key: SurfaceKey,
        start: V,
        end: V,
        error: f64,
        f: &NavQueryFilter,
        mut result: NavRaycastResult<V>,
    ) -> NavRaycastResult<V> {
        use NavRaycastOutcome::*;
        let root = &self.0.root;
        let (from, to) = (start.plane(), end.plane());
        let dir = to - from;
        // Convex faces have a single ray interval. Vertex fans may consume several
        // portals at the same t, but a non-overlapping walk cannot revisit a face.
        for _ in 0..root.face_count {
            let tile = &root.tiles[&key.tile_key()];
            let face = tile.index(key);
            let points = tile.points(face);
            result.last = Some(key);
            if error > 0.
                && let Some(q) = projection::horizontal_foot(end.xyz(), points.map(V::xyz), error)
            {
                result.outcome = Clear;
                result.t = 1.;
                result.normal = V::default();
                result.position = V::from_xyz(DVec3::new(
                    q.x,
                    elevation(points.map(V::xyz), DVec2::new(q.x, q.z)),
                    q.z,
                ));
                return result;
            }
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
                let next = if left == 0. || right == 0. {
                    let vertex = if left == 0. { a } else { b };
                    match root.vertex_exit(key, vertex.plane(), to, f) {
                        Ok(destination) => Some(destination),
                        Err((last, index)) => {
                            let owner = &root.tiles[&last.tile_key()];
                            let incident = owner.points(owner.index(last));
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
                    root.portal(key, side, f).and_then(|portal| {
                        // Measure directly from A, even when B's local parameter rounds to 1.
                        let t_canon = if portal.reverse { right } else { -left } / (right - left);
                        portal.contains(t_canon).then_some(portal.dest)
                    })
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
