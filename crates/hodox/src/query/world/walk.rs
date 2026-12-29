use super::*;
use crate::{
    hash::CanonicalHasher,
    math::{
        compare_intersection_parameter, determinant_pair, flat, interpolate, orient,
        project_segment, safe_normal, safe_ratio,
    },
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
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type NavRaycastResult2d = NavRaycastResult<verim::DVec2>;
/// Spatial trace result.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type NavRaycastResult3d = NavRaycastResult<DVec3>;

/// Caller storage cannot hold all matching query results.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueryCapacityError;

/// Checked avoidance input in the batch's local binary32 frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RebasedWall {
    /// Distinct horizontal endpoints in the original winding.
    pub ends: [verim::Vec2; 2],
    /// Ordered vertical bounds relative to the batch origin.
    pub height_span: [f32; 2],
    /// Clearance convention inherited from the source wall.
    pub clearance: WallClearanceConvention,
}

/// Directed wall with traversable space on the left in XY or XZ.
///
/// Use [`Self::try_rebase_f32`] to keep [`Self::clearance`] with each
/// fragment when converting to a local avoidance batch.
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
    /// Reject overflow, invalid spans and segments collapsed by narrowing.
    pub fn try_rebase_f32(&self, batch_origin: V) -> Option<RebasedWall> {
        let ends = self.rebased_ends_f32(batch_origin);
        let height_span = self.rebased_height_span_f32(batch_origin.xyz().y);
        (ends.iter().all(|p| p.is_finite())
            && ends[0] != ends[1]
            && height_span.iter().all(|v| v.is_finite())
            && height_span[0] <= height_span[1]
            && self.height_span[0] <= self.height_span[1])
            .then_some(RebasedWall {
                ends,
                height_span,
                clearance: self.clearance,
            })
    }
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
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type NavWallSegment2d = NavWallSegment<verim::DVec2>;
/// Spatial boundary fragment.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type NavWallSegment3d = NavWallSegment<DVec3>;

fn normal<V: SurfacePoint>(a: V, b: V) -> V {
    V::from_xyz(safe_normal(a.plane(), b.plane()))
}

pub(super) fn local_bounds<V: SurfacePoint>(
    pose: IslandPose<V>,
    bounds_min: V,
    bounds_max: V,
) -> (DVec3, DVec3) {
    let (min, max) = (bounds_min.xyz(), bounds_max.xyz());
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
    let error = pose
        .roundtrip_extents(bounds_min)
        .max(pose.roundtrip_extents(bounds_max));
    (lo.xyz() - error, hi.xyz() + error)
}

fn intersects(a: DVec3, b: DVec3, min: DVec3, max: DVec3) -> bool {
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    for i in 0..3 {
        let p = a.to_array()[i];
        let q = b.to_array()[i];
        let (l, h) = (min.to_array()[i], max.to_array()[i]);
        if p == q {
            if p < l || p > h {
                return false;
            }
        } else {
            let parameter = |x: f64| {
                if (q - p).is_finite() && (x - p).is_finite() {
                    (x - p) / (q - p)
                } else {
                    (x * 0.5 - p * 0.5) / (q * 0.5 - p * 0.5)
                }
            };
            let u = parameter(l);
            let v = parameter(h);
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
    pub(super) fn identity(&self, edge: u8, index: usize) -> SurfaceCrossing {
        let seam = self.border.map(|(id, _)| match id {
            PortalId::Seam(id, _) => (IslandId(0), id),
            PortalId::IslandSeam(island, id, _) => (island, id),
            PortalId::Segment(key, ..) => key,
            PortalId::Link(_) => unreachable!(),
        });
        SurfaceCrossing {
            edge,
            seam,
            interval: self.intervals[index],
        }
    }
    pub(super) fn interval(&self, t: f64) -> Option<usize> {
        let i = self.intervals.partition_point(|span| span[1] < t);
        self.intervals.get(i).filter(|span| span[0] <= t).map(|_| i)
    }
    pub(super) fn admits_point(&self, mut a: DVec2, mut b: DVec2, p: DVec2) -> bool {
        if self.reverse {
            core::mem::swap(&mut a, &mut b);
        }
        self.interval(project_segment(flat(p), flat(a), flat(b)))
            .is_some()
    }
    pub(super) fn crossing_interval(
        &self,
        from: DVec2,
        to: DVec2,
        a: DVec2,
        b: DVec2,
    ) -> Option<usize> {
        let (a, b) = if self.reverse { (b, a) } else { (a, b) };
        let cmp = |threshold| compare_intersection_parameter(from, to, a, b, threshold);
        let i = self.intervals.partition_point(|span| cmp(span[1]).is_gt());
        self.intervals
            .get(i)
            .filter(|span| cmp(span[0]).is_ge())
            .map(|_| i)
    }
}

pub(super) struct FanExit {
    pub key: SurfaceKey,
    pub clockwise: bool,
    pub wall: Option<usize>,
}

/// Solid complement of the admitted intervals, in the owner's winding.
pub(super) fn fragments(
    a: DVec3,
    b: DVec3,
    portal: Option<Portal<'_>>,
) -> impl Iterator<Item = (usize, [DVec3; 2])> {
    let reverse = portal.is_some_and(|p| p.reverse);
    let spans = portal.map_or(&[][..], |p| p.intervals);
    let [u, v] = if reverse { [b, a] } else { [a, b] };
    (0..=spans.len()).filter_map(move |fragment| {
        let i = if reverse {
            spans.len() - fragment
        } else {
            fragment
        };
        let start = if i == 0 { 0. } else { spans[i - 1][1] };
        let end = spans.get(i).map_or(1., |s| s[0]);
        if start >= end {
            return None;
        }
        let at = |t| u * (1. - t) + v * t;
        Some((
            fragment,
            if reverse {
                [at(end), at(start)]
            } else {
                [at(start), at(end)]
            },
        ))
    })
}

impl<V: SurfacePoint> NavSnapshot<V> {
    // At a vertex, the incident faces form a ring or an open fan. Explore
    // both directions from the current face, crossing only admitted edges
    // that contain the vertex. Coincident disconnected fans stay separate.
    pub(super) fn vertex_exit(
        &self,
        start: SurfaceKey,
        vertex: DVec2,
        target: DVec2,
        f: &NavQueryFilter,
        mut charge: impl FnMut() -> Option<()>,
    ) -> Option<FanExit> {
        let mut best: Option<FanExit> = None;
        let mut wall: Option<FanExit> = None;
        for clockwise in [true, false] {
            let mut key = start;
            for _ in 0..self.face_count {
                if key != start {
                    charge()?;
                }
                let tile = &self.tiles[&key.tile_key()];
                let points = tile.points(tile.index(key)).map(V::plane);
                let i = points
                    .iter()
                    .position(|&p| p == vertex)
                    .expect("validated reciprocal vertex");
                let left = orient(vertex, points[(i + 1) % 3], target);
                let right = orient(points[(i + 2) % 3], vertex, target);
                if left >= 0. && right >= 0. {
                    if best.as_ref().is_none_or(|e| key < e.key) {
                        best = Some(FanExit {
                            key,
                            clockwise,
                            wall: None,
                        });
                    }
                    break;
                }
                let side = if clockwise { i } else { (i + 2) % 3 };
                let portal = self.portal(key, side as u8, f).filter(|p| {
                    p.interval(if clockwise == p.reverse { 1. } else { 0. })
                        .is_some()
                });
                let Some(portal) = portal else {
                    let candidate = (key, side);
                    let leaving = if clockwise { left } else { right } < 0.;
                    if leaving
                        && wall
                            .as_ref()
                            .is_none_or(|prior| candidate < (prior.key, prior.wall.unwrap()))
                    {
                        wall = Some(FanExit {
                            key,
                            clockwise,
                            wall: Some(side),
                        });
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
        best.or(wall)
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

// Project onto the supporting line beyond the segment. Both endpoints
// must already be within the pose's round-trip error of that line.
fn aligned_end(a: DVec2, b: DVec2, from: DVec2, to: DVec2, error: f64) -> Option<DVec2> {
    let foot = |p| {
        let t = project_segment(flat(p), flat(a), flat(b));
        let q = interpolate(flat(a), flat(b), t);
        DVec2::new(q.x, q.z)
    };
    let start = foot(from);
    if !start.is_finite() || (start - from).abs().to_array().iter().any(|&x| x > error) {
        return None;
    }
    let q = foot(to);
    let delta = (q - to).abs();
    (q.is_finite() && delta.x.max(delta.y) <= error && orient(a, b, q) >= 0.).then_some(q)
}

// A one-ULP face can have no representable interior. Bisect along the
// original segment, retaining only candidates that bind to this component.
fn retreat<V: SurfacePoint>(
    from: DVec2,
    p: DVec2,
    tri: [DVec2; 3],
    lift: impl Fn(DVec2) -> V,
    stays: impl Fn(V) -> bool,
) -> Option<V> {
    let candidate = |q| {
        projection::horizontal_foot(q, tri, 0.)
            .map(&lift)
            .filter(|&v| stays(v))
    };
    let mut best = candidate(from);
    // Positive binary64 bit patterns are monotone. Search representable
    // fractions directly, including the subnormal range next to the start.
    let (mut low, mut high) = (0, 1f64.to_bits());
    while high - low > 1 {
        let mid = low + (high - low) / 2;
        let q = interpolate(flat(from), flat(p), f64::from_bits(mid));
        let q = DVec2::new(q.x, q.z);
        if let Some(q) = projection::horizontal_foot(q, tri, 0.) {
            let v = lift(q);
            if !stays(v) {
                high = mid;
                continue;
            }
            best = Some(v);
        }
        // The ray may enter this face after leaving the origin face.
        low = mid;
    }
    if best.is_some() {
        return best;
    }
    // Rounding both coordinates together can skip a usable neighbor.
    let near = |x: f64, toward: f64| {
        if x < toward {
            x.next_up()
        } else if x > toward {
            x.next_down()
        } else {
            x
        }
    };
    let adjacent = DVec2::new(near(p.x, from.x), near(p.y, from.y));
    [
        DVec2::new(adjacent.x, p.y),
        DVec2::new(p.x, adjacent.y),
        adjacent,
    ]
    .into_iter()
    .find_map(candidate)
}

// Both tracing and motion must decide vertex incidence and interval membership
// against the original run, before rounding a contact onto the new face.
pub(super) fn exit_side(
    points: [DVec2; 3],
    from: DVec2,
    to: DVec2,
) -> Option<(usize, Option<DVec2>)> {
    (0..3).find_map(|side| {
        let (a, b) = (points[side], points[(side + 1) % 3]);
        if orient(a, b, to) >= 0. {
            return None;
        }
        let left = orient(from, to, a);
        let right = orient(from, to, b);
        if left > 0. || right < 0. || left == right {
            return None;
        }
        let vertex = if left == 0. {
            Some(a)
        } else if right == 0. {
            Some(b)
        } else {
            None
        };
        Some((side, vertex))
    })
}

// Horizontal trace in the owner frame. Lift only the final point and use
// the incident face's winding for both containment and the wall normal.
struct TraceEnd {
    key: SurfaceKey,
    point: DVec2,
    wall: Option<usize>,
    t: f64,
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
                let (lo, hi) = local_bounds(pose, bounds_min, bounds_max);
                (lo, hi, (pose, V::from_xyz(lo), V::from_xyz(hi)))
            },
            |_, coord, tile, (pose, lo, hi)| {
                if tile.profile() != f.profile {
                    return true;
                }
                tile.visit_candidates(lo, hi, |face| {
                    if count > out.len()
                        || root.masked(coord, face)
                        || !f.areas.contains(root.effective_area_by_index(coord, face))
                    {
                        return;
                    }
                    let key = root.key(coord, face);
                    let points = tile.points(face);
                    for edge in 0..3u8 {
                        let a = points[edge as usize];
                        let b = points[(edge as usize + 1) % 3];
                        let portal = root.portal(key, edge, f);
                        for (fragment, ends) in fragments(a.xyz(), b.xyz(), portal) {
                            let [p, q] = ends.map(|v| pose.local_to_world(V::from_xyz(v)).xyz());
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
    /// At coincident walls or overlapping sheets, `position` may retreat to
    /// keep a follow-up trace on the same component. `t` still measures the
    /// original intersection. Use [`Self::nav_raycast_from`] for exact contact
    /// with an explicit face identity.
    pub fn nav_raycast(
        &self,
        start: V,
        end: V,
        filter: impl Borrow<NavQueryFilter>,
    ) -> NavRaycastResult<V> {
        self.ray(None, None, start, end, filter.borrow())
    }
    /// Trace a local segment on one island, returning local position and normal.
    pub fn nav_raycast_on_island(
        &self,
        island: IslandId,
        start: V,
        end: V,
        filter: impl Borrow<NavQueryFilter>,
    ) -> NavRaycastResult<V> {
        self.ray(Some(island), None, start, end, filter.borrow())
    }
    /// Trace from a validated logical face in world space. The returned
    /// `last` identifies the contact even when multiple faces coincide.
    pub fn nav_raycast_from(
        &self,
        start: SurfaceLocation<V>,
        end: V,
        filter: impl Borrow<NavQueryFilter>,
    ) -> NavRaycastResult<V> {
        self.ray(None, Some(start.key), start.point, end, filter.borrow())
    }
    /// Trace from an explicit face on one island in island-local coordinates.
    pub fn nav_raycast_from_on_island(
        &self,
        island: IslandId,
        start: SurfaceLocation<V>,
        end: V,
        filter: impl Borrow<NavQueryFilter>,
    ) -> NavRaycastResult<V> {
        self.ray(
            Some(island),
            Some(start.key),
            start.point,
            end,
            filter.borrow(),
        )
    }
    fn ray(
        &self,
        local: Option<IslandId>,
        requested: Option<SurfaceKey>,
        start: V,
        end: V,
        f: &NavQueryFilter,
    ) -> NavRaycastResult<V> {
        use NavRaycastOutcome::*;
        let root = &self.0.root;
        let result = NavRaycastResult {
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
        let origin = match requested {
            Some(key) => self.local_location(SurfaceLocation { key, point: start }, local, f),
            None => root
                .nearest(start, extents, Some(f), true, local)
                .map(|a| SurfaceLocation {
                    key: a.key,
                    point: a.point,
                }),
        };
        let Some(anchor) = origin else {
            return result;
        };
        let pose = if local.is_some() {
            IslandPose::default()
        } else {
            root.frame(anchor.key.island)
        };
        let from = anchor.point.plane();
        let to = pose.world_to_local(end).plane();
        if !to.is_finite() {
            return result;
        }
        let (error, _) = pose.roundtrip_error_bound(end);
        let mut trace = self.trace(anchor.key, from, to, f);
        // A transformed collinear ray can round out through the wall before
        // reaching the next face. Retry from the original start so all
        // intervening portals are checked against one consistent segment.
        // A collinear correction may finish just beyond the last vertex.
        // Allow a second pass to recover that endpoint on the reached face.
        for _ in 0..2 {
            let Some(i) = trace.wall else {
                break;
            };
            if error == 0. || !error.is_finite() {
                break;
            }
            let owner = &root.tiles[&trace.key.tile_key()];
            let points = owner.points(owner.index(trace.key)).map(V::plane);
            let (a, b) = (points[i], points[(i + 1) % 3]);
            let matches = |q: &DVec2| {
                let world = pose.local_to_world(V::from_xyz(flat(*q))).plane();
                // With no rotation a corrected endpoint must reproduce the
                // input exactly. A rotated foot also rounds in both axes.
                let local_error = 8. * f64::EPSILON * q.x.abs().max(q.y.abs());
                world == end.plane()
                    || (pose.yaw_rad != 0.
                        && world
                            .to_array()
                            .into_iter()
                            .zip(end.plane().to_array())
                            .all(|(x, y)| (x - y).abs() <= local_error + f64::EPSILON * y.abs()))
            };
            let corrected = projection::horizontal_foot(to, points, error)
                .filter(matches)
                .or_else(|| aligned_end(a, b, from, to, error).filter(matches));
            let Some(q) = corrected else {
                break;
            };
            trace = self.trace(anchor.key, from, q, f);
        }
        let TraceEnd {
            key,
            point,
            wall,
            t,
        } = trace;
        let tile = &root.tiles[&key.tile_key()];
        let face = tile.index(key);
        let tri = tile.points(face).map(V::plane);
        let p = projection::on_face(point, tri, wall);
        let lift = |p: DVec2| {
            let y = tile
                .height_at(face, p.x, p.y)
                .expect("finite height on a validated face");
            pose.local_to_world(V::from_xyz(DVec3::new(p.x, y, p.y)))
        };
        let mut position = lift(p);
        // Even a strictly interior point can coincide with another sheet.
        // Only coordinate-based callers need a continuation that rebinds.
        if requested.is_none() {
            let stays = |q: V| {
                let Some(next) = root.nearest(q, extents, Some(f), true, local) else {
                    return false;
                };
                next.key == key
                    || (0..3).any(|i| {
                        wall != Some(i)
                            && root.portal(key, i as u8, f).is_some_and(|portal| {
                                portal.dest == next.key
                                    && portal.admits_point(
                                        tri[i],
                                        tri[(i + 1) % 3],
                                        next.point.plane(),
                                    )
                            })
                    })
            };
            if !stays(position) {
                let inward = projection::inward(p, tri)
                    .map(lift)
                    .find(|&q| q != position && stays(q));
                position = inward
                    .or_else(|| retreat(from, p, tri, lift, stays))
                    .unwrap_or(start);
            }
        }
        let normal = wall.map_or_else(V::default, |i| {
            let vertices = tile.points(face);
            pose.local_dir_to_world(normal(vertices[i], vertices[(i + 1) % 3]))
        });
        NavRaycastResult {
            outcome: if wall.is_some() { Hit } else { Clear },
            position,
            normal,
            t,
            last: Some(key),
        }
    }
    fn trace(&self, mut key: SurfaceKey, from: DVec2, to: DVec2, f: &NavQueryFilter) -> TraceEnd {
        let root = &self.0.root;
        let mut entry = 0.;
        // Convex faces have a single ray interval. Vertex fans may consume several
        // portals at the same t, but a non-overlapping walk cannot revisit a face.
        let mut remaining = root.face_count;
        loop {
            let tile = &root.tiles[&key.tile_key()];
            let points = tile.points(tile.index(key)).map(V::plane);
            let Some((side, vertex)) = exit_side(points, from, to) else {
                return TraceEnd {
                    key,
                    point: to,
                    wall: None,
                    t: 1.,
                };
            };
            let (a, b) = (points[side], points[(side + 1) % 3]);
            let [initial, finish] = determinant_pair([a, b, from], [a, b, to]);
            let t = safe_ratio(initial, finish).clamp(entry, 1.);
            let next = if let Some(vertex) = vertex {
                let exit = root
                    .vertex_exit(key, vertex, to, f, || Some(()))
                    .expect("a closed fan covers every direction");
                if exit.wall.is_some() {
                    return TraceEnd {
                        key: exit.key,
                        point: vertex,
                        wall: exit.wall,
                        t,
                    };
                }
                Some(exit.key)
            } else {
                root.portal(key, side as u8, f).and_then(|portal| {
                    // Measure directly from A, even when B's local parameter rounds to 1.
                    portal
                        .crossing_interval(from, to, a, b)
                        .map(|_| portal.dest)
                })
            };
            if let Some(dest) = next
                && remaining > 1
            {
                remaining -= 1;
                key = dest;
                entry = t;
                continue;
            }
            return TraceEnd {
                key,
                point: {
                    let q = interpolate(flat(from), flat(to), t);
                    DVec2::new(q.x, q.z)
                },
                wall: Some(side),
                t,
            };
        }
    }
}
