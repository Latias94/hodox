//! Continuous surface motion. A straight run has a fixed horizontal heading,
//! but a separate lifted length on every face and at each vertical step.
use super::*;
use crate::math::{determinant_pair, flat, interpolate, safe_normal, safe_ratio};
use SurfaceMotionOutcome::*;
use verim::DVec2;

/// Response to a blocked continuous crossing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceMotionMode {
    /// Keep the first contact.
    Stop,
    /// Project the residual movement onto at most four wall tangents.
    Slide,
}
/// A world-space displacement from a specific admitted face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceMotionRequest<V> {
    /// World point and its owner.
    pub start: SurfaceLocation<V>,
    /// Horizontal heading and total world length (including elevation).
    pub displacement: V,
    /// How to respond to a wall.
    pub mode: SurfaceMotionMode,
    /// Work allowance for faces, crossings, fan probes and slides.
    pub budget: QueryBudget,
}
impl<V> SurfaceMotionRequest<V> {
    /// Stop at first contact.
    pub fn stop(start: SurfaceLocation<V>, displacement: V, budget: QueryBudget) -> Self {
        Self {
            start,
            displacement,
            mode: SurfaceMotionMode::Stop,
            budget,
        }
    }
    /// Slide along blocking walls.
    pub fn slide(start: SurfaceLocation<V>, displacement: V, budget: QueryBudget) -> Self {
        Self {
            mode: SurfaceMotionMode::Slide,
            ..Self::stop(start, displacement, budget)
        }
    }
}
/// Planar motion request.
#[cfg(feature = "2d")]
pub type SurfaceMotionRequest2d = SurfaceMotionRequest<DVec2>;
/// Motion request on an elevated sheet.
#[cfg(feature = "3d")]
pub type SurfaceMotionRequest3d = SurfaceMotionRequest<DVec3>;

/// Exact opening used to enter the next face. The source is the preceding visit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceCrossing {
    /// Normalized source half-edge, in `0..3`.
    pub edge: u8,
    /// Island and border for a tile cut, absent on an interior edge.
    pub seam: Option<SeamKey>,
    /// Inclusive span in the canonical seam parameter domain.
    pub interval: [f64; 2],
}
/// One face in a continuous walk, including zero-length vertex crossings.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct SurfaceVisit {
    /// Logical face reached.
    pub surface: SurfaceKey,
    /// Absent only for the initial face.
    pub entered_via: Option<SurfaceCrossing>,
}
/// Reason a bounded displacement ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceMotionOutcome {
    /// The unobstructed request finished.
    Complete,
    /// A boundary or a step beyond the residual length stopped movement.
    StoppedAtWall,
    /// Contact in slide mode, including a tangent that stalled.
    SlidToStop,
    /// No work left. The recorded prefix is still usable.
    BudgetExhausted,
    /// The next face did not fit in the visit slice.
    ScratchTooSmall,
    /// The start was invalid or the displacement unrepresentable.
    InvalidStart,
}
/// Result of moving without taking any host-managed traversal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceMotionResult<V> {
    /// Termination reason.
    pub outcome: SurfaceMotionOutcome,
    /// Last reached world location. Ignore on invalid input.
    pub location: SurfaceLocation<V>,
    /// Written prefix of the supplied visits.
    pub visited_count: usize,
    /// Last blocking fragment in world space.
    pub hit_wall: Option<[V; 2]>,
    /// Outward horizontal normal in world space.
    pub wall_normal: Option<V>,
    /// Requested length less actual surface travel, including rejected motion.
    pub remaining_distance: f64,
}

fn magnitude(v: DVec3) -> f64 {
    let len = v.length();
    if len.is_normal() {
        return len;
    }
    let m = v.x.abs().max(v.y.abs()).max(v.z.abs());
    if m == 0. {
        return len;
    }
    (v / m).length() * m
}

struct Walk<'a, V> {
    view: &'a NavView<V>,
    filter: &'a NavQueryFilter,
    budget: QueryBudget,
    visits: &'a mut [SurfaceVisit],
    result: &'a mut SurfaceMotionResult<V>,
    local: SurfaceLocation<V>,
    // Tangent projection can discard part of the remaining distance.
    allowance: f64,
}
impl<V: SurfacePoint> Walk<'_, V> {
    fn charge(&mut self) -> Result<(), SurfaceMotionOutcome> {
        self.budget.charge().map_err(|_| BudgetExhausted)
    }
    // Measure the two representable world endpoints. In particular, local
    // progress on a distant deck may round away or leave the lifted plane.
    fn step_length(&self, key: SurfaceKey, end: DVec3) -> Option<f64> {
        let pose = self.view.root.frame(key.island);
        let point = pose.local_to_world(V::from_xyz(end));
        if key.island != IslandId(0) {
            self.view
                .query()
                .validate_location(SurfaceLocation { key, point }, self.filter)?;
        }
        let delta = point.xyz() - pose.local_to_world(self.local.point).xyz();
        let length = magnitude(delta);
        length.is_finite().then_some(length)
    }
    fn approach(&mut self, end: DVec3) -> bool {
        let key = self.local.key;
        let Some(length) = self.step_length(key, end) else {
            return false;
        };
        if length <= self.allowance {
            if length == 0. && end != self.local.point.xyz() {
                return false;
            }
            self.travel(end, length);
            return self.allowance > 0.;
        }
        let tile = &self.view.root.tiles[&key.tile_key()];
        let face = tile.index(key);
        let start = self.local.point.xyz();
        let mut best = (start, 0.);
        // Positive binary64 bit patterns are ordered. Search the entire
        // representable interval, including very small fractions.
        let (mut lo, mut hi) = (0u64, 1f64.to_bits());
        let mut t = self.allowance / length;
        while hi - lo > 1 {
            let q = interpolate(start, end, t);
            let candidate = projection::lift(tile, face, DVec2::new(q.x, q.z));
            if let Some(actual) = self
                .step_length(key, candidate)
                .filter(|&d| d <= self.allowance)
            {
                if actual > best.1 {
                    best = (candidate, actual);
                }
                if actual == self.allowance {
                    break;
                }
                lo = t.to_bits();
            } else {
                hi = t.to_bits();
            }
            t = f64::from_bits(lo + (hi - lo) / 2);
        }
        self.travel(best.0, best.1);
        false
    }
    fn travel(&mut self, point: DVec3, length: f64) {
        self.allowance = (self.allowance - length).max(0.);
        self.result.remaining_distance = (self.result.remaining_distance - length).max(0.);
        self.local.point = V::from_xyz(point);
    }
    fn cross(
        &mut self,
        side: u8,
        portal: walk::Portal<'_>,
        index: usize,
        p: DVec2,
    ) -> Result<(), SurfaceMotionOutcome> {
        self.charge()?;
        let tile = &self.view.root.tiles[&portal.dest.tile_key()];
        let landing = projection::lift(tile, tile.index(portal.dest), p);
        let step = self
            .step_length(portal.dest, landing)
            .ok_or(StoppedAtWall)?;
        if step > self.allowance {
            return Err(StoppedAtWall);
        }
        let i = self.result.visited_count;
        if i == self.visits.len() {
            return Err(ScratchTooSmall);
        }
        self.charge()?;
        self.visits[i] = SurfaceVisit {
            surface: portal.dest,
            entered_via: Some(portal.identity(side, index)),
        };
        self.result.visited_count += 1;
        self.local.key = portal.dest;
        self.travel(landing, step);
        Ok(())
    }
    // Choose the same exit as a raycast, then replay that direction to retain
    // every half-edge, even when several portals meet at one vertex.
    fn fan(&mut self, vertex: DVec2, to: DVec2) -> Result<Option<usize>, SurfaceMotionOutcome> {
        let exit = self
            .view
            .root
            .vertex_exit(self.local.key, vertex, to, self.filter, || {
                self.budget.charge().ok()
            })
            .ok_or(BudgetExhausted)?;
        while self.local.key != exit.key {
            let key = self.local.key;
            let tile = &self.view.root.tiles[&key.tile_key()];
            let i = tile
                .points(tile.index(key))
                .iter()
                .position(|p| p.plane() == vertex)
                .ok_or(StoppedAtWall)?;
            let side = if exit.clockwise { i } else { (i + 2) % 3 } as u8;
            let portal = self
                .view
                .root
                .portal(key, side, self.filter)
                .ok_or(StoppedAtWall)?;
            let index = portal
                .interval(if exit.clockwise == portal.reverse {
                    1.
                } else {
                    0.
                })
                .ok_or(StoppedAtWall)?;
            self.cross(side, portal, index, vertex)?;
        }
        Ok(exit.wall)
    }
    fn run(
        &mut self,
        displacement: DVec2,
        mode: SurfaceMotionMode,
    ) -> Result<(), SurfaceMotionOutcome> {
        self.charge()?;
        let mut from = self.local.point.plane();
        let mut to = from + displacement;
        let mut heading = displacement.normalize_or_zero();
        let mut slides = 0;
        let mut last_contact = None;
        while self.allowance > 0. && heading != DVec2::ZERO {
            let key = self.local.key;
            let tile = &self.view.root.tiles[&key.tile_key()];
            let face = tile.index(key);
            let tri = tile.points(face).map(V::plane);
            if !to.is_finite() {
                return Err(InvalidStart);
            }
            let exit = walk::exit_side(tri, from, to);
            let p = match exit {
                None => to,
                Some((_, Some(vertex))) => vertex,
                Some((side, None)) => {
                    let (a, b) = (tri[side], tri[(side + 1) % 3]);
                    let [x, y] = determinant_pair([from, to, a], [from, to, b]);
                    let q = interpolate(flat(a), flat(b), safe_ratio(x, y).clamp(0., 1.));
                    DVec2::new(q.x, q.z)
                }
            };
            let end = projection::lift(tile, face, p);
            if !self.approach(end) {
                break;
            }
            let Some((side, vertex)) = exit else { break };
            let wall = if let Some(vertex) = vertex {
                let Some(side) = self.fan(vertex, to)? else {
                    continue;
                };
                side
            } else {
                if let Some(portal) = self.view.root.portal(key, side as u8, self.filter)
                    && let Some(index) =
                        portal.crossing_interval(from, to, tri[side], tri[(side + 1) % 3])
                {
                    self.cross(side as u8, portal, index, p)?;
                    continue;
                }
                side
            };
            let key = self.local.key;
            let pose = self.view.root.frame(key.island);
            let tile = &self.view.root.tiles[&key.tile_key()];
            let points = tile.points(tile.index(key));
            let (a, b) = (points[wall], points[(wall + 1) % 3]);
            let portal = self.view.root.portal(key, wall as u8, self.filter);
            let ends = walk::fragments(a.xyz(), b.xyz(), portal)
                .min_by(|(_, x), (_, y)| {
                    let dist = |&[a, b]: &[DVec3; 2]| {
                        let p = self.local.point.xyz();
                        (interpolate(a, b, crate::math::project_segment(p, a, b).clamp(0., 1.)) - p)
                            .length()
                    };
                    dist(x).total_cmp(&dist(y))
                })
                .map_or([a.xyz(), b.xyz()], |(_, e)| e);
            self.result.hit_wall = Some(ends.map(|v| pose.local_to_world(V::from_xyz(v))));
            self.result.wall_normal =
                Some(pose.local_dir_to_world(V::from_xyz(safe_normal(a.plane(), b.plane()))));
            if mode == SurfaceMotionMode::Stop {
                return Err(StoppedAtWall);
            }
            if slides == 4 || last_contact == Some(self.local.point) {
                break;
            }
            self.charge()?;
            let tangent = (b.xyz() - a.xyz()).normalize_or_zero();
            let normal = tile.normal(tile.index(key));
            let mut direction = flat(heading);
            direction.y = -direction.dot(normal) / normal.y;
            let along = direction.normalize_or_zero().dot(tangent).clamp(-1., 1.);
            if !along.is_finite() || along.abs() <= f64::EPSILON {
                break;
            }
            self.allowance *= along.abs();
            heading = (b.plane() - a.plane()).normalize_or_zero() * along.signum();
            from = self.local.point.plane();
            to = from + heading * self.allowance;
            last_contact = Some(self.local.point);
            slides += 1;
        }
        if self.result.hit_wall.is_some() || self.result.remaining_distance > 0. {
            Err(if mode == SurfaceMotionMode::Slide {
                SlidToStop
            } else {
                StoppedAtWall
            })
        } else {
            Ok(())
        }
    }
}
impl<V: SurfacePoint> NavQuery<'_, V> {
    /// Walk a displacement on the start sheet, spending length on lifted face
    /// segments and vertical steps. No link is followed. The visit slice is
    /// sufficient working storage, even with an empty [`QueryScratch`].
    pub fn move_along_surface(
        &self,
        request: SurfaceMotionRequest<V>,
        filter: impl Borrow<NavQueryFilter>,
        _scratch: &mut QueryScratch,
        visited_out: &mut [SurfaceVisit],
    ) -> SurfaceMotionResult<V> {
        let f = filter.borrow();
        let mut result = SurfaceMotionResult {
            outcome: InvalidStart,
            location: SurfaceLocation {
                key: request.start.key,
                point: if request.start.point.xyz().is_finite() {
                    canonical_point(request.start.point)
                } else {
                    V::default()
                },
            },
            visited_count: 0,
            hit_wall: None,
            wall_normal: None,
            remaining_distance: 0.,
        };
        let Some(local) = self.local_location(request.start, None, f) else {
            return result;
        };
        let pose = self.0.root.frame(local.key.island);
        let distance = magnitude(request.displacement.xyz());
        if !distance.is_finite() {
            return result;
        }
        let world_start = pose.local_to_world(local.point);
        if !world_start.xyz().is_finite() {
            return result;
        }
        result.location.point = world_start;
        result.remaining_distance = distance;
        let Some(start) = visited_out.first_mut() else {
            result.outcome = ScratchTooSmall;
            return result;
        };
        *start = SurfaceVisit {
            surface: local.key,
            entered_via: None,
        };
        result.visited_count = 1;
        let mut walk = Walk {
            view: self.0,
            filter: f,
            budget: request.budget,
            visits: visited_out,
            result: &mut result,
            local,
            allowance: distance,
        };
        let direction = pose.world_dir_to_local(request.displacement).plane();
        // Keep horizontal input bits intact at exact seam thresholds. With a
        // vertical component only the requested length changes, never heading.
        let ray = if request.displacement.xyz().y == 0. {
            direction
        } else {
            direction.normalize_or_zero() * distance
        };
        let outcome = walk.run(ray, request.mode);
        let end = walk.local;
        result.outcome = outcome.err().unwrap_or(Complete);
        let point = pose.local_to_world(end.point);
        if !point.xyz().is_finite()
            || result
                .hit_wall
                .is_some_and(|ends| ends.iter().any(|p| !p.xyz().is_finite()))
        {
            result.visited_count = 1;
            result.hit_wall = None;
            result.wall_normal = None;
            result.outcome = InvalidStart;
            result.remaining_distance = distance;
            return result;
        }
        result.location = SurfaceLocation {
            key: end.key,
            point,
        };
        result
    }
}
