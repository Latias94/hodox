//! Connected neighborhoods in a closed world-space ball. A triangle clipped
//! by the ball is convex, so any two admitted points in it can reach each other.
use super::*;
use crate::math::{area_weight, interpolate, project_segment, safe_normal, scaled, sqrt_f64};
use LocalQueryOutcome::*;
use core::ops::ControlFlow;

/// Termination of a local surface query.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LocalQueryOutcome {
    /// The requested neighborhood or sample batch was completed.
    Complete,
    /// The callback requested early termination.
    Stopped,
    /// Invalid radius or inadmissible start.
    InvalidStart,
    /// Insufficient deterministic work allowance.
    BudgetExhausted,
    /// Not enough face slots in the sampling arena.
    ScratchTooSmall,
}
/// Nearest solid wall in the connected part of the search ball.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WallDistanceResult<V> {
    /// Only a complete result certifies the minimum.
    pub outcome: LocalQueryOutcome,
    /// Euclidean distance, absent when no wall was found.
    pub distance: Option<f64>,
    /// Closest world point on the wall.
    pub point: Option<V>,
    /// Outward horizontal world normal.
    pub normal: Option<V>,
    /// Owner of the selected fragment.
    pub surface: Option<SurfaceKey>,
}
/// Size and status of a deterministic local sample batch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReachableSampleResult {
    /// Termination reason.
    pub outcome: LocalQueryOutcome,
    /// Number of valid locations written, including on exhaustion.
    pub count: usize,
}

struct Ball<'a, V> {
    root: &'a NavSnapshot<V>,
    filter: &'a NavQueryFilter,
    start: SurfaceLocation<V>,
    radius: f64,
}
fn charge(budget: &mut QueryBudget) -> Result<(), LocalQueryOutcome> {
    budget.charge().map_err(|_| BudgetExhausted)
}
fn on_segment(p: DVec3, [a, b]: [DVec3; 2]) -> bool {
    if p.min(a.min(b)) != a.min(b) || p.max(a.max(b)) != a.max(b) {
        return false;
    }
    [(0, 1), (0, 2), (1, 2)].into_iter().all(|(i, j)| {
        let [a, b, p] = [a, b, p].map(|v| verim::DVec2::new(v.to_array()[i], v.to_array()[j]));
        crate::math::orient(a, b, p) == 0.
    })
}
fn closest(p: DVec3, [a, b]: [DVec3; 2]) -> DVec3 {
    if on_segment(p, [a, b]) {
        return p;
    }
    interpolate(a, b, project_segment(p, a, b).clamp(0., 1.))
}
impl<'a, V: SurfacePoint> Ball<'a, V> {
    fn new(
        q: &'a NavQuery<'_, V>,
        start: SurfaceLocation<V>,
        radius: f64,
        filter: &'a NavQueryFilter,
    ) -> Result<Self, LocalQueryOutcome> {
        if !radius.is_finite() || radius < 0. {
            return Err(InvalidStart);
        }
        Ok(Self {
            root: &q.0.root,
            filter,
            start: q.local_location(start, None, filter).ok_or(InvalidStart)?,
            radius,
        })
    }
    // For a vertical step the two spans have equal horizontal coordinates.
    // The maximum of their squared distances is piecewise quadratic. Test
    // both minima and the two possible equal-height / reflected-height cuts.
    fn admits(&self, outgoing: [DVec3; 2], incoming: [DVec3; 2]) -> bool {
        let p = self.start.point.xyz();
        if outgoing == incoming {
            return (closest(p, outgoing) - p).length() <= self.radius;
        }
        if on_segment(p, outgoing) && on_segment(p, incoming) {
            return true;
        }
        let [a, b] = outgoing;
        let [c, d] = incoming;
        let cut = |u: f64, v: f64| {
            if u == v {
                0.
            } else {
                crate::math::safe_ratio(u, v)
            }
        };
        [
            project_segment(p, a, b),
            project_segment(p, c, d),
            cut(a.y - c.y, b.y - d.y),
            cut((a.y - p.y) + (c.y - p.y), (b.y - p.y) + (d.y - p.y)),
        ]
        .into_iter()
        .any(|t| {
            let t = t.clamp(0., 1.);
            (interpolate(a, b, t) - p).length() <= self.radius
                && (interpolate(c, d, t) - p).length() <= self.radius
        })
    }
    fn expand(
        &self,
        budget: &mut QueryBudget,
        scratch: &mut QueryScratch,
        mut visit: impl FnMut(
            SurfaceKey,
            &mut QueryBudget,
            [Option<walk::Portal<'_>>; 3],
        ) -> Result<(), LocalQueryOutcome>,
    ) -> Result<(), LocalQueryOutcome> {
        let queue = &mut scratch.samples;
        queue.clear();
        queue
            .add(self.start.key, None)
            .map_err(|_| ScratchTooSmall)?;
        let mut first = 0;
        while first < queue.items.len() {
            let layer = &mut scratch.layer;
            layer.clear();
            layer.extend(queue.items[first..].iter().map(|p| p.0));
            layer.sort_unstable();
            first = queue.items.len();
            for &key in layer.iter() {
                charge(budget)?;
                let portals = [0, 1, 2].map(|side| self.root.portal(key, side, self.filter));
                visit(key, budget, portals)?;
                for (side, portal) in portals.into_iter().enumerate() {
                    let Some(portal) = portal else {
                        continue;
                    };
                    if queue.index(portal.dest).is_some() {
                        continue;
                    }
                    for i in 0..portal.intervals.len() {
                        charge(budget)?;
                        let Crossing::Portal {
                            outgoing, incoming, ..
                        } = self.root.across(key, side as u8, portal, i).crossing
                        else {
                            unreachable!()
                        };
                        if self.admits(outgoing, incoming) {
                            queue.add(portal.dest, None).map_err(|_| ScratchTooSmall)?;
                            break;
                        }
                    }
                }
            }
        }
        Ok(())
    }
    fn sample(
        &self,
        budget: &mut QueryBudget,
        scratch: &QueryScratch,
        rng: &mut sampling::SplitMix64,
    ) -> Result<SurfaceLocation<V>, LocalQueryOutcome> {
        let p = self.start.point.xyz();
        let extent = DVec3::splat(self.radius);
        loop {
            let mut total = 0.;
            let mut exponent = i32::MIN;
            let mut choice = None;
            // Clip to the circumscribed box before rejection. A large face
            // containing a tiny ball therefore still has a useful hit rate.
            for &(key, _) in &scratch.samples.items {
                charge(budget)?;
                let tile = &self.root.tiles[&key.tile_key()];
                let tri = tile.points(tile.index(key)).map(V::xyz);
                let Some((poly, n)) = projection::clip_box(tri, p - extent, p + extent) else {
                    continue;
                };
                for i in 2..n {
                    let tri = [poly[0], poly[i - 1], poly[i]].map(|v| V::from_xyz(v).plane());
                    let [a, b, c] = tri;
                    let area = crate::math::orient(a, b, c).abs();
                    if area == 0. {
                        continue;
                    }
                    let (weight, e) = area_weight(tri, area);
                    if e > exponent {
                        if choice.is_some() {
                            total = scaled(total, exponent - e);
                        }
                        exponent = e;
                    }
                    let weight = scaled(weight, e - exponent);
                    total += weight;
                    if rng.unit() * total < weight {
                        choice = Some((key, tri));
                    }
                }
            }
            let Some((key, [a, b, c])) = choice else {
                return Ok(self.start);
            };
            let s = sqrt_f64(rng.unit());
            let t = rng.unit();
            let q = a * (1. - s) + b * (s * (1. - t)) + c * (s * t);
            let tile = &self.root.tiles[&key.tile_key()];
            let point = projection::lift(tile, tile.index(key), q);
            if (point - p).length() <= self.radius {
                return Ok(SurfaceLocation {
                    key,
                    point: V::from_xyz(point),
                });
            }
        }
    }
}

impl<V: SurfacePoint> NavQuery<'_, V> {
    /// Visit faces reachable through openings inside the closed world ball,
    /// excluding links. Each BFS layer is in logical order. The callback's
    /// distance is the Euclidean minimum to that triangle, in world units.
    pub fn visit_reachable_in_radius(
        &self,
        start: SurfaceLocation<V>,
        max_radius: f64,
        filter: impl Borrow<NavQueryFilter>,
        mut budget: QueryBudget,
        scratch: &mut QueryScratch,
        mut visitor: impl FnMut(SurfaceKey, f64) -> ControlFlow<()>,
    ) -> LocalQueryOutcome {
        let Ok(ball) = Ball::new(self, start, max_radius, filter.borrow()) else {
            return InvalidStart;
        };
        let p = ball.start.point.xyz();
        ball.expand(&mut budget, scratch, |key, _, _| {
            let tile = &ball.root.tiles[&key.tile_key()];
            let i = tile.index(key);
            let tri = tile.points(i).map(V::xyz);
            if (0..3).any(|i| on_segment(p, [tri[i], tri[(i + 1) % 3]])) {
                return if visitor(key, 0.).is_break() {
                    Err(Stopped)
                } else {
                    Ok(())
                };
            }
            let q = projection::closest(
                p,
                tri,
                tile.normal(i),
                DVec3::splat(f64::MIN),
                DVec3::splat(f64::MAX),
            )
            .ok_or(InvalidStart)?;
            if visitor(key, (q - p).length()).is_break() {
                return Err(Stopped);
            }
            Ok(())
        })
        .err()
        .unwrap_or(Complete)
    }
    /// Exact nearest segment distance in the connected neighborhood. Filtered
    /// faces, masks and the closed parts of seams are solid. Links are ignored.
    pub fn distance_to_wall(
        &self,
        start: SurfaceLocation<V>,
        max_radius: f64,
        filter: impl Borrow<NavQueryFilter>,
        mut budget: QueryBudget,
        scratch: &mut QueryScratch,
    ) -> WallDistanceResult<V> {
        let mut result = WallDistanceResult {
            outcome: InvalidStart,
            distance: None,
            point: None,
            normal: None,
            surface: None,
        };
        let Ok(ball) = Ball::new(self, start, max_radius, filter.borrow()) else {
            return result;
        };
        let p = ball.start.point.xyz();
        let pose = ball.root.frame(start.key.island);
        let mut best = None;
        result.outcome = ball
            .expand(&mut budget, scratch, |key, budget, portals| {
                let tile = &ball.root.tiles[&key.tile_key()];
                let tri = tile.points(tile.index(key));
                for side in 0..3 {
                    let (a, b) = (tri[side], tri[(side + 1) % 3]);
                    let portal = portals[side];
                    for (fragment, span) in walk::fragments(a.xyz(), b.xyz(), portal) {
                        charge(budget)?;
                        let q = closest(p, span);
                        let distance = (q - p).length();
                        let rank = (distance, key, side, fragment);
                        if distance <= max_radius && best.is_none_or(|old| rank < old) {
                            best = Some(rank);
                            result.distance = Some(distance);
                            result.point = Some(pose.local_to_world(V::from_xyz(q)));
                            result.normal = Some(pose.local_dir_to_world(V::from_xyz(
                                safe_normal(a.plane(), b.plane()),
                            )));
                            result.surface = Some(key);
                        }
                    }
                }
                Ok(())
            })
            .err()
            .unwrap_or(Complete);
        result
    }
    /// Sample uniformly by horizontal area inside the connected world ball.
    /// Rejection attempts share the work budget. A zero radius returns the start.
    #[expect(
        clippy::too_many_arguments,
        reason = "Keep the radius query arguments common and pass seed and output explicitly"
    )]
    pub fn sample_reachable_in_radius(
        &self,
        start: SurfaceLocation<V>,
        max_radius: f64,
        filter: impl Borrow<NavQueryFilter>,
        mut budget: QueryBudget,
        scratch: &mut QueryScratch,
        seed: u64,
        out: &mut [SurfaceLocation<V>],
    ) -> ReachableSampleResult {
        let mut count = 0;
        let result = (|| {
            let ball = Ball::new(self, start, max_radius, filter.borrow())?;
            ball.expand(&mut budget, scratch, |_, _, _| Ok(()))?;
            let pose = ball.root.frame(start.key.island);
            let mut rng = sampling::SplitMix64(seed);
            for slot in out {
                let mut loc = ball.sample(&mut budget, scratch, &mut rng)?;
                loc.point = pose.local_to_world(loc.point);
                *slot = loc;
                count += 1;
            }
            Ok(())
        })();
        ReachableSampleResult {
            outcome: result.err().unwrap_or(Complete),
            count,
        }
    }
    /// Visit admitted triangles intersecting an inclusive world AABB, in
    /// `SurfaceKey` order across static and moving islands. Invalid bounds are empty.
    pub fn visit_surfaces_in_bounds(
        &self,
        min: V,
        max: V,
        filter: impl Borrow<NavQueryFilter>,
        mut visitor: impl FnMut(SurfaceKey) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        let (lo, hi) = (min.xyz(), max.xyz());
        if !lo.is_finite() || !hi.is_finite() || lo.min(hi) != lo {
            return ControlFlow::Continue(());
        }
        let f = filter.borrow();
        let root = &self.0.root;
        let complete = root.tiles.visit(
            None,
            |id| {
                let pose = root.frame(id);
                let (a, b) = walk::local_bounds(pose, min, max);
                (a, b, (pose, V::from_xyz(a), V::from_xyz(b)))
            },
            |_, coord, tile, (pose, a, b)| {
                if tile.profile() != f.profile {
                    return true;
                }
                // The BVH's physical traversal order need not match custom logical
                // face numbers. Select bounded batches of the smallest remaining
                // candidates. Only tiles with many hits require another BVH pass.
                let mut batch = [SurfaceKey::default(); 64];
                let mut last = None;
                loop {
                    let mut count = 0;
                    let mut more = false;
                    tile.visit_candidates(a, b, |face| {
                        let key = root.key(coord, face);
                        if last.is_some_and(|k| key <= k) || !root.allowed(key, f) {
                            return;
                        }
                        if count == batch.len() {
                            more = true;
                            if key >= batch[count - 1] {
                                return;
                            }
                            count -= 1;
                        }
                        let i = batch[..count].partition_point(|&v| v < key);
                        batch.copy_within(i..count, i + 1);
                        batch[i] = key;
                        count += 1;
                    });
                    for &key in &batch[..count] {
                        let tri = tile
                            .points(tile.index(key))
                            .map(|p| pose.local_to_world(p).xyz());
                        if projection::clip_box(tri, lo, hi).is_some() && visitor(key).is_break() {
                            return false;
                        }
                    }
                    if !more {
                        return true;
                    }
                    last = Some(batch[count - 1]);
                }
            },
        );
        if !complete {
            return ControlFlow::Break(());
        }
        ControlFlow::Continue(())
    }
}
