//! Incremental string pulling. Each endpoint enters one deque once and leaves
//! at most once, either as an obsolete tail or as a forced corner at the head.
use super::scratch::{Corner, Hulls};
use super::*;
use crate::math::{determinant_pair, orient, safe_ratio};
use SearchOutcome::*;
use verim::DVec2;

type Work = Result<(), SearchOutcome>;
fn plane(p: DVec3) -> DVec2 {
    DVec2::new(p.x, p.z)
}
fn surface<V: SurfacePoint>(out: &mut Vec<NavPathStep<V>>, p: DVec3) -> Work {
    let step = NavPathStep::Surface(V::from_xyz(p));
    if out.last() == Some(&step) {
        return Ok(());
    }
    push(out, step)
}
impl Hulls {
    fn extend(
        &mut self,
        left: bool,
        tip: Corner,
        apex: &mut DVec2,
        budget: &mut QueryBudget,
    ) -> Work {
        budget.charge()?;
        let (chain, opposite, sign) = if left {
            (&mut self.left_hull, &mut self.right_hull, 1.)
        } else {
            (&mut self.right_hull, &mut self.left_hull, -1.)
        };
        if chain.back().is_some_and(|v| v.point == tip.point) {
            return Ok(());
        }
        while let Some(last) = chain.back() {
            let prev = if chain.len() > 1 {
                chain[chain.len() - 2].point
            } else {
                *apex
            };
            if sign * orient(prev, last.point, tip.point) > 0. {
                break;
            }
            budget.charge()?;
            chain.pop_back();
        }
        // Only a new tangent from the apex can cross the opposite chain.
        if chain.is_empty() {
            while let Some(first) = opposite.front() {
                if sign * orient(*apex, first.point, tip.point) >= 0. {
                    break;
                }
                budget.charge()?;
                let corner = opposite.pop_front().unwrap();
                *apex = corner.point;
                push(&mut self.corners, corner)?;
            }
        }
        if tip.point != *apex {
            if chain.len() == chain.capacity() {
                return Err(ScratchTooSmall);
            }
            chain.push_back(tip);
        }
        Ok(())
    }
    fn string(
        &mut self,
        start: DVec3,
        run: &[Visit],
        goal: DVec3,
        budget: &mut QueryBudget,
    ) -> Work {
        self.corners.clear();
        self.left_hull.clear();
        self.right_hull.clear();
        let mut apex = plane(start);
        for (index, visit) in run.iter().enumerate() {
            let Some(Crossing::Portal { outgoing, .. }) = visit.crossing else {
                return Err(Invalidated);
            };
            let [left, right] = outgoing.map(plane);
            self.extend(true, Corner { point: left, index }, &mut apex, budget)?;
            self.extend(
                false,
                Corner {
                    point: right,
                    index,
                },
                &mut apex,
                budget,
            )?;
        }
        let end = Corner {
            point: plane(goal),
            index: run.len(),
        };
        self.extend(true, end, &mut apex, budget)?;
        self.extend(false, end, &mut apex, budget)?;
        push(&mut self.corners, end)
    }
}

// Measure each endpoint weight independently. Subtracting a rounded weight
// from one can move a crossing all the way to a narrow portal's endpoint.
fn intersect(from: DVec2, to: DVec2, [a, b]: [DVec2; 2]) -> Result<[f64; 2], SearchOutcome> {
    let [x, y] = determinant_pair([from, to, a], [from, to, b]);
    if x == 0. && y == 0. {
        // Collinear run. Take the first shared point in travel order.
        let edge = b - a;
        if edge == DVec2::ZERO {
            return Ok([1., 0.]);
        }
        let axis = if edge.x.abs() > edge.y.abs() {
            |v: DVec2| v.x
        } else {
            |v: DVec2| v.y
        };
        return Ok([b - from, from - a].map(|v| (axis(v) / axis(edge)).clamp(0., 1.)));
    }
    if x.signum() == y.signum() && x != 0. && y != 0. {
        return Err(Invalidated);
    }
    Ok([safe_ratio(y, x), safe_ratio(x, y)])
}
fn at([a, b]: [DVec3; 2], [u, v]: [f64; 2]) -> DVec3 {
    a * u + b * v
}
fn run<V: SurfacePoint>(
    root: &NavSnapshot<V>,
    start: DVec3,
    visits: &[Visit],
    goal: DVec3,
    budget: &mut QueryBudget,
    hulls: &mut Hulls,
    out: &mut Vec<NavPathStep<V>>,
) -> Work {
    let (origin, visits) = visits.split_first().ok_or(Invalidated)?;
    let pose = root.frame(origin.key.island);
    let lift = |key: SurfaceKey, p: DVec3| {
        let tile = &root.tiles[&key.tile_key()];
        projection::lift(tile, tile.index(key), plane(p))
    };
    let begin = out.len();
    surface(out, start)?;
    hulls.string(start, visits, goal, budget)?;
    let mut first = 0;
    let mut from = plane(start);
    for corner in &hulls.corners {
        let last = (corner.index + 1).min(visits.len());
        let span = visits.get(first..last).ok_or(Invalidated)?;
        for (offset, visit) in span.iter().enumerate() {
            let i = first + offset;
            budget.charge()?;
            let Some(Crossing::Portal {
                outgoing,
                incoming,
                crease,
            }) = visit.crossing
            else {
                return Err(Invalidated);
            };
            // A bend may run exactly along the diagonal that owns the
            // corner. Use the forced endpoint for its lift.
            let weights = if i == corner.index {
                if plane(outgoing[0]) == corner.point {
                    [1., 0.]
                } else {
                    [0., 1.]
                }
            } else {
                intersect(from, corner.point, outgoing.map(plane))?
            };
            if crease || outgoing != incoming || i == corner.index {
                let owner = if i == 0 {
                    origin.key
                } else {
                    visits[i - 1].key
                };
                surface(out, lift(owner, at(outgoing, weights)))?;
                if outgoing != incoming {
                    surface(out, lift(visit.key, at(incoming, weights)))?;
                }
            }
        }
        first = last;
        from = corner.point;
    }
    surface(out, goal)?;
    for step in &mut out[begin..] {
        if let NavPathStep::Surface(point) = step {
            *point = pose.local_to_world(*point);
        }
    }
    Ok(())
}
pub(super) fn pull<V: SurfacePoint>(
    root: &NavSnapshot<V>,
    corridor: &PathCorridor,
    budget: &mut QueryBudget,
    hulls: &mut Hulls,
    out: &mut Vec<NavPathStep<V>>,
) -> Work {
    let (first, rest) = corridor.visits.split_first().ok_or(Invalidated)?;
    if corridor.visits.len() > hulls.corners.capacity() {
        return Err(ScratchTooSmall);
    }
    let mut start = first.entry;
    let mut begin = 0;
    for (i, v) in rest.iter().enumerate() {
        if let Some(Crossing::Link {
            crossing,
            start: a,
            end: b,
            traversal,
            tag,
            ..
        }) = v.crossing
        {
            budget.charge()?;
            run(
                root,
                start,
                &corridor.visits[begin..=i],
                a,
                budget,
                hulls,
                out,
            )?;
            push(
                out,
                NavPathStep::OffMeshLink {
                    id: crossing.link,
                    crossing,
                    start: root
                        .frame(corridor.visits[i].key.island)
                        .local_to_world(V::from_xyz(a)),
                    end: root.frame(v.key.island).local_to_world(V::from_xyz(b)),
                    traversal,
                    tag,
                },
            )?;
            start = b;
            begin = i + 1;
        }
    }
    run(
        root,
        start,
        &corridor.visits[begin..],
        corridor.goal,
        budget,
        hulls,
        out,
    )
}
impl<V: SurfacePoint> NavQuery<'_, V> {
    /// Revalidate and string-pull the remaining suffix into a preallocated vector.
    ///
    /// Starts at the current visit's stored entry, which can differ from the agent's
    /// live position after [`PathCorridor::advance`]. The output uses current world
    /// poses. Steer toward the next corner and trace motion with [`Self::nav_raycast`].
    pub fn pull_funnel(
        &self,
        corridor: &PathCorridor,
        mut budget: QueryBudget,
        scratch: &mut QueryScratch,
        out: &mut Vec<NavPathStep<V>>,
    ) -> SearchOutcome {
        out.clear();
        if !corridor.check(None, self.0) {
            return Invalidated;
        }
        match pull(&self.0.root, corridor, &mut budget, &mut scratch.hulls, out) {
            Ok(()) => Complete,
            Err(e) => {
                out.clear();
                e
            }
        }
    }
}
