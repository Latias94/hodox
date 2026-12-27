//! Exact search on the directed midpoint/anchor graph. Pulling changes geometry,
//! while the published cost remains the settled discrete route cost.
use super::scratch::{Arrival, Frontier, StateKey};
use super::*;
use SearchOutcome::*;

fn distance(a: DVec3, b: DVec3) -> f64 {
    (a - b).length()
}
fn midpoint([a, b]: [DVec3; 2]) -> DVec3 {
    a * 0.5 + b * 0.5
}

#[derive(Clone, Copy)]
pub(super) struct Transition {
    pub key: StateKey,
    pub crossing: Crossing,
    pub via: Option<RegionalPortal>,
}
impl Transition {
    fn anchors(self) -> [DVec3; 2] {
        match self.crossing {
            Crossing::Portal {
                outgoing, incoming, ..
            } => [midpoint(outgoing), midpoint(incoming)],
            Crossing::Link { start, end, .. } => [start, end],
        }
    }
}
impl<V: SurfacePoint> NavSnapshot<V> {
    pub(super) fn anchor(&self, p: V, f: &NavQueryFilter) -> Option<projection::Anchor<V>> {
        let ext = V::from_xyz(DVec3::new(0., f.profile.max_climb(), 0.));
        self.nearest(p, ext, Some(f), true)
    }
    fn face_cost(&self, key: SurfaceKey, f: &NavQueryFilter) -> f64 {
        let t = &self.tiles[&key.tile];
        f.effective_cost(t.areas()[key.face.0 as usize], t.cooked_costs())
    }
    fn link_cost(&self, coord: TileCoord, id: OffMeshLinkId, f: &NavQueryFilter) -> f64 {
        let d = self.resolved[&id].desc;
        d.cost_multiplier * f.effective_cost(d.area, self.tiles[&coord].cooked_costs())
    }
    fn lower_bound(&self, f: &NavQueryFilter) -> f64 {
        let mut scale = self
            .tiles
            .values()
            .filter(|t| t.profile() == f.profile)
            .filter_map(|t| f.min_area_cost(t.cooked_costs()))
            .fold(f64::INFINITY, f64::min);
        for (&id, edge) in self.graph.portals() {
            if let PortalId::Link(link, _) = id
                && self.admits(id, f)
            {
                scale = scale.min(self.link_cost(edge.from.tile, link, f));
            }
        }
        scale
    }
    fn across(&self, source: SurfaceKey, side: u8, f: &NavQueryFilter) -> Option<Transition> {
        let (dest, span) = self.portal(source, side, f)?;
        let face = source.face.0 as u32;
        let a = &self.tiles[&source.tile];
        let b = &self.tiles[&dest.tile];
        let tri = a.points(face).map(V::xyz);
        let i = side as usize;
        let (p, q) = (tri[i], tri[(i + 1) % 3]);
        // CCW source: the high-parameter endpoint is on the traveller's left.
        let outgoing = [span[1], span[0]].map(|t| p * (1. - t) + q * t);
        let mut incoming = outgoing;
        let mut via = None;
        if source.tile != dest.tile {
            let id = self.borders[&(source.tile, (face, side))].id;
            let binding = &self.seams[&id];
            let reverse = source.tile == binding.tile_b;
            via = Some(self.graph.portals()[&PortalId::Seam(id, reverse)]);
            let (other, j) = if reverse {
                binding.edge_a
            } else {
                binding.edge_b
            };
            let pts = b.points(other).map(V::xyz);
            let j = j as usize;
            for (point, t) in incoming.iter_mut().zip([span[1], span[0]]) {
                point.y = pts[(j + 1) % 3].y * (1. - t) + pts[j].y * t;
            }
        }
        let normal = |[p, q, r]: [DVec3; 3]| (q - p).cross(r - p);
        let crease =
            normal(tri).cross(normal(b.points(dest.face.0 as u32).map(V::xyz))) != DVec3::ZERO;
        Some(Transition {
            key: StateKey(
                dest,
                Arrival::Portal {
                    source,
                    side,
                    interval: span.map(f64::to_bits),
                },
            ),
            via,
            crossing: Crossing::Portal {
                outgoing,
                incoming,
                crease,
            },
        })
    }
    fn through(&self, id: OffMeshLinkId, reverse: bool) -> Transition {
        let link = self.resolved[&id];
        let d = link.desc;
        let i = usize::from(reverse);
        Transition {
            key: StateKey(link.faces[1 - i], Arrival::Link(id, reverse)),
            via: Some(self.graph.portals()[&PortalId::Link(id, reverse)]),
            crossing: Crossing::Link {
                id,
                start: link.points[i].xyz(),
                end: link.points[1 - i].xyz(),
                traversal: d.traversal,
                tag: d.tag,
                policy: self.links[&id],
            },
        }
    }
    pub(super) fn transitions<'a>(
        &'a self,
        key: SurfaceKey,
        f: &'a NavQueryFilter,
    ) -> impl Iterator<Item = Transition> + 'a {
        (0..3)
            .filter_map(move |side| self.across(key, side, f))
            .chain(self.graph.links(key).filter_map(move |id| {
                let PortalId::Link(link, reverse) = id else {
                    return None;
                };
                self.admits(id, f).then(|| self.through(link, reverse))
            }))
    }
    fn visit(
        &self,
        key: StateKey,
        entry: DVec3,
        f: &NavQueryFilter,
    ) -> Result<Visit, SearchOutcome> {
        let t = match key.1 {
            Arrival::Start => None,
            Arrival::Portal { source, side, .. } => {
                Some(self.across(source, side, f).ok_or(Invalidated)?)
            }
            Arrival::Link(id, reverse) => Some(self.through(id, reverse)),
            Arrival::Goal => return Err(Invalidated),
        };
        if t.is_some_and(|edge| edge.key != key) {
            return Err(Invalidated);
        }
        Ok(Visit {
            key: key.0,
            entry,
            via: t.and_then(|edge| edge.via),
            crossing: t.map(|edge| edge.crossing),
        })
    }
}
struct Solution {
    last: usize,
    point: DVec3,
    cost: f64,
    kind: SearchOutcome,
}
struct Planner<'a, V> {
    root: &'a NavSnapshot<V>,
    filter: &'a NavQueryFilter,
    goal: SurfaceKey,
    target: DVec3,
    partial: bool,
}
impl<V: SurfacePoint> Planner<'_, V> {
    fn solve(
        &self,
        from: SurfaceKey,
        start: DVec3,
        budget: &mut QueryBudget,
        scratch: &mut QueryScratch,
    ) -> Result<Solution, SearchOutcome> {
        let root = self.root;
        let f = self.filter;
        let coarse = region(from) != region(self.goal) && !self.partial;
        if coarse {
            root.regions_to(
                region(from),
                region(self.goal),
                f,
                budget,
                &mut scratch.regions,
                true,
            )?;
        }
        let scale = root.lower_bound(f);
        let heuristic = |p| {
            let bound = distance(p, self.target) * scale;
            if bound.is_finite() { bound } else { 0. }
        };
        let open = &mut scratch.frontier;
        open.clear();
        open.relax(
            StateKey(from, Arrival::Start),
            start,
            0.,
            heuristic(start),
            None,
        )?;
        let mut fallback = None;
        while let Some(i) = open.pop() {
            budget.charge()?;
            let state = open.states[i];
            let key = state.key.0;
            if state.key.1 == Arrival::Goal {
                return Ok(Solution {
                    last: state.parent.unwrap(),
                    point: self.target,
                    cost: state.g,
                    kind: Complete,
                });
            }
            let unit = root.face_cost(key, f);
            let walk = |point| state.g + distance(state.point, point) * unit;
            if key == self.goal {
                open.relax(
                    StateKey(key, Arrival::Goal),
                    self.target,
                    walk(self.target),
                    0.,
                    Some(i),
                )?;
            }
            if self.partial {
                let tri = root.tiles[&key.tile].points(key.face.0 as u32).map(V::xyz);
                if let Some(p) = projection::closest(
                    self.target,
                    tri,
                    DVec3::splat(f64::NEG_INFINITY),
                    DVec3::splat(f64::INFINITY),
                ) {
                    let rank = (distance(p, self.target), walk(p), state.key);
                    if fallback.as_ref().is_none_or(|(old, _)| rank < *old) {
                        fallback = Some((
                            rank,
                            Solution {
                                last: i,
                                point: p,
                                cost: rank.1,
                                kind: Partial,
                            },
                        ));
                    }
                }
            }
            for edge in root.transitions(key, f) {
                if coarse && scratch.regions.index(region(edge.key.0)).is_none() {
                    continue;
                }
                let [a, b] = edge.anchors();
                let rate = match edge.key.1 {
                    Arrival::Link(id, _) => root.link_cost(key.tile, id, f),
                    _ => unit,
                };
                let cost = walk(a) + distance(a, b) * rate;
                open.relax(edge.key, b, cost, heuristic(b), Some(i))?;
            }
        }
        if root.incomplete {
            return Err(Unknown);
        }
        fallback.map(|(_, s)| s).ok_or(Unreachable)
    }
    fn reconstruct(
        &self,
        solution: &Solution,
        open: &Frontier,
        route: &mut Vec<usize>,
        out: &mut PathOutput<V>,
    ) -> Result<(), SearchOutcome> {
        route.clear();
        let mut current = Some(solution.last);
        while let Some(i) = current {
            push(route, i)?;
            current = open.states[i].parent;
        }
        for &i in route.iter().rev() {
            let state = open.states[i];
            push(
                &mut out.corridor.visits,
                self.root.visit(state.key, state.point, self.filter)?,
            )?;
        }
        out.corridor.index_products(|coord| {
            (
                self.root.tiles[&coord].epoch(),
                self.root.graph.products[&coord],
            )
        })?;
        out.cost = solution.cost;
        out.corridor.goal = solution.point;
        Ok(())
    }
}
impl<V: SurfacePoint> NavQuery<'_, V> {
    /// Plan between locally projected points. The cost uses the midpoint of each
    /// permitted span. Walking and vertical steps use the source face rate. Links
    /// use the departure tile's link-area rate times the authored multiplier.
    /// Pass a `QueryBudget` for exact search
    /// or `budget.with_partial()` to permit a verified intermediate destination.
    /// Each regional/arrival expansion and funnel work unit shares one allowance.
    pub fn find_path(
        &self,
        start: V,
        goal: V,
        filter: impl Borrow<NavQueryFilter>,
        request: impl Into<PathRequest>,
        scratch: &mut QueryScratch,
        out: &mut PathOutput<V>,
    ) -> SearchOutcome {
        out.clear();
        let PathRequest {
            mut budget,
            partial,
        } = request.into();
        let root = &*self.0.root;
        let f = filter.borrow();
        let Some(origin) = root.anchor(start, f) else {
            return Unknown;
        };
        let Some(destination) = root.anchor(goal, f) else {
            return Unknown;
        };
        // Constant-time after projection, even with a zero work allowance.
        if !partial
            && root.graph.label_at(origin.slot, origin.key.sheet)
                != root.graph.label_at(destination.slot, destination.key.sheet)
        {
            return root.failure();
        }
        let (from, p) = (origin.key, origin.point.xyz());
        let (goal, target) = (destination.key, destination.point.xyz());
        let plan = Planner {
            root,
            filter: f,
            goal,
            target,
            partial,
        };
        let result = (|| {
            let solution = plan.solve(from, p, &mut budget, scratch)?;
            plan.reconstruct(&solution, &scratch.frontier, &mut scratch.route, out)?;
            funnel::pull(
                &out.corridor,
                &mut budget,
                &mut scratch.hulls,
                &mut out.steps,
            )?;
            Ok(solution.kind)
        })();
        result.unwrap_or_else(|e| {
            out.clear();
            e
        })
    }
}
