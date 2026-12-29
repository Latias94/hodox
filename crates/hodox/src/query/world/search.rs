//! Exact search on the directed midpoint/anchor graph. Pulling changes geometry,
//! while the published cost remains the settled discrete route cost.
use super::scratch::{Arrival, Frontier, Queue, StateKey};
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
        self.nearest(p, ext, Some(f), true, None)
    }
    fn face_cost(&self, key: SurfaceKey, f: &NavQueryFilter) -> f64 {
        let t = &self.tiles[&key.tile_key()];
        f.effective_cost(
            self.effective_area_by_index(key.tile_key(), t.index(key)),
            t.cooked_costs(),
        )
    }
    fn link_cost(&self, coord: TileKey, id: OffMeshLinkId, f: &NavQueryFilter) -> f64 {
        let d = self.resolved[&id].desc;
        d.cost_multiplier * f.effective_cost(d.area, self.tiles[&coord].cooked_costs())
    }
    fn lower_bound(&self, f: &NavQueryFilter) -> f64 {
        let mut scale = self.tiles.min_cost(f);
        for (&id, edge) in self.graph.external() {
            if let PortalId::Link(link) = id
                && self.admits(id, f)
            {
                scale = scale.min(self.link_cost(edge.from.tile_key(), link.link, f));
            }
        }
        scale
    }
    fn across(
        &self,
        source: SurfaceKey,
        side: u8,
        portal: walk::Portal<'_>,
        interval_index: usize,
    ) -> Transition {
        let dest = portal.dest;
        let a = &self.tiles[&source.tile_key()];
        let b = &self.tiles[&dest.tile_key()];
        let face = a.index(source);
        let other = b.index(dest);
        let [lo, hi] = portal.intervals[interval_index];
        // Left and right swap in reverse. Both sides interpolate from A's origin.
        let parameters = if portal.reverse { [lo, hi] } else { [hi, lo] };
        let ends = |points: [V; 3], side: u8, backwards: bool| {
            let i = side as usize;
            let mut edge = [points[i].xyz(), points[(i + 1) % 3].xyz()];
            if backwards {
                edge.swap(0, 1);
            }
            parameters.map(|t| edge[0] * (1. - t) + edge[1] * t)
        };
        let outgoing = ends(a.points(face), side, portal.reverse);
        let mut incoming = outgoing;
        let via = portal.border.map(|(id, other_side)| {
            incoming = ends(b.points(other), other_side, !portal.reverse);
            self.graph.portals()[&id]
        });
        let crease = a.normal(face) != b.normal(other)
            || a.uncertain_plane(face)
            || b.uncertain_plane(other);
        Transition {
            key: StateKey(
                dest,
                Arrival::Portal {
                    source,
                    side,
                    interval_index,
                },
            ),
            via,
            crossing: Crossing::Portal {
                outgoing,
                incoming,
                crease,
            },
        }
    }
    fn through(&self, crossing: LinkCrossingKey, filter: &NavQueryFilter) -> Transition {
        let id = crossing.link;
        let link = &self.resolved[&id];
        let d = link.desc;
        let i = usize::from(crossing.reverse);
        Transition {
            key: StateKey(crossing.to, Arrival::Link(crossing)),
            via: Some(self.graph.portals()[&PortalId::Link(crossing)]),
            crossing: Crossing::Link {
                crossing,
                rate: self.link_cost(crossing.from.tile_key(), id, filter),
                start: link.local_points[i].xyz(),
                end: link.local_points[1 - i].xyz(),
                world: [link.points[i].xyz(), link.points[1 - i].xyz()],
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
            .filter_map(move |side| Some((side, self.portal(key, side, f)?)))
            .flat_map(move |(side, portal)| {
                (0..portal.intervals.len()).map(move |i| self.across(key, side, portal, i))
            })
            .chain(self.graph.links(key).filter_map(move |id| {
                let PortalId::Link(link) = id else {
                    return None;
                };
                self.admits(id, f).then(|| self.through(link, f))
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
            Arrival::Portal {
                source,
                side,
                interval_index,
            } => {
                let portal = self.portal(source, side, f).ok_or(Invalidated)?;
                portal.intervals.get(interval_index).ok_or(Invalidated)?;
                Some(self.across(source, side, portal, interval_index))
            }
            Arrival::Link(key) => Some(self.through(key, f)),
            Arrival::Goal => return Err(Invalidated),
        };
        if t.is_some_and(|edge| edge.key != key) {
            return Err(Invalidated);
        }
        Ok(Visit {
            key: key.0,
            area: self.effective_area_by_index(
                key.0.tile_key(),
                self.tiles[&key.0.tile_key()].index(key.0),
            ),
            rate: self.face_cost(key.0, f),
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
        // The single-frame bound cannot compare positions in different frames.
        let scale = if root.islands.len() > 1 {
            0.
        } else {
            root.lower_bound(f)
        };
        let heuristic = |p| {
            let bound = distance(p, self.target) * scale;
            // Leave room for rounding in the sum of short discounted edges.
            if bound.is_finite() {
                (bound * (1. - 1e-12)).max(0.)
            } else {
                0.
            }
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
                let tile = &root.tiles[&key.tile_key()];
                let face = tile.index(key);
                let tri = tile.points(face).map(V::xyz);
                let local_target = if key.island == self.goal.island {
                    self.target
                } else {
                    root.frame(key.island)
                        .world_to_local(V::from_xyz(root.world(self.goal.island, self.target)))
                        .xyz()
                };
                if let Some(p) = projection::closest(
                    local_target,
                    tri,
                    tile.normal(face),
                    DVec3::splat(f64::NEG_INFINITY),
                    DVec3::splat(f64::INFINITY),
                ) {
                    let rank = (distance(p, local_target), walk(p), state.key);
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
                let rate = match edge.crossing {
                    Crossing::Link { rate, .. } => rate,
                    _ => unit,
                };
                let span = match edge.crossing {
                    Crossing::Link {
                        world: [from, to], ..
                    } if key.island != edge.key.0.island => distance(from, to),
                    _ => distance(a, b),
                };
                let cost = walk(a) + span * rate;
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
                *self.root.graph.product(coord).unwrap(),
            )
        })?;
        out.cost = solution.cost;
        out.corridor.goal = solution.point;
        Ok(())
    }
}
impl<V: SurfacePoint> NavQuery<'_, V> {
    /// Plan between world positions. The cost uses the midpoint of each
    /// permitted span. Walking and vertical steps use the source face rate. Links
    /// use the departure tile's link-area rate times the authored multiplier.
    /// Pass a [`QueryBudget`] for exact search or use [`QueryBudget::with_partial`]
    /// to permit a verified intermediate destination. The returned [`PathOutput::steps`]
    /// already include string pulling. Use [`Self::pull_funnel`] to refresh a retained
    /// corridor after movement.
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
        let f = filter.borrow();
        let lookup = |p| {
            self.0.root.anchor(p, f).map(|a| SurfaceLocation {
                key: a.key,
                point: a.point,
            })
        };
        self.plan(lookup(start), lookup(goal), f, request.into(), scratch, out)
    }

    /// Plan between two world locations on explicitly selected faces.
    /// Invalid or inadmissible endpoints yield `Unknown`.
    pub fn find_path_from(
        &self,
        start: SurfaceLocation<V>,
        goal: SurfaceLocation<V>,
        filter: impl Borrow<NavQueryFilter>,
        request: impl Into<PathRequest>,
        scratch: &mut QueryScratch,
        out: &mut PathOutput<V>,
    ) -> SearchOutcome {
        let f = filter.borrow();
        self.plan(
            self.local_location(start, None, f),
            self.local_location(goal, None, f),
            f,
            request.into(),
            scratch,
            out,
        )
    }

    fn plan(
        &self,
        origin: Option<SurfaceLocation<V>>,
        destination: Option<SurfaceLocation<V>>,
        f: &NavQueryFilter,
        request: PathRequest,
        scratch: &mut QueryScratch,
        out: &mut PathOutput<V>,
    ) -> SearchOutcome {
        out.clear();
        let PathRequest {
            mut budget,
            partial,
        } = request;
        let root = &*self.0.root;
        let (Some(origin), Some(destination)) = (origin, destination) else {
            return Unknown;
        };
        // Reject disconnected anchors before charging any search work.
        if !partial
            && root.graph.component(region(origin.key))
                != root.graph.component(region(destination.key))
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
                root,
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

impl<V: SurfacePoint> NavSnapshot<V> {
    pub(super) fn failure(&self) -> SearchOutcome {
        if self.incomplete {
            Unknown
        } else {
            Unreachable
        }
    }
    pub(super) fn allowed(&self, key: SurfaceKey, f: &NavQueryFilter) -> bool {
        let tile = &self.tiles[&key.tile_key()];
        let face = tile.index(key);
        !self.masked(key.tile_key(), face)
            && tile.profile() == f.profile
            && f.areas
                .contains(self.effective_area_by_index(key.tile_key(), face))
    }
    pub(super) fn admits(&self, id: PortalId, f: &NavQueryFilter) -> bool {
        let e = self.graph.portals()[&id];
        self.allowed(e.from, f)
            && self.allowed(e.to, f)
            && match id {
                PortalId::Seam(..) | PortalId::IslandSeam(..) | PortalId::Segment(..) => true,
                PortalId::Link(link) => {
                    let d = self.resolved[&link.link].desc;
                    f.admits_link(d.area, d.traversal)
                }
            }
    }
    // Reverse BFS. Exhausting this queue gives a conservative set of regions
    // for exact refinement, including alternatives outside the shortest hop path.
    pub(super) fn regions_to(
        &self,
        start: RegionKey,
        goal: RegionKey,
        f: &NavQueryFilter,
        budget: &mut QueryBudget,
        queue: &mut Queue<RegionKey>,
        full: bool,
    ) -> Result<usize, SearchOutcome> {
        queue.clear();
        for key in [start, goal] {
            let areas = self.graph.areas(key).ok_or(Unknown)?;
            if self.tiles[&(key.0, key.1)].profile() != f.profile || areas & f.areas.0 == 0 {
                return Err(Unknown);
            }
        }
        if self.graph.component(start) != self.graph.component(goal) {
            return Err(self.failure());
        }
        queue.add(goal, None)?;
        let mut i = 0;
        while let Some(&(key, _)) = queue.items.get(i) {
            budget.charge()?;
            if !full && key == start {
                return Ok(i);
            }
            for id in self.graph.incoming(key) {
                if self.admits(id, f) {
                    queue.add(region(self.graph.portals()[&id].from), Some(i))?;
                }
            }
            i += 1;
        }
        queue.index(start).ok_or_else(|| self.failure())
    }
}
impl<V: SurfacePoint> NavQuery<'_, V> {
    /// Minimum-hop regional candidate. Refine before using it for movement.
    pub fn find_regional_path(
        &self,
        start: RegionKey,
        goal: RegionKey,
        filter: impl Borrow<NavQueryFilter>,
        mut budget: QueryBudget,
        scratch: &mut QueryScratch,
        out: &mut Vec<RegionKey>,
    ) -> SearchOutcome {
        out.clear();
        let q = &mut scratch.regions;
        let result = self
            .0
            .root
            .regions_to(start, goal, filter.borrow(), &mut budget, q, false);
        let mut i = match result {
            Ok(i) => i,
            Err(e) => return e,
        };
        loop {
            let (key, next) = q.items[i];
            if push(out, key).is_err() {
                out.clear();
                return ScratchTooSmall;
            }
            let Some(j) = next else {
                return Complete;
            };
            i = j;
        }
    }
}
