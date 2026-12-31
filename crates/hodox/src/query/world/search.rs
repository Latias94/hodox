//! Exact search on the directed midpoint/anchor graph. Pulling changes geometry,
//! while the published cost remains the settled discrete route cost.
use super::scratch::{Arrival, Frontier, Goal, Queue, StateKey};
use super::*;
use crate::query::MultiGoalSearchResult;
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
    pub(super) fn across(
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
                identity: portal.identity(side, interval_index),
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
            Arrival::Goal(_) => return Err(Invalidated),
        };
        if t.is_some_and(|edge| edge.key != key) {
            return Err(Invalidated);
        }
        // A rounded midpoint can fall strictly on the source side. Persist a
        // representable destination entry so prefix consumption remains rebindable.
        let entry = if matches!(key.1, Arrival::Portal { .. }) {
            let tile = &self.tiles[&key.0.tile_key()];
            projection::lift(tile, tile.index(key.0), V::from_xyz(entry).plane())
        } else {
            entry
        };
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
    selected: usize,
    point: DVec3,
    cost: f64,
    kind: SearchOutcome,
}
struct Planner<'a, V> {
    root: &'a NavSnapshot<V>,
    filter: &'a NavQueryFilter,
    goals: &'a [Goal],
    multi: bool,
    partial: bool,
}
impl<V: SurfacePoint> Planner<'_, V> {
    fn solve(
        &self,
        from: SurfaceKey,
        start: DVec3,
        budget: &mut QueryBudget,
        regions: &mut Queue<RegionKey>,
        open: &mut Frontier,
    ) -> Result<Solution, SearchOutcome> {
        let root = self.root;
        let f = self.filter;
        let Goal {
            key: goal,
            point: target,
            ..
        } = self.goals[0];
        let coarse = !self.multi && region(from) != region(goal) && !self.partial;
        if coarse {
            root.regions_to(region(from), region(goal), f, budget, regions, true)?;
        }
        // The single-frame bound cannot compare positions in different frames.
        let scale = if root.islands.len() > 1 {
            0.
        } else {
            root.lower_bound(f)
        };
        let heuristic = |p, budget: &mut QueryBudget| -> Result<f64, SearchOutcome> {
            if scale == 0. {
                return Ok(0.);
            }
            let mut bound = f64::INFINITY;
            for goal in self.goals {
                if self.multi {
                    budget.charge()?;
                }
                bound = bound.min(distance(p, goal.point) * scale);
            }
            // Leave room for rounding in the sum of short discounted edges.
            Ok(if bound.is_finite() {
                (bound * (1. - 1e-12)).max(0.)
            } else {
                0.
            })
        };
        open.clear();
        open.relax(
            StateKey(from, Arrival::Start),
            start,
            scratch::CompensatedCost::default(),
            heuristic(start, budget)?,
            None,
        )?;
        let mut fallback = None;
        while let Some(i) = open.pop() {
            budget.charge()?;
            let state = open.states[i];
            let key = state.key.0;
            if let Arrival::Goal(selected) = state.key.1 {
                return Ok(Solution {
                    last: state.parent.unwrap(),
                    selected,
                    point: state.point,
                    cost: state.g.value(),
                    kind: Complete,
                });
            }
            let unit = root.face_cost(key, f);
            let walk = |point| state.g.add(distance(state.point, point) * unit);
            for goal in self.goals {
                if self.multi {
                    budget.charge()?;
                }
                if key == goal.key {
                    open.relax(
                        StateKey(key, Arrival::Goal(goal.index)),
                        goal.point,
                        walk(goal.point),
                        0.,
                        Some(i),
                    )?;
                }
            }
            if self.partial {
                let tile = &root.tiles[&key.tile_key()];
                let face = tile.index(key);
                let tri = tile.points(face).map(V::xyz);
                let local_target = if key.island == goal.island {
                    target
                } else {
                    root.frame(key.island)
                        .world_to_local(V::from_xyz(root.world(goal.island, target)))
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
                                selected: 0,
                                point: p,
                                cost: rank.1.value(),
                                kind: Partial,
                            },
                        ));
                    }
                }
            }
            for edge in root.transitions(key, f) {
                if coarse && regions.index(region(edge.key.0)).is_none() {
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
                let cost = walk(a).add(span * rate);
                let h = if cost.needs_dijkstra() {
                    0.
                } else {
                    heuristic(b, budget)?
                };
                open.relax(edge.key, b, cost, h, Some(i))?;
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
        let plan = Planner {
            root,
            filter: f,
            multi: false,
            partial,
            goals: &[Goal {
                index: 0,
                key: destination.key,
                point: destination.point.xyz(),
            }],
        };
        plan.execute(origin, &mut budget, &mut scratch.search, out)
            .map_or_else(|e| e, |s| s.kind)
    }

    /// Search once from a world position to the cheapest admitted explicit goal.
    /// Invalid goals are ignored. No admissible endpoint yields `Unknown`.
    /// Reserve one scratch goal per admitted input and an arrival per terminal.
    pub fn find_path_to_any(
        &self,
        start: V,
        goals: &[SurfaceLocation<V>],
        filter: impl Borrow<NavQueryFilter>,
        budget: QueryBudget,
        scratch: &mut QueryScratch,
        out: &mut PathOutput<V>,
    ) -> MultiGoalSearchResult<V> {
        let f = filter.borrow();
        let origin = self.0.root.anchor(start, f).map(|a| SurfaceLocation {
            key: a.key,
            point: a.point,
        });
        self.plan_any(origin, goals, f, budget, scratch, out)
    }

    /// As [`Self::find_path_to_any`], retaining the start's explicit sheet identity.
    pub fn find_path_from_to_any(
        &self,
        start: SurfaceLocation<V>,
        goals: &[SurfaceLocation<V>],
        filter: impl Borrow<NavQueryFilter>,
        budget: QueryBudget,
        scratch: &mut QueryScratch,
        out: &mut PathOutput<V>,
    ) -> MultiGoalSearchResult<V> {
        let f = filter.borrow();
        self.plan_any(
            self.local_location(start, None, f),
            goals,
            f,
            budget,
            scratch,
            out,
        )
    }

    fn plan_any(
        &self,
        origin: Option<SurfaceLocation<V>>,
        goals: &[SurfaceLocation<V>],
        f: &NavQueryFilter,
        mut budget: QueryBudget,
        scratch: &mut QueryScratch,
        out: &mut PathOutput<V>,
    ) -> MultiGoalSearchResult<V> {
        out.clear();
        let result = (|| {
            let origin = origin.ok_or(Unknown)?;
            scratch.goals.clear();
            for (index, &location) in goals.iter().enumerate() {
                budget.charge()?;
                if let Some(hit) = self.local_location(location, None, f) {
                    push(
                        &mut scratch.goals,
                        Goal {
                            index,
                            key: hit.key,
                            point: hit.point.xyz(),
                        },
                    )?;
                }
            }
            if scratch.goals.is_empty() {
                return Err(Unknown);
            }
            let plan = Planner {
                root: &self.0.root,
                filter: f,
                goals: &scratch.goals,
                multi: true,
                partial: false,
            };
            plan.execute(origin, &mut budget, &mut scratch.search, out)
        })();
        match result {
            Ok(s) => MultiGoalSearchResult {
                outcome: Complete,
                selected_goal: Some(s.selected),
                goal_location: out.corridor.goal(self.0),
            },
            Err(outcome) => MultiGoalSearchResult {
                outcome,
                selected_goal: None,
                goal_location: None,
            },
        }
    }
}

impl<V: SurfacePoint> Planner<'_, V> {
    fn execute(
        &self,
        origin: SurfaceLocation<V>,
        budget: &mut QueryBudget,
        buffers: &mut scratch::SearchBuffers,
        out: &mut PathOutput<V>,
    ) -> Result<Solution, SearchOutcome> {
        let scratch::SearchBuffers {
            frontier,
            regions,
            route,
            hulls,
        } = buffers;
        let solution = self.solve(origin.key, origin.point.xyz(), budget, regions, frontier)?;
        self.reconstruct(&solution, frontier, route, out)
            .and_then(|()| funnel::pull(self.root, &out.corridor, budget, hulls, &mut out.steps))
            .inspect_err(|_| out.clear())?;
        Ok(solution)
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
            for (id, from) in self.graph.incoming(key) {
                // Published seams already exclude masked endpoints and preserve
                // the profile of the admitted destination. Links have extra policy.
                let open_seam = f.areas == NavAreaMask::ALL && !matches!(id, PortalId::Link(_));
                if open_seam || self.admits(id, f) {
                    queue.add(from, Some(i))?;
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
        let q = &mut scratch.search.regions;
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

impl<V: SurfacePoint> NavView<V> {
    pub(in crate::query) fn corridor_start(
        &self,
        location: SurfaceLocation<V>,
        f: &NavQueryFilter,
        local: bool,
    ) -> Option<Visit> {
        let hit = self
            .query()
            .local_location(location, local.then_some(location.key.island), f)?;
        self.root
            .visit(StateKey(hit.key, Arrival::Start), hit.point.xyz(), f)
            .ok()
    }

    // Source and destination have already been resolved and admitted by the
    // caller. Reverse the actual half-edge, never just the pair of face keys.
    pub(in crate::query) fn portal_visit(
        &self,
        from: SurfaceKey,
        to: SurfaceKey,
        identity: SurfaceCrossing,
        reverse: bool,
        f: &NavQueryFilter,
    ) -> Option<Visit> {
        let root = &self.root;
        let side = identity.edge;
        if side >= 3 {
            return None;
        }
        let p = root.portal(from, side, f)?;
        let index = p.intervals.iter().position(|&s| s == identity.interval)?;
        if p.dest != to || p.identity(side, index) != identity {
            return None;
        }
        let (source, side, portal) = if reverse {
            let other = if let Some((_, other)) = p.border {
                other
            } else {
                let tile = &root.tiles[&from.tile_key()];
                (tile.opposite()[tile.index(from) as usize][side as usize]? % 3) as u8
            };
            let back = root.portal(to, other, f)?;
            if back.dest != from || back.intervals.get(index) != Some(&identity.interval) {
                return None;
            }
            (to, other, back)
        } else {
            (from, side, p)
        };
        let transition = root.across(source, side, portal, index);
        root.visit(transition.key, transition.anchors()[1], f).ok()
    }
    pub(in crate::query) fn link_visit(
        &self,
        link: LinkCrossingKey,
        f: &NavQueryFilter,
    ) -> Option<Visit> {
        let id = PortalId::Link(link);
        self.root.graph.portals().get(&id)?;
        if !self.root.admits(id, f) {
            return None;
        }
        let edge = self.root.through(link, f);
        self.root.visit(edge.key, edge.anchors()[1], f).ok()
    }
}
