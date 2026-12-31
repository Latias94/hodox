//! Owned route suffix. No view handles or references to the search arena escape.
use super::*;
use crate::{
    TileKey,
    filter::{NavAreaId, NavQueryFilter, OffMeshKind, OffMeshLinkPolicy},
    identity::*,
    surface::SurfacePoint,
};
use alloc::vec::Vec;
use verim::DVec3;

/// An explicit host action or a local point on the pulled surface path.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NavPathStep<V> {
    /// Continuous motion to this position.
    Surface(V),
    /// Host-managed traversal between two snapped anchors.
    OffMeshLink {
        /// Allocated link identity.
        id: OffMeshLinkId,
        /// Directed face pair used by this traversal.
        crossing: LinkCrossingKey,
        /// Departure position.
        start: V,
        /// Arrival position.
        end: V,
        /// Host traversal implementation.
        traversal: OffMeshKind,
        /// Authored tag.
        tag: u32,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Crossing {
    Portal {
        identity: SurfaceCrossing,
        outgoing: [DVec3; 2],
        incoming: [DVec3; 2],
        crease: bool,
    },
    Link {
        crossing: LinkCrossingKey,
        rate: f64,
        start: DVec3,
        end: DVec3,
        world: [DVec3; 2],
        traversal: OffMeshKind,
        tag: u32,
        policy: OffMeshLinkPolicy,
    },
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Visit {
    pub key: SurfaceKey,
    pub area: NavAreaId,
    pub rate: f64,
    pub entry: DVec3,
    pub via: Option<RegionalPortal>,
    pub crossing: Option<Crossing>,
}
#[derive(Debug, Clone, Copy, PartialEq)]
struct Product {
    coord: TileKey,
    epoch: TileEpoch,
    stamp: [u8; 32],
    last: usize,
}
/// Result of checking the unconsumed route against a view and filter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CorridorStatus {
    /// All dependencies and costs still match.
    Valid,
    /// The route is usable but its policy or price changed.
    CostChanged,
    /// A mask, filter or traversal policy prevents travel.
    Blocked,
    /// The geometry, crossing or occupant changed.
    TopologyChanged,
}
/// Logical face sequence and per-visit dependencies, independent of physical slots.
#[derive(Debug, Clone, Default)]
pub struct PathCorridor {
    head: usize,
    pub(super) visits: Vec<Visit>,
    products: Vec<Product>,
    pub(super) goal: DVec3,
}
impl PartialEq for PathCorridor {
    fn eq(&self, other: &Self) -> bool {
        self.goal == other.goal
            && self.remaining() == other.remaining()
            && self.remaining_products().eq(other.remaining_products())
    }
}
impl PathCorridor {
    pub(super) fn remaining(&self) -> &[Visit] {
        &self.visits[self.head..]
    }
    fn remaining_products(&self) -> impl Iterator<Item = Product> + '_ {
        self.products.iter().filter_map(|p| {
            Some(Product {
                last: p.last.checked_sub(self.head)?,
                ..*p
            })
        })
    }
    /// Destination in the original occupant's local frame, as stored in [`CorridorState`].
    pub fn local_goal(&self) -> DVec3 {
        self.goal
    }
    /// Sheet of the current visit, if any.
    pub fn layer(&self) -> Option<SurfaceSheetId> {
        self.first_surface().map(|s| s.sheet)
    }
    /// First unconsumed surface.
    pub fn first_surface(&self) -> Option<SurfaceKey> {
        self.current_surface()
    }
    /// Destination surface, if any.
    pub fn last_surface(&self) -> Option<SurfaceKey> {
        self.remaining().last().map(|v| v.key)
    }
    /// Number of visits in the live suffix, including the current face.
    pub fn remaining_len(&self) -> usize {
        self.len()
    }

    /// Ensure capacity for the complete route and its distinct tile products.
    /// Existing visits and larger reservations are retained.
    pub fn reserve_for(&mut self, max_visits: usize, max_products: usize) {
        self.visits
            .reserve(max_visits.saturating_sub(self.visits.len()));
        self.products
            .reserve(max_products.saturating_sub(self.products.len()));
    }
    /// Whether no visits remain.
    pub fn is_empty(&self) -> bool {
        self.remaining().is_empty()
    }
    /// Number of remaining visits, including the current face and revisits.
    pub fn len(&self) -> usize {
        self.remaining().len()
    }
    /// Logical identity of the current face.
    pub fn current_surface(&self) -> Option<SurfaceKey> {
        self.remaining().first().map(|v| v.key)
    }
    /// First pending traversal and its required admission policy.
    pub fn next_link(&self) -> Option<(OffMeshLinkId, OffMeshLinkPolicy)> {
        self.links().next()
    }
    /// Remaining faces, including the current face.
    pub fn surfaces(&self) -> impl ExactSizeIterator<Item = SurfaceKey> + '_ {
        self.remaining().iter().map(|v| v.key)
    }
    pub(super) fn index_products(
        &mut self,
        lookup: impl Fn(TileKey) -> (TileEpoch, [u8; 32]),
    ) -> Result<(), SearchOutcome> {
        // A host may reserve only distinct products. In that case avoid
        // writing a temporary product per run before deduplicating revisits.
        let compact = self.products.capacity() < self.visits.len();
        for (last, v) in self.visits.iter().enumerate() {
            let coord = v.key.tile_key();
            if let Some(prev) = self.products.last_mut()
                && prev.coord == coord
            {
                prev.last = last;
                continue;
            }
            if compact && let Some(prev) = self.products.iter_mut().find(|p| p.coord == coord) {
                prev.last = last;
                continue;
            }
            let (epoch, stamp) = lookup(coord);
            push(
                &mut self.products,
                Product {
                    coord,
                    epoch,
                    stamp,
                    last,
                },
            )?;
        }
        // Keep the final usage so consuming a prefix preserves later revisits.
        self.products
            .sort_unstable_by_key(|p| (p.coord, core::cmp::Reverse(p.last)));
        self.products.dedup_by_key(|p| p.coord);
        Ok(())
    }
    /// Island-scoped product dependencies in canonical order.
    pub fn tile_keys(&self) -> impl Iterator<Item = (TileKey, TileEpoch)> + '_ {
        self.remaining_products().map(|p| (p.coord, p.epoch))
    }
    /// Remaining directed crossings in route order, including repeated traversals.
    pub fn link_crossings(&self) -> impl Iterator<Item = LinkCrossingKey> + '_ {
        self.remaining().iter().filter_map(|v| match v.crossing {
            Some(Crossing::Link { crossing, .. }) => Some(crossing),
            _ => None,
        })
    }
    /// Remaining link commitments and required admission policy.
    pub fn links(&self) -> impl Iterator<Item = (OffMeshLinkId, OffMeshLinkPolicy)> + '_ {
        self.remaining().iter().filter_map(|v| match v.crossing {
            Some(Crossing::Link {
                crossing, policy, ..
            }) => Some((crossing.link, policy)),
            _ => None,
        })
    }
    /// Consume everything before the first occurrence, including the current
    /// face in the lookup. Use explicit visits or link completion for revisits.
    pub fn advance(&mut self, reached_surface: SurfaceKey) -> bool {
        let Some(i) = self.surfaces().position(|key| key == reached_surface) else {
            return false;
        };
        self.advance_to_visit(i)
    }
    /// Consume through the landing of the next link, only if its identity matches.
    pub fn complete_next_link(&mut self, link_id: OffMeshLinkId) -> bool {
        let next = self
            .remaining()
            .iter()
            .enumerate()
            .find_map(|(i, v)| match v.crossing {
                Some(Crossing::Link { crossing, .. }) => Some((i, crossing.link)),
                _ => None,
            });
        next.is_some_and(|(i, id)| id == link_id && self.advance_to_visit(i))
    }
    /// Make a zero-based visit of the remaining corridor current, consuming its entry.
    pub fn advance_to_visit(&mut self, visit_index: usize) -> bool {
        if visit_index >= self.len() {
            return false;
        }
        self.head += visit_index;
        if self.head >= 16 && self.head >= self.visits.len() - self.head {
            self.visits.drain(..self.head);
            self.products.retain_mut(|p| {
                let Some(last) = p.last.checked_sub(self.head) else {
                    return false;
                };
                p.last = last;
                true
            });
            self.head = 0;
        }
        self.visits[self.head].via = None;
        self.visits[self.head].crossing = None;
        true
    }
    /// Recheck only dependencies touched by this publication. Apply changes in order.
    pub fn validate<V: SurfacePoint>(&self, changes: &NavChangeSet, view: &NavView<V>) -> bool {
        self.check(Some(changes), view)
    }
    pub(super) fn check<V: SurfacePoint>(
        &self,
        changes: Option<&NavChangeSet>,
        view: &NavView<V>,
    ) -> bool {
        self.status(changes, view, None, self.len()) == CorridorStatus::Valid
    }
    /// Recheck all remaining visits and crossings with the caller's current filter.
    pub fn revalidate<V: SurfacePoint>(
        &self,
        view: &NavView<V>,
        filter: impl core::borrow::Borrow<NavQueryFilter>,
    ) -> CorridorStatus {
        self.status(None, view, Some(filter.borrow()), self.len())
    }
    pub(super) fn check_prefix<V: SurfacePoint>(&self, view: &NavView<V>, count: usize) -> bool {
        self.status(None, view, None, count) == CorridorStatus::Valid
    }
    fn status<V: SurfacePoint>(
        &self,
        changes: Option<&NavChangeSet>,
        view: &NavView<V>,
        filter: Option<&NavQueryFilter>,
        count: usize,
    ) -> CorridorStatus {
        use CorridorStatus::*;
        let graph = view.regional_graph();
        let touched = |coord| changes.is_none_or(|c| c.tile_keys.binary_search(&coord).is_ok());
        let full = count == self.len();
        if count == 0
            || full
                && self.products.iter().any(|p| {
                    p.last >= self.head
                        && touched(p.coord)
                        && graph.product(p.coord) != Some(&p.stamp)
                })
        {
            return TopologyChanged;
        }
        let mut status = Valid;
        for v in &self.remaining()[..count] {
            if touched(v.key.tile_key()) {
                if !full && graph.product(v.key.tile_key()) != self.product_stamp(v.key.tile_key())
                {
                    return TopologyChanged;
                }
                let Some(face) = view.resolve_surface(v.key) else {
                    return TopologyChanged;
                };
                if face.masked
                    || filter.is_some_and(|f| {
                        f.profile != face.tile.profile() || !f.areas.contains(face.area)
                    })
                {
                    return Blocked;
                }
                if face.area != v.area
                    || filter.is_some_and(|f| {
                        f.effective_cost(face.area, face.tile.cooked_costs()) != v.rate
                    })
                {
                    status = CostChanged;
                }
            }
            let Some(edge) = v.via else { continue };
            let mut check = touched(edge.from.tile_key()) || touched(edge.to.tile_key());
            if let Some(Crossing::Link {
                crossing,
                world,
                rate,
                ..
            }) = v.crossing
            {
                let id = crossing.link;
                check |= changes.is_none_or(|c| c.links.binary_search(&id).is_ok());
                if !check {
                    continue;
                }
                let Some(link) = view.link(id) else {
                    return TopologyChanged;
                };
                if view.policy(id) != Some(OffMeshLinkPolicy::Open)
                    || filter.is_some_and(|f| !f.admits_link(link.desc.area, link.desc.traversal))
                {
                    return Blocked;
                }
                if let Some(f) = filter {
                    let Some(face) = view.resolve_surface(crossing.from) else {
                        return TopologyChanged;
                    };
                    if link.desc.cost_multiplier
                        * f.effective_cost(link.desc.area, face.tile.cooked_costs())
                        != rate
                    {
                        status = CostChanged;
                    }
                }
                if edge.from.island != edge.to.island {
                    let mut current = link.points.map(V::xyz);
                    if crossing.reverse {
                        current.swap(0, 1);
                    }
                    if current
                        .into_iter()
                        .zip(world)
                        .any(|(a, b)| (a - b).length() > link.desc.max_snap_distance)
                    {
                        return TopologyChanged;
                    }
                    if filter.is_some()
                        && (current[0] - current[1]).length() != (world[0] - world[1]).length()
                    {
                        status = CostChanged;
                    }
                }
            }
            if check
                && graph.portals().get(&edge.id).is_none_or(|p| {
                    p.from != edge.from
                        || p.to != edge.to
                        || p.dependency_stamp != edge.dependency_stamp
                })
            {
                if view.is_surface_masked(edge.from) || view.is_surface_masked(edge.to) {
                    return Blocked;
                }
                return TopologyChanged;
            }
        }
        status
    }
}

/// Reusable caller storage. Cost is the discrete arrival-state cost before string pulling.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PathOutput<V> {
    /// Surface corners, lifted creases and typed traversals.
    pub steps: Vec<NavPathStep<V>>,
    /// Remaining logical dependencies.
    pub corridor: PathCorridor,
    /// Sum including the terminal segment to the actual returned destination.
    pub cost: f64,
}
impl<V> PathOutput<V> {
    /// Reserve space for `n` faces and `n` output steps independently.
    pub fn with_capacity(n: usize) -> Self {
        Self {
            steps: Vec::with_capacity(n),
            corridor: PathCorridor {
                head: 0,
                visits: Vec::with_capacity(n),
                products: Vec::with_capacity(n),
                goal: DVec3::ZERO,
            },
            cost: 0.,
        }
    }
    /// Discard a cancelled route, its dependencies and cost without releasing storage.
    /// [`NavQuery::find_path`] already does this at the start of each request.
    pub fn clear(&mut self) {
        self.steps.clear();
        self.corridor.head = 0;
        self.corridor.visits.clear();
        self.corridor.products.clear();
        self.corridor.goal = DVec3::ZERO;
        self.cost = 0.;
    }
}
/// Planar path output.
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type PathOutput2d = PathOutput<verim::DVec2>;
/// Spatial path output.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type PathOutput3d = PathOutput<verim::DVec3>;

/// Result of incorporating a continuous walk into the remaining route.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CorridorMoveOutcome {
    /// The live face remains on the continuous prefix.
    Valid,
    /// A reverse walk back to the continuous prefix was inserted.
    Spliced,
    /// Movement succeeded and the retained route was repriced. Replanning may improve it.
    CostChanged,
    /// Admission failed or the walk would bypass a pending traversal.
    Blocked,
    /// The walk or a geometry dependency no longer matches.
    Invalidated,
    /// The complete splice would exceed reserved storage. Nothing changed.
    ScratchTooSmall,
}

/// Logical crossing data for a saved route. Geometry is rebuilt on rebind.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CorridorEntry {
    /// First visit, with an island-local position (XY embedded as XZ).
    Start(DVec3),
    /// Continuous crossing in the preceding face's winding.
    Portal(SurfaceCrossing),
    /// Directed traversal, including the rate charged on departure.
    Link {
        /// Directed pair of incident faces.
        crossing: LinkCrossingKey,
        /// Saved unit cost.
        rate: f64,
        /// Original anchors for the cross-island displacement limit.
        world: [DVec3; 2],
    },
}
/// One saved dependency. A host can encode the fields without engine handles.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CorridorVisitState {
    /// Island, occupant, tile, sheet and logical face.
    pub surface: SurfaceKey,
    /// Effective policy at planning time.
    pub area: NavAreaId,
    /// Effective cost per unit length.
    pub rate: f64,
    /// Fingerprint of the visible geometry and product selection.
    pub product: [u8; 32],
    /// Seam or link dependency fingerprint, absent for interior edges.
    pub dependency: Option<[u8; 32]>,
    /// How the route reached this face.
    pub entry: CorridorEntry,
}
/// Host-owned logical route, independent of a publication or scratch arena.
#[derive(Debug, Clone, PartialEq)]
pub struct CorridorState {
    /// Ordered suffix including the live face.
    pub visits: Vec<CorridorVisitState>,
    /// Destination in its occupant's local coordinates (XY embedded as XZ).
    pub goal: DVec3,
}
impl PathCorridor {
    fn product_stamp(&self, key: TileKey) -> Option<&[u8; 32]> {
        let i = self.products.binary_search_by_key(&key, |p| p.coord).ok()?;
        Some(&self.products[i].stamp)
    }
    /// Resolve the destination in the current pose of its original occupant.
    pub fn goal<V: SurfacePoint>(&self, view: &NavView<V>) -> Option<SurfaceLocation<V>> {
        let key = self.last_surface()?;
        if view.resolve_surface(key)?.masked
            || view.regional_graph().product(key.tile_key()) != self.product_stamp(key.tile_key())
        {
            return None;
        }
        let point = view
            .island(key.island)?
            .pose
            .local_to_world(V::from_xyz(self.goal));
        point
            .xyz()
            .is_finite()
            .then_some(SurfaceLocation { key, point })
    }
    /// Allocate a logical copy of the remaining route for host persistence.
    pub fn export_state(&self) -> CorridorState {
        let visits = self
            .remaining()
            .iter()
            .map(|v| CorridorVisitState {
                surface: v.key,
                area: v.area,
                rate: v.rate,
                product: *self.product_stamp(v.key.tile_key()).expect("indexed visit"),
                dependency: v.via.map(|p| p.dependency_stamp),
                entry: match v.crossing {
                    None => CorridorEntry::Start(v.entry),
                    Some(Crossing::Portal { identity, .. }) => CorridorEntry::Portal(identity),
                    Some(Crossing::Link {
                        crossing,
                        rate,
                        world,
                        ..
                    }) => CorridorEntry::Link {
                        crossing,
                        rate,
                        world,
                    },
                },
            })
            .collect();
        CorridorState {
            visits,
            goal: self.goal,
        }
    }
    /// Rebuild an owned corridor from a logical save, validating every face,
    /// opening, cost, traversal and endpoint against the restored publication.
    pub fn rebind<V: SurfacePoint>(
        state: &CorridorState,
        view: &NavView<V>,
        filter: impl core::borrow::Borrow<NavQueryFilter>,
    ) -> Result<Self, CorridorStatus> {
        let mut route = Self::default();
        route.reserve_for(state.visits.len(), state.visits.len());
        match route.rebind_into(state, view, filter) {
            CorridorStatus::Valid => Ok(route),
            status => Err(status),
        }
    }
    /// Replace this route from a logical save, reusing both reservations.
    /// Failure leaves an empty corridor with its storage intact.
    pub fn rebind_into<V: SurfacePoint>(
        &mut self,
        state: &CorridorState,
        view: &NavView<V>,
        filter: impl core::borrow::Borrow<NavQueryFilter>,
    ) -> CorridorStatus {
        self.head = 0;
        self.visits.clear();
        self.products.clear();
        self.goal = state.goal;
        let f = filter.borrow();
        let status = match self.restore_visits(state, view, f) {
            Ok(()) => self.revalidate(view, f),
            Err(status) => status,
        };
        if status != CorridorStatus::Valid {
            self.visits.clear();
            self.products.clear();
            self.goal = DVec3::ZERO;
        }
        status
    }
    fn restore_visits<V: SurfacePoint>(
        &mut self,
        state: &CorridorState,
        view: &NavView<V>,
        f: &NavQueryFilter,
    ) -> Result<(), CorridorStatus> {
        use CorridorStatus::*;
        for record in &state.visits {
            let key = record.surface;
            let face = view.resolve_surface(key).ok_or(TopologyChanged)?;
            if view.regional_graph().product(key.tile_key()) != Some(&record.product) {
                return Err(TopologyChanged);
            }
            if face.masked || face.tile.profile() != f.profile || !f.areas.contains(face.area) {
                return Err(Blocked);
            }
            let visit = match (self.last_surface(), record.entry) {
                (None, CorridorEntry::Start(p)) => {
                    let v = view
                        .corridor_start(
                            SurfaceLocation {
                                key,
                                point: V::from_xyz(p),
                            },
                            f,
                            true,
                        )
                        .ok_or(TopologyChanged)?;
                    if v.entry != p {
                        return Err(TopologyChanged);
                    }
                    v
                }
                (Some(prev), CorridorEntry::Portal(identity)) => view
                    .portal_visit(prev, key, identity, false, f)
                    .ok_or(TopologyChanged)?,
                (
                    Some(prev),
                    CorridorEntry::Link {
                        crossing,
                        rate,
                        world,
                    },
                ) if crossing.from == prev && crossing.to == key => {
                    if world.iter().any(|p| !p.is_finite()) {
                        return Err(TopologyChanged);
                    }
                    let mut visit = view.link_visit(crossing, f).ok_or(Blocked)?;
                    let Some(Crossing::Link {
                        rate: current,
                        world: anchors,
                        ..
                    }) = &mut visit.crossing
                    else {
                        return Err(TopologyChanged);
                    };
                    if *current != rate {
                        return Err(CostChanged);
                    }
                    *anchors = world;
                    visit
                }
                _ => return Err(TopologyChanged),
            };
            if visit.via.map(|p| p.dependency_stamp) != record.dependency {
                return Err(TopologyChanged);
            }
            if (visit.area, visit.rate) != (record.area, record.rate) {
                return Err(CostChanged);
            }
            self.visits.push(visit);
        }
        let key = self.last_surface().ok_or(TopologyChanged)?;
        let goal = view
            .corridor_start(
                SurfaceLocation {
                    key,
                    point: V::from_xyz(state.goal),
                },
                f,
                true,
            )
            .ok_or(TopologyChanged)?;
        if goal.entry != state.goal {
            return Err(TopologyChanged);
        }
        if self.try_reindex(view).is_err() {
            // The caller reserved fewer slots than there are distinct products.
            self.reserve_for(self.len(), self.len());
            self.try_reindex(view).expect("one slot per visit");
        }
        Ok(())
    }
    fn try_reindex<V: SurfacePoint>(&mut self, view: &NavView<V>) -> Result<(), SearchOutcome> {
        self.products.clear();
        self.index_products(|key| {
            (
                view.tiles()[&key].epoch(),
                *view.regional_graph().product(key).unwrap(),
            )
        })
    }
    /// Incorporate visits from [`NavQuery::move_along_surface`]. Only the
    /// continuous prefix before the first pending link can be consumed.
    /// Errors preserve the entire route. An empty walk can update the current face.
    pub fn move_position<V: SurfacePoint>(
        &mut self,
        current: SurfaceLocation<V>,
        visited: &[SurfaceVisit],
        view: &NavView<V>,
        filter: impl core::borrow::Borrow<NavQueryFilter>,
    ) -> CorridorMoveOutcome {
        use CorridorMoveOutcome::*;
        let f = filter.borrow();
        let status = self.revalidate(view, f);
        match status {
            CorridorStatus::Blocked => return Blocked,
            CorridorStatus::TopologyChanged => return Invalidated,
            _ => {}
        }
        let first = self.visits[self.head].key;
        if visited
            .first()
            .is_some_and(|v| v.surface != first || v.entered_via.is_some())
            || visited.last().map_or(first, |v| v.surface) != current.key
        {
            return Invalidated;
        }
        let end = self
            .remaining()
            .iter()
            .position(|v| matches!(v.crossing, Some(Crossing::Link { .. })))
            .unwrap_or(self.len());
        let mut join = (0, 0);
        let reverse = |i: usize| {
            view.portal_visit(
                visited[i - 1].surface,
                visited[i].surface,
                visited[i].entered_via?,
                true,
                f,
            )
        };
        for (i, v) in visited.iter().enumerate() {
            let Some(face) = view.resolve_surface(v.surface) else {
                return Invalidated;
            };
            if face.masked || face.tile.profile() != f.profile || !f.areas.contains(face.area) {
                return Blocked;
            }
            if i != 0 && reverse(i).is_none() {
                return Invalidated;
            }
            if let Some(j) = self.remaining()[..end]
                .iter()
                .position(|old| old.key == v.surface)
            {
                join = (i, j);
            } else if self.remaining()[end..]
                .iter()
                .any(|old| old.key == v.surface)
            {
                return Blocked;
            }
        }
        let Some(start) = view.corridor_start(current, f, false) else {
            return Invalidated;
        };
        let (at, skip) = join;
        // Trace backwards, erasing loops at repeated side-step faces. Replay
        // this same sequence after preflight, without a temporary vector.
        let backtrack = || {
            let mut i = visited.len().saturating_sub(1);
            core::iter::from_fn(move || {
                if i <= at {
                    return None;
                }
                let key = visited[i].surface;
                let j = at
                    + visited[at..=i]
                        .iter()
                        .position(|v| v.surface == key)
                        .unwrap();
                i = j - 1;
                Some(j)
            })
        };
        let extra = backtrack().count();
        let len = self.len() - skip + extra;
        if len > self.visits.capacity() {
            return ScratchTooSmall;
        }
        if extra > 0 && len > self.products.capacity() {
            let retained = self
                .products
                .iter()
                .filter(|p| p.last >= self.head + skip)
                .count();
            let mut count = retained;
            for (i, j) in backtrack().enumerate() {
                let key = visited[j].surface.tile_key();
                if !self
                    .products
                    .iter()
                    .any(|p| p.coord == key && p.last >= self.head + skip)
                    && !backtrack()
                        .take(i)
                        .any(|k| visited[k].surface.tile_key() == key)
                {
                    count += 1;
                }
            }
            if count > self.products.capacity() {
                return ScratchTooSmall;
            }
        }
        self.advance_to_visit(skip);
        if extra > 0 {
            let old_len = self.visits.len();
            if len > old_len {
                self.visits.resize(len, start);
            }
            self.visits.copy_within(self.head..old_len, extra);
            self.visits.truncate(len);
            self.head = 0;
            for (i, j) in backtrack().enumerate() {
                self.visits[i + 1] = reverse(j).expect("preflighted opening");
            }
        }
        self.visits[self.head] = start;
        if extra > 0 {
            self.try_reindex(view)
                .expect("capacity checked before splice");
        }
        if status == CorridorStatus::CostChanged {
            for visit in &mut self.visits[self.head + extra + 1..] {
                if let Some(Crossing::Link { crossing, .. }) = visit.crossing {
                    *visit = view.link_visit(crossing, f).expect("validated link");
                } else {
                    let face = view.resolve_surface(visit.key).expect("validated suffix");
                    visit.area = face.area;
                    visit.rate = f.effective_cost(face.area, face.tile.cooked_costs());
                    if let Some(edge) = visit.via {
                        visit.via = view.regional_graph().portals().get(&edge.id).copied();
                    }
                }
            }
            return CostChanged;
        }
        if extra == 0 { Valid } else { Spliced }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn logical_prefix_compacts_without_losing_late_tile_revisits() {
        let mut route = PathOutput::<DVec3>::with_capacity(64).corridor;
        for i in 0..48 {
            route.visits.push(Visit {
                key: SurfaceKey {
                    tile: TileCoord(i % 17, 0),
                    face: LogicalFaceId(i as u64),
                    ..Default::default()
                },
                entry: DVec3::ZERO,
                area: NavAreaId::DEFAULT,
                rate: 1.,
                via: None,
                crossing: None,
            });
        }
        route.index_products(|_| (TileEpoch(0), [0; 32])).unwrap();
        for i in 1..48 {
            assert!(route.advance_to_visit(1));
            assert_eq!(route.tile_keys().count(), (48 - i).min(17));
            assert_eq!(route.first_surface().unwrap().face, LogicalFaceId(i as u64));
            assert_eq!(route.export_state().visits.len(), 48 - i);
            assert_eq!(route.last_surface().unwrap().face, LogicalFaceId(47));
            if i == 23 {
                assert_eq!(route.head, 23);
            }
            if i == 24 {
                assert_eq!(route.head, 0);
            }
        }
        assert!(!route.advance_to_visit(1));
    }
}
