//! Published, directed regional graph. Weak labels only prove disconnection.
use super::scratch::Queue;
use super::*;
use crate::hash::CanonicalHasher;
use SearchOutcome::*;

/// Region in the island-scoped tile hierarchy.
pub type RegionKey = (IslandId, TileCoord, SurfaceSheetId);
/// Recover a regional node from a logical face.
pub fn region(key: SurfaceKey) -> RegionKey {
    (key.island, key.tile, key.sheet)
}

/// A directed logical edge in the regional graph.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum PortalId {
    /// Canonical border and reverse flag.
    Seam(u64, bool),
    /// Island-local border identity and reverse flag.
    IslandSeam(IslandId, u64, bool),
    /// World link and reverse flag.
    Link(OffMeshLinkId, bool),
}
impl PortalId {
    pub(super) fn seam((island, id): SeamKey, reverse: bool) -> Self {
        if island.0 == 0 {
            Self::Seam(id, reverse)
        } else {
            Self::IslandSeam(island, id, reverse)
        }
    }
}
/// Regional edge with precise face dependencies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RegionalPortal {
    /// Stable directed portal identity.
    pub id: PortalId,
    /// Departure face.
    pub from: SurfaceKey,
    /// Arrival face.
    pub to: SurfaceKey,
    /// Geometry, cost and endpoint product fingerprint.
    pub stamp: [u8; 32],
}
/// Regional graph change, ordered by directed portal identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PortalChange {
    /// Newly admitted edge.
    Added(RegionalPortal),
    /// Previous and replacement edges.
    Updated(RegionalPortal, RegionalPortal),
    /// Retired or closed edge.
    Removed(RegionalPortal),
}
#[derive(Debug, Default, Clone, PartialEq, Eq)]
struct Region {
    component: usize,
    areas: u64,
    incoming: Vec<PortalId>,
}
// Local connectivity, fingerprints and per-face indices never depend on pose.
#[derive(Debug, Default, PartialEq, Eq)]
struct SurfaceHierarchy {
    nodes: BTreeMap<RegionKey, Region>,
    labels: Vec<Vec<usize>>,
    products: BTreeMap<TileKey, [u8; 32]>,
    seams: BTreeMap<PortalId, RegionalPortal>,
}

// Weak component labels are flattened once at publication for O(1) rejection.
fn components(count: usize, edges: impl Iterator<Item = (usize, usize)>) -> Vec<usize> {
    let mut labels: Vec<_> = (0..=count).collect();
    fn find(labels: &mut [usize], mut i: usize) -> usize {
        while labels[i] != i {
            labels[i] = labels[labels[i]];
            i = labels[i];
        }
        i
    }
    for (a, b) in edges {
        let (a, b) = (find(&mut labels, a), find(&mut labels, b));
        labels[a.max(b)] = a.min(b);
    }
    for i in 0..labels.len() {
        labels[i] = find(&mut labels, i);
    }
    labels
}
impl SurfaceHierarchy {
    fn edge(
        &self,
        id: PortalId,
        from: SurfaceKey,
        to: SurfaceKey,
        mut h: CanonicalHasher,
    ) -> RegionalPortal {
        for k in [from, to] {
            h.field(&self.products[&k.tile_key()]);
        }
        RegionalPortal {
            id,
            from,
            to,
            stamp: h.finish(),
        }
    }
    fn labels_for(&self, edges: &BTreeMap<PortalId, RegionalPortal>) -> Vec<usize> {
        let component = |k| self.nodes[&region(k)].component;
        components(
            self.nodes.len(),
            edges.values().map(|e| (component(e.from), component(e.to))),
        )
    }
    fn build<V: SurfacePoint>(root: &NavSnapshot<V>) -> Self {
        let mut surface = Self::default();
        for (&coord, tile) in root.tiles.iter() {
            let mut h = CanonicalHasher::new("hodox.product.v1");
            // An XY corridor cannot be rebound to an otherwise identical flat XZ mesh.
            h.field(if V::from_xyz(DVec3::Y).xyz().y == 0. {
                b"XY"
            } else {
                b"XYZ"
            });
            h.field(&root.islands[&coord.0].incarnation.0.to_le_bytes());
            h.tile(tile);
            h.field(&root.mounted[&coord].variant.0.to_le_bytes());
            surface.products.insert(coord, h.finish());
            for (face, area) in tile.areas().iter().enumerate() {
                if root.masked(coord, face as u32) {
                    continue;
                }
                let key = root.key(coord, face as u32);
                surface.nodes.entry(region(key)).or_default().areas |= 1 << area.index();
            }
        }
        for (&id, b) in root.seams.iter() {
            for reverse in [false, true] {
                let (coord, (face, side)) = if reverse {
                    (b.tile_b, b.edge_b)
                } else {
                    (b.tile_a, b.edge_a)
                };
                let coord = (id.0, coord);
                let tile = &root.tiles[&coord];
                let from = root.key(coord, face);
                let f = NavQueryFilter::new(tile.profile(), NavAreaMask::ALL);
                if let Some(portal) = root.portal(from, side, &f) {
                    // One regional edge represents the union. Refinement enumerates
                    // every interval independently, using the same border record.
                    let to = portal.dest;
                    let mut h = CanonicalHasher::new("hodox.border.v1");
                    h.binding(b);
                    let id = PortalId::seam(id, reverse);
                    let edge = surface.edge(id, from, to, h);
                    surface
                        .nodes
                        .get_mut(&region(to))
                        .unwrap()
                        .incoming
                        .push(id);
                    surface.seams.insert(id, edge);
                }
            }
        }
        for (i, node) in surface.nodes.values_mut().enumerate() {
            node.component = i + 1;
        }
        let labels = surface.labels_for(&surface.seams);
        for node in surface.nodes.values_mut() {
            node.component = labels[node.component];
        }
        for (&(island, coord), tile) in root.tiles.iter() {
            surface.labels.push(
                tile.sheets()
                    .iter()
                    .map(|&sheet| {
                        surface
                            .nodes
                            .get(&(island, coord, sheet))
                            .map_or(0, |n| n.component)
                    })
                    .collect(),
            );
        }
        surface
    }
}
/// The ordered union of persistent seam portals and dynamic link portals.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct PortalDirectory {
    surface: Arc<SurfaceHierarchy>,
    external: BTreeMap<PortalId, RegionalPortal>,
}
impl PortalDirectory {
    /// Look up a directed portal.
    pub fn get(&self, id: &PortalId) -> Option<&RegionalPortal> {
        match id {
            PortalId::Link(..) => self.external.get(id),
            _ => self.surface.seams.get(id),
        }
    }
    /// Total number of directed edges.
    pub fn len(&self) -> usize {
        self.surface.seams.len() + self.external.len()
    }
    /// Whether there are no directed edges.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// Seams followed by links, in portal ID order.
    pub fn iter(&self) -> impl Iterator<Item = (&PortalId, &RegionalPortal)> {
        self.into_iter()
    }
    /// Directed portal identifiers in canonical order.
    pub fn keys(&self) -> impl Iterator<Item = &PortalId> {
        self.iter().map(|(id, _)| id)
    }
    /// Directed edges in canonical order.
    pub fn values(&self) -> impl Iterator<Item = &RegionalPortal> {
        self.iter().map(|(_, edge)| edge)
    }
    /// Whether this directed edge is admitted.
    pub fn contains_key(&self, id: &PortalId) -> bool {
        self.get(id).is_some()
    }
}
impl<'a> IntoIterator for &'a PortalDirectory {
    type Item = (&'a PortalId, &'a RegionalPortal);
    type IntoIter = core::iter::Chain<
        alloc::collections::btree_map::Iter<'a, PortalId, RegionalPortal>,
        alloc::collections::btree_map::Iter<'a, PortalId, RegionalPortal>,
    >;
    fn into_iter(self) -> Self::IntoIter {
        self.surface.seams.iter().chain(&self.external)
    }
}
impl core::ops::Index<&PortalId> for PortalDirectory {
    type Output = RegionalPortal;
    fn index(&self, id: &PortalId) -> &RegionalPortal {
        self.get(id).expect("published portal")
    }
}
/// Immutable graph of profile-compatible seams and admitted links. A world
/// anchor rebind only replaces the link indices and component remapping.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct RegionalGraph {
    portals: PortalDirectory,
    incoming: BTreeMap<RegionKey, Vec<PortalId>>,
    links: BTreeMap<SurfaceKey, Vec<PortalId>>,
    components: Vec<usize>,
}
impl RegionalGraph {
    /// Whether both graphs retain the exact same local hierarchy.
    pub fn shares_surface_hierarchy(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.portals.surface, &other.portals.surface)
    }
    /// Directed macro edges in canonical order.
    pub fn portals(&self) -> &PortalDirectory {
        &self.portals
    }
    /// Weak component label in this publication. Equality alone does not prove reachability.
    pub fn component(&self, key: RegionKey) -> Option<usize> {
        self.portals
            .surface
            .nodes
            .get(&key)
            .map(|n| self.components[n.component])
    }
    pub(super) fn label_at(&self, slot: u32, face: u32) -> usize {
        self.components[self.portals.surface.labels[slot as usize][face as usize]]
    }
    /// All mounted regions in logical order.
    pub fn regions(&self) -> impl Iterator<Item = RegionKey> + '_ {
        self.portals.surface.nodes.keys().copied()
    }
    pub(in crate::query) fn product(&self, key: TileKey) -> Option<&[u8; 32]> {
        self.portals.surface.products.get(&key)
    }
    pub(super) fn links(&self, key: SurfaceKey) -> impl Iterator<Item = PortalId> + '_ {
        self.links.get(&key).into_iter().flatten().copied()
    }
    pub(super) fn build<V: SurfacePoint>(root: &NavSnapshot<V>, rebuild_surface: bool) -> Self {
        let surface = if rebuild_surface {
            Arc::new(SurfaceHierarchy::build(root))
        } else {
            root.graph.portals.surface.clone()
        };
        let mut graph = Self {
            portals: PortalDirectory {
                surface,
                external: BTreeMap::new(),
            },
            ..Self::default()
        };
        for (&id, link) in root.resolved.iter() {
            if link
                .faces
                .iter()
                .any(|&key| root.masked(key.tile_key(), root.tiles[&key.tile_key()].index(key)))
                || root.links[&id] != OffMeshLinkPolicy::Open
            {
                continue;
            }
            for reverse in [false, true] {
                if reverse && !link.desc.bidirectional {
                    continue;
                }
                let i = usize::from(reverse);
                let mut h = CanonicalHasher::new("hodox.link.v1");
                h.resolved_link(link);
                let edge = graph.portals.surface.edge(
                    PortalId::Link(id, reverse),
                    link.faces[i],
                    link.faces[1 - i],
                    h,
                );
                graph
                    .incoming
                    .entry(region(edge.to))
                    .or_default()
                    .push(edge.id);
                graph.links.entry(edge.from).or_default().push(edge.id);
                graph.portals.external.insert(edge.id, edge);
            }
        }
        graph.components = graph.portals.surface.labels_for(&graph.portals.external);
        graph
    }
    pub(super) fn diff(&self, old: &Self) -> Vec<PortalChange> {
        let mut changes = BTreeMap::new();
        let mut compare = |before: &BTreeMap<PortalId, RegionalPortal>,
                           after: &BTreeMap<PortalId, RegionalPortal>| {
            for (&id, &edge) in before {
                if !after.contains_key(&id) {
                    changes.insert(id, PortalChange::Removed(edge));
                }
            }
            for (&id, &edge) in after {
                let change = match before.get(&id) {
                    None => PortalChange::Added(edge),
                    Some(&prior) if prior != edge => PortalChange::Updated(prior, edge),
                    _ => continue,
                };
                changes.insert(id, change);
            }
        };
        if !self.shares_surface_hierarchy(old) {
            compare(&old.portals.surface.seams, &self.portals.surface.seams);
        }
        compare(&old.portals.external, &self.portals.external);
        changes.into_values().collect()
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
            && f.areas.contains(tile.areas()[face as usize])
    }
    pub(super) fn admits(&self, id: PortalId, f: &NavQueryFilter) -> bool {
        let e = self.graph.portals[&id];
        self.allowed(e.from, f)
            && self.allowed(e.to, f)
            && match id {
                PortalId::Seam(..) | PortalId::IslandSeam(..) => true,
                PortalId::Link(link, _) => f.areas.contains(self.resolved[&link].desc.area),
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
            let node = self.graph.portals.surface.nodes.get(&key).ok_or(Unknown)?;
            if self.tiles[&(key.0, key.1)].profile() != f.profile || node.areas & f.areas.0 == 0 {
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
            for &id in self.graph.portals.surface.nodes[&key]
                .incoming
                .iter()
                .chain(self.graph.incoming.get(&key).into_iter().flatten())
            {
                if self.admits(id, f) {
                    queue.add(region(self.graph.portals[&id].from), Some(i))?;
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
