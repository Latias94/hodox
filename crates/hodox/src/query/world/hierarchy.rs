//! Published, directed regional graph. Weak labels only prove disconnection.
use super::*;
use crate::{
    cow::{DiffItem, diff_sorted},
    hash::CanonicalHasher,
};
use alloc::{boxed::Box, collections::BTreeSet};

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
    /// Additional ordered fragment of a carved source seam.
    Segment(SeamKey, u32, bool),
    /// World link, direction and visible face pair.
    Link(LinkCrossingKey),
}
impl PortalId {
    pub(super) fn segment(r: &BorderRef) -> Self {
        if r.part == 0 {
            Self::seam(r.id, r.reverse)
        } else {
            Self::Segment(r.id, r.part, r.reverse)
        }
    }
    fn seam((island, id): SeamKey, reverse: bool) -> Self {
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
    /// Effective policy on both adjacent products.
    pub policy_stamp: [u8; 32],
    pub(in crate::query) dependency_stamp: [u8; 32],
}
impl RegionalPortal {
    fn price(&mut self, distance: f64) {
        let mut cost = CanonicalHasher::new("hodox.crossing.v1");
        cost.field(&self.dependency_stamp);
        cost.field(&self.policy_stamp);
        cost.field(&distance.to_le_bytes());
        self.stamp = cost.finish();
    }
}
/// Regional graph change, ordered by directed portal identity.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PortalChange {
    /// Newly admitted edge.
    Added(RegionalPortal),
    /// Previous and replacement edges.
    Updated(Box<RegionalPortal>, RegionalPortal),
    /// Retired or closed edge.
    Removed(RegionalPortal),
}
#[derive(Debug, Default, Clone, PartialEq, Eq)]
struct Region {
    id: usize,
    component: usize,
    areas: u64,
    incoming: Vec<(PortalId, RegionKey)>,
}
// IDs and union-find representatives are local to a publication.
#[derive(Debug, Default, Clone)]
struct SurfaceHierarchy {
    next_id: usize,
    nodes: PagedCowMap<RegionKey, Region>,
    products: PagedCowMap<TileKey, [u8; 32]>,
    policies: PagedCowMap<TileKey, [u8; 32]>,
    seams: PagedCowMap<PortalId, RegionalPortal>,
}
// Number classes by first occurrence in region key order for logical equality.
fn partition(labels: impl Iterator<Item = usize>) -> impl Iterator<Item = usize> {
    let mut seen = BTreeMap::new();
    labels
        .enumerate()
        .map(move |(i, label)| *seen.entry(label).or_insert(i))
}
impl PartialEq for SurfaceHierarchy {
    fn eq(&self, other: &Self) -> bool {
        fn labels(s: &SurfaceHierarchy) -> impl Iterator<Item = usize> {
            partition(s.nodes.values().map(|n| n.component))
        }
        self.products == other.products
            && self.policies == other.policies
            && self.seams == other.seams
            && self.nodes.len() == other.nodes.len()
            && self
                .nodes
                .iter()
                .zip(other.nodes.iter())
                .all(|((k, a), (l, b))| k == l && a.areas == b.areas && a.incoming == b.incoming)
            && labels(self).eq(labels(other))
    }
}
impl Eq for SurfaceHierarchy {}

// Flatten weak component labels once per connectivity change.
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
        let mut policy = CanonicalHasher::new("hodox.portal.policy.v2");
        for k in [from, to] {
            policy.field(&self.policies[&k.tile_key()]);
            h.key(k);
            h.field(&self.products[&k.tile_key()]);
        }
        let stamp = h.finish();
        let mut edge = RegionalPortal {
            policy_stamp: policy.finish(),
            id,
            from,
            to,
            stamp,
            dependency_stamp: stamp,
        };
        edge.price(0.);
        edge
    }
    fn labels_for(&self, edges: &BTreeMap<PortalId, RegionalPortal>) -> Vec<usize> {
        let component = |k| self.nodes[&region(k)].component;
        components(
            self.next_id,
            edges.values().map(|e| (component(e.from), component(e.to))),
        )
    }
    fn relabel(&mut self, canonical: bool) {
        if canonical || self.next_id > 2 * self.nodes.len() + 64 {
            self.next_id = self.nodes.len();
            for (i, key) in self.nodes.clone().keys().enumerate() {
                self.nodes.get_mut(key).unwrap().id = i + 1;
            }
        }
        let id = |k| self.nodes[&region(k)].id;
        let labels = components(
            self.next_id,
            self.seams.values().map(|e| (id(e.from), id(e.to))),
        );
        for (key, node) in self.nodes.clone().iter() {
            if node.component != labels[node.id] {
                self.nodes.get_mut(key).unwrap().component = labels[node.id];
            }
        }
    }
    fn put_tile<V: SurfacePoint>(
        &mut self,
        root: &NavSnapshot<V>,
        coord: TileKey,
        same_product: bool,
    ) -> bool {
        let mut areas = BTreeMap::<RegionKey, u64>::new();
        if let Some(tile) = root.tiles.get(&coord) {
            if !same_product {
                let mut h = CanonicalHasher::new("hodox.product.v1");
                // An XY corridor cannot be rebound to an otherwise identical flat XZ mesh.
                h.field(if !V::HAS_ELEVATION { b"XY" } else { b"XYZ" });
                h.field(&root.islands[&coord.0].incarnation.0.to_le_bytes());
                h.tile(tile);
                h.field(&root.mounted[&coord].variant.0.to_le_bytes());
                self.products.insert(coord, h.finish());
            }
            let mut policy = CanonicalHasher::new("hodox.tile.policy.v2");
            for face in 0..tile.triangles().len() {
                let area = root.effective_area_by_index(coord, face as u32);
                policy.field(&[area.index() as u8]);
                if !root.masked(coord, face as u32) {
                    let key = (coord.0, coord.1, tile.sheets()[face]);
                    *areas.entry(key).or_default() |= 1 << area.index();
                }
            }
            self.policies.insert(coord, policy.finish());
        } else {
            self.policies.remove(&coord);
            self.products.remove(&coord);
        }
        let mut dirty = false;
        let key = |sheet| (coord.0, coord.1, SurfaceSheetId(sheet));
        for (k, node) in self.nodes.clone().range(key(0)..=key(u32::MAX)) {
            if let Some(mask) = areas.remove(k) {
                if node.areas != mask {
                    self.nodes.get_mut(k).unwrap().areas = mask;
                }
            } else {
                self.nodes.remove(k);
                dirty = true;
            }
        }
        for (key, areas) in areas {
            self.next_id += 1;
            let id = self.next_id;
            self.nodes.insert(
                key,
                Region {
                    id,
                    component: id,
                    areas,
                    incoming: Vec::new(),
                },
            );
            dirty = true;
        }
        dirty
    }
    fn add_seam<V: SurfacePoint>(
        &mut self,
        root: &NavSnapshot<V>,
        key: HalfEdge,
        border: &BorderRef,
    ) -> Option<RegionalPortal> {
        let (coord, (face, side)) = key;
        let from = root.key(coord, face);
        let f = NavQueryFilter::new(root.tiles[&coord].profile(), NavAreaMask::ALL);
        let to = root.portal(from, side, &f)?.dest;
        let mut h = CanonicalHasher::new("hodox.border.v1");
        h.binding(&root.seams[&border.id]);
        h.field(&[side, border.other.1.1]);
        for t in border.span {
            h.field(&t.to_le_bytes());
        }
        let id = PortalId::segment(border);
        let edge = self.edge(id, from, to, h);
        let incoming = &mut self.nodes.get_mut(&region(to)).unwrap().incoming;
        incoming.insert(incoming.partition_point(|p| p.0 < id), (id, region(from)));
        self.seams.insert(id, edge);
        Some(edge)
    }
    fn build<V: SurfacePoint>(root: &NavSnapshot<V>) -> Self {
        let mut surface = Self::default();
        for &coord in root.tiles.keys() {
            surface.put_tile(root, coord, false);
        }
        for (&key, border) in root.borders.iter() {
            surface.add_seam(root, key, border);
        }
        surface.relabel(false);
        surface
    }
    fn update<V: SurfacePoint>(
        old: &Self,
        old_root: &NavSnapshot<V>,
        new_root: &NavSnapshot<V>,
        changed_tiles: &BTreeSet<TileKey>,
    ) -> Self {
        if old.products.is_empty() {
            return Self::build(new_root);
        }
        let mut surface = old.clone();
        let pair = |e: RegionalPortal| {
            let (a, b) = (region(e.from), region(e.to));
            (a.min(b), a.max(b))
        };
        let mut before = BTreeSet::new();
        for (_, border) in incident(old_root, changed_tiles) {
            let id = PortalId::segment(border);
            if let Some(edge) = surface.seams.remove(&id) {
                before.insert(pair(edge));
                let incoming = &mut surface.nodes.get_mut(&region(edge.to)).unwrap().incoming;
                incoming.remove(incoming.binary_search_by_key(&id, |p| p.0).unwrap());
            }
        }
        let mut dirty = false;
        for &coord in changed_tiles {
            let same_product = old_root
                .tiles
                .get(&coord)
                .zip(new_root.tiles.get(&coord))
                .is_some_and(|(a, b)| {
                    Arc::ptr_eq(a, b)
                        && old_root.mounted[&coord].variant == new_root.mounted[&coord].variant
                        && old_root.islands[&coord.0].incarnation
                            == new_root.islands[&coord.0].incarnation
                });
            dirty |= surface.put_tile(new_root, coord, same_product);
        }
        let after = incident(new_root, changed_tiles)
            .filter_map(|(key, b)| surface.add_seam(new_root, key, b).map(pair))
            .collect();
        // Preserve the previous bulk rebuild's public component numbering
        // without rehashing every unchanged product.
        let canonical = changed_tiles.len() * 4 >= new_root.tiles.len().max(1)
            && (surface.next_id != surface.nodes.len()
                || surface
                    .nodes
                    .values()
                    .enumerate()
                    .any(|(i, n)| n.id != i + 1));
        if dirty || before != after || canonical {
            surface.relabel(canonical);
        }
        surface
    }
}

// Each border has two half-edges. Include the peer even for a stamp-only
// change, but visit each direction just once when both tiles changed.
fn incident<'a, V>(
    root: &'a NavSnapshot<V>,
    tiles: &'a BTreeSet<TileKey>,
) -> impl Iterator<Item = (HalfEdge, &'a BorderRef)> {
    tiles.iter().flat_map(move |&c| {
        root.borders
            .range((c, (0, 0))..=(c, (u32::MAX, u8::MAX)))
            .filter(|(_, b)| !b.reverse || !tiles.contains(&b.other.0))
            .flat_map(|(&key, b)| [(key, b), (b.other, &root.borders[&b.other])])
    })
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
        crate::cow::Iter<'a, PortalId, RegionalPortal>,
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
#[derive(Debug, Default, Clone)]
pub struct RegionalGraph {
    portals: PortalDirectory,
    incoming: Arc<BTreeMap<RegionKey, Vec<PortalId>>>,
    links: Arc<BTreeMap<SurfaceKey, Vec<PortalId>>>,
    components: Option<Arc<Vec<usize>>>,
}
impl PartialEq for RegionalGraph {
    fn eq(&self, other: &Self) -> bool {
        fn labels(g: &RegionalGraph) -> impl Iterator<Item = usize> {
            partition(g.regions().map(|k| g.component(k).unwrap()))
        }
        self.portals == other.portals
            && self.incoming == other.incoming
            && self.links == other.links
            && (self.components.is_none() && other.components.is_none()
                || labels(self).eq(labels(other)))
    }
}
impl Eq for RegionalGraph {}
impl RegionalGraph {
    /// Whether both graphs retain the exact same local hierarchy.
    pub fn shares_surface_hierarchy(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.portals.surface, &other.portals.surface)
    }
    pub(super) fn external(&self) -> &BTreeMap<PortalId, RegionalPortal> {
        &self.portals.external
    }
    /// Directed macro edges in canonical order.
    pub fn portals(&self) -> &PortalDirectory {
        &self.portals
    }
    /// Weak component label in this publication. Equality alone does not prove reachability.
    pub fn component(&self, key: RegionKey) -> Option<usize> {
        self.portals.surface.nodes.get(&key).map(|n| {
            self.components
                .as_ref()
                .map_or(n.component, |v| v[n.component])
        })
    }
    pub(super) fn areas(&self, key: RegionKey) -> Option<u64> {
        self.portals.surface.nodes.get(&key).map(|node| node.areas)
    }
    pub(super) fn incoming(
        &self,
        key: RegionKey,
    ) -> impl Iterator<Item = (PortalId, RegionKey)> + '_ {
        self.portals.surface.nodes[&key]
            .incoming
            .iter()
            .copied()
            .chain(
                self.incoming
                    .get(&key)
                    .into_iter()
                    .flatten()
                    .map(|&id| (id, region(self.portals[&id].from))),
            )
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
    pub(super) fn build<V: SurfacePoint>(root: &NavSnapshot<V>) -> Result<Self, TransactionError> {
        Self::with_links(root, Arc::new(SurfaceHierarchy::build(root)))
    }
    pub(super) fn update<V: SurfacePoint>(
        old: &NavSnapshot<V>,
        root: &NavSnapshot<V>,
        changed: Option<&BTreeSet<TileKey>>,
    ) -> Result<Self, TransactionError> {
        let surface = &old.graph.portals.surface;
        let surface = match changed {
            Some(tiles) => Arc::new(SurfaceHierarchy::update(surface, old, root, tiles)),
            None => surface.clone(),
        };
        Self::with_links(root, surface)
    }
    fn with_links<V: SurfacePoint>(
        root: &NavSnapshot<V>,
        surface: Arc<SurfaceHierarchy>,
    ) -> Result<Self, TransactionError> {
        let mut graph = Self {
            portals: PortalDirectory {
                surface,
                external: BTreeMap::new(),
            },
            incoming: Arc::default(),
            links: Arc::default(),
            components: None,
        };
        for (&id, link) in root.resolved.iter() {
            if link.state != LinkBindingState::Active {
                continue;
            }
            let ends = [root.visible_faces(link, 0)?, root.visible_faces(link, 1)?];
            if root.links[&id] != OffMeshLinkPolicy::Open {
                continue;
            }
            for reverse in [false, true] {
                if reverse && !link.desc.bidirectional {
                    continue;
                }
                let i = usize::from(reverse);
                for &from in &ends[i] {
                    for &to in &ends[1 - i] {
                        let key = LinkCrossingKey {
                            link: id,
                            reverse,
                            from,
                            to,
                        };
                        let mut h = CanonicalHasher::new("hodox.link.v2");
                        h.resolved_link(link);
                        let mut edge = graph.portals.surface.edge(PortalId::Link(key), from, to, h);
                        if edge.from.island != edge.to.island {
                            edge.price(link.distance());
                        }
                        Arc::make_mut(&mut graph.incoming)
                            .entry(region(edge.to))
                            .or_default()
                            .push(edge.id);
                        Arc::make_mut(&mut graph.links)
                            .entry(edge.from)
                            .or_default()
                            .push(edge.id);
                        graph.portals.external.insert(edge.id, edge);
                    }
                }
            }
        }
        if !graph.portals.external.is_empty() {
            graph.components = Some(Arc::new(
                graph.portals.surface.labels_for(&graph.portals.external),
            ));
        }
        Ok(graph)
    }
    // Pose-only repricing leaves connectivity and every local index shared.
    pub(super) fn reprice<V: SurfacePoint>(
        root: &mut NavSnapshot<V>,
        changed: &[OffMeshLinkId],
    ) -> Vec<PortalChange> {
        let mut result = Vec::new();
        for (&key, &old) in &root.graph.portals.external {
            let PortalId::Link(crossing) = key else {
                continue;
            };
            if old.from.island != old.to.island && changed.binary_search(&crossing.link).is_ok() {
                let mut edge = old;
                edge.price(root.resolved[&crossing.link].distance());
                if edge != old {
                    result.push(PortalChange::Updated(Box::new(old), edge));
                }
            }
        }
        for change in &result {
            if let PortalChange::Updated(_, edge) = change {
                Arc::make_mut(&mut root.graph)
                    .portals
                    .external
                    .insert(edge.id, *edge);
            }
        }
        result
    }
    pub(super) fn diff(&self, old: &Self) -> Vec<PortalChange> {
        let mut changes = Vec::new();
        let mut emit = |item: DiffItem<&PortalId, &RegionalPortal>| {
            changes.push(match item {
                DiffItem::Added(_, &edge) => PortalChange::Added(edge),
                DiffItem::Removed(_, &edge) => PortalChange::Removed(edge),
                DiffItem::Updated(_, &a, &b) => PortalChange::Updated(Box::new(a), b),
            })
        };
        old.portals
            .surface
            .seams
            .diff(&self.portals.surface.seams, &mut emit);
        diff_sorted(
            old.portals.external.iter(),
            self.portals.external.iter(),
            emit,
        );
        changes
    }
}
