//! Published, directed regional graph. Weak labels only prove disconnection.
use super::scratch::Queue;
use super::*;
use crate::hash::CanonicalHasher;
use SearchOutcome::*;

/// Region in the static tile hierarchy.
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
    /// World link and reverse flag.
    Link(OffMeshLinkId, bool),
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
    outgoing: Vec<PortalId>,
}
/// Immutable graph of profile-compatible seams and links open to new agents.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct RegionalGraph {
    nodes: BTreeMap<RegionKey, Region>,
    // Tile slots and physical face indices are used only for direct label lookup.
    labels: Vec<Vec<usize>>,
    portals: BTreeMap<PortalId, RegionalPortal>,
    links: BTreeMap<SurfaceKey, Vec<PortalId>>,
    pub(in crate::query) products: BTreeMap<TileCoord, [u8; 32]>,
}
impl RegionalGraph {
    /// Directed macro edges in canonical order.
    pub fn portals(&self) -> &BTreeMap<PortalId, RegionalPortal> {
        &self.portals
    }
    /// Weak component label in this publication. Equality alone does not prove reachability.
    pub fn component(&self, key: RegionKey) -> Option<usize> {
        self.nodes.get(&key).map(|n| n.component)
    }
    pub(super) fn label_at(&self, slot: u32, face: u32) -> usize {
        self.labels[slot as usize][face as usize]
    }
    /// All mounted regions in logical order.
    pub fn regions(&self) -> impl Iterator<Item = RegionKey> + '_ {
        self.nodes.keys().copied()
    }
    pub(super) fn links(&self, key: SurfaceKey) -> impl Iterator<Item = PortalId> + '_ {
        self.links.get(&key).into_iter().flatten().copied()
    }
    pub(super) fn build<V: SurfacePoint>(root: &NavSnapshot<V>) -> Self {
        let mut graph = Self::default();
        for (&coord, tile) in &root.tiles {
            let mut h = CanonicalHasher::new("hodox.product.v1");
            // An XY corridor cannot be rebound to an otherwise identical flat XZ mesh.
            h.field(if V::from_xyz(DVec3::Y).xyz().y == 0. {
                b"XY"
            } else {
                b"XYZ"
            });
            h.tile(tile);
            graph.products.insert(coord, h.finish());
            for (face, area) in tile.areas().iter().enumerate() {
                let key = tile.key(coord, face as u32);
                graph.nodes.entry(region(key)).or_default().areas |= 1 << area.index();
            }
        }
        for (&id, b) in &root.seams {
            for reverse in [false, true] {
                let (coord, (face, side)) = if reverse {
                    (b.tile_b, b.edge_b)
                } else {
                    (b.tile_a, b.edge_a)
                };
                let tile = &root.tiles[&coord];
                let from = tile.key(coord, face);
                let f = NavQueryFilter::new(tile.profile(), NavAreaMask::ALL);
                if let Some(portal) = root.portal(from, side, &f) {
                    // One regional edge represents the union. Refinement enumerates
                    // every interval independently, using the same border record.
                    let to = portal.dest;
                    let mut h = CanonicalHasher::new("hodox.border.v1");
                    h.binding(b);
                    graph.add(PortalId::Seam(id, reverse), from, to, h);
                }
            }
        }
        for (&id, link) in &root.resolved {
            if root.links[&id] != OffMeshLinkPolicy::Open {
                continue;
            }
            for reverse in [false, true] {
                if reverse && !link.desc.bidirectional {
                    continue;
                }
                let i = usize::from(reverse);
                let mut h = CanonicalHasher::new("hodox.link.v1");
                h.resolved_link(link);
                graph.add(
                    PortalId::Link(id, reverse),
                    link.faces[i],
                    link.faces[1 - i],
                    h,
                );
            }
        }
        graph.label();
        for (&coord, tile) in &root.tiles {
            let mut labels = Vec::new();
            for &sheet in tile.sheets() {
                labels.push(graph.nodes[&(IslandId(0), coord, sheet)].component);
            }
            graph.labels.push(labels);
        }
        graph
    }
    fn add(&mut self, id: PortalId, from: SurfaceKey, to: SurfaceKey, mut h: CanonicalHasher) {
        for k in [from, to] {
            h.field(&self.products[&k.tile]);
        }
        self.portals.insert(
            id,
            RegionalPortal {
                id,
                from,
                to,
                stamp: h.finish(),
            },
        );
        self.nodes.get_mut(&region(from)).unwrap().outgoing.push(id);
        self.nodes.get_mut(&region(to)).unwrap().incoming.push(id);
        if matches!(id, PortalId::Link(..)) {
            self.links.entry(from).or_default().push(id);
        }
    }
    fn label(&mut self) {
        let mut todo = Vec::new();
        for (i, key) in self.regions().collect::<Vec<_>>().into_iter().enumerate() {
            if self.nodes[&key].component != 0 {
                continue;
            }
            todo.push(key);
            while let Some(k) = todo.pop() {
                let node = self.nodes.get_mut(&k).unwrap();
                if node.component != 0 {
                    continue;
                }
                node.component = i + 1;
                for id in &node.outgoing {
                    todo.push(region(self.portals[id].to));
                }
                for id in &node.incoming {
                    todo.push(region(self.portals[id].from));
                }
            }
        }
    }
    pub(super) fn diff(&self, old: &Self) -> Vec<PortalChange> {
        let mut changes = BTreeMap::new();
        for (&id, &edge) in &old.portals {
            if !self.portals.contains_key(&id) {
                changes.insert(id, PortalChange::Removed(edge));
            }
        }
        for (&id, &edge) in &self.portals {
            let change = match old.portals.get(&id) {
                None => PortalChange::Added(edge),
                Some(&before) if before != edge => PortalChange::Updated(before, edge),
                _ => continue,
            };
            changes.insert(id, change);
        }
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
        let tile = &self.tiles[&key.tile];
        tile.profile() == f.profile && f.areas.contains(tile.areas()[tile.index(key) as usize])
    }
    pub(super) fn admits(&self, id: PortalId, f: &NavQueryFilter) -> bool {
        let e = self.graph.portals[&id];
        self.allowed(e.from, f)
            && self.allowed(e.to, f)
            && match id {
                PortalId::Seam(..) => true,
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
            let node = self.graph.nodes.get(&key).ok_or(Unknown)?;
            if self.tiles[&key.1].profile() != f.profile || node.areas & f.areas.0 == 0 {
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
            for &id in &self.graph.nodes[&key].incoming {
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
