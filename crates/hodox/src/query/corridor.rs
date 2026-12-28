//! Owned route suffix. No view handles or references to the search arena escape.
use super::*;
use crate::{
    TileKey,
    filter::{NavTraversalKind, OffMeshLinkPolicy},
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
        /// Departure position.
        start: V,
        /// Arrival position.
        end: V,
        /// Host traversal implementation.
        traversal: NavTraversalKind,
        /// Authored tag.
        tag: u32,
    },
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum Crossing {
    Portal {
        outgoing: [DVec3; 2],
        incoming: [DVec3; 2],
        crease: bool,
    },
    Link {
        id: OffMeshLinkId,
        start: DVec3,
        end: DVec3,
        world: [DVec3; 2],
        traversal: NavTraversalKind,
        tag: u32,
        policy: OffMeshLinkPolicy,
    },
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Visit {
    pub key: SurfaceKey,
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
/// Logical face sequence and per-visit dependencies, independent of physical slots.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PathCorridor {
    pub(super) visits: Vec<Visit>,
    products: Vec<Product>,
    pub(super) goal: DVec3,
}
impl PathCorridor {
    /// Whether no visits remain.
    pub fn is_empty(&self) -> bool {
        self.visits.is_empty()
    }
    /// Number of remaining visits, including the current face and revisits.
    pub fn len(&self) -> usize {
        self.visits.len()
    }
    /// Logical identity of the current face.
    pub fn current_surface(&self) -> Option<SurfaceKey> {
        self.visits.first().map(|v| v.key)
    }
    /// First pending traversal and its required admission policy.
    pub fn next_link(&self) -> Option<(OffMeshLinkId, OffMeshLinkPolicy)> {
        self.links().next()
    }
    /// Remaining faces, including the current face.
    pub fn surfaces(&self) -> impl ExactSizeIterator<Item = SurfaceKey> + '_ {
        self.visits.iter().map(|v| v.key)
    }
    pub(super) fn index_products(
        &mut self,
        lookup: impl Fn(TileKey) -> (TileEpoch, [u8; 32]),
    ) -> Result<(), SearchOutcome> {
        for (last, v) in self.visits.iter().enumerate() {
            let coord = v.key.tile_key();
            if let Some(prev) = self.products.last_mut()
                && prev.coord == coord
            {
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
    /// Unique products still referenced, in canonical tile order.
    pub fn tiles(&self) -> impl Iterator<Item = (TileCoord, TileEpoch)> + '_ {
        self.products.iter().map(|p| (p.coord.1, p.epoch))
    }
    /// Island-scoped product dependencies in canonical order.
    pub fn tile_keys(&self) -> impl Iterator<Item = (TileKey, TileEpoch)> + '_ {
        self.products.iter().map(|p| (p.coord, p.epoch))
    }
    /// Remaining link commitments and required admission policy.
    pub fn links(&self) -> impl Iterator<Item = (OffMeshLinkId, OffMeshLinkPolicy)> + '_ {
        self.visits.iter().filter_map(|v| match v.crossing {
            Some(Crossing::Link { id, policy, .. }) => Some((id, policy)),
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
            .visits
            .iter()
            .enumerate()
            .find_map(|(i, v)| match v.crossing {
                Some(Crossing::Link { id, .. }) => Some((i, id)),
                _ => None,
            });
        next.is_some_and(|(i, id)| id == link_id && self.advance_to_visit(i))
    }
    /// Make a zero-based visit of the remaining corridor current, consuming its entry.
    pub fn advance_to_visit(&mut self, visit_index: usize) -> bool {
        let i = visit_index;
        if i >= self.visits.len() {
            return false;
        }
        self.visits.drain(..i);
        self.products.retain_mut(|p| {
            if p.last < i {
                return false;
            }
            p.last -= i;
            true
        });
        self.visits[0].via = None;
        self.visits[0].crossing = None;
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
        let graph = view.regional_graph();
        let touched = |coord| changes.is_none_or(|c| c.tile_keys.binary_search(&coord).is_ok());
        for p in &self.products {
            if touched(p.coord) && graph.product(p.coord) != Some(&p.stamp) {
                return false;
            }
        }
        for v in &self.visits {
            if touched(v.key.tile_key()) && view.is_masked(v.key) {
                return false;
            }
            if let Some(edge) = v.via {
                if edge.from.island != edge.to.island
                    && let Some(Crossing::Link { id, world, .. }) = v.crossing
                {
                    let Some(link) = view.link(id) else {
                        return false;
                    };
                    let mut current = link.points.map(V::xyz);
                    if matches!(edge.id, PortalId::Link(_, true)) {
                        current.swap(0, 1);
                    }
                    if current
                        .into_iter()
                        .zip(world)
                        .any(|(a, b)| (a - b).length() > link.desc.max_snap_distance)
                    {
                        return false;
                    }
                }
                let link_changed = match edge.id {
                    PortalId::Link(id, _) => {
                        changes.is_none_or(|c| c.links.binary_search(&id).is_ok())
                    }
                    PortalId::Seam(..) | PortalId::IslandSeam(..) | PortalId::Segment(..) => false,
                };
                // The displacement check above owns pose tolerance. A distance-only
                // price update does not revoke a usable crossing.
                if (link_changed || touched(edge.from.tile_key()) || touched(edge.to.tile_key()))
                    && graph.portals().get(&edge.id).is_none_or(|p| {
                        p.from != edge.from
                            || p.to != edge.to
                            || p.dependency_stamp != edge.dependency_stamp
                    })
                {
                    return false;
                }
            }
        }
        !self.visits.is_empty()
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
