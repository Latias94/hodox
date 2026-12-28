//! Resolve the final set of link descriptions only after every mount and pose.
use super::*;
use crate::{
    filter::NavTraversalKind,
    math::{canonicalize_f64, distance_cmp},
};
use alloc::collections::BTreeSet;

impl<V> NavTransaction<V> {
    /// Replace both anchors while retaining traversal metadata and admission.
    pub fn set_link_anchors(
        &mut self,
        id: OffMeshLinkId,
        start: LinkAnchor<V>,
        end: LinkAnchor<V>,
    ) {
        self.anchors.insert(id, [start, end]);
    }
    /// Author a link using world or island-local endpoints independently.
    pub fn upsert_anchored_link(
        &mut self,
        id: OffMeshLinkId,
        desc: OffMeshLinkDesc<LinkAnchor<V>>,
        policy: OffMeshLinkPolicy,
    ) where
        V: Copy,
    {
        let OffMeshLinkDesc {
            start,
            end,
            bidirectional,
            area,
            cost_multiplier,
            tag,
            traversal,
            max_snap_distance,
        } = desc;
        self.upsert_link(
            id,
            OffMeshLinkDesc {
                start: start.parts().1,
                end: end.parts().1,
                bidirectional,
                area,
                cost_multiplier,
                tag,
                traversal,
                max_snap_distance,
            },
            policy,
        );
        self.set_link_anchors(id, start, end);
    }
}

pub(super) struct LinkEdits<V> {
    pub descriptions: BTreeMap<OffMeshLinkId, Option<OffMeshLinkDesc<V>>>,
    pub policies: BTreeMap<OffMeshLinkId, OffMeshLinkPolicy>,
    pub anchors: BTreeMap<OffMeshLinkId, [LinkAnchor<V>; 2]>,
}
#[derive(Default)]
pub(super) struct LinkChanges {
    pub changed: Vec<OffMeshLinkId>,
    pub policies: Vec<(OffMeshLinkId, OffMeshLinkPolicy)>,
    pub topology: bool,
    pub rebind: bool,
}
impl<V: Copy> LinkEdits<V> {
    fn anchors_for(
        &self,
        id: OffMeshLinkId,
        desc: OffMeshLinkDesc<V>,
        prior: Option<&ResolvedLink<V>>,
    ) -> [LinkAnchor<V>; 2] {
        if let Some(anchors) = self.anchors.get(&id) {
            return *anchors;
        }
        if !self.descriptions.contains_key(&id)
            && let Some(link) = prior
        {
            return link.anchors;
        }
        [LinkAnchor::World(desc.start), LinkAnchor::World(desc.end)]
    }
}
enum Binding<V> {
    Active(ResolvedLink<V>),
    WaitingForDestination(ResolvedLink<V>),
    Suspended(ResolvedLink<V>),
}
impl<V: SurfacePoint> NavSnapshot<V> {
    pub(super) fn snap_link(
        &self,
        desc: OffMeshLinkDesc<V>,
        anchors: [LinkAnchor<V>; 2],
    ) -> Option<ResolvedLink<V>> {
        match self.bind_link(desc, anchors, None, None)? {
            Binding::Active(link) => Some(link),
            Binding::WaitingForDestination(_) | Binding::Suspended(_) => None,
        }
    }
    fn bind_link(
        &self,
        mut desc: OffMeshLinkDesc<V>,
        anchors: [LinkAnchor<V>; 2],
        reuse: Option<&ResolvedLink<V>>,
        retained: Option<&ResolvedLink<V>>,
    ) -> Option<Binding<V>> {
        let anchors = anchors.map(|a| match a {
            LinkAnchor::World(p) => LinkAnchor::World(canonical_point(p)),
            LinkAnchor::IslandLocal { island, point } => LinkAnchor::IslandLocal {
                island,
                point: canonical_point(point),
            },
        });
        [desc.start, desc.end] = anchors.map(|a| a.parts().1);
        desc.max_snap_distance = canonicalize_f64(desc.max_snap_distance);
        let radius = desc.max_snap_distance;
        if !radius.is_finite()
            || radius < 0.
            || !desc.start.xyz().is_finite()
            || !desc.end.xyz().is_finite()
            || !desc.cost_multiplier.is_finite()
            || desc.cost_multiplier <= 0.
            || !matches!(desc.traversal, NavTraversalKind::OffMesh(_))
        {
            return None;
        }
        let snap = |i: usize| {
            let (local, p) = anchors[i].parts();
            if local.is_some()
                && let Some(old) = reuse
            {
                return Some((old.faces[i], old.local_points[i], true));
            }
            let hit = self.nearest(p, V::from_xyz(DVec3::splat(radius)), None, false, local)?;
            let within = distance_cmp(hit.offset, DVec3::new(radius, 0., 0.)).is_le();
            Some((hit.key, canonical_point(hit.point), within))
        };
        // Resolve independently. Losing the departure must not freeze a
        // pinned landing on a tile which no longer owns it.
        let hits = [snap(0), snap(1)];
        if let [Some((a, p, true)), Some((b, q, true))] = hits
            && self.tiles[&a.tile_key()].profile() == self.tiles[&b.tile_key()].profile()
        {
            let points = [
                self.frame(a.island).local_to_world(p),
                self.frame(b.island).local_to_world(q),
            ];
            return points
                .iter()
                .all(|v| v.xyz().is_finite())
                .then_some(Binding::Active(ResolvedLink {
                    desc,
                    anchors,
                    points,
                    faces: [a, b],
                    local_points: [p, q],
                }));
        }
        if let [Some((a, p, true)), None] = hits
            && matches!(anchors[1], LinkAnchor::World(_))
        {
            // HODXCP v1 represents a pending world landing by repeating the
            // departure. Re-evaluate both authored anchors before activation.
            let start = self.frame(a.island).local_to_world(p);
            return start
                .xyz()
                .is_finite()
                .then_some(Binding::WaitingForDestination(ResolvedLink {
                    desc,
                    anchors,
                    points: [start; 2],
                    faces: [a; 2],
                    local_points: [p; 2],
                }));
        }
        let mut pending = *retained?;
        for (i, hit) in hits.into_iter().enumerate() {
            if let Some((key, p, true)) = hit {
                let world = self.frame(key.island).local_to_world(p);
                if world.xyz().is_finite() {
                    pending.faces[i] = key;
                    pending.local_points[i] = p;
                    pending.points[i] = world;
                }
            }
        }
        Some(Binding::Suspended(pending))
    }

    pub(super) fn link_dependencies(
        &self,
        old: &Self,
        id: OffMeshLinkId,
        tiles: &mut BTreeSet<TileKey>,
    ) {
        // Rigid motion alone changes world positions, not tile dependencies.
        // A changed portal price is reported by the graph diff separately.
        let dependency =
            |link: &ResolvedLink<V>| (link.desc, link.anchors, link.faces, link.local_points);
        if self.links.get(&id) == old.links.get(&id)
            && self.resolved.get(&id).map(dependency) == old.resolved.get(&id).map(dependency)
            && self.dormant.get(&id).map(dependency) == old.dormant.get(&id).map(dependency)
        {
            return;
        }
        for root in [old, self] {
            if let Some(link) = root.resolved.get(&id).or_else(|| root.dormant.get(&id)) {
                tiles.extend(link.faces.map(SurfaceKey::tile_key));
            }
        }
    }
    pub(super) fn resolve_links(
        &mut self,
        old: &Self,
        edits: LinkEdits<V>,
        structural: bool,
        tiles: &mut BTreeSet<TileKey>,
    ) -> Result<LinkChanges, TransactionError> {
        let mut result = LinkChanges::default();
        if edits
            .descriptions
            .keys()
            .chain(edits.anchors.keys())
            .chain(edits.policies.keys())
            .any(|id| !old.links.contains_key(id))
        {
            return Err(TransactionError::UnknownLink);
        }
        for (&id, &before) in old.links.iter() {
            let previous = old.resolved.get(&id);
            let dormant = old.dormant.get(&id);
            let prior = previous.or(dormant);
            let edit = edits.descriptions.get(&id);
            let explicit = edit.is_some() || edits.anchors.contains_key(&id);
            let desc = edit.copied().unwrap_or_else(|| prior.map(|l| l.desc));
            let refresh = explicit || structural || self.pose != old.pose;
            let binding = if let Some(desc) = desc.filter(|_| refresh) {
                let anchors = edits.anchors_for(id, desc, prior);
                let replay = dormant.is_some_and(|d| d.desc == desc && d.anchors == anchors);
                let reuse = previous.filter(|_| !explicit && !structural);
                let retained = prior.filter(|_| !explicit || replay);
                let next = self.bind_link(desc, anchors, reuse, retained);
                // Only initial registration and identical dormant replays
                // may publish an explicit edit without a live landing.
                if explicit
                    && !matches!(next, Some(Binding::Active(_)))
                    && (next.is_none() || (prior.is_some() && !replay))
                {
                    return Err(TransactionError::InvalidLink);
                }
                next
            } else {
                None
            };
            // A pinned anchor may change tiles on the same occupant. Check
            // its refreshed tile before retiring the old dependency.
            let retired = !explicit
                && structural
                && prior.is_some_and(|old| {
                    let current = match &binding {
                        Some(
                            Binding::Active(link)
                            | Binding::Suspended(link)
                            | Binding::WaitingForDestination(link),
                        ) => link,
                        None => old,
                    };
                    old.anchors.iter().enumerate().any(|(i, anchor)| {
                        let key = old.faces[i];
                        matches!(anchor, LinkAnchor::IslandLocal { .. })
                            && (self
                                .islands
                                .get(&key.island)
                                .is_none_or(|island| island.incarnation != key.incarnation)
                                || !self.tiles.contains_key(&current.faces[i].tile_key()))
                    })
                });
            let mut changed = false;
            if edit.is_some_and(Option::is_none) || retired {
                if edits.policies.contains_key(&id) || edits.anchors.contains_key(&id) {
                    return Err(TransactionError::UnknownLink);
                }
                self.links.remove(&id);
                self.dormant.remove(&id);
                self.resolved.remove(&id);
                result.topology = true;
                changed = true;
                if before != OffMeshLinkPolicy::Closed {
                    result.policies.push((id, OffMeshLinkPolicy::Closed));
                }
            } else {
                if explicit && desc.is_none() {
                    return Err(TransactionError::InvalidLink);
                }
                if refresh && desc.is_some() {
                    let link = match binding {
                        Some(Binding::Active(link)) => Some(link),
                        Some(Binding::WaitingForDestination(link) | Binding::Suspended(link)) => {
                            // Even while the landing is missing, a replacement can
                            // change the departure's logical face or snapped point.
                            if old.dormant.get(&id) != Some(&link) {
                                self.dormant.insert(id, link);
                                result.topology |= explicit;
                                changed = true;
                            }
                            None
                        }
                        None => None,
                    };
                    if link.as_ref() != previous {
                        changed = true;
                        result.topology |= explicit;
                        result.rebind |= match (previous, link.as_ref()) {
                            (Some(a), Some(b)) => {
                                a.faces != b.faces || a.local_points != b.local_points
                            }
                            _ => true,
                        };
                        if let Some(link) = link {
                            self.dormant.remove(&id);
                            self.resolved.insert(id, link);
                        } else if let Some(prior) = self.resolved.remove(&id)
                            && !self.dormant.contains_key(&id)
                        {
                            self.dormant.insert(id, prior);
                        }
                    }
                }
                if let Some(&policy) = edits.policies.get(&id)
                    && before != policy
                {
                    self.links.insert(id, policy);
                    result.policies.push((id, policy));
                    changed = true;
                }
            }
            if changed {
                result.changed.push(id);
                self.link_dependencies(old, id, tiles);
            }
        }
        Ok(result)
    }
}
