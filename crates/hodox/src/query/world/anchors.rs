//! Resolve the final set of link descriptions only after every mount and pose.
use super::*;
use crate::{filter::NavTraversalKind, math::canonicalize_f64};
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
}
impl<V: SurfacePoint> NavSnapshot<V> {
    pub(super) fn snap_link(
        &self,
        desc: OffMeshLinkDesc<V>,
        anchors: [LinkAnchor<V>; 2],
    ) -> Option<ResolvedLink<V>> {
        match self.bind_link(desc, anchors, None)? {
            Binding::Active(link) => Some(link),
            Binding::WaitingForDestination(_) => None,
        }
    }
    fn bind_link(
        &self,
        mut desc: OffMeshLinkDesc<V>,
        anchors: [LinkAnchor<V>; 2],
        reuse: Option<&ResolvedLink<V>>,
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
                return Some((old.faces[i], old.local_points[i], 0.));
            }
            let hit = self.nearest(p, V::from_xyz(DVec3::splat(radius)), None, false, local)?;
            Some((hit.key, canonical_point(hit.point), hit.distance_squared))
        };
        let (a, p, start_distance) = snap(0)?;
        if start_distance > radius * radius {
            return None;
        }
        let Some((b, q, end_distance)) = snap(1) else {
            if !matches!(anchors[1], LinkAnchor::World(_)) {
                return None;
            }
            let start = self.frame(a.island).local_to_world(p);
            // HODXCP v1 retains a pair even before the first landing. Only
            // the departure has ever bound, so repeat that dependency. Both
            // authored anchors are snapped afresh before publishing a portal.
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
        };
        if end_distance > radius * radius
            || self.tiles[&a.tile_key()].profile() != self.tiles[&b.tile_key()].profile()
        {
            return None;
        }
        let points = [
            self.frame(a.island).local_to_world(p),
            self.frame(b.island).local_to_world(q),
        ];
        points
            .iter()
            .all(|v| v.xyz().is_finite())
            .then_some(Binding::Active(ResolvedLink {
                desc,
                anchors,
                points,
                faces: [a, b],
                local_points: [p, q],
            }))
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
            let prior = old.resolved.get(&id).or_else(|| old.dormant.get(&id));
            let edit = edits.descriptions.get(&id);
            let explicit = edit.is_some() || edits.anchors.contains_key(&id);
            // A pinned endpoint belongs to its occupant. A world anchor can
            // acquire a different occupant in the very same publication.
            let retired = prior.is_some_and(|l| {
                l.faces.iter().zip(l.anchors).any(|(key, anchor)| {
                    matches!(anchor, LinkAnchor::IslandLocal { .. })
                        && (!self.tiles.contains_key(&key.tile_key())
                            || self.islands[&key.island].incarnation != key.incarnation)
                })
            });
            let mut changed = false;
            if edit.is_some_and(Option::is_none) || (!explicit && retired) {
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
                let desc = edit.copied().flatten().or_else(|| prior.map(|l| l.desc));
                if explicit && desc.is_none() {
                    return Err(TransactionError::InvalidLink);
                }
                if (explicit || structural || self.pose != old.pose)
                    && let Some(desc) = desc
                {
                    let anchors = edits.anchors_for(id, desc, prior);
                    let previous = old.resolved.get(&id);
                    let reuse = previous.filter(|_| !explicit && !structural);
                    let link = match self.bind_link(desc, anchors, reuse) {
                        Some(Binding::Active(link)) => Some(link),
                        Some(Binding::WaitingForDestination(link))
                            if explicit && prior.is_none() =>
                        {
                            self.dormant.insert(id, link);
                            result.topology = true;
                            changed = true;
                            None
                        }
                        Some(Binding::WaitingForDestination(link))
                            if old.dormant.get(&id).is_some_and(|d| {
                                d.desc == link.desc && d.anchors == link.anchors
                            }) =>
                        {
                            None
                        }
                        _ if explicit => return Err(TransactionError::InvalidLink),
                        _ => None,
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
                        } else if let Some(prior) = self.resolved.remove(&id) {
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
                if structural || explicit || edits.policies.contains_key(&id) {
                    for link in old
                        .resolved
                        .get(&id)
                        .into_iter()
                        .chain(self.resolved.get(&id))
                    {
                        tiles.extend(link.faces.map(SurfaceKey::tile_key));
                    }
                }
            }
        }
        Ok(result)
    }
}
