//! Authored coordinates, structural binding and visible crossings have separate lifetimes.
use super::*;
use crate::math::{canonicalize_f64, distance_cmp, orient};
use TransactionError::InvalidLink;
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

impl<V: SurfacePoint> NavSnapshot<V> {
    // Walk only edges containing the snapped point. Coincident disconnected walls
    // cannot join a fan, even when an importer reused the same sheet identifier.
    fn incident_faces(
        &self,
        first: SurfaceKey,
        point: V,
    ) -> Result<Arc<[SurfaceKey]>, TransactionError> {
        let mut faces = alloc::vec![first];
        let mut at = 0;
        while at < faces.len() {
            let key = faces[at];
            at += 1;
            let tile = self.mounted[&key.tile_key()].selected();
            let i = tile.index(key);
            let tri = tile.points(i).map(V::plane);
            for side in 0..3 {
                let (a, b) = (tri[side], tri[(side + 1) % 3]);
                if orient(a, b, point.plane()) != 0. {
                    continue;
                }
                let neighbor = if let Some(other) = tile.opposite()[i as usize][side] {
                    Some((key.tile, other / 3))
                } else {
                    let edge = (i, side as u8);
                    self.seams.iter().find_map(|(&(island, _), s)| {
                        if island != key.island {
                            return None;
                        }
                        let (coord, peer, reverse) = if (s.tile_a, s.edge_a) == (key.tile, edge) {
                            (s.tile_b, s.edge_b, false)
                        } else if (s.tile_b, s.edge_b) == (key.tile, edge) {
                            (s.tile_a, s.edge_a, true)
                        } else {
                            return None;
                        };
                        let [p, q] = if reverse { [b, a] } else { [a, b] };
                        let t = validation::parameter([p, q], point.plane())?;
                        let other = self.mounted[&(island, coord)].selected();
                        let y = other.height_at(peer.0, point.plane().x, point.plane().y)?;
                        (y == point.xyz().y
                            && s.seam
                                .admissible_intervals(tile.profile(), false)
                                .iter()
                                .any(|&[l, h]| l <= t && t <= h))
                        .then_some((coord, peer.0))
                    })
                };
                if let Some((coord, face)) = neighbor {
                    let other = self.mounted[&(key.island, coord)].selected();
                    let candidate = SurfaceKey {
                        island: key.island,
                        incarnation: key.incarnation,
                        ..other.key(coord, face)
                    };
                    if !faces.contains(&candidate) {
                        if faces.len() == MAX_ENDPOINT_INCIDENT_FACES {
                            return Err(InvalidLink);
                        }
                        faces.push(candidate);
                    }
                }
            }
        }
        faces.sort_unstable();
        Ok(faces.into())
    }
    pub(super) fn snap_link(
        &self,
        mut desc: OffMeshLinkDesc<V>,
    ) -> Result<ResolvedLink<V>, TransactionError> {
        let radius = canonicalize_f64(desc.max_snap_distance);
        if !radius.is_finite()
            || radius < 0.
            || !desc.cost_multiplier.is_finite()
            || desc.cost_multiplier <= 0.
        {
            return Err(InvalidLink);
        }
        desc.max_snap_distance = radius;
        let mut incident_faces: [Arc<[SurfaceKey]>; 2] = Default::default();
        let mut local_points = [V::default(); 2];
        let mut points = local_points;
        let mut profiles = [None; 2];
        let mut waiting = false;
        for (i, anchor) in [&mut desc.start, &mut desc.end].into_iter().enumerate() {
            let (local, p) = anchor.parts();
            if !p.xyz().is_finite() || local.is_some_and(|id| !self.islands.contains_key(&id)) {
                return Err(InvalidLink);
            }
            let p = canonical_point(p);
            *anchor = local.map_or(LinkAnchor::World(p), |island| LinkAnchor::IslandLocal {
                island,
                point: p,
            });
            let Some(hit) = self.nearest(p, V::from_xyz(DVec3::splat(radius)), None, false, local)
            else {
                waiting = i == 1 && local.is_none();
                continue;
            };
            if distance_cmp(hit.offset, DVec3::new(radius, 0., 0.)).is_gt() {
                continue;
            }
            profiles[i] = Some(self.mounted[&hit.key.tile_key()].selected().profile());
            local_points[i] = canonical_point(hit.point);
            points[i] = self.frame(hit.key.island).local_to_world(local_points[i]);
            if !points[i].xyz().is_finite() {
                return Err(InvalidLink);
            }
            incident_faces[i] = self.incident_faces(hit.key, local_points[i])?;
        }
        let state = if profiles[0].is_some() && profiles[0] == profiles[1] {
            LinkBindingState::Active
        } else if profiles[0].is_some() && waiting {
            LinkBindingState::WaitingForDestination
        } else {
            LinkBindingState::Suspended
        };
        Ok(ResolvedLink {
            desc,
            state,
            incident_faces,
            profiles,
            local_points,
            points,
        })
    }
    pub(super) fn visible_faces(
        &self,
        link: &ResolvedLink<V>,
        i: usize,
    ) -> Result<Vec<SurfaceKey>, TransactionError> {
        let p = link.local_points[i];
        let mut faces = Vec::new();
        for &key in link.incident_faces[i].iter() {
            let coord = key.tile_key();
            let m = &self.mounted[&coord];
            let parent = m.selected().index(key);
            let tile = &self.tiles[&coord];
            if Some(tile.profile()) != link.profiles[i] {
                return Err(InvalidLink);
            }
            if let Some(overlay) = &m.overlay {
                let Some(origins) = overlay.origins() else {
                    continue;
                };
                // Height was checked against the immutable parent. A child's rounded
                // plane can differ by an ulp, so test only its projected footprint.
                let mut lo = p.xyz();
                let mut hi = lo;
                lo.y = f64::MIN;
                hi.y = f64::MAX;
                tile.visit_candidates(V::from_xyz(lo), V::from_xyz(hi), |face| {
                    if origins.parent(face) == Some(parent)
                        && !self.masked(coord, face)
                        && projection::horizontal_foot(
                            p.plane(),
                            tile.points(face).map(V::plane),
                            0.,
                        )
                        .is_some()
                    {
                        faces.push(self.key(coord, face));
                    }
                });
            } else if !self.masked(coord, parent) {
                faces.push(key);
            }
        }
        if faces.len() > MAX_ENDPOINT_INCIDENT_FACES {
            return Err(InvalidLink);
        }
        faces.sort_unstable();
        Ok(faces)
    }
    pub(super) fn link_dependencies(
        &self,
        old: &Self,
        id: OffMeshLinkId,
        tiles: &mut BTreeSet<TileKey>,
    ) {
        if self.links.get(&id) == old.links.get(&id)
            && self
                .resolved
                .get(&id)
                .zip(old.resolved.get(&id))
                .is_some_and(|(a, b)| {
                    a.desc == b.desc
                        && a.state == b.state
                        && a.profiles == b.profiles
                        && a.incident_faces == b.incident_faces
                        && a.local_points == b.local_points
                })
        {
            return;
        }
        for root in [old, self] {
            if let Some(link) = root.resolved.get(&id) {
                for faces in &link.incident_faces {
                    tiles.extend(faces.iter().map(|k| k.tile_key()));
                }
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
            .any(|id| !self.links.contains_key(id))
        {
            return Err(TransactionError::UnknownLink);
        }
        for (&id, &before) in self.links.clone().iter() {
            let prior = old.resolved.get(&id);
            let edit = edits.descriptions.get(&id);
            let explicit = edit.is_some() || edits.anchors.contains_key(&id);
            let mut desc = edit.copied().unwrap_or_else(|| prior.map(|l| l.desc));
            if let Some(&[start, end]) = edits.anchors.get(&id) {
                let d = desc.as_mut().ok_or(InvalidLink)?;
                d.start = start;
                d.end = end;
            }
            let retired = !explicit
                && structural
                && prior.is_some_and(|l| {
                    [l.desc.start, l.desc.end].iter().any(|a| {
                        a.parts().0.is_some_and(|island| {
                            self.islands
                                .get(&island)
                                .is_none_or(|r| r.incarnation != old.islands[&island].incarnation)
                        })
                    })
                });
            let refresh = explicit || structural || self.pose != old.pose;
            let binding = if !explicit
                && !structural
                && self.pose != old.pose
                && let Some(link) = prior
                && link.state == LinkBindingState::Active
                && let [
                    LinkAnchor::IslandLocal { island: a, .. },
                    LinkAnchor::IslandLocal { island: b, .. },
                ] = [link.desc.start, link.desc.end]
            {
                // Rigid motion preserves both pinned incident fans and their local points.
                let mut next = link.clone();
                next.points = [
                    self.frame(a).local_to_world(link.local_points[0]),
                    self.frame(b).local_to_world(link.local_points[1]),
                ];
                if next.points.iter().any(|p| !p.xyz().is_finite()) {
                    return Err(InvalidLink);
                }
                Some(next)
            } else if refresh && !retired {
                desc.map(|d| self.snap_link(d)).transpose()?
            } else {
                None
            };
            if explicit
                && let Some(link) = &binding
                && link.state != LinkBindingState::Active
                && prior.map_or(link.state == LinkBindingState::Suspended, |l| {
                    l.desc != link.desc
                })
            {
                return Err(InvalidLink);
            }
            let lost_tile = !explicit
                && structural
                && binding.as_ref().zip(prior).is_some_and(|(link, prev)| {
                    [link.desc.start, link.desc.end]
                        .iter()
                        .enumerate()
                        .any(|(i, a)| {
                            a.parts().0.is_some()
                                && link.incident_faces[i].is_empty()
                                && !prev.incident_faces[i].is_empty()
                                && prev.incident_faces[i]
                                    .iter()
                                    .all(|k| !self.mounted.contains_key(&k.tile_key()))
                        })
                });
            let mut changed = !old.links.contains_key(&id);
            let policy = if retired || lost_tile || edit.is_some_and(Option::is_none) {
                if edits.policies.contains_key(&id) {
                    return Err(TransactionError::UnknownLink);
                }
                self.links.remove(&id);
                self.resolved.remove(&id);
                result.topology = true;
                changed = true;
                OffMeshLinkPolicy::Closed
            } else {
                if let Some(link) = binding
                    && Some(&link) != prior
                {
                    result.rebind |= prior.is_none_or(|l| {
                        l.incident_faces != link.incident_faces
                            || l.local_points != link.local_points
                            || l.state != link.state
                    });
                    self.resolved.insert(id, link);
                    result.topology |= explicit;
                    changed = true;
                }
                let policy = edits.policies.get(&id).copied().unwrap_or(before);
                if policy != before {
                    self.links.insert(id, policy);
                }
                policy
            };
            if policy != before {
                result.policies.push((id, policy));
                changed = true;
            }
            if changed {
                result.changed.push(id);
                self.link_dependencies(old, id, tiles);
            }
        }
        Ok(result)
    }
}
