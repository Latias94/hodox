//! Shared dependency rules for scheduling, publication and logical restore.
use super::*;
use alloc::collections::BTreeSet;

type Edge = (u32, u8);

impl<V: SurfacePoint> NavSnapshot<V> {
    pub(super) fn index_seams(&mut self) {
        self.incident_seams = Default::default();
        for (&(island, id), b) in self.seams.iter() {
            for coord in [b.tile_a, b.tile_b] {
                self.incident_seams.insert(((island, coord), id), ());
            }
        }
    }
    pub(super) fn bindings(&self, key: TileKey) -> impl Iterator<Item = &SeamBinding> {
        self.incident_seams
            .range((key, 0)..=(key, u64::MAX))
            .map(move |(&(_, id), _)| &self.seams[&(key.0, id)])
    }
    fn incident(&self, key: TileKey) -> impl Iterator<Item = (Edge, TileKey, Edge)> + '_ {
        self.bindings(key).map(move |b| {
            if key.1 == b.tile_a {
                (b.edge_a, (key.0, b.tile_b), b.edge_b)
            } else {
                (b.edge_b, (key.0, b.tile_a), b.edge_a)
            }
        })
    }

    pub(super) fn seam_edges(&self, key: TileKey) -> BTreeSet<Edge> {
        self.incident(key).map(|(edge, _, _)| edge).collect()
    }

    // Evaluate the shared segment at the peer's elevation. The degenerate
    // triangle uses the same closed separating-axis test as mask coverage.
    fn cuts_edge(&self, key: TileKey, (face, side): Edge, obstacle: &DynamicObstacle<V>) -> bool {
        let Some(m) = self.mounted.get(&key) else {
            return false;
        };
        let tile = m.selected();
        if face as usize >= tile.triangles().len() || side >= 3 {
            return false;
        }
        let (lo, hi) = obstacle.bounds(tile.profile());
        let points = tile.points(face).map(V::xyz);
        let a = points[side as usize];
        let b = points[(side as usize + 1) % 3];
        overlap::intersects([a, b, a], lo, hi, false) && overlap::intersects(points, lo, hi, true)
    }

    pub(super) fn peer_contact(&self, key: TileKey, obstacle: &DynamicObstacle<V>) -> bool {
        // A peer may differ in elevation, but its edge must coincide in XZ.
        // Reject remote inputs before scanning the seam directory.
        let tile = self.mounted[&key].selected();
        let (mut lo, mut hi) = obstacle.bounds(tile.profile());
        lo.y = f64::MIN;
        hi.y = f64::MAX;
        tile.contacts_bounds(lo, hi)
            && self
                .incident(key)
                .any(|(_, peer, edge)| self.cuts_edge(peer, edge, obstacle))
    }

    pub(super) fn affected(&self, key: TileKey, o: &DynamicObstacle<V>) -> bool {
        o.island == key.0
            && (rebuild::overlaps(self.mounted[&key].selected(), o, |_| {})
                || self.peer_contact(key, o))
    }

    pub(super) fn active_on(&self, key: TileKey) -> bool {
        self.obstacles
            .values()
            .any(|o| o.active && self.affected(key, o))
    }

    pub(super) fn valid_bounds(&self, o: &DynamicObstacle<V>) -> bool {
        self.islands.contains_key(&o.island)
            && o.valid()
            && !matches!(o.shape, ObstacleShape::Obb{yaw_rad,..} if !(-core::f64::consts::PI..core::f64::consts::PI).contains(&yaw_rad))
            && self
                .mounted
                .iter()
                .filter(|(key, _)| key.0 == o.island)
                .all(|(_, m)| {
                    let (lo, hi) = o.bounds(m.selected().profile());
                    lo.is_finite() && hi.is_finite()
                })
    }

    // An unchanged active obstacle may already have published when two
    // unrelated edits dirty its participants again. Include those dependencies
    // as well as the old footprints retained for removal and rollback.
    pub(super) fn split_groups(&self) -> BTreeSet<(CoupledGroupId, CoupledGroupId)> {
        let mut owners = BTreeMap::new();
        let mut splits = BTreeSet::new();
        let mut groups = self.dirty.values().map(|w| w.group);
        if groups
            .next()
            .is_none_or(|first| groups.all(|group| group == first))
        {
            return splits;
        }
        // An old cut can still couple the two sides during removal, even if
        // a malformed checkpoint omitted its footprint on one participant.
        for (&(island, _), b) in self.seams.iter() {
            let (a, c) = ((island, b.tile_a), (island, b.tile_b));
            if let (Some(left), Some(right)) = (self.dirty.get(&a), self.dirty.get(&c))
                && left.group != right.group
                && left
                    .footprints
                    .iter()
                    .chain(&right.footprints)
                    .any(|o| self.cuts_edge(a, b.edge_a, o) || self.cuts_edge(c, b.edge_b, o))
            {
                splits.insert((left.group, right.group));
            }
        }
        for (&key, work) in self.dirty.iter() {
            let active = self
                .obstacles
                .values()
                .filter(|o| o.active && self.affected(key, o));
            for o in work.footprints.iter().chain(active) {
                let mut hash = crate::hash::CanonicalHasher::new("hodox.obstacle.v2");
                hash.obstacle(o);
                let id = hash.finish();
                let prior = *owners.entry(id).or_insert(work.group);
                if prior != work.group {
                    splits.insert((prior, work.group));
                }
            }
        }
        splits
    }

    pub(super) fn merge_dependencies(&mut self) -> Result<(), TransactionError> {
        let mut merged = BTreeMap::new();
        for (a, b) in self.split_groups() {
            let left = *merged.get(&a).unwrap_or(&a);
            let right = *merged.get(&b).unwrap_or(&b);
            if left == right {
                continue;
            }
            let group = CoupledGroupId(self.next_group);
            self.next_group = transaction::advance(self.next_group)?;
            for value in merged.values_mut() {
                if *value == left || *value == right {
                    *value = group;
                }
            }
            merged.insert(a, group);
            merged.insert(b, group);
        }
        if !merged.is_empty() {
            for (&key, work) in self.dirty.clone().iter() {
                if let Some(&group) = merged.get(&work.group) {
                    self.dirty.get_mut(&key).unwrap().group = group;
                }
            }
        }
        Ok(())
    }
}
