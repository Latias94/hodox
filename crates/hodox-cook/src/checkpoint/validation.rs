use super::*;
use hodox::{filter::OffMeshLinkPolicy, math::is_canonical_finite_f64 as finite, wire::WireError};

pub(crate) fn point(point: [f64; 3], dim: u8) -> bool {
    point.into_iter().all(finite) && (dim != 2 || point[1] == 0.)
}
pub(crate) fn ordered<T: Ord>(values: &[T]) -> bool {
    values.windows(2).all(|pair| pair[0] < pair[1])
}
pub(crate) fn interval([start, end]: [f64; 2]) -> bool {
    [start, end]
        .into_iter()
        .all(|value| finite(value) && (0. ..=1.).contains(&value))
        && start != end
}
impl PortableIsland {
    pub(crate) fn valid(&self, dim: u8) -> bool {
        point(self.translation, dim)
            && finite(self.yaw_rad)
            && (-core::f64::consts::PI..core::f64::consts::PI).contains(&self.yaw_rad)
    }
}
impl PortableLink {
    pub(crate) fn validate(&self, dim: u8) -> Result<()> {
        let Some(binding) = &self.binding else {
            return if self.dormant {
                Err(CookError::InvalidReference)
            } else {
                Ok(())
            };
        };
        binding.desc.validate(dim)?;
        if [binding.desc.start, binding.desc.end] != binding.anchors.map(PortableAnchor::point)
            || !binding
                .anchors
                .iter()
                .all(|anchor| point(anchor.point(), dim))
            || !binding
                .points
                .into_iter()
                .chain(binding.local_points)
                .all(|value| point(value, dim))
        {
            return Err(CookError::InvalidGeometry);
        }
        for (anchor, face) in binding.anchors.into_iter().zip(binding.faces) {
            if let PortableAnchor::IslandLocal { island, .. } = anchor
                && island != face.island
            {
                return Err(CookError::InvalidReference);
            }
        }
        Ok(())
    }
}
impl PortableObstacle {
    pub(crate) fn valid(&self, dim: u8) -> bool {
        point(self.min, dim)
            && point(self.max, dim)
            && finite(self.padding)
            && self.padding >= 0.
            && self
                .min
                .iter()
                .zip(self.max)
                .all(|(low, high)| *low <= high)
    }
}
impl PortableTileState {
    pub(crate) fn validate(&self, dim: u8, budget: &mut Option<&mut BinaryBudget>) -> Result<()> {
        if self.package_epochs.contains_key(&self.variant)
            || self.package_epochs.get(&TileVariantId(0)) == Some(&TileEpoch(0))
        {
            return Err(CookError::NonCanonical);
        }
        for (&id, edges) in &self.variant_overrides {
            if edges.is_empty() {
                return Err(CookError::NonCanonical);
            }
            // The zero-epoch base is implicit. Actual boundary membership
            // is checked against the named product when binding the root.
            if (id.0 != 0 && id != self.variant && !self.package_epochs.contains_key(&id))
                || edges
                    .keys()
                    .any(|&(face, side)| face >= u32::MAX / 3 || side >= 3)
            {
                return Err(CookError::InvalidReference);
            }
        }
        if let Some(overlay) = &self.overlay {
            overlay.validate(dim, budget)?;
        }
        Ok(())
    }
}
impl PortableDirtyWork {
    pub(crate) fn validate(&self, dim: u8, budget: &mut Option<&mut BinaryBudget>) -> Result<()> {
        if self.footprints.is_empty()
            || !ordered(&self.sheets)
            || self
                .footprints
                .iter()
                .any(|footprint| !footprint.active || !footprint.valid(dim))
        {
            return Err(CookError::InvalidGeometry);
        }
        if let Some(staged) = &self.staged {
            staged.validate(dim, budget)?;
        }
        Ok(())
    }
}
impl PortableReplacement {
    fn validate(&self, dim: u8, budget: &mut Option<&mut BinaryBudget>) -> Result<()> {
        let Some(tile) = self.tile() else {
            return Ok(());
        };
        let seams = self.seams();
        if seams
            .iter()
            .any(|seam| !interval(seam.interval) || seam.interval[0] >= seam.interval[1])
            || seams.windows(2).any(|pair| {
                pair[0].border > pair[1].border
                    || (pair[0].border == pair[1].border
                        && pair[0].interval[1] > pair[1].interval[0])
            })
        {
            return Err(CookError::InvalidSeam);
        }
        tile.validate(dim, seams, budget)
    }
}
fn charge(budget: &mut Option<&mut BinaryBudget>, bytes: usize) -> Result<()> {
    if let Some(budget) = budget.as_deref_mut() {
        budget.charge(bytes as u64)?;
    }
    Ok(())
}
impl PortableNavTile {
    fn validate(
        &self,
        dim: u8,
        seams: &[PortableReplacementSeam],
        budget: &mut Option<&mut BinaryBudget>,
    ) -> Result<()> {
        let count = self.triangles.len();
        if count == 0
            || count > u32::MAX as usize / 3
            || self.vertices.len() > u32::MAX as usize
            || [
                self.areas.len(),
                self.logical_faces.len(),
                self.sheets.len(),
            ] != [count; 3]
            || !self
                .area_costs
                .iter()
                .all(|&cost| finite(cost) && cost > 0.)
            || !self.vertices.iter().all(|&vertex| point(vertex, dim))
        {
            return Err(CookError::InvalidGeometry);
        }
        for (face, indices) in self.triangles.iter().enumerate() {
            if indices
                .iter()
                .any(|&vertex| vertex as usize >= self.vertices.len())
            {
                return Err(CookError::InvalidReference);
            }
            if crate::slicer::check_face(
                indices.map(|vertex| self.vertices[vertex as usize]),
                self.profile,
                face as u32,
            )? < 0.
            {
                return Err(CookError::NonCanonical);
            }
        }
        let edges = count * 3;
        charge(
            budget,
            edges
                .checked_mul(size_of::<u32>())
                .ok_or(WireError::Overflow)?,
        )?;
        charge(budget, tree_bytes::<((u32, u8), ())>(seams.len())?)?;
        let mut order = Vec::new();
        order
            .try_reserve_exact(edges)
            .map_err(|_| WireError::Overflow)?;
        order.extend(0..count as u32);
        let logical = |&face: &u32| {
            (
                self.sheets[face as usize],
                self.logical_faces[face as usize],
            )
        };
        order.sort_unstable_by_key(logical);
        if order
            .windows(2)
            .any(|pair| logical(&pair[0]) == logical(&pair[1]))
        {
            return Err(CookError::InvalidReference);
        }
        order.clear();
        order.extend(0..edges as u32);
        let endpoints = |edge: u32| {
            let tri = self.triangles[(edge / 3) as usize];
            let side = (edge % 3) as usize;
            [tri[side], tri[(side + 1) % 3]]
        };
        let undirected = |&edge: &u32| {
            let [start, end] = endpoints(edge);
            (start.min(end), start.max(end))
        };
        order.sort_unstable_by_key(undirected);
        for group in order.chunk_by(|left, right| undirected(left) == undirected(right)) {
            match *group {
                [_] => {}
                [left, right]
                    if endpoints(left) == {
                        let [start, end] = endpoints(right);
                        [end, start]
                    } && self.sheets[(left / 3) as usize]
                        == self.sheets[(right / 3) as usize] => {}
                _ => return Err(CookError::NonManifoldEdge(endpoints(group[0]))),
            }
        }
        let mut claimed = BTreeSet::new();
        for &(face, side) in self
            .edge_clearance
            .keys()
            .chain(seams.iter().map(|seam| &seam.edge))
        {
            if face as usize >= count || side >= 3 {
                return Err(CookError::InvalidSeam);
            }
            let key = undirected(&(face * 3 + u32::from(side)));
            let first = order.partition_point(|edge| undirected(edge) < key);
            if order
                .get(first + 1)
                .is_some_and(|edge| undirected(edge) == key)
            {
                return Err(CookError::InvalidSeam);
            }
        }
        if seams.iter().any(|seam| !claimed.insert(seam.edge)) {
            return Err(CookError::InvalidSeam);
        }
        Ok(())
    }
}

pub(crate) fn valid_seam(key: PortableSeamKey, binding: &SeamBinding) -> bool {
    key.1 == binding.seam.border
        && binding.tile_a != binding.tile_b
        && binding.edge_a.1 < 3
        && binding.edge_b.1 < 3
        && interval(binding.seam.interval)
}

impl PortableCheckpoint {
    /// Validate canonical state and local references before binding immutable assets.
    pub fn validate(&self) -> Result<()> {
        self.validate_budgeted(None)
    }

    pub(crate) fn validate_budgeted(&self, mut budget: Option<&mut BinaryBudget>) -> Result<()> {
        self.validate_root(&mut budget)?;
        if let Some(candidate) = &self.provisional {
            if candidate.provisional.is_some()
                || candidate.meta.dimension != self.meta.dimension
                || candidate.meta.bundle_digest != self.meta.bundle_digest
                || candidate.meta.next_link_id < self.meta.next_link_id
                || candidate.meta.next_group < self.meta.next_group
                || candidate.meta.topology < self.meta.topology
                || candidate.meta.pose < self.meta.pose
                || candidate.meta.admission < self.meta.admission
            {
                return Err(CookError::NonCanonical);
            }
            candidate.validate_root(&mut budget)?;
            self.check_revisions(candidate)?;
        }
        Ok(())
    }

    fn check_revisions(&self, next: &Self) -> Result<()> {
        let moved = self.islands.iter().any(|(id, prior)| {
            next.islands
                .get(id)
                .is_some_and(|after| after.incarnation == prior.incarnation && after != prior)
        });
        if self.meta.pose == next.meta.pose && (moved || self.meta.origin != next.meta.origin) {
            return Err(CookError::NonCanonical);
        }
        if self.meta.admission == next.meta.admission && !self.policies().eq(next.policies()) {
            return Err(CookError::NonCanonical);
        }
        // Obstacles outside resident surfaces can change the registry without
        // changing topology. Masks and pending work must still match exactly.
        if self.meta.topology == next.meta.topology
            && (self.meta.connectivity_complete != next.meta.connectivity_complete
                || self.tiles != next.tiles
                || self.seams != next.seams
                || self.face_masks != next.face_masks
                || self.seam_masks != next.seam_masks
                || self.dirty_queue != next.dirty_queue
                || self.retired_islands != next.retired_islands
                || !self
                    .islands
                    .iter()
                    .map(|(id, i)| (id, i.incarnation))
                    .eq(next.islands.iter().map(|(id, i)| (id, i.incarnation)))
                || !self.same_link_topology(next))
        {
            return Err(CookError::NonCanonical);
        }
        Ok(())
    }

    fn policies(&self) -> impl Iterator<Item = (OffMeshLinkId, OffMeshLinkPolicy)> {
        // An unallocated or retired slot has no admission rights.
        self.links.iter().filter_map(|(id, link)| {
            (link.policy != OffMeshLinkPolicy::Closed).then_some((*id, link.policy))
        })
    }

    fn same_link_topology(&self, next: &Self) -> bool {
        if self.links.len() != next.links.len() {
            return false;
        }
        let pose = |island: &PortableIsland| (island.translation, island.yaw_rad);
        let island_moved = self.islands.iter().any(|(id, prior)| {
            next.islands
                .get(id)
                .is_some_and(|after| pose(prior) != pose(after))
        });
        let moved = |face: SurfaceKey| {
            self.islands.get(&face.island).map(pose) != next.islands.get(&face.island).map(pose)
        };
        for ((id, a), (other, b)) in self.links.iter().zip(&next.links) {
            if id != other {
                return false;
            }
            if a.binding == b.binding && a.dormant == b.dormant {
                continue;
            }
            let (Some(old), Some(new)) = (&a.binding, &b.binding) else {
                return false;
            };
            // Pose-only motion may resnap a world anchor or move a pinned
            // endpoint. The runtime verifies the resulting snaps on restore.
            if old.desc != new.desc || old.anchors != new.anchors {
                return false;
            }
            // A dormant world anchor can lose a rejected snap candidate
            // when an island outside both saved endpoint pairs moves away.
            // WaitingForDestination records repeat the snapped departure.
            let refresh = a.dormant
                && island_moved
                && if b.dormant {
                    matches!(new.anchors[1], PortableAnchor::World(_))
                        && new.faces[0] == new.faces[1]
                        && new.points[0] == new.points[1]
                        && new.local_points[0] == new.local_points[1]
                } else {
                    new.anchors
                        .iter()
                        .any(|anchor| matches!(anchor, PortableAnchor::World(_)))
                };
            if !refresh && !old.faces.into_iter().chain(new.faces).any(moved) {
                return false;
            }
        }
        true
    }

    fn validate_root(&self, budget: &mut Option<&mut BinaryBudget>) -> Result<()> {
        let dim = self.meta.dimension;
        if !matches!(dim, 2 | 3) || !point(self.meta.origin, dim) {
            return Err(CookError::NonCanonical);
        }
        if self.islands.get(&IslandId(0)) != Some(&PortableIsland::default())
            || self
                .islands
                .iter()
                .any(|(id, island)| !island.valid(dim) || id.0 != 0 && island.incarnation.0 == 0)
            || self
                .retired_islands
                .iter()
                .any(|(id, incarnation)| self.islands.contains_key(id) || incarnation.0 == 0)
        {
            return Err(CookError::InvalidReference);
        }
        for (&key, tile) in &self.tiles {
            if !self.islands.contains_key(&key.0) || (key.0.0 != 0 && tile.overlay.is_some()) {
                return Err(CookError::InvalidReference);
            }
            tile.validate(dim, budget)?;
            self.check_fragments(key, tile.overlay.as_ref())?;
        }
        charge(
            budget,
            tree_bytes::<((TileAddress, (u32, u8)), ())>(
                self.seams.len().checked_mul(2).ok_or(WireError::Overflow)?,
            )?,
        )?;
        let mut claimed = BTreeSet::new();
        for (&key, binding) in &self.seams {
            if !valid_seam(key, binding) {
                return Err(CookError::InvalidSeam);
            }
            for (coord, edge) in [
                (binding.tile_a, binding.edge_a),
                (binding.tile_b, binding.edge_b),
            ] {
                let tile = (key.0, coord);
                if !self.tiles.contains_key(&tile) || !claimed.insert((tile, edge)) {
                    return Err(CookError::InvalidSeam);
                }
            }
        }
        if self
            .seam_masks
            .iter()
            .any(|(key, _)| !self.seams.contains_key(key))
        {
            return Err(CookError::InvalidReference);
        }
        for (&id, link) in &self.links {
            if id.0 >= self.meta.next_link_id {
                return Err(CookError::InvalidReference);
            }
            link.validate(dim)?;
            if let Some(binding) = &link.binding {
                for (anchor, face) in binding.anchors.into_iter().zip(binding.faces) {
                    if (!link.dormant || matches!(anchor, PortableAnchor::IslandLocal { .. }))
                        && (!self.tiles.contains_key(&face.tile_key())
                            || self
                                .islands
                                .get(&face.island)
                                .map(|island| island.incarnation)
                                != Some(face.incarnation))
                    {
                        return Err(CookError::InvalidReference);
                    }
                }
            }
        }
        if self.obstacles.values().any(|obstacle| !obstacle.valid(dim)) {
            return Err(CookError::InvalidGeometry);
        }
        for (key, faces) in &self.face_masks {
            if !self.dirty_queue.contains_key(key) || faces.is_empty() || !ordered(faces) {
                return Err(CookError::InvalidReference);
            }
            if let Some(overlay) = self.tiles.get(key).and_then(|tile| tile.overlay.as_ref())
                && overlay.tile().is_none_or(|tile| {
                    faces
                        .last()
                        .is_some_and(|face| *face as usize >= tile.triangles.len())
                })
            {
                return Err(CookError::InvalidReference);
            }
        }
        charge(
            budget,
            tree_bytes::<(CoupledGroupId, ())>(self.dirty_queue.len())?,
        )?;
        let mut waiting = BTreeSet::new();
        for (&key, work) in &self.dirty_queue {
            if key.0.0 != 0
                || !self.tiles.contains_key(&key)
                || work.group.0 >= self.meta.next_group
            {
                return Err(CookError::InvalidReference);
            }
            work.validate(dim, budget)?;
            self.check_fragments(key, work.staged.as_ref())?;
            if work.staged.is_none() {
                waiting.insert(work.group);
            }
        }
        if self
            .dirty_queue
            .values()
            .any(|work| !waiting.contains(&work.group))
        {
            return Err(CookError::InvalidReference);
        }
        Ok(())
    }

    fn check_fragments(
        &self,
        key: TileAddress,
        replacement: Option<&PortableReplacement>,
    ) -> Result<()> {
        if let Some(PortableReplacement::Surface { tile, seams }) = replacement {
            for fragment in seams {
                let binding = self
                    .seams
                    .get(&(key.0, fragment.border))
                    .ok_or(CookError::InvalidSeam)?;
                if (binding.tile_a != key.1 && binding.tile_b != key.1)
                    || tile.sheets.get(fragment.edge.0 as usize) != Some(&binding.seam.sheet)
                {
                    return Err(CookError::InvalidSeam);
                }
            }
        }
        Ok(())
    }
}
