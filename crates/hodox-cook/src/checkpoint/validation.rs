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
            return Ok(());
        };
        let desc = binding.desc;
        if !finite(desc.cost_multiplier)
            || desc.cost_multiplier <= 0.
            || !finite(desc.max_snap_distance)
            || desc.max_snap_distance < 0.
        {
            return Err(CookError::InvalidGeometry);
        }
        for (i, anchor) in [desc.start, desc.end].into_iter().enumerate() {
            let faces = &binding.incident_faces[i];
            if !point(anchor.point(), dim)
                || !point(binding.points[i], dim)
                || !point(binding.local_points[i], dim)
            {
                return Err(CookError::InvalidGeometry);
            }
            if faces.len() > MAX_ENDPOINT_INCIDENT_FACES || !ordered(faces) {
                return Err(CookError::NonCanonical);
            }
            if faces.is_empty() != binding.profiles[i].is_none() {
                return Err(CookError::InvalidReference);
            }
            if let Some(first) = faces.first() {
                if faces.iter().any(|f| f.island != first.island)
                    || matches!(anchor, PortableAnchor::IslandLocal { island, .. } if island != first.island)
                {
                    return Err(CookError::InvalidReference);
                }
            } else if binding.points[i] != [0.; 3] || binding.local_points[i] != [0.; 3] {
                return Err(CookError::NonCanonical);
            }
        }
        let active = binding.profiles[0].is_some() && binding.profiles[0] == binding.profiles[1];
        if active != (binding.state == LinkBindingState::Active)
            || binding.state == LinkBindingState::WaitingForDestination
                && (binding.profiles[0].is_none()
                    || binding.profiles[1].is_some()
                    || !matches!(desc.end, PortableAnchor::World(_)))
        {
            return Err(CookError::InvalidReference);
        }
        Ok(())
    }
}
// A convex CCW ring has one ascending and one descending lexicographic
// chain. Checking both prevents repeated windings and self-intersecting stars.
fn convex(ring: &[[f64; 2]]) -> bool {
    let n = ring.len();
    if !(3..=MAX_OBSTACLE_VERTICES).contains(&n) || !ring.iter().flatten().copied().all(finite) {
        return false;
    }
    let mut descending = false;
    let mut turns = false;
    for i in 0..n {
        let (a, b, c) = (ring[i], ring[(i + 1) % n], ring[(i + 2) % n]);
        if a == b || a < ring[0] || (descending && a < b) {
            return false;
        }
        descending |= a > b;
        let turn = crate::orient_2d([a, b, c]);
        if turn < 0. || turn.is_nan() || turn == 0. && (a < b) != (b < c) {
            return false;
        }
        turns |= turn > 0.;
    }
    turns
}
impl PortableObstacle {
    pub(crate) fn valid(&self, dim: u8) -> bool {
        finite(self.padding)
            && self.padding >= 0.
            && match &self.shape {
                PortableObstacleShape::Aabb { min, max } => {
                    point(*min, dim) && point(*max, dim) && min.iter().zip(max).all(|(a, b)| a <= b)
                }
                PortableObstacleShape::Obb {
                    center,
                    half_extents,
                    yaw_rad,
                } => {
                    point(*center, dim)
                        && point(*half_extents, dim)
                        && half_extents.iter().all(|&x| x >= 0.)
                        && finite(*yaw_rad)
                        && (-core::f64::consts::PI..core::f64::consts::PI).contains(yaw_rad)
                }
                PortableObstacleShape::Convex {
                    footprint,
                    height_span: [lo, hi],
                } => finite(*lo) && finite(*hi) && lo <= hi && convex(footprint),
            }
    }
}
impl PortableTileState {
    pub(crate) fn validate(&self, dim: u8, budget: &mut Option<&mut BinaryBudget>) -> Result<()> {
        if self.package_epochs.contains_key(&self.variant)
            || self.package_epochs.get(&TileVariantId(0)) == Some(&TileEpoch(0))
        {
            return Err(CookError::NonCanonical);
        }
        for (&id, edges) in &self.variant_edge_clearance {
            if edges.is_empty() {
                return Err(CookError::NonCanonical);
            }
            // The zero-epoch base is implicit. Actual boundary membership
            // is checked against the named product when binding the root.
            if self.product_epoch(id).is_none()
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
        if let Some(PortableFaceOrigins::Parents(parents)) = self.origins()
            && parents.len() != tile.triangles.len()
        {
            return Err(CookError::InvalidReference);
        }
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
    binding.seam.provenance != hodox::seam::SeamProvenance::None
        && key.1 == binding.seam.border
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
                || candidate.meta.origin != self.meta.origin
                || candidate
                    .links
                    .keys()
                    .any(|id| id.0 < self.meta.next_link_id && !self.links.contains_key(id))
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
        // Mirror NavWorldLogicalState::valid_island_successor even in the standalone codec.
        let changed = self.meta.topology < next.meta.topology;
        let mut moved = false;
        for id in self
            .islands
            .keys()
            .chain(self.retired_islands.keys())
            .chain(next.islands.keys())
            .chain(next.retired_islands.keys())
        {
            let before = (self.islands.get(id), self.retired_islands.get(id));
            let after = (next.islands.get(id), next.retired_islands.get(id));
            let valid = match (before, after) {
                ((Some(a), None), (Some(b), None)) if a.incarnation == b.incarnation => {
                    moved |= a != b;
                    a == b || (b.pose_revision > a.pose_revision && next.meta.pose > self.meta.pose)
                }
                ((Some(a), None), (Some(b), None)) => changed && b.incarnation > a.incarnation,
                ((Some(a), None), (None, Some(k))) => changed && *k >= a.incarnation,
                ((None, Some(k)), (Some(b), None)) => changed && b.incarnation > *k,
                ((None, Some(k)), (None, Some(n))) => n == k || (changed && n > k),
                ((None, None), (Some(_), None) | (None, Some(_))) => changed,
                _ => false,
            };
            if !valid {
                return Err(CookError::NonCanonical);
            }
        }
        if self.meta.admission == next.meta.admission
            && (!self.policies().eq(next.policies()) || self.area_overrides != next.area_overrides)
        {
            return Err(CookError::NonCanonical);
        }
        // Obstacles outside resident surfaces can change the registry without
        // changing topology. Masks and pending work must still match exactly.
        if self.meta.topology == next.meta.topology
            && (self.meta.next_group != next.meta.next_group
                || self.meta.connectivity_complete != next.meta.connectivity_complete
                || self.tiles != next.tiles
                || self.seams != next.seams
                || self.face_masks != next.face_masks
                || self.seam_masks != next.seam_masks
                || self.dirty_queue != next.dirty_queue
                || !self.same_link_topology(next, moved))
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

    fn same_link_topology(&self, next: &Self, moved: bool) -> bool {
        // New closed slots need no topology revision. Motion can change even
        // a world anchor whose old and new islands stayed in place.
        for id in self.links.keys().chain(next.links.keys()) {
            let a = self.links.get(id).and_then(|l| l.binding.as_ref());
            let b = next.links.get(id).and_then(|l| l.binding.as_ref());
            if a != b && (!moved || a.map(|l| l.desc) != b.map(|l| l.desc)) {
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
        if let ProductBinding::Empty { grid } = self.meta.binding {
            grid.validate()?;
            if !self.tiles.is_empty() || !self.seams.is_empty() || !self.area_overrides.is_empty() {
                return Err(CookError::InvalidReference);
            }
        }
        for (product, entries) in &self.area_overrides {
            let tile = self
                .tiles
                .get(&product.tile_key())
                .ok_or(CookError::InvalidReference)?;
            if tile.product_epoch(product.variant).is_none() {
                return Err(CookError::InvalidReference);
            }
            if entries.is_empty() || entries.windows(2).any(|w| w[0].0 >= w[1].0) {
                return Err(CookError::NonCanonical);
            }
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
            if !self.islands.contains_key(&key.0) {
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
                for anchor in [binding.desc.start, binding.desc.end] {
                    if let PortableAnchor::IslandLocal { island, .. } = anchor
                        && !self.islands.contains_key(&island)
                    {
                        return Err(CookError::InvalidReference);
                    }
                }
                for face in binding.incident_faces.iter().flatten() {
                    if !self.tiles.contains_key(&face.tile_key())
                        || self.islands.get(&face.island).map(|i| i.incarnation)
                            != Some(face.incarnation)
                    {
                        return Err(CookError::InvalidReference);
                    }
                }
            }
        }
        for obstacle in self.obstacles.values() {
            if !self.islands.contains_key(&obstacle.island) {
                return Err(CookError::InvalidReference);
            }
            if !obstacle.valid(dim) {
                return Err(CookError::InvalidGeometry);
            }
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
            if work.footprints.iter().any(|o| o.island != key.0)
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
        if let Some(PortableReplacement::Surface { tile, seams, .. }) = replacement {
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
