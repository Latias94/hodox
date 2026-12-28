//! HODXDL v1 carries only changed sections. Within a map, a present value
//! replaces or inserts one logical record and a tombstone removes it.
use crate::{
    BinaryBudget, BinaryLimits, CookError,
    checkpoint::{validation::*, *},
    codec::*,
};
use alloc::{
    boxed::Box,
    collections::{BTreeMap, BTreeSet},
    vec::Vec,
};
use hodox::{
    identity::*, math::is_canonical_finite_f64 as finite, seam::SeamBinding, wire::WireProtocol,
};

/// Sparse world fields. Each origin coordinate is independently replaceable.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MetadataDelta {
    /// New dimension.
    pub dimension: Option<u8>,
    /// New stripped bundle identity.
    pub bundle_digest: Option<[u8; 32]>,
    /// Changed XYZ components.
    pub origin: [Option<f64>; 3],
    /// New topology revision.
    pub topology: Option<TopologyRevision>,
    /// New pose revision.
    pub pose: Option<PoseRevision>,
    /// New policy revision.
    pub admission: Option<AdmissionRevision>,
    /// Updated link allocator.
    pub next_link_id: Option<u64>,
    /// Updated coupled group allocator.
    pub next_group: Option<u64>,
    /// Updated streaming status.
    pub connectivity_complete: Option<bool>,
}
record!(
    MetadataDelta,
    dimension: Option<u8>,
    bundle_digest: Option<[u8; 32]>,
    origin: [Option<f64>; 3],
    topology: Option<TopologyRevision>,
    pose: Option<PoseRevision>,
    admission: Option<AdmissionRevision>,
    next_link_id: Option<u64>,
    next_group: Option<u64>,
    connectivity_complete: Option<bool>,
);
fn changed<T: PartialEq>(a: T, b: T) -> Option<T> {
    (a != b).then_some(b)
}
impl MetadataDelta {
    fn between(a: WorldMetadata, b: WorldMetadata) -> Self {
        Self {
            dimension: changed(a.dimension, b.dimension),
            bundle_digest: changed(a.bundle_digest, b.bundle_digest),
            origin: core::array::from_fn(|i| changed(a.origin[i], b.origin[i])),
            topology: changed(a.topology, b.topology),
            pose: changed(a.pose, b.pose),
            admission: changed(a.admission, b.admission),
            next_link_id: changed(a.next_link_id, b.next_link_id),
            next_group: changed(a.next_group, b.next_group),
            connectivity_complete: changed(a.connectivity_complete, b.connectivity_complete),
        }
    }
    fn apply(self, m: WorldMetadata) -> WorldMetadata {
        WorldMetadata {
            dimension: self.dimension.unwrap_or(m.dimension),
            bundle_digest: self.bundle_digest.unwrap_or(m.bundle_digest),
            origin: core::array::from_fn(|i| self.origin[i].unwrap_or(m.origin[i])),
            topology: self.topology.unwrap_or(m.topology),
            pose: self.pose.unwrap_or(m.pose),
            admission: self.admission.unwrap_or(m.admission),
            next_link_id: self.next_link_id.unwrap_or(m.next_link_id),
            next_group: self.next_group.unwrap_or(m.next_group),
            connectivity_complete: self
                .connectivity_complete
                .unwrap_or(m.connectivity_complete),
        }
    }
}
/// Changed logical records. `None` deletes an existing key.
pub type Changes<K, V> = BTreeMap<K, Option<V>>;
/// Base-bound sparse logical patch.
#[derive(Clone, Debug, Default, PartialEq)]
#[doc(alias = "HODXDL")]
pub struct SparseDelta {
    /// Expected input checkpoint digest.
    pub base_digest: [u8; 32],
    /// Required result digest.
    pub target_digest: [u8; 32],
    /// World replacements.
    pub meta: MetadataDelta,
    /// Live occupant and pose edits.
    pub islands: Changes<IslandId, PortableIsland>,
    /// Retired occupant edits.
    pub retired_islands: Changes<IslandId, IslandIncarnation>,
    /// Package selection, ownership, per-variant clearance and overlay edits.
    pub tiles: Changes<TileAddress, PortableTileState>,
    /// Registered source binding edits.
    pub seams: Changes<PortableSeamKey, SeamBinding>,
    /// Link slot, binding and admission edits.
    pub links: Changes<OffMeshLinkId, PortableLink>,
    /// Footprint edits.
    pub obstacles: Changes<ObstacleId, PortableObstacle>,
    /// Face exclusions.
    pub face_masks: Changes<TileAddress, Vec<u32>>,
    /// Insert (true) or remove (false) a masked source fragment.
    pub seam_masks: BTreeMap<(PortableSeamKey, u32), bool>,
    /// Pending work edits.
    pub dirty_queue: Changes<TileAddress, PortableDirtyWork>,
    /// Unchanged (`None`), removed (`Some(None)`), or replaced candidate.
    pub provisional: Option<Option<Box<PortableCheckpoint>>>,
}
fn changes<K: Copy + Ord, V: Clone + PartialEq>(
    a: &BTreeMap<K, V>,
    b: &BTreeMap<K, V>,
) -> Changes<K, V> {
    let mut result = Changes::new();
    for k in a.keys() {
        if !b.contains_key(k) {
            result.insert(*k, None);
        }
    }
    for (k, v) in b {
        if a.get(k) != Some(v) {
            result.insert(*k, Some(v.clone()));
        }
    }
    result
}
/// Compute the unique minimal record patch between two validated states.
pub fn compute_delta(base: &PortableCheckpoint, target: &PortableCheckpoint) -> SparseDelta {
    SparseDelta {
        base_digest: base.digest(),
        target_digest: target.digest(),
        meta: MetadataDelta::between(base.meta, target.meta),
        islands: changes(&base.islands, &target.islands),
        retired_islands: changes(&base.retired_islands, &target.retired_islands),
        tiles: changes(&base.tiles, &target.tiles),
        seams: changes(&base.seams, &target.seams),
        links: changes(&base.links, &target.links),
        obstacles: changes(&base.obstacles, &target.obstacles),
        face_masks: changes(&base.face_masks, &target.face_masks),
        seam_masks: base
            .seam_masks
            .difference(&target.seam_masks)
            .map(|&key| (key, false))
            .chain(
                target
                    .seam_masks
                    .difference(&base.seam_masks)
                    .map(|&key| (key, true)),
            )
            .collect(),
        dirty_queue: changes(&base.dirty_queue, &target.dirty_queue),
        provisional: (base.provisional != target.provisional).then(|| target.provisional.clone()),
    }
}
fn patch_set<K: Copy + Ord>(set: &mut BTreeSet<K>, edits: &BTreeMap<K, bool>) -> Result<()> {
    for (&key, &present) in edits {
        let changed = if present {
            set.insert(key)
        } else {
            set.remove(&key)
        };
        if !changed {
            return Err(CookError::NonCanonical);
        }
    }
    Ok(())
}
fn patch<K: Copy + Ord, V: Clone + PartialEq>(
    map: &mut BTreeMap<K, V>,
    edits: &Changes<K, V>,
) -> Result<()> {
    for (k, v) in edits {
        if map.get(k) == v.as_ref() {
            return Err(CookError::NonCanonical);
        }
        match v {
            Some(value) => {
                map.insert(*k, value.clone());
            }
            None => {
                map.remove(k);
            }
        }
    }
    Ok(())
}
/// Validate both identities and all final references before returning any changes.
pub fn apply_delta(base: &PortableCheckpoint, delta: &SparseDelta) -> Result<PortableCheckpoint> {
    base.validate()?;
    if base.digest() != delta.base_digest {
        return Err(CookError::BaseDigestMismatch);
    }
    delta.validate(None)?;
    let mut result = base.clone();
    result.meta = delta.meta.apply(base.meta);
    if MetadataDelta::between(base.meta, result.meta) != delta.meta {
        return Err(CookError::NonCanonical);
    }
    patch(&mut result.islands, &delta.islands)?;
    patch(&mut result.retired_islands, &delta.retired_islands)?;
    patch(&mut result.tiles, &delta.tiles)?;
    patch(&mut result.seams, &delta.seams)?;
    patch(&mut result.links, &delta.links)?;
    patch(&mut result.obstacles, &delta.obstacles)?;
    patch(&mut result.face_masks, &delta.face_masks)?;
    patch_set(&mut result.seam_masks, &delta.seam_masks)?;
    patch(&mut result.dirty_queue, &delta.dirty_queue)?;
    if let Some(candidate) = &delta.provisional {
        if &result.provisional == candidate {
            return Err(CookError::NonCanonical);
        }
        result.provisional.clone_from(candidate);
    }
    result.validate()?;
    if result.digest() != delta.target_digest {
        return Err(CookError::TargetDigestMismatch);
    }
    Ok(result)
}
fn optional<T: Default + PartialEq + Wire>(f: &mut Sections<'_, '_>, tag: u8) -> Result<T> {
    if !f.has(tag) {
        return Ok(T::default());
    }
    let v = f.read(tag)?;
    if v == T::default() {
        return Err(CookError::NonCanonical);
    }
    Ok(v)
}
impl SparseDelta {
    fn validate(&self, mut budget: Option<&mut BinaryBudget>) -> Result<()> {
        let dim = self.meta.dimension.unwrap_or(3);
        if self.meta.dimension.is_some_and(|d| !matches!(d, 2 | 3))
            || !self.meta.origin.into_iter().flatten().all(finite)
            || self.meta.dimension == Some(2) && self.meta.origin[1].is_some_and(|v| v != 0.)
            || self
                .face_masks
                .values()
                .flatten()
                .any(|faces| faces.is_empty() || !ordered(faces))
        {
            return Err(CookError::NonCanonical);
        }
        if self
            .islands
            .values()
            .flatten()
            .any(|island| !island.valid(dim))
            || self
                .obstacles
                .values()
                .flatten()
                .any(|obstacle| !obstacle.valid(dim))
        {
            return Err(CookError::InvalidGeometry);
        }
        for (&key, binding) in &self.seams {
            if binding
                .as_ref()
                .is_some_and(|binding| !valid_seam(key, binding))
            {
                return Err(CookError::InvalidSeam);
            }
        }
        for tile in self.tiles.values().flatten() {
            tile.validate(dim, &mut budget)?;
        }
        for link in self.links.values().flatten() {
            link.validate(dim)?;
        }
        for work in self.dirty_queue.values().flatten() {
            work.validate(dim, &mut budget)?;
        }
        if let Some(Some(candidate)) = &self.provisional {
            if candidate.provisional.is_some() {
                return Err(CookError::NonCanonical);
            }
            candidate.validate_budgeted(budget)?;
        }
        Ok(())
    }
    /// Encode only nonempty edits, in directory order.
    pub fn encode(&self) -> Result<Vec<u8>> {
        self.validate(None)?;
        let mut f = Frame::default();
        f.section(1, &(self.base_digest, self.target_digest));
        if self.meta != MetadataDelta::default() {
            f.section(2, &self.meta)
        }
        macro_rules! section {
            ($($tag:literal => $field:ident),+ $(,)?) => {
                $(if !self.$field.is_empty() { f.section($tag, &self.$field); })+
            };
        }
        section!(3 => islands, 4 => retired_islands, 5 => tiles, 6 => seams, 7 => links,
            8 => obstacles, 9 => face_masks, 10 => seam_masks, 11 => dirty_queue);
        if let Some(candidate) = &self.provisional {
            f.section(12, candidate);
        }
        Ok(f.finish(WireProtocol::Delta))
    }
    /// Decode with safe default limits.
    pub fn decode(bytes: &[u8]) -> Result<Self> {
        Self::decode_with_limits(bytes, BinaryLimits::default())
    }
    /// Decode one bounded frame.
    pub fn decode_with_limits(bytes: &[u8], limits: BinaryLimits) -> Result<Self> {
        Self::decode_with_budget(bytes, &mut BinaryBudget::new(limits))
    }
    /// Charge the same stream budget for every nested edit.
    pub fn decode_with_budget(bytes: &[u8], budget: &mut BinaryBudget) -> Result<Self> {
        let mut f = Sections::new(bytes, budget, WireProtocol::Delta)?;
        let (base_digest, target_digest) = f.read(1)?;
        let result = Self {
            base_digest,
            target_digest,
            meta: optional(&mut f, 2)?,
            islands: optional(&mut f, 3)?,
            retired_islands: optional(&mut f, 4)?,
            tiles: optional(&mut f, 5)?,
            seams: optional(&mut f, 6)?,
            links: optional(&mut f, 7)?,
            obstacles: optional(&mut f, 8)?,
            face_masks: optional(&mut f, 9)?,
            seam_masks: optional(&mut f, 10)?,
            dirty_queue: optional(&mut f, 11)?,
            provisional: if f.has(12) { Some(f.read(12)?) } else { None },
        };
        f.finish()?;
        result.validate(Some(budget))?;
        Ok(result)
    }
}
