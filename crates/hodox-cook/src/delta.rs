//! HODXDL v1 carries only changed sections. Within a map, a present value
//! replaces or inserts one logical record and a tombstone removes it.
use crate::{AuthoredLink, BinaryBudget, BinaryLimits, CookError, checkpoint::*, codec::*};
use alloc::{collections::BTreeMap, vec::Vec};
use hodox::{
    filter::OffMeshLinkPolicy, identity::*, math::is_canonical_finite_f64 as finite,
    wire::WireProtocol,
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
    /// Updated obstacle allocator.
    pub next_obstacle_id: Option<u64>,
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
    next_obstacle_id: Option<u64>,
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
            next_obstacle_id: changed(a.next_obstacle_id, b.next_obstacle_id),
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
            next_obstacle_id: self.next_obstacle_id.unwrap_or(m.next_obstacle_id),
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
pub struct SparseDelta {
    /// Expected input checkpoint digest.
    pub base_digest: [u8; 32],
    /// Required result digest.
    pub target_digest: [u8; 32],
    /// World replacements.
    pub meta: MetadataDelta,
    /// Product and epoch edits.
    pub variants: Changes<TileAddress, ActiveVariant>,
    /// Link edits.
    pub links: Changes<OffMeshLinkId, AuthoredLink>,
    /// Admission edits.
    pub policies: Changes<OffMeshLinkId, OffMeshLinkPolicy>,
    /// Footprint edits.
    pub obstacles: Changes<u64, DynamicObstacle>,
    /// Face exclusions.
    pub face_masks: Changes<SurfaceKey, u64>,
    /// Seam exclusions.
    pub seam_masks: Changes<u64, u64>,
    /// Pending work edits.
    pub dirty_queue: Changes<TileAddress, DirtyEntry>,
    /// Staging edits.
    pub staged: Changes<TileAddress, StagedProgress>,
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
        variants: changes(&base.variants, &target.variants),
        links: changes(&base.links, &target.links),
        policies: changes(&base.policies, &target.policies),
        obstacles: changes(&base.obstacles, &target.obstacles),
        face_masks: changes(&base.face_masks, &target.face_masks),
        seam_masks: changes(&base.seam_masks, &target.seam_masks),
        dirty_queue: changes(&base.dirty_queue, &target.dirty_queue),
        staged: changes(&base.staged, &target.staged),
    }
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
    delta.validate()?;
    let mut result = base.clone();
    result.meta = delta.meta.apply(base.meta);
    if MetadataDelta::between(base.meta, result.meta) != delta.meta {
        return Err(CookError::NonCanonical);
    }
    patch(&mut result.variants, &delta.variants)?;
    patch(&mut result.links, &delta.links)?;
    patch(&mut result.policies, &delta.policies)?;
    patch(&mut result.obstacles, &delta.obstacles)?;
    patch(&mut result.face_masks, &delta.face_masks)?;
    patch(&mut result.seam_masks, &delta.seam_masks)?;
    patch(&mut result.dirty_queue, &delta.dirty_queue)?;
    patch(&mut result.staged, &delta.staged)?;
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
    fn validate(&self) -> Result<()> {
        if self.meta.dimension.is_some_and(|d| !matches!(d, 2 | 3))
            || !self.meta.origin.into_iter().flatten().all(finite)
            || self.meta.dimension == Some(2) && self.meta.origin[1].is_some_and(|v| v != 0.)
            || self
                .face_masks
                .values()
                .chain(self.seam_masks.values())
                .any(|v| *v == Some(0))
        {
            return Err(CookError::NonCanonical);
        }
        for link in self.links.values().flatten() {
            link.validate(self.meta.dimension.unwrap_or(3))?
        }
        for obstacle in self.obstacles.values().flatten() {
            obstacle.validate()?
        }
        for progress in self.staged.values().flatten() {
            progress.validate()?
        }
        Ok(())
    }
    /// Encode only nonempty edits, in directory order.
    pub fn encode(&self) -> Result<Vec<u8>> {
        self.validate()?;
        let mut f = Frame::default();
        f.section(1, &(self.base_digest, self.target_digest));
        if self.meta != MetadataDelta::default() {
            f.section(2, &self.meta)
        }
        if !self.variants.is_empty() {
            f.section(3, &self.variants)
        }
        if !self.links.is_empty() {
            f.section(4, &self.links)
        }
        if !self.policies.is_empty() {
            f.section(5, &self.policies)
        }
        if !self.obstacles.is_empty() {
            f.section(6, &self.obstacles)
        }
        if !self.face_masks.is_empty() {
            f.section(7, &self.face_masks)
        }
        if !self.seam_masks.is_empty() {
            f.section(8, &self.seam_masks)
        }
        if !self.dirty_queue.is_empty() {
            f.section(9, &self.dirty_queue)
        }
        if !self.staged.is_empty() {
            f.section(10, &self.staged)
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
            variants: optional(&mut f, 3)?,
            links: optional(&mut f, 4)?,
            policies: optional(&mut f, 5)?,
            obstacles: optional(&mut f, 6)?,
            face_masks: optional(&mut f, 7)?,
            seam_masks: optional(&mut f, 8)?,
            dirty_queue: optional(&mut f, 9)?,
            staged: optional(&mut f, 10)?,
        };
        f.finish()?;
        result.validate()?;
        Ok(result)
    }
}
