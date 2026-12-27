//! HODXCP v1 logical state. Geometry is resolved against the stripped bundle
//! digest. Queue ties use the logical tile key, independent of storage order.
use crate::{AuthoredLink, BinaryBudget, BinaryLimits, CookError, TileVariantId, codec::*};
use alloc::{collections::BTreeMap, vec::Vec};
use hodox::{
    filter::OffMeshLinkPolicy, identity::*, math::is_canonical_finite_f64 as finite,
    wire::WireProtocol,
};

/// A logical island tile, before selecting a product.
pub type TileAddress = (IslandId, TileCoord);
/// Immutable product selection and published content generation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ActiveVariant {
    /// Selected product in the referenced bundle.
    pub variant: TileVariantId,
    /// Published revision.
    pub epoch: TileEpoch,
}
record!(ActiveVariant, variant: TileVariantId, epoch: TileEpoch);
/// A polygonal obstacle in an island's horizontal frame.
#[derive(Clone, Debug, PartialEq)]
pub struct DynamicObstacle {
    /// Owning island.
    pub island: IslandId,
    /// Ordered local perimeter without a repeated closing vertex.
    pub footprint: Vec<[f64; 2]>,
    /// Closed elevation interval.
    pub heights: [f64; 2],
}
record!(DynamicObstacle, island: IslandId, footprint: Vec<[f64; 2]>, heights: [f64; 2]);
impl DynamicObstacle {
    pub(crate) fn validate(&self) -> Result<()> {
        if self.footprint.len() < 3
            || !self.footprint.iter().flatten().copied().all(finite)
            || !self.heights.into_iter().all(finite)
            || self.heights[0] > self.heights[1]
            || self.footprint.first() == self.footprint.last()
            || self.footprint.windows(2).any(|p| p[0] == p[1])
        {
            return Err(CookError::InvalidGeometry);
        }
        Ok(())
    }
}
/// Pending conservative rebuild. Higher waiting age runs first.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DirtyEntry {
    /// Number of ticks waiting, retained across superseding edits.
    pub waiting_age: u64,
    /// Tiles in the same publication must commit together.
    pub coupled_group: u64,
    /// Generation of the inputs being rebuilt.
    pub generation: u64,
}
record!(DirtyEntry, waiting_age: u64, coupled_group: u64, generation: u64);
/// Deterministic resume point for an unpublished replacement.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StagedProgress {
    /// Matching dirty input generation.
    pub generation: u64,
    /// Consumed deterministic work units.
    pub completed: u64,
    /// Total required units, including seam reconciliation.
    pub total: u64,
    /// Identity of staged logical results, independent of memory layout.
    pub result_digest: [u8; 32],
}
record!(
    StagedProgress,
    generation: u64,
    completed: u64,
    total: u64,
    result_digest: [u8; 32],
);
impl StagedProgress {
    pub(crate) fn validate(&self) -> Result<()> {
        if self.completed > self.total {
            return Err(CookError::InvalidReference);
        }
        Ok(())
    }
}
/// World-wide state independent of individual tile and link records.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldMetadata {
    /// Two or three coordinate components.
    pub dimension: u8,
    /// Asset identity without debug symbols.
    pub bundle_digest: [u8; 32],
    /// Local frame origin in XYZ. Planar positions use [x, 0, y].
    pub origin: [f64; 3],
    /// Surface revision.
    pub topology: TopologyRevision,
    /// Transform revision.
    pub pose: PoseRevision,
    /// Admission revision.
    pub admission: AdmissionRevision,
    /// First unallocated link identity.
    pub next_link_id: u64,
    /// First unallocated obstacle identity.
    pub next_obstacle_id: u64,
    /// Whether all regional dependencies are known.
    pub connectivity_complete: bool,
}
impl Default for WorldMetadata {
    fn default() -> Self {
        Self {
            dimension: 2,
            bundle_digest: [0; 32],
            origin: [0.; 3],
            topology: TopologyRevision(0),
            pose: PoseRevision(0),
            admission: AdmissionRevision(0),
            next_link_id: 0,
            next_obstacle_id: 0,
            connectivity_complete: true,
        }
    }
}
record!(
    WorldMetadata,
    dimension: u8,
    bundle_digest: [u8; 32],
    origin: [f64; 3],
    topology: TopologyRevision,
    pose: PoseRevision,
    admission: AdmissionRevision,
    next_link_id: u64,
    next_obstacle_id: u64,
    connectivity_complete: bool,
);

/// Complete portable logical checkpoint. Branch tokens and physical pages never enter the frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PortableCheckpoint {
    /// World-wide metadata and allocation cursors.
    pub meta: WorldMetadata,
    /// Mounted product selections.
    pub variants: BTreeMap<TileAddress, ActiveVariant>,
    /// Dynamic traversal descriptors.
    pub links: BTreeMap<OffMeshLinkId, AuthoredLink>,
    /// Admission overrides, including authored bundle links.
    pub policies: BTreeMap<OffMeshLinkId, OffMeshLinkPolicy>,
    /// Active dynamic obstacle footprints.
    pub obstacles: BTreeMap<u64, DynamicObstacle>,
    /// Nonempty conservative face exclusion bits.
    pub face_masks: BTreeMap<SurfaceKey, u64>,
    /// Nonempty conservative border exclusion bits.
    pub seam_masks: BTreeMap<u64, u64>,
    /// Pending work by logical tile.
    pub dirty_queue: BTreeMap<TileAddress, DirtyEntry>,
    /// Unpublished progress by logical tile.
    pub staged: BTreeMap<TileAddress, StagedProgress>,
}
impl PortableCheckpoint {
    /// Scheduling order after restore, oldest first with stable logical ties.
    pub fn work_order(&self) -> Vec<TileAddress> {
        let mut order: Vec<_> = self.dirty_queue.keys().copied().collect();
        order.sort_unstable_by_key(|k| (core::cmp::Reverse(self.dirty_queue[k].waiting_age), *k));
        order
    }
    /// Validate local references. Asset-owned IDs resolve against the named bundle at mount.
    pub fn validate(&self) -> Result<()> {
        let m = self.meta;
        if !matches!(m.dimension, 2 | 3)
            || !m.origin.into_iter().all(finite)
            || m.dimension == 2 && m.origin[1] != 0.
        {
            return Err(CookError::NonCanonical);
        }
        if self
            .links
            .keys()
            .chain(self.policies.keys())
            .any(|id| id.0 >= m.next_link_id)
            || self.obstacles.keys().any(|&id| id >= m.next_obstacle_id)
            || self
                .face_masks
                .values()
                .chain(self.seam_masks.values())
                .any(|&v| v == 0)
            || self
                .face_masks
                .keys()
                .any(|k| !self.variants.contains_key(&(k.island, k.tile)))
            || self
                .dirty_queue
                .keys()
                .any(|k| !self.variants.contains_key(k))
        {
            return Err(CookError::InvalidReference);
        }
        for link in self.links.values() {
            link.validate(m.dimension)?
        }
        for obstacle in self.obstacles.values() {
            obstacle.validate()?
        }
        for (key, progress) in &self.staged {
            progress.validate()?;
            if self.dirty_queue.get(key).map(|v| v.generation) != Some(progress.generation) {
                return Err(CookError::InvalidReference);
            }
        }
        Ok(())
    }
    fn bytes(&self) -> Vec<u8> {
        let mut f = Frame::default();
        f.section(1, &self.meta);
        f.section(2, &self.variants);
        f.section(3, &self.links);
        f.section(4, &self.policies);
        f.section(5, &self.obstacles);
        f.section(6, &self.face_masks);
        f.section(7, &self.seam_masks);
        f.section(8, &self.dirty_queue);
        f.section(9, &self.staged);
        f.finish(WireProtocol::Checkpoint)
    }
    /// BLAKE3 of the complete canonical HODXCP frame for a validated state.
    pub fn digest(&self) -> [u8; 32] {
        *blake3::hash(&self.bytes()).as_bytes()
    }
    /// Validate and encode HODXCP v1.
    pub fn encode(&self) -> Result<Vec<u8>> {
        self.validate()?;
        Ok(self.bytes())
    }
    /// Decode with safe default limits.
    pub fn decode(bytes: &[u8]) -> Result<Self> {
        Self::decode_with_limits(bytes, BinaryLimits::default())
    }
    /// Decode with a new bounded stream.
    pub fn decode_with_limits(bytes: &[u8], limits: BinaryLimits) -> Result<Self> {
        Self::decode_with_budget(bytes, &mut BinaryBudget::new(limits))
    }
    /// Reuse one counter across all frames and nested collections.
    pub fn decode_with_budget(bytes: &[u8], budget: &mut BinaryBudget) -> Result<Self> {
        let mut f = Sections::new(bytes, budget, WireProtocol::Checkpoint)?;
        let result = Self {
            meta: f.read(1)?,
            variants: f.read(2)?,
            links: f.read(3)?,
            policies: f.read(4)?,
            obstacles: f.read(5)?,
            face_masks: f.read(6)?,
            seam_masks: f.read(7)?,
            dirty_queue: f.read(8)?,
            staged: f.read(9)?,
        };
        f.finish()?;
        result.validate()?;
        Ok(result)
    }
}
