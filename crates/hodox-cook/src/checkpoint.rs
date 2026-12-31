//! HODXCP v2 logical roots, excluding physical pages and branch authority.
use crate::{BinaryBudget, BinaryLimits, CookError, TileGridSpec, codec::*};
use alloc::{
    boxed::Box,
    collections::{BTreeMap, BTreeSet},
    vec::Vec,
};
use hodox::{filter::NavAreaId, identity::*, seam::SeamBinding, wire::WireProtocol};

mod model;
pub(crate) mod validation;
pub use model::*;

/// Island-scoped tile address, without a product selection.
#[cfg(any(feature = "2d", feature = "3d"))]
pub type TileAddress = hodox::TileKey;
/// Island-scoped tile address for the standalone codec.
#[cfg(not(any(feature = "2d", feature = "3d")))]
pub type TileAddress = (IslandId, TileCoord);
/// Source border identity scoped to its owning island.
pub type PortableSeamKey = (IslandId, u64);

/// Immutable products used by one root, independently of its successor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProductBinding {
    /// No mounted surfaces. The grid remains available for future streaming.
    Empty {
        /// Local grid of the empty root.
        grid: TileGridSpec,
    },
    /// Products from a validated HODXBN asset.
    Bundle {
        /// BLAKE3 digest of the stripped bundle.
        digest: [u8; 32],
    },
}
impl Wire for ProductBinding {
    const MIN_BYTES: usize = 1 + TileGridSpec::MIN_BYTES;
    fn write(&self, out: &mut impl EncodeSink) {
        match self {
            Self::Empty { grid } => {
                0u8.write(out);
                grid.write(out);
            }
            Self::Bundle { digest } => {
                1u8.write(out);
                digest.write(out);
            }
        }
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        match u8::read(r)? {
            0 => Ok(Self::Empty {
                grid: Wire::read(r)?,
            }),
            1 => Ok(Self::Bundle {
                digest: Wire::read(r)?,
            }),
            _ => Err(CookError::NonCanonical),
        }
    }
}
/// World-wide state independent of directory layout.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldMetadata {
    /// Coordinate dimension, either two or three.
    pub dimension: u8,
    /// Product source for this root.
    pub binding: ProductBinding,
    /// Absolute origin; planar coordinates use [x, 0, y].
    pub origin: [f64; 3],
    /// Surface revision.
    pub topology: TopologyRevision,
    /// Transform revision.
    pub pose: PoseRevision,
    /// Admission revision.
    pub admission: AdmissionRevision,
    /// First unallocated link identity.
    pub next_link_id: u64,
    /// First unused coupled input revision.
    pub next_group: u64,
    /// Whether all regional dependencies are known.
    pub connectivity_complete: bool,
}
impl Default for WorldMetadata {
    fn default() -> Self {
        Self {
            dimension: 2,
            binding: ProductBinding::Empty {
                grid: TileGridSpec::origin_zero(1.),
            },
            origin: [0.; 3],
            topology: TopologyRevision(0),
            pose: PoseRevision(0),
            admission: AdmissionRevision(0),
            next_link_id: 0,
            next_group: 0,
            connectivity_complete: true,
        }
    }
}
record!(WorldMetadata, dimension: u8, binding: ProductBinding, origin: [f64; 3],
    topology: TopologyRevision, pose: PoseRevision, admission: AdmissionRevision,
    next_link_id: u64, next_group: u64, connectivity_complete: bool);

/// Complete portable state. The outer root remains the cancellation root.
#[derive(Clone, Debug, PartialEq)]
#[doc(alias = "HODXCP")]
pub struct PortableCheckpoint {
    /// Revisions, origin and allocation cursors.
    pub meta: WorldMetadata,
    /// Live occupants, including the static island zero.
    pub islands: BTreeMap<IslandId, PortableIsland>,
    /// Last occupant of every retired slot.
    pub retired_islands: BTreeMap<IslandId, IslandIncarnation>,
    /// Mounted immutable package selections and published replacements.
    pub tiles: BTreeMap<TileAddress, PortableTileState>,
    /// Currently registered source bindings, not all available bundle seams.
    pub seams: BTreeMap<PortableSeamKey, SeamBinding>,
    /// All allocated traversal slots, active or dormant.
    pub links: BTreeMap<OffMeshLinkId, PortableLink>,
    /// Active and inactive dynamic inputs.
    pub obstacles: BTreeMap<ObstacleId, PortableObstacle>,
    /// Nonempty sorted face exclusions on visible products.
    pub face_masks: BTreeMap<TileAddress, Vec<u32>>,
    /// Masked fragments in island, border and part order.
    pub seam_masks: BTreeSet<(PortableSeamKey, u32)>,
    /// Pending work, including private staged replacements.
    pub dirty_queue: BTreeMap<TileAddress, PortableDirtyWork>,
    /// Validated successor; a candidate cannot itself contain a candidate.
    pub provisional: Option<Box<Self>>,
    /// Sparse labels by immutable product and strictly increasing authored face index.
    pub area_overrides: BTreeMap<TileProductKey, Vec<(u32, NavAreaId)>>,
}
impl Default for PortableCheckpoint {
    fn default() -> Self {
        Self {
            meta: WorldMetadata::default(),
            islands: BTreeMap::from([(IslandId(0), PortableIsland::default())]),
            retired_islands: BTreeMap::new(),
            tiles: BTreeMap::new(),
            seams: BTreeMap::new(),
            links: BTreeMap::new(),
            obstacles: BTreeMap::new(),
            face_masks: BTreeMap::new(),
            seam_masks: BTreeSet::new(),
            dirty_queue: BTreeMap::new(),
            provisional: None,
            area_overrides: BTreeMap::new(),
        }
    }
}
impl PortableCheckpoint {
    /// Unstaged work ordered by deferrals, original waiting tick and tile key.
    pub fn work_order(&self) -> Vec<TileAddress> {
        let mut order: Vec<_> = self
            .dirty_queue
            .iter()
            .filter_map(|(key, work)| work.staged.is_none().then_some(*key))
            .collect();
        order.sort_unstable_by_key(|key| {
            let work = &self.dirty_queue[key];
            (work.deferral_count, work.first_enqueued_tick, *key)
        });
        order
    }
    fn sections(&self, frame: &mut Frame<'_>) {
        frame.section(1, &self.meta);
        frame.section(2, &self.islands);
        frame.section(3, &self.retired_islands);
        frame.section(4, &self.tiles);
        frame.section(5, &self.seams);
        frame.section(6, &self.links);
        frame.section(7, &self.obstacles);
        frame.section(8, &self.face_masks);
        frame.section(9, &self.seam_masks);
        frame.section(10, &self.dirty_queue);
        frame.section(11, &self.provisional);
        frame.section(12, &self.area_overrides);
    }
    /// BLAKE3 of the canonical HODXCP frame for a validated state, without heap allocation.
    pub fn digest(&self) -> [u8; 32] {
        Frame::digest(WireProtocol::Checkpoint, |frame| self.sections(frame))
    }
    /// Validate and encode a single canonical frame.
    pub fn encode(&self) -> Result<Vec<u8>> {
        self.validate()?;
        Frame::encode(WireProtocol::Checkpoint, |frame| self.sections(frame))
    }
    /// Decode with safe default limits.
    pub fn decode(bytes: &[u8]) -> Result<Self> {
        Self::decode_with_limits(bytes, BinaryLimits::default())
    }
    /// Decode one frame with a fresh cumulative budget.
    pub fn decode_with_limits(bytes: &[u8], limits: BinaryLimits) -> Result<Self> {
        Self::decode_with_budget(bytes, &mut BinaryBudget::new(limits))
    }
    /// Charge frame bytes, nested roots and all collection storage to one counter.
    pub fn decode_with_budget(bytes: &[u8], budget: &mut BinaryBudget) -> Result<Self> {
        let mut frame = Sections::new(bytes, budget, WireProtocol::Checkpoint)?;
        let result = Self {
            meta: frame.read(1)?,
            islands: frame.read(2)?,
            retired_islands: frame.read(3)?,
            tiles: frame.read(4)?,
            seams: frame.read(5)?,
            links: frame.read(6)?,
            obstacles: frame.read(7)?,
            face_masks: frame.read(8)?,
            seam_masks: frame.read(9)?,
            dirty_queue: frame.read(10)?,
            provisional: frame.read(11)?,
            area_overrides: frame.read(12)?,
        };
        frame.finish()?;
        result.validate_budgeted(Some(budget))?;
        Ok(result)
    }
}
impl Wire for PortableCheckpoint {
    const MIN_BYTES: usize = WorldMetadata::MIN_BYTES + 10 * 8 + 1;
    fn write(&self, out: &mut impl EncodeSink) {
        self.meta.write(out);
        self.islands.write(out);
        self.retired_islands.write(out);
        self.tiles.write(out);
        self.seams.write(out);
        self.links.write(out);
        self.obstacles.write(out);
        self.face_masks.write(out);
        self.seam_masks.write(out);
        self.dirty_queue.write(out);
        self.provisional.is_some().write(out);
        self.area_overrides.write(out);
    }
    fn read(reader: &mut Reader<'_, '_>) -> Result<Self> {
        let result = Self {
            meta: Wire::read(reader)?,
            islands: Wire::read(reader)?,
            retired_islands: Wire::read(reader)?,
            tiles: Wire::read(reader)?,
            seams: Wire::read(reader)?,
            links: Wire::read(reader)?,
            obstacles: Wire::read(reader)?,
            face_masks: Wire::read(reader)?,
            seam_masks: Wire::read(reader)?,
            dirty_queue: Wire::read(reader)?,
            provisional: {
                if bool::read(reader)? {
                    return Err(CookError::NonCanonical);
                }
                None
            },
            area_overrides: Wire::read(reader)?,
        };
        Ok(result)
    }
}
