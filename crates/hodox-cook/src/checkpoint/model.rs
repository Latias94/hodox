use super::*;
use crate::AuthoredLink;
use hodox::{
    filter::{AREA_COUNT, NavAreaId, OffMeshLinkPolicy},
    seam::CanonicalSeam,
};

/// Streaming product ownership, available without a runtime facade.
#[cfg(not(any(feature = "2d", feature = "3d")))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PortableTileOwner {
    /// Streaming region.
    pub region: u64,
    /// Region instance.
    pub instance: u64,
    /// Installation generation.
    pub generation: u64,
}
/// Streaming product ownership, shared with the runtime when enabled.
#[cfg(any(feature = "2d", feature = "3d"))]
pub use hodox::TileOwner as PortableTileOwner;
record!(PortableTileOwner, region: u64, instance: u64, generation: u64);
/// One live occupant and its exact absolute transform.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PortableIsland {
    /// Occupant identity.
    pub incarnation: IslandIncarnation,
    /// Absolute XYZ translation.
    pub translation: [f64; 3],
    /// Canonical yaw in [-pi, pi).
    pub yaw_rad: f64,
    /// Per-occupant motion revision.
    pub pose_revision: PoseRevision,
}
record!(PortableIsland, incarnation: IslandIncarnation, translation: [f64; 3],
    yaw_rad: f64, pose_revision: PoseRevision);
/// Explicit boundary labels, including entries equal to the product default.
pub type EdgeClearance = BTreeMap<(u32, u8), WallClearanceConvention>;
/// Immutable product selection and its published overlay.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PortableTileState {
    /// Selected product, zero for the base.
    pub variant: TileVariantId,
    /// Selected immutable product's content epoch.
    pub epoch: TileEpoch,
    /// Ownership checked during streaming retirement.
    pub owner: Option<PortableTileOwner>,
    /// Content epochs of alternatives other than the selection, plus base zero if nonzero.
    pub package_epochs: BTreeMap<TileVariantId, TileEpoch>,
    /// Nonempty override maps for mounted products, including the base (zero).
    pub variant_overrides: BTreeMap<TileVariantId, EdgeClearance>,
    /// Published replacement on the selected immutable base.
    pub overlay: Option<PortableReplacement>,
}
record!(PortableTileState, variant: TileVariantId, epoch: TileEpoch,
    owner: Option<PortableTileOwner>, package_epochs: BTreeMap<TileVariantId, TileEpoch>,
    variant_overrides: BTreeMap<TileVariantId, EdgeClearance>,
    overlay: Option<PortableReplacement>);
/// Canonical replacement geometry; no BVH, page tree or physical handle is stored.
#[derive(Clone, Debug, PartialEq)]
pub struct PortableNavTile {
    /// Canonical XYZ coordinates, with zero elevation for planar data.
    pub vertices: Vec<[f64; 3]>,
    /// Counterclockwise projected triangle indices.
    pub triangles: Vec<[u32; 3]>,
    /// Traversal areas in triangle order.
    pub areas: Vec<NavAreaId>,
    /// Positive finite traversal costs.
    pub area_costs: [f64; AREA_COUNT],
    /// Stable faces in triangle order.
    pub logical_faces: Vec<LogicalFaceId>,
    /// Stable surface sheets in triangle order.
    pub sheets: Vec<SurfaceSheetId>,
    /// Agent dimensions and walkability constraints.
    pub profile: hodox::identity::AgentProfile,
    /// Default clearance convention for the surface.
    pub wall_clearance: WallClearanceConvention,
    /// Per-boundary-half-edge clearance overrides, including explicit defaults.
    pub edge_clearance: EdgeClearance,
    /// Producer content generation.
    pub epoch: TileEpoch,
}
record!(PortableNavTile, vertices: Vec<[f64; 3]>, triangles: Vec<[u32; 3]>,
    areas: Vec<NavAreaId>, area_costs: [f64; AREA_COUNT], logical_faces: Vec<LogicalFaceId>,
    sheets: Vec<SurfaceSheetId>, profile: AgentProfile, wall_clearance: WallClearanceConvention,
    edge_clearance: EdgeClearance, epoch: TileEpoch);
/// One surviving source border fragment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PortableReplacementSeam {
    /// Original border identity.
    pub border: u64,
    /// Increasing positive-width interval in the source A parameterization.
    pub interval: [f64; 2],
    /// Replacement face and side.
    pub edge: (u32, u8),
}
record!(PortableReplacementSeam, border: u64, interval: [f64; 2], edge: (u32, u8));
/// Complete published or privately staged tile result.
#[derive(Clone, Debug, PartialEq)]
pub enum PortableReplacement {
    /// All original seam bindings retain their normalized half-edge identities.
    Inherited(PortableNavTile),
    /// Explicit surviving seam fragments; omitted borders remain closed.
    Surface {
        /// Validated replacement surface.
        tile: PortableNavTile,
        /// Ordered surviving border fragments.
        seams: Vec<PortableReplacementSeam>,
    },
    /// No walkable surface remains.
    FullyBlocked,
}
impl PortableReplacement {
    pub(crate) fn kind(&self) -> u8 {
        match self {
            Self::FullyBlocked => 0,
            Self::Inherited(_) => 1,
            Self::Surface { .. } => 2,
        }
    }
    pub(crate) fn tile(&self) -> Option<&PortableNavTile> {
        match self {
            Self::FullyBlocked => None,
            Self::Surface { tile, .. } | Self::Inherited(tile) => Some(tile),
        }
    }
    pub(crate) fn seams(&self) -> &[PortableReplacementSeam] {
        match self {
            Self::Surface { seams, .. } => seams,
            _ => &[],
        }
    }
}
impl Wire for PortableReplacement {
    const MIN_BYTES: usize = 1;
    fn write(&self, out: &mut Vec<u8>) {
        self.kind().write(out);
        match self {
            Self::FullyBlocked => {}
            Self::Inherited(tile) => tile.write(out),
            Self::Surface { tile, seams } => {
                tile.write(out);
                seams.write(out);
            }
        }
    }
    fn read(reader: &mut Reader<'_, '_>) -> Result<Self> {
        match u8::read(reader)? {
            0 => Ok(Self::FullyBlocked),
            1 => Ok(Self::Inherited(Wire::read(reader)?)),
            2 => Ok(Self::Surface {
                tile: Wire::read(reader)?,
                seams: Wire::read(reader)?,
            }),
            _ => Err(CookError::NonCanonical),
        }
    }
}
/// Exact authoring frame of a traversal endpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PortableAnchor {
    /// Absolute world point.
    World([f64; 3]),
    /// Point pinned to an island-local frame.
    IslandLocal {
        /// Owning source island.
        island: IslandId,
        /// Local XYZ coordinates.
        point: [f64; 3],
    },
}
impl Default for PortableAnchor {
    fn default() -> Self {
        Self::World([0.; 3])
    }
}
impl PortableAnchor {
    pub(crate) fn point(self) -> [f64; 3] {
        match self {
            Self::World(point) | Self::IslandLocal { point, .. } => point,
        }
    }
}
impl Wire for PortableAnchor {
    const MIN_BYTES: usize = 25;
    fn write(&self, out: &mut Vec<u8>) {
        match self {
            Self::World(point) => {
                0u8.write(out);
                point.write(out);
            }
            Self::IslandLocal { island, point } => {
                1u8.write(out);
                island.write(out);
                point.write(out);
            }
        }
    }
    fn read(reader: &mut Reader<'_, '_>) -> Result<Self> {
        match u8::read(reader)? {
            0 => Ok(Self::World(Wire::read(reader)?)),
            1 => Ok(Self::IslandLocal {
                island: Wire::read(reader)?,
                point: Wire::read(reader)?,
            }),
            _ => Err(CookError::NonCanonical),
        }
    }
}
/// Authored descriptor plus the latest snapped endpoints, retained while dormant.
#[derive(Clone, Debug, PartialEq)]
pub struct PortableLinkBinding {
    /// Authored points and traversal metadata.
    pub desc: AuthoredLink,
    /// Exact endpoint authoring frames.
    pub anchors: [PortableAnchor; 2],
    /// Snapped logical surfaces, possibly retired for dormant world anchors.
    pub faces: [SurfaceKey; 2],
    /// Snapped positions in their respective island-local frames.
    pub local_points: [[f64; 3]; 2],
    /// Latest absolute snapped positions.
    pub points: [[f64; 3]; 2],
}
record!(PortableLinkBinding, desc: AuthoredLink, anchors: [PortableAnchor; 2],
    faces: [SurfaceKey; 2], local_points: [[f64; 3]; 2], points: [[f64; 3]; 2]);
/// One allocated traversal slot.
#[derive(Clone, Debug, PartialEq)]
pub struct PortableLink {
    /// Current admission policy.
    pub policy: OffMeshLinkPolicy,
    /// Binding currently cannot resolve.
    pub dormant: bool,
    /// Latest authored and snapped data, absent for an unused slot.
    pub binding: Option<PortableLinkBinding>,
}
record!(PortableLink, policy: OffMeshLinkPolicy, dormant: bool, binding: Option<PortableLinkBinding>);
/// Inclusive local AABB, preserving inactive entries and horizontal padding.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PortableObstacle {
    /// Lower XYZ corner.
    pub min: [f64; 3],
    /// Upper XYZ corner.
    pub max: [f64; 3],
    /// Nonnegative horizontal expansion beyond the profile radius.
    pub padding: f64,
    /// Whether this input currently blocks navigation.
    pub active: bool,
}
record!(PortableObstacle, min: [f64; 3], max: [f64; 3], padding: f64, active: bool);
/// Complete deterministic work item, including any private result.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PortableDirtyWork {
    /// Coupled input revision.
    pub group: CoupledGroupId,
    /// Original waiting tick, retained across superseding edits.
    pub first_enqueued_tick: u64,
    /// Active and superseded footprints retained through publication.
    pub footprints: Vec<PortableObstacle>,
    /// Sorted affected surface sheets.
    pub sheets: Vec<SurfaceSheetId>,
    /// Private replacement awaiting coupled peers.
    pub staged: Option<PortableReplacement>,
}
record!(PortableDirtyWork, group: CoupledGroupId, first_enqueued_tick: u64,
    footprints: Vec<PortableObstacle>, sheets: Vec<SurfaceSheetId>, staged: Option<PortableReplacement>);
record!(SeamBinding, tile_a: TileCoord, edge_a: (u32, u8), tile_b: TileCoord,
    edge_b: (u32, u8), seam: CanonicalSeam);
impl Wire for AgentProfile {
    const MIN_BYTES: usize = 32;
    fn write(&self, out: &mut Vec<u8>) {
        [
            self.radius(),
            self.height(),
            self.max_climb(),
            self.max_slope_rad(),
        ]
        .write(out);
    }
    fn read(reader: &mut Reader<'_, '_>) -> Result<Self> {
        let [radius, height, climb, slope] = Wire::read(reader)?;
        Self::new(radius, height, climb, slope).ok_or(CookError::InvalidGeometry)
    }
}
impl Wire for WallClearanceConvention {
    const MIN_BYTES: usize = 1;
    fn write(&self, out: &mut Vec<u8>) {
        (*self == Self::ErodedAgentCenter).write(out);
    }
    fn read(reader: &mut Reader<'_, '_>) -> Result<Self> {
        Ok(if bool::read(reader)? {
            Self::ErodedAgentCenter
        } else {
            Self::SolidBoundary
        })
    }
}
