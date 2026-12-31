use super::*;

use hodox::{
    filter::{AREA_COUNT, OffMeshKind, OffMeshLinkPolicy},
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
    pub variant_edge_clearance: BTreeMap<TileVariantId, EdgeClearance>,
    /// Published replacement on the selected immutable base.
    pub overlay: Option<PortableReplacement>,
}
record!(PortableTileState, variant: TileVariantId, epoch: TileEpoch,
    owner: Option<PortableTileOwner>, package_epochs: BTreeMap<TileVariantId, TileEpoch>,
    variant_edge_clearance: BTreeMap<TileVariantId, EdgeClearance>,
    overlay: Option<PortableReplacement>);
impl PortableTileState {
    /// Epoch of a mounted variant, including the implicit zero-epoch base.
    pub fn product_epoch(&self, id: TileVariantId) -> Option<TileEpoch> {
        if id == self.variant {
            Some(self.epoch)
        } else {
            self.package_epochs
                .get(&id)
                .copied()
                .or_else(|| (id.0 == 0).then_some(TileEpoch(0)))
        }
    }
}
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
/// One immutable parent per replacement face.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PortableFaceOrigins {
    /// Each child has its own index as parent.
    Identity,
    /// Authored triangle indices in child order.
    Parents(Vec<u32>),
}
impl Wire for PortableFaceOrigins {
    const MIN_BYTES: usize = 1;
    fn write(&self, out: &mut impl EncodeSink) {
        match self {
            Self::Identity => 0u8.write(out),
            Self::Parents(p) => {
                1u8.write(out);
                p.write(out);
            }
        }
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        match u8::read(r)? {
            0 => Ok(Self::Identity),
            1 => Ok(Self::Parents(Wire::read(r)?)),
            _ => Err(CookError::NonCanonical),
        }
    }
}
/// Complete published or privately staged tile result.
#[derive(Clone, Debug, PartialEq)]
pub enum PortableReplacement {
    /// All original seam bindings retain their normalized half-edge identities.
    Inherited {
        /// Validated replacement surface.
        tile: PortableNavTile,
        /// Parent of each replacement face.
        origins: PortableFaceOrigins,
    },
    /// Explicit surviving seam fragments; omitted borders remain closed.
    Surface {
        /// Validated replacement surface.
        tile: PortableNavTile,
        /// Ordered surviving border fragments.
        seams: Vec<PortableReplacementSeam>,
        /// Parent of each replacement face.
        origins: PortableFaceOrigins,
    },
    /// No walkable surface remains.
    FullyBlocked,
}
impl PortableReplacement {
    pub(crate) fn kind(&self) -> u8 {
        match self {
            Self::FullyBlocked => 0,
            Self::Inherited { .. } => 1,
            Self::Surface { .. } => 2,
        }
    }
    pub(crate) fn tile(&self) -> Option<&PortableNavTile> {
        match self {
            Self::FullyBlocked => None,
            Self::Surface { tile, .. } | Self::Inherited { tile, .. } => Some(tile),
        }
    }
    /// Parent mapping for nonempty replacements.
    pub fn origins(&self) -> Option<&PortableFaceOrigins> {
        match self {
            Self::FullyBlocked => None,
            Self::Inherited { origins, .. } | Self::Surface { origins, .. } => Some(origins),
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
    fn write(&self, out: &mut impl EncodeSink) {
        self.kind().write(out);
        match self {
            Self::FullyBlocked => {}
            Self::Inherited { tile, origins } => {
                tile.write(out);
                origins.write(out);
            }
            Self::Surface {
                tile,
                seams,
                origins,
            } => {
                tile.write(out);
                seams.write(out);
                origins.write(out);
            }
        }
    }
    fn read(reader: &mut Reader<'_, '_>) -> Result<Self> {
        match u8::read(reader)? {
            0 => Ok(Self::FullyBlocked),
            1 => Ok(Self::Inherited {
                tile: Wire::read(reader)?,
                origins: Wire::read(reader)?,
            }),
            2 => Ok(Self::Surface {
                tile: Wire::read(reader)?,
                seams: Wire::read(reader)?,
                origins: Wire::read(reader)?,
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
    fn write(&self, out: &mut impl EncodeSink) {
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
/// Original traversal fields, including the authoring frame of each endpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PortableLinkDesc {
    /// Departure anchor.
    pub start: PortableAnchor,
    /// Destination anchor.
    pub end: PortableAnchor,
    /// Allow reverse traversal.
    pub bidirectional: bool,
    /// Positive cost factor.
    pub cost_multiplier: f64,
    /// Traversal area.
    pub area: NavAreaId,
    /// Application tag.
    pub tag: u32,
    /// Host traversal implementation.
    pub traversal: OffMeshKind,
    /// Nonnegative endpoint search radius.
    pub max_snap_distance: f64,
}
record!(PortableLinkDesc, start: PortableAnchor, end: PortableAnchor, bidirectional: bool,
    cost_multiplier: f64, area: NavAreaId, tag: u32, traversal: OffMeshKind, max_snap_distance: f64);

#[cfg(any(feature = "2d", feature = "3d"))]
pub use hodox::link::{LinkBindingState, MAX_ENDPOINT_INCIDENT_FACES};
/// Maximum connected immutable faces at an endpoint.
#[cfg(not(any(feature = "2d", feature = "3d")))]
pub const MAX_ENDPOINT_INCIDENT_FACES: usize = 8;
/// Structural availability before carving and admission policy.
#[cfg(not(any(feature = "2d", feature = "3d")))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkBindingState {
    /// Both endpoints snapped to compatible surfaces.
    Active,
    /// The world-space destination is absent.
    WaitingForDestination,
    /// No compatible crossing is available.
    Suspended,
}
impl Wire for LinkBindingState {
    const MIN_BYTES: usize = 1;
    fn write(&self, out: &mut impl EncodeSink) {
        out.push(match self {
            Self::Active => 0,
            Self::WaitingForDestination => 1,
            Self::Suspended => 2,
        });
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        match u8::read(r)? {
            0 => Ok(Self::Active),
            1 => Ok(Self::WaitingForDestination),
            2 => Ok(Self::Suspended),
            _ => Err(CookError::NonCanonical),
        }
    }
}
/// Authored traversal and current immutable endpoint evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct PortableLinkBinding {
    /// Authored points and traversal metadata.
    pub desc: PortableLinkDesc,
    /// Availability before dynamic masks and policy.
    pub state: LinkBindingState,
    /// Ordered connected faces on each selected base product.
    pub incident_faces: [Vec<SurfaceKey>; 2],
    /// Selected product profile for each snapped endpoint.
    pub profiles: [Option<AgentProfile>; 2],
    /// Snapped positions in their respective island-local frames.
    pub local_points: [[f64; 3]; 2],
    /// Latest absolute snapped positions.
    pub points: [[f64; 3]; 2],
}
impl Wire for PortableLinkBinding {
    const MIN_BYTES: usize = PortableLinkDesc::MIN_BYTES + 1 + 16 + 2 + 96;
    fn write(&self, out: &mut impl EncodeSink) {
        self.desc.write(out);
        self.state.write(out);
        for faces in &self.incident_faces {
            faces.write(out);
        }
        self.profiles.write(out);
        self.local_points.write(out);
        self.points.write(out);
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        Ok(Self {
            desc: Wire::read(r)?,
            state: Wire::read(r)?,
            incident_faces: [
                read_vec(r, MAX_ENDPOINT_INCIDENT_FACES)?,
                read_vec(r, MAX_ENDPOINT_INCIDENT_FACES)?,
            ],
            profiles: Wire::read(r)?,
            local_points: Wire::read(r)?,
            points: Wire::read(r)?,
        })
    }
}
/// One allocated traversal slot.
#[derive(Clone, Debug, PartialEq)]
pub struct PortableLink {
    /// Current admission policy.
    pub policy: OffMeshLinkPolicy,
    /// Absent for an unused slot.
    pub binding: Option<PortableLinkBinding>,
}
record!(PortableLink, policy: OffMeshLinkPolicy, binding: Option<PortableLinkBinding>);

/// Maximum vertices in a portable convex obstacle.
pub const MAX_OBSTACLE_VERTICES: usize = 4096;
/// Physical solid before horizontal expansion.
#[derive(Clone, Debug, PartialEq)]
pub enum PortableObstacleShape {
    /// Axis-aligned bounds.
    Aabb {
        /// Lower XYZ corner.
        min: [f64; 3],
        /// Upper XYZ corner.
        max: [f64; 3],
    },
    /// Oriented box.
    Obb {
        /// Local center.
        center: [f64; 3],
        /// Nonnegative half lengths.
        half_extents: [f64; 3],
        /// Canonical yaw in radians.
        yaw_rad: f64,
    },
    /// Convex prism.
    Convex {
        /// Open CCW ring starting at its lexicographic minimum.
        footprint: Vec<[f64; 2]>,
        /// Ordered vertical limits.
        height_span: [f64; 2],
    },
}
impl Default for PortableObstacleShape {
    fn default() -> Self {
        Self::Aabb {
            min: [0.; 3],
            max: [0.; 3],
        }
    }
}
impl Wire for PortableObstacleShape {
    const MIN_BYTES: usize = 1 + 8 + 16;
    fn write(&self, out: &mut impl EncodeSink) {
        match self {
            Self::Aabb { min, max } => {
                0u8.write(out);
                min.write(out);
                max.write(out);
            }
            Self::Obb {
                center,
                half_extents,
                yaw_rad,
            } => {
                1u8.write(out);
                center.write(out);
                half_extents.write(out);
                yaw_rad.write(out);
            }
            Self::Convex {
                footprint,
                height_span,
            } => {
                2u8.write(out);
                footprint.write(out);
                height_span.write(out);
            }
        }
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        match u8::read(r)? {
            0 => Ok(Self::Aabb {
                min: Wire::read(r)?,
                max: Wire::read(r)?,
            }),
            1 => Ok(Self::Obb {
                center: Wire::read(r)?,
                half_extents: Wire::read(r)?,
                yaw_rad: Wire::read(r)?,
            }),
            2 => Ok(Self::Convex {
                footprint: read_vec(r, MAX_OBSTACLE_VERTICES)?,
                height_span: Wire::read(r)?,
            }),
            _ => Err(CookError::NonCanonical),
        }
    }
}
/// Island-local obstacle including inactive entries.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PortableObstacle {
    /// Owner of the local frame.
    pub island: IslandId,
    /// Physical shape.
    pub shape: PortableObstacleShape,
    /// Nonnegative horizontal expansion beyond the profile radius.
    pub padding: f64,
    /// Whether this input currently blocks navigation.
    pub active: bool,
}
record!(PortableObstacle, island: IslandId, shape: PortableObstacleShape, padding: f64, active: bool);
/// Complete deterministic work item, including any private result.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PortableDirtyWork {
    /// Coupled input revision.
    pub group: CoupledGroupId,
    /// Original waiting tick, retained across superseding edits.
    pub first_enqueued_tick: u64,
    /// Saturating group deferrals since the current work was enqueued.
    pub deferral_count: u64,
    /// Active and superseded footprints retained through publication.
    pub footprints: Vec<PortableObstacle>,
    /// Sorted affected surface sheets.
    pub sheets: Vec<SurfaceSheetId>,
    /// Private replacement awaiting coupled peers.
    pub staged: Option<PortableReplacement>,
}
record!(PortableDirtyWork, group: CoupledGroupId, first_enqueued_tick: u64, deferral_count: u64,
    footprints: Vec<PortableObstacle>, sheets: Vec<SurfaceSheetId>, staged: Option<PortableReplacement>);
record!(SeamBinding, tile_a: TileCoord, edge_a: (u32, u8), tile_b: TileCoord,
    edge_b: (u32, u8), seam: CanonicalSeam);
impl Wire for AgentProfile {
    const MIN_BYTES: usize = 32;
    fn write(&self, out: &mut impl EncodeSink) {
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
    fn write(&self, out: &mut impl EncodeSink) {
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
