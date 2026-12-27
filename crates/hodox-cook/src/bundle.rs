//! HODXBN v1. IDs are logical keys. Section 6 contains only removable symbols.
use crate::{BinaryBudget, BinaryLimits, CookError, TileGridSpec, codec::*};
use alloc::{collections::BTreeMap, string::String, vec::Vec};
use hodox::{
    filter::*, identity::*, math::is_canonical_finite_f64 as finite, seam::*, wire::WireProtocol,
};

/// Stable selection within an island tile.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct TileVariantId(pub u64);
/// Product location in the tile directory.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct TileKey {
    /// Source island.
    pub island: IslandId,
    /// Local grid cell.
    pub coord: TileCoord,
    /// Precompiled selection.
    pub variant: TileVariantId,
}
record!(TileKey, island: IslandId, coord: TileCoord, variant: TileVariantId);
/// Profile and clearance are selected together.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfileProduct {
    /// Dimensions and walkability constraints.
    pub profile: AgentProfile,
    /// Radius convention of this layer.
    pub wall_clearance: WallClearanceConvention,
}
impl ProfileProduct {
    fn key(self) -> ([u64; 4], bool) {
        let p = self.profile;
        (
            [p.radius(), p.height(), p.max_climb(), p.max_slope_rad()].map(f64::to_bits),
            self.wall_clearance == WallClearanceConvention::ErodedAgentCenter,
        )
    }
}
impl Wire for ProfileProduct {
    const MIN_BYTES: usize = 33;
    fn write(&self, out: &mut Vec<u8>) {
        self.key().write(out)
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        let [a, b, c, d] = <[f64; 4]>::read(r)?;
        Ok(Self {
            profile: AgentProfile::new(a, b, c, d).ok_or(CookError::InvalidGeometry)?,
            wall_clearance: if bool::read(r)? {
                WallClearanceConvention::ErodedAgentCenter
            } else {
                WallClearanceConvention::SolidBoundary
            },
        })
    }
}
/// Binary64 tile geometry in a common local frame.
#[derive(Clone, Debug, PartialEq)]
pub struct CookedTile<const D: usize> {
    /// Zero-based index into the sorted profile table.
    pub profile_index: u32,
    /// Indexed local coordinates.
    pub vertices: Vec<[f64; D]>,
    /// Packed source index pairs. Equal indices identify an original vertex,
    /// distinct indices an edge cut, and u64::MAX a face-interior grid corner.
    pub vertex_sources: Vec<u64>,
    /// Counterclockwise in projection.
    pub triangles: Vec<[u32; 3]>,
    /// Inherited traversal area per child.
    pub areas: Vec<NavAreaId>,
    /// Positive traversal costs.
    pub area_costs: [f64; AREA_COUNT],
    /// Low 32 bits are the parent ID, high 32 bits the fan ordinal in this tile.
    pub logical_faces: Vec<LogicalFaceId>,
    /// Global source component per child.
    pub sheets: Vec<SurfaceSheetId>,
}
/// Planar product.
pub type CookedTile2d = CookedTile<2>;
/// Spatial product.
pub type CookedTile3d = CookedTile<3>;
impl<const D: usize> Wire for CookedTile<D> {
    const MIN_BYTES: usize = 4 + 6 * 8 + 8 * AREA_COUNT;
    fn write(&self, out: &mut Vec<u8>) {
        self.profile_index.write(out);
        self.vertices.write(out);
        self.vertex_sources.write(out);
        self.triangles.write(out);
        self.areas.write(out);
        self.area_costs.write(out);
        self.logical_faces.write(out);
        self.sheets.write(out)
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        Ok(Self {
            profile_index: Wire::read(r)?,
            vertices: Wire::read(r)?,
            vertex_sources: Wire::read(r)?,
            triangles: Wire::read(r)?,
            areas: Wire::read(r)?,
            area_costs: Wire::read(r)?,
            logical_faces: Wire::read(r)?,
            sheets: Wire::read(r)?,
        })
    }
}
#[cfg(any(feature = "2d", feature = "3d"))]
macro_rules! convert_tile {
    ($d:literal,$point:ty,$nav:ty) => {
        impl CookedTile<$d> {
            /// Construct an immutable runtime tile with global sheet and face names.
            pub fn to_nav_tile(&self, profiles: &[ProfileProduct]) -> Result<$nav> {
                let p = profiles
                    .get(self.profile_index as usize)
                    .ok_or(CookError::InvalidReference)?;
                let vertices = self
                    .vertices
                    .iter()
                    .copied()
                    .map(<$point>::from_array)
                    .collect::<Vec<_>>();
                <$nav>::new_with_costs(
                    vertices,
                    self.triangles.clone(),
                    self.areas.clone(),
                    self.area_costs,
                    p.profile,
                    p.wall_clearance,
                )
                .and_then(|t| {
                    t.with_surface_ids(Some(self.sheets.clone()), Some(self.logical_faces.clone()))
                })
                .map_err(|_| CookError::InvalidGeometry)
            }
        }
    };
}
#[cfg(feature = "2d")]
convert_tile!(2, verim::DVec2, hodox::NavTile2d);
#[cfg(feature = "3d")]
convert_tile!(3, verim::DVec3, hodox::NavTile3d);

/// Single owner record in A's directed parameterization.
#[derive(Clone, Debug, PartialEq)]
pub struct CookedSeam {
    /// Smaller tile key.
    pub tile_a: TileKey,
    /// Owner face and side.
    pub edge_a: (u32, u8),
    /// Opposite tile key.
    pub tile_b: TileKey,
    /// Opposite face and side.
    pub edge_b: (u32, u8),
    /// Shared interval, source witness and piecewise elevation functions.
    pub seam: CanonicalSeam,
}
impl CookedSeam {
    /// Bind after choosing both products in the same island.
    pub fn to_binding(&self) -> SeamBinding {
        SeamBinding {
            tile_a: self.tile_a.coord,
            tile_b: self.tile_b.coord,
            edge_a: self.edge_a,
            edge_b: self.edge_b,
            seam: self.seam.clone(),
        }
    }
}
impl Wire for SeamProvenance {
    const MIN_BYTES: usize = 9;
    fn write(&self, out: &mut Vec<u8>) {
        let pair = match self {
            Self::None => (0u8, 0),
            Self::SharedSourceEdge(id) => (1, *id),
            Self::ContinuousSourceFace(id) => (2, *id),
            Self::ExplicitBorderContract(id) => (3, *id),
        };
        pair.write(out)
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        match <(u8, u64)>::read(r)? {
            (1, id) => Ok(Self::SharedSourceEdge(id)),
            (2, id) => Ok(Self::ContinuousSourceFace(id)),
            (3, id) => Ok(Self::ExplicitBorderContract(id)),
            _ => Err(CookError::InvalidSeam),
        }
    }
}
impl Wire for SeamHeightProfile {
    const MIN_BYTES: usize = 8 + 32;
    fn write(&self, out: &mut Vec<u8>) {
        (self.knots().len() as u64).write(out);
        for knot in self.knots() {
            knot.write(out)
        }
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        Self::new(Vec::read(r)?).ok_or(CookError::InvalidSeam)
    }
}
record!(
    CanonicalSeam,
    border: u64,
    interval: [f64; 2],
    sheet: SurfaceSheetId,
    provenance: SeamProvenance,
    outgoing: SeamHeightProfile,
    incoming: SeamHeightProfile,
);
record!(
    CookedSeam,
    tile_a: TileKey,
    edge_a: (u32, u8),
    tile_b: TileKey,
    edge_b: (u32, u8),
    seam: CanonicalSeam,
);

/// Portable off-mesh descriptor. Planar points use [x, 0, y].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AuthoredLink {
    /// Departure point.
    pub start: [f64; 3],
    /// Arrival point.
    pub end: [f64; 3],
    /// Allow reverse travel.
    pub bidirectional: bool,
    /// Positive traversal cost factor.
    pub cost_multiplier: f64,
    /// Filter area.
    pub area: NavAreaId,
    /// Stable application tag.
    pub tag: u32,
    /// Host off-mesh traversal kind.
    pub traversal: NavTraversalKind,
    /// Nonnegative snap radius.
    pub max_snap_distance: f64,
}
impl AuthoredLink {
    pub(crate) fn validate(&self, dim: u8) -> Result<()> {
        if !self.start.into_iter().chain(self.end).all(finite)
            || dim == 2 && (self.start[1] != 0. || self.end[1] != 0.)
            || !finite(self.cost_multiplier)
            || self.cost_multiplier <= 0.
            || !finite(self.max_snap_distance)
            || self.max_snap_distance < 0.
            || !matches!(self.traversal, NavTraversalKind::OffMesh(_))
        {
            return Err(CookError::InvalidGeometry);
        }
        Ok(())
    }
}
impl Wire for NavTraversalKind {
    const MIN_BYTES: usize = 4;
    fn write(&self, out: &mut Vec<u8>) {
        if let Self::OffMesh(kind) = self {
            kind.write(out)
        }
    }
    fn read(r: &mut Reader<'_, '_>) -> Result<Self> {
        Ok(Self::OffMesh(u32::read(r)?))
    }
}
record!(
    AuthoredLink,
    start: [f64; 3],
    end: [f64; 3],
    bidirectional: bool,
    cost_multiplier: f64,
    area: NavAreaId,
    tag: u32,
    traversal: NavTraversalKind,
    max_snap_distance: f64,
);
record!(TileGridSpec, origin: [f64; 2], tile_size: f64);

/// Canonical asset directory for one dimension.
#[derive(Clone, Debug, PartialEq)]
pub struct CookedBundle<const D: usize> {
    /// Shared local grid.
    pub grid: TileGridSpec,
    /// Strictly sorted by dimensions, then clearance.
    pub profiles: Vec<ProfileProduct>,
    /// All products in logical order.
    pub tiles: BTreeMap<TileKey, CookedTile<D>>,
    /// One record per border ID.
    pub seams: BTreeMap<u64, CookedSeam>,
    /// Authored traversals.
    pub links: BTreeMap<OffMeshLinkId, AuthoredLink>,
    /// Optional human-readable tags excluded from the simulation digest.
    pub debug_symbols: Option<BTreeMap<u64, String>>,
}
/// HODXBN planar asset.
pub type CookedBundle2d = CookedBundle<2>;
/// HODXBN spatial asset.
pub type CookedBundle3d = CookedBundle<3>;

mod validation;
use validation::HalfEdge;

impl<const D: usize> CookedBundle<D> {
    fn bytes(&self, debug: bool) -> Vec<u8> {
        let mut f = Frame::default();
        let symbols = self.debug_symbols.as_ref().filter(|_| debug);
        f.section(1, &(D as u8, (self.grid, u32::from(symbols.is_some()))));
        f.section(2, &self.profiles);
        f.section(3, &self.tiles);
        f.section(4, &self.seams);
        f.section(5, &self.links);
        if let Some(names) = symbols {
            f.section(6, names)
        }
        f.finish(WireProtocol::Bundle)
    }
    /// Validate and encode a complete HODXBN frame.
    pub fn encode(&self) -> Result<Vec<u8>> {
        self.validate()?;
        Ok(self.bytes(true))
    }
    /// BLAKE3 of the canonical stripped frame.
    pub fn digest(&self) -> Result<[u8; 32]> {
        self.validate()?;
        Ok(*blake3::hash(&self.bytes(false)).as_bytes())
    }
    /// Read a single frame with default limits.
    pub fn decode(bytes: &[u8]) -> Result<Self> {
        Self::decode_with_limits(bytes, BinaryLimits::default())
    }
    /// Read a single frame with caller-selected limits.
    pub fn decode_with_limits(bytes: &[u8], limits: BinaryLimits) -> Result<Self> {
        Self::decode_with_budget(bytes, &mut BinaryBudget::new(limits))
    }
    /// Charge the frame and all nested collections against the stream budget.
    pub fn decode_with_budget(bytes: &[u8], budget: &mut BinaryBudget) -> Result<Self> {
        let mut f = Sections::new(bytes, budget, WireProtocol::Bundle)?;
        let (dim, (grid, flags)): (u8, (TileGridSpec, u32)) = f.read(1)?;
        if usize::from(dim) != D || !matches!(dim, 2 | 3) || flags > 1 {
            return Err(CookError::NonCanonical);
        }
        let result = Self {
            grid,
            profiles: f.read(2)?,
            tiles: f.read(3)?,
            seams: f.read(4)?,
            links: f.read(5)?,
            debug_symbols: if flags == 1 { Some(f.read(6)?) } else { None },
        };
        f.finish()?;
        // Charge validation scratch before allocating the edge index and
        // the two outstanding half-edge references per seam.
        let endpoints = result
            .seams
            .len()
            .checked_mul(2)
            .ok_or(hodox::wire::WireError::Overflow)?;
        let mut scratch = tree_bytes::<HalfEdge>(endpoints)?;
        for tile in result.tiles.values() {
            scratch = tile
                .triangles
                .len()
                .checked_mul(3 * size_of::<u32>())
                .and_then(|v| scratch.checked_add(v))
                .ok_or(hodox::wire::WireError::Overflow)?;
        }
        budget.charge(scratch as u64)?;
        result.validate()?;
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::RawMesh2d;
    use alloc::vec;

    fn bundle(shared: bool) -> CookedBundle2d {
        let (vertices, triangles) = if shared {
            (
                vec![[1., 0.], [1., 1.], [0., 0.], [2., 0.]],
                vec![[0, 1, 2], [0, 3, 1]],
            )
        } else {
            (vec![[0., 0.], [2., 0.], [0., 1.]], vec![[0, 1, 2]])
        };
        RawMesh2d {
            vertices,
            areas: vec![NavAreaId::new(0).unwrap(); triangles.len()],
            triangles,
            area_costs: [1.; AREA_COUNT],
            profile: AgentProfile::new(0.1, 1.8, 0.4, 1.).unwrap(),
            wall_clearance: WallClearanceConvention::SolidBoundary,
        }
        .compile(TileGridSpec {
            origin: [0.; 2],
            tile_size: 1.,
        })
        .unwrap()
    }

    fn invalid(b: &CookedBundle2d) {
        assert_eq!(b.validate(), Err(CookError::InvalidSeam));
        assert_eq!(b.encode(), Err(CookError::InvalidSeam));
        // Bypass encode's validation to exercise the actual wire reader.
        assert_eq!(
            CookedBundle2d::decode(&b.bytes(false)),
            Err(CookError::InvalidSeam)
        );
    }

    #[test]
    fn missing_continuous_face_cut_is_invalid() {
        let mut b = bundle(false);
        assert_eq!(b.seams.len(), 1);
        b.seams.clear();
        invalid(&b);
    }

    #[test]
    fn source_witnesses_match_each_directed_endpoint() {
        for shared in [true, false] {
            let mut b = bundle(shared);
            let s = &b.seams[&0];
            let tile = b.tiles.get_mut(&s.tile_b).unwrap();
            let edge = s.edge_b.1 as usize;
            let t = tile.triangles[s.edge_b.0 as usize];
            tile.vertex_sources
                .swap(t[edge] as usize, t[(edge + 1) % 3] as usize);
            invalid(&b);
            b.seams.get_mut(&0).unwrap().seam.provenance =
                SeamProvenance::ExplicitBorderContract(7);
            assert_eq!(CookedBundle2d::decode(&b.encode().unwrap()).unwrap(), b);
        }
    }
}
