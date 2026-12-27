//! HODXBN v1. IDs are logical keys. Section 6 contains only removable symbols.
use crate::{
    BinaryBudget, BinaryLimits, CookError, TileGridSpec,
    codec::*,
    slicer::{check_face, common_edge, edge_id, xyz},
};
use alloc::{
    collections::{BTreeMap, BTreeSet},
    string::String,
    vec::Vec,
};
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

type HalfEdge = (TileKey, (u32, u8));
impl<const D: usize> CookedTile<D> {
    fn validate(
        &self,
        profile: AgentProfile,
        bounds: [[f64; 2]; 2],
        key: TileKey,
        unverified: &mut BTreeSet<HalfEdge>,
    ) -> Result<()> {
        let n = self.triangles.len();
        if n == 0
            || n > u32::MAX as usize / 3
            || self.vertices.len() > u32::MAX as usize
            || self.vertices.len() != self.vertex_sources.len()
            || [
                self.sheets.len(),
                self.logical_faces.len(),
                self.areas.len(),
            ] != [n; 3]
            || !self.area_costs.iter().all(|&x| finite(x) && x > 0.)
        {
            return Err(CookError::InvalidGeometry);
        }
        for (&point, &source) in self.vertices.iter().zip(&self.vertex_sources) {
            let p = xyz(point);
            if !p.into_iter().all(finite)
                || (0..2).any(|i| p[i * 2] < bounds[i][0] || p[i * 2] > bounds[i][1])
                || source >> 32 > u64::from(source as u32)
            {
                return Err(CookError::InvalidGeometry);
            }
        }
        for (f, t) in self.triangles.iter().enumerate() {
            if t.iter().any(|&v| v as usize >= self.vertices.len()) {
                return Err(CookError::InvalidReference);
            }
            if check_face(t.map(|v| xyz(self.vertices[v as usize])), profile, f as u32)? < 0. {
                return Err(CookError::NonCanonical);
            }
        }
        // Reuse one bounded index array for both uniqueness checks. Only
        // endpoints requested by the seam directory need cross-tile storage.
        let mut order = Vec::new();
        let count = n.checked_mul(3).ok_or(hodox::wire::WireError::Overflow)?;
        order
            .try_reserve_exact(count)
            .map_err(|_| hodox::wire::WireError::Overflow)?;
        order.extend(0..n as u32);
        let logical = |&i: &u32| (self.sheets[i as usize], self.logical_faces[i as usize]);
        order.sort_unstable_by_key(logical);
        if order.windows(2).any(|w| logical(&w[0]) == logical(&w[1])) {
            return Err(CookError::InvalidReference);
        }
        order.clear();
        order.extend(0..count as u32);
        let ends = |i: u32| {
            let t = self.triangles[(i / 3) as usize];
            let side = (i % 3) as usize;
            [t[side], t[(side + 1) % 3]]
        };
        let undirected = |&i: &u32| {
            let [a, b] = ends(i);
            edge_id(a, b)
        };
        order.sort_unstable_by_key(undirected);
        for group in order.chunk_by(|a, b| undirected(a) == undirected(b)) {
            match *group {
                [i] => {
                    unverified.remove(&(key, (i / 3, (i % 3) as u8)));
                }
                [i, j]
                    if ends(i)[0] == ends(j)[1]
                        && self.sheets[(i / 3) as usize] == self.sheets[(j / 3) as usize] => {}
                _ => return Err(CookError::NonManifoldEdge(ends(group[0]))),
            }
        }
        Ok(())
    }
}
struct Endpoint {
    points: [[f64; 3]; 2],
    parent: u64,
    source: Option<u64>,
    profile: u32,
}
impl<const D: usize> CookedBundle<D> {
    /// Check geometry, manifold topology, source lineage and every reference.
    pub fn validate(&self) -> Result<()> {
        self.grid.validate()?;
        if !matches!(D, 2 | 3)
            || self.profiles.is_empty()
            || self.tiles.is_empty()
            || !self.profiles.windows(2).all(|p| p[0].key() < p[1].key())
        {
            return Err(CookError::NonCanonical);
        }
        let mut unverified = BTreeSet::new();
        for b in self.seams.values() {
            if !unverified.insert((b.tile_a, b.edge_a)) || !unverified.insert((b.tile_b, b.edge_b))
            {
                return Err(CookError::InvalidSeam);
            }
        }
        for (&key, tile) in &self.tiles {
            let p = self
                .profiles
                .get(tile.profile_index as usize)
                .ok_or(CookError::InvalidReference)?;
            tile.validate(
                p.profile,
                self.grid.bounds(key.coord)?,
                key,
                &mut unverified,
            )?;
        }
        if !unverified.is_empty() {
            return Err(CookError::InvalidSeam);
        }
        for (&id, b) in &self.seams {
            let seam = &b.seam;
            let [lo, hi] = seam.interval;
            if id != seam.border
                || b.tile_a >= b.tile_b
                || b.tile_a.island != b.tile_b.island
                || !finite(lo)
                || !finite(hi)
                || lo == hi
                || !(0.0..=1.).contains(&lo)
                || !(0.0..=1.).contains(&hi)
            {
                return Err(CookError::InvalidSeam);
            }
            let x = b.tile_a.coord;
            let y = b.tile_b.coord;
            if u64::from(x.0.abs_diff(y.0)) + u64::from(x.1.abs_diff(y.1)) != 1 {
                return Err(CookError::InvalidSeam);
            }
            // Both endpoints were proved to be boundary half-edges above.
            let endpoint = |key, edge: (u32, u8)| -> Result<Endpoint> {
                let tile = &self.tiles[&key];
                let f = edge.0 as usize;
                let s = edge.1 as usize;
                if tile.sheets[f] != seam.sheet {
                    return Err(CookError::InvalidSeam);
                }
                let pair = [s, (s + 1) % 3].map(|i| tile.triangles[f][i] as usize);
                let [u, v] = pair.map(|i| tile.vertex_sources[i]);
                Ok(Endpoint {
                    points: pair.map(|i| xyz(tile.vertices[i])),
                    parent: tile.logical_faces[f].0 as u32 as u64,
                    source: common_edge(u, v),
                    profile: tile.profile_index,
                })
            };
            let a = endpoint(b.tile_a, b.edge_a)?;
            let mut c = endpoint(b.tile_b, b.edge_b)?;
            c.points.reverse();
            if a.profile != c.profile {
                return Err(CookError::InvalidSeam);
            }
            for i in 0..2 {
                let p = a.points[i];
                let q = c.points[i];
                let t = i as f64;
                if p[0] != q[0]
                    || p[2] != q[2]
                    || seam.outgoing.height(t) != Some(p[1])
                    || seam.incoming.height(t) != Some(q[1])
                {
                    return Err(CookError::InvalidSeam);
                }
            }
            let valid = match seam.provenance {
                SeamProvenance::SharedSourceEdge(e) => {
                    a.parent != c.parent
                        && a.source == Some(e)
                        && c.source == Some(e)
                        && a.points == c.points
                }
                SeamProvenance::ContinuousSourceFace(f) => {
                    a.parent == f
                        && c.parent == f
                        && a.source.is_none()
                        && c.source.is_none()
                        && a.points == c.points
                }
                SeamProvenance::ExplicitBorderContract(_) => true,
                SeamProvenance::None => false,
            };
            if !valid {
                return Err(CookError::InvalidSeam);
            }
        }
        for link in self.links.values() {
            link.validate(D as u8)?
        }
        Ok(())
    }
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
        let mut scratch = result
            .seams
            .len()
            .checked_mul(2 * (size_of::<HalfEdge>() + 32))
            .ok_or(hodox::wire::WireError::Overflow)?;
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
