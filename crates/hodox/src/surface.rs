//! Immutable tile products in a common local frame. Tile coordinates are logical names.
use crate::{
    filter::{AREA_COUNT, NavAreaId},
    identity::*,
    math::orient,
    spatial::{Aabb, Bvh},
};
use alloc::{collections::BTreeMap, vec, vec::Vec};
use verim::{DVec2, DVec3};

/// Failure while building geometry or connecting two tiles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceError {
    /// Empty product or unrepresentable index count.
    InvalidCount,
    /// Non-finite coordinate.
    InvalidVertex(usize),
    /// Missing vertex or degenerate projection.
    InvalidTriangle(usize),
    /// More than two incident faces or inconsistent edge orientation.
    NonManifoldEdge([u32; 2]),
    /// One area per triangle is required.
    InvalidAreaCount,
    /// Non-positive or non-finite cost.
    InvalidAreaCost(NavAreaId),
    /// Incompatible profile products.
    InvalidProfile,
    /// Reused border or half-edge.
    DuplicateSeam,
    /// Inconsistent border geometry or interval.
    InvalidSeam,
}

/// Conversion between facade coordinates and the common horizontal plane.
pub trait SurfacePoint: Copy + Default + PartialEq + core::fmt::Debug {
    /// Embed XY as XZ at zero elevation, or keep XYZ unchanged.
    fn xyz(self) -> DVec3;
    /// Construct the facade representation.
    fn from_xyz(p: DVec3) -> Self;
    /// Horizontal coordinates.
    fn plane(self) -> DVec2 {
        let p = self.xyz();
        DVec2::new(p.x, p.z)
    }
}
#[cfg(feature = "2d")]
impl SurfacePoint for DVec2 {
    fn xyz(self) -> DVec3 {
        DVec3::new(self.x, 0., self.y)
    }
    fn from_xyz(p: DVec3) -> Self {
        Self::new(p.x, p.z)
    }
}
#[cfg(feature = "3d")]
impl SurfacePoint for DVec3 {
    fn xyz(self) -> DVec3 {
        self
    }
    fn from_xyz(p: DVec3) -> Self {
        p
    }
}

/// Planar walkable mesh in XY.
#[cfg(feature = "2d")]
pub type NavTile2d = NavTile<DVec2>;
/// Walkable sheets in XZ with Y elevation.
#[cfg(feature = "3d")]
pub type NavTile3d = NavTile<DVec3>;

/// A validated immutable surface, with derived connectivity and spatial index.
#[derive(Debug, Clone, PartialEq)]
pub struct NavTile<V> {
    vertices: Vec<V>,
    triangles: Vec<[u32; 3]>,
    opposite: Vec<[Option<u32>; 3]>,
    sheets: Vec<SurfaceSheetId>,
    areas: Vec<NavAreaId>,
    costs: [f64; AREA_COUNT],
    triangle_areas: Vec<f64>,
    profile: AgentProfile,
    clearance: WallClearanceConvention,
    epoch: TileEpoch,
    bvh: Bvh<3>,
}

fn adjacency(triangles: &[[u32; 3]]) -> Result<Vec<[Option<u32>; 3]>, SurfaceError> {
    let mut first = BTreeMap::new();
    let mut result = vec![[None; 3]; triangles.len()];
    for (face, t) in triangles.iter().enumerate() {
        for side in 0..3 {
            let (a, b) = (t[side], t[(side + 1) % 3]);
            let edge = [a.min(b), a.max(b)];
            let (f, s) = *first.entry(edge).or_insert((face, side));
            if f == face {
                continue;
            }
            if result[f][s].is_some() || triangles[f][s] != b {
                return Err(SurfaceError::NonManifoldEdge(edge));
            }
            result[face][side] = Some((3 * f + s) as u32);
            result[f][s] = Some((3 * face + side) as u32);
        }
    }
    Ok(result)
}

fn components(edges: &[[Option<u32>; 3]]) -> Vec<SurfaceSheetId> {
    let unseen = SurfaceSheetId(u32::MAX);
    let mut ids = vec![unseen; edges.len()];
    let mut next = 0;
    let mut stack = Vec::new();
    for start in 0..edges.len() {
        if ids[start] != unseen {
            continue;
        }
        let sheet = SurfaceSheetId(next);
        next += 1;
        ids[start] = sheet;
        stack.push(start);
        while let Some(face) = stack.pop() {
            for edge in edges[face].iter().flatten() {
                let other = (edge / 3) as usize;
                if ids[other] == unseen {
                    ids[other] = sheet;
                    stack.push(other);
                }
            }
        }
    }
    ids
}

impl<V: SurfacePoint> NavTile<V> {
    /// Build with unit area costs. Side i runs from vertex i to (i + 1) modulo 3 after normalization.
    pub fn new(
        vertices: impl Into<Vec<V>>,
        triangles: impl Into<Vec<[u32; 3]>>,
        areas: impl Into<Vec<NavAreaId>>,
        profile: AgentProfile,
        clearance: WallClearanceConvention,
    ) -> Result<Self, SurfaceError> {
        Self::new_with_costs(
            vertices,
            triangles,
            areas,
            [1.; AREA_COUNT],
            profile,
            clearance,
        )
    }
    /// Build with an explicit cooked area cost table.
    pub fn new_with_costs(
        vertices: impl Into<Vec<V>>,
        triangles: impl Into<Vec<[u32; 3]>>,
        areas: impl Into<Vec<NavAreaId>>,
        costs: [f64; AREA_COUNT],
        profile: AgentProfile,
        clearance: WallClearanceConvention,
    ) -> Result<Self, SurfaceError> {
        let vertices = vertices.into();
        let mut triangles = triangles.into();
        let areas = areas.into();
        if triangles.is_empty()
            || triangles.len() > u32::MAX as usize / 3
            || vertices.len() > u32::MAX as usize
        {
            return Err(SurfaceError::InvalidCount);
        }
        if areas.len() != triangles.len() {
            return Err(SurfaceError::InvalidAreaCount);
        }
        for (i, cost) in costs.iter().enumerate() {
            if !cost.is_finite() || *cost <= 0. {
                return Err(SurfaceError::InvalidAreaCost(
                    NavAreaId::new(i as u8).unwrap(),
                ));
            }
        }
        if let Some(i) = vertices.iter().position(|v| !v.xyz().is_finite()) {
            return Err(SurfaceError::InvalidVertex(i));
        }
        let mut boxes = Vec::with_capacity(triangles.len());
        let mut triangle_areas = Vec::with_capacity(triangles.len());
        for (i, t) in triangles.iter_mut().enumerate() {
            if t.iter().any(|&v| v as usize >= vertices.len()) {
                return Err(SurfaceError::InvalidTriangle(i));
            }
            let points = t.map(|v| vertices[v as usize]);
            let [a, b, c] = points.map(V::plane);
            let twice = orient(a, b, c);
            if !twice.is_finite() || twice == 0. {
                return Err(SurfaceError::InvalidTriangle(i));
            }
            if twice < 0. {
                t.swap(1, 2);
            }
            triangle_areas.push(twice.abs() * 0.5);
            let mut bounds = Aabb::empty();
            for v in points {
                let p = v.xyz().to_array();
                bounds.include(Aabb { min: p, max: p });
            }
            boxes.push(bounds);
        }
        let opposite = adjacency(&triangles)?;
        Ok(Self {
            vertices,
            triangles,
            sheets: components(&opposite),
            opposite,
            areas,
            costs,
            triangle_areas,
            profile,
            clearance,
            epoch: TileEpoch(0),
            bvh: Bvh::build(&boxes),
        })
    }
    /// Specify the producer's content epoch before mounting.
    pub fn with_epoch(mut self, epoch: TileEpoch) -> Self {
        self.epoch = epoch;
        self
    }
    /// Producer revision.
    pub fn epoch(&self) -> TileEpoch {
        self.epoch
    }
    /// Local binary64 coordinates.
    pub fn vertices(&self) -> &[V] {
        &self.vertices
    }
    /// Counterclockwise projected topology.
    pub fn triangles(&self) -> &[[u32; 3]] {
        &self.triangles
    }
    /// Reciprocal neighbors encoded as `3 * face + side`.
    pub fn opposite(&self) -> &[[Option<u32>; 3]] {
        &self.opposite
    }
    /// Projected face areas.
    pub fn triangle_areas(&self) -> &[f64] {
        &self.triangle_areas
    }
    /// Traversal area IDs in triangle order.
    pub fn areas(&self) -> &[NavAreaId] {
        &self.areas
    }
    /// Cooked cost multipliers.
    pub fn cooked_costs(&self) -> &[f64; AREA_COUNT] {
        &self.costs
    }
    /// Connected components numbered from zero by first face.
    pub fn sheets(&self) -> &[SurfaceSheetId] {
        &self.sheets
    }
    /// Validated agent dimensions.
    pub fn profile(&self) -> AgentProfile {
        self.profile
    }
    /// Clearance already applied to this product.
    pub fn wall_convention(&self) -> WallClearanceConvention {
        self.clearance
    }
    /// Enumerate triangle boxes intersecting inclusive local bounds.
    pub fn visit_candidates(&self, min: V, max: V, visitor: impl FnMut(u32)) {
        self.bvh
            .visit(min.xyz().to_array(), max.xyz().to_array(), visitor);
    }
    pub(crate) fn points(&self, face: u32) -> [V; 3] {
        self.triangles[face as usize].map(|i| self.vertices[i as usize])
    }
    pub(crate) fn key(&self, tile: TileCoord, face: u32) -> SurfaceKey {
        SurfaceKey {
            island: IslandId(0),
            incarnation: IslandIncarnation(0),
            tile,
            sheet: self.sheets[face as usize],
            face: LogicalFaceId(face.into()),
        }
    }
    /// Interpolate elevation on the plane of a valid face.
    pub fn height_at(&self, face: u32, x: f64, z: f64) -> Option<f64> {
        let [a, b, c] = self
            .triangles
            .get(face as usize)?
            .map(|i| self.vertices[i as usize]);
        let p = DVec2::new(x, z);
        if !p.is_finite() {
            return None;
        }
        let [u, v, w] = [a, b, c].map(V::plane);
        let h = a.xyz().y;
        let y = if h == b.xyz().y && h == c.xyz().y {
            h
        } else {
            let area = orient(u, v, w);
            h + (b.xyz().y - h) * (orient(u, p, w) / area)
                + (c.xyz().y - h) * (orient(u, v, p) / area)
        };
        y.is_finite().then_some(y)
    }
}
