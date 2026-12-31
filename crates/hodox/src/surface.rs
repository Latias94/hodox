//! Immutable tile products in a common local frame. Tile coordinates are logical names.
//!
//! Start with [`NavTile::from_triangles`] for a uniform floor. Share vertex
//! indices across interior edges. At a tile cut supply a [`crate::seam::SeamBinding`]
//! with evidence of connectivity. A pair of coincident edges can also be a wall.
//! The profile used here must match the one in [`crate::filter::NavQueryFilter`].
use crate::{
    filter::{AREA_COUNT, NavAreaId},
    identity::*,
    math::{canonicalize_f64, determinant_pair, exceeds_slope, orient},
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
    /// Face exceeds the agent's maximum inclination.
    ExceedsMaxSlope(usize),
    /// Missing or duplicate logical keys, or inconsistent sheets across an internal edge.
    InvalidSurfaceIds,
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
    /// Whether the facade represents vertical coordinates.
    const HAS_ELEVATION: bool;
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
    const HAS_ELEVATION: bool = false;
    fn xyz(self) -> DVec3 {
        DVec3::new(self.x, 0., self.y)
    }
    fn from_xyz(p: DVec3) -> Self {
        Self::new(p.x, p.z)
    }
}
#[cfg(feature = "3d")]
impl SurfacePoint for DVec3 {
    const HAS_ELEVATION: bool = true;
    fn xyz(self) -> DVec3 {
        self
    }
    fn from_xyz(p: DVec3) -> Self {
        p
    }
}

/// Planar walkable mesh in XY.
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub type NavTile2d = NavTile<DVec2>;
/// Walkable sheets in XZ with Y elevation.
#[cfg(feature = "3d")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d")))]
pub type NavTile3d = NavTile<DVec3>;

/// A validated immutable surface, with derived connectivity and spatial index.
#[derive(Debug, Clone, PartialEq)]
pub struct NavTile<V> {
    vertices: Vec<V>,
    triangles: Vec<[u32; 3]>,
    opposite: Vec<[Option<u32>; 3]>,
    sheets: Vec<SurfaceSheetId>,
    faces: Vec<LogicalFaceId>,
    indices: BTreeMap<(SurfaceSheetId, LogicalFaceId), u32>,
    normals: Vec<DVec3>,
    areas: Vec<NavAreaId>,
    costs: [f64; AREA_COUNT],
    triangle_areas: Vec<f64>,
    pub(crate) unit_costs: bool,
    profile: AgentProfile,
    clearance: WallClearanceConvention,
    edge_clearance: BTreeMap<(u32, u8), WallClearanceConvention>,
    epoch: TileEpoch,
    bvh: Bvh<3>,
}

pub(crate) fn canonical_point<V: SurfacePoint>(p: V) -> V {
    V::from_xyz(DVec3::from_array(p.xyz().to_array().map(canonicalize_f64)))
}

// Compute each minor independently. Subtracting a distant common vertex
// first can round two distinct edges to the same vector.
fn face_normal(points: [DVec3; 3]) -> DVec3 {
    let n = crate::math::normal_cofactors(points);
    n / n.x.abs().max(n.y.abs()).max(n.z.abs())
}

pub(crate) fn elevation([a, b, c]: [DVec3; 3], p: DVec2) -> f64 {
    if a.y == b.y && a.y == c.y {
        return a.y;
    }
    let [u, v, w] = [a, b, c].map(|q| DVec2::new(q.x, q.z));
    if p == u {
        return a.y;
    }
    if p == v {
        return b.y;
    }
    if p == w {
        return c.y;
    }
    // An edge belongs to both faces. Its elevation cannot depend on the
    // opposite vertex or on which owner supplied the winding.
    for (mut x, mut y) in [(a, b), (b, c), (c, a)] {
        if [x.x, x.z, x.y] > [y.x, y.z, y.y] {
            core::mem::swap(&mut x, &mut y);
        }
        let l = DVec2::new(x.x, x.z);
        let r = DVec2::new(y.x, y.z);
        if p.min(l.min(r)) == l.min(r) && p.max(l.max(r)) == l.max(r) && orient(l, r, p) == 0. {
            let t = crate::math::project_segment(
                crate::math::flat(p),
                crate::math::flat(l),
                crate::math::flat(r),
            )
            .clamp(0., 1.);
            let d = y.y - x.y;
            return canonicalize_f64(if d.is_finite() {
                x.y + d * t
            } else {
                x.y * (1. - t) + y.y * t
            });
        }
    }
    // Each numerator shares its denominator's scale even when the true
    // double area lies below the smallest representable binary64 value.
    let weight = |t| {
        let [num, den] = determinant_pair(t, [u, v, w]);
        num / den
    };
    let wb = weight([u, p, w]);
    let wc = weight([u, v, p]);
    let relative = |scale| {
        let y = a.y * scale;
        y + (b.y * scale - y) * wb + (c.y * scale - y) * wc
    };
    let mut y = relative(1.);
    if !y.is_finite() {
        y = relative(0.25) * 4.;
    }
    if wb >= 0. && wc >= 0. && orient(v, w, p) >= 0. {
        y = y.clamp(a.y.min(b.y).min(c.y), a.y.max(b.y).max(c.y));
    }
    canonicalize_f64(y)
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
    pub(crate) fn contacts_bounds(&self, lo: DVec3, hi: DVec3) -> bool {
        let mut hit = false;
        self.visit_candidates(V::from_xyz(lo), V::from_xyz(hi), |_| hit = true);
        hit
    }

    pub(crate) fn indexed_bounds(&self) -> Aabb<3> {
        self.bvh.bounds()
    }
    /// Inclusive local bounds of the indexed faces. Fully blocked products
    /// have inverted infinite bounds on each represented axis.
    pub fn bounds(&self) -> (V, V) {
        let b = self.indexed_bounds();
        (
            V::from_xyz(DVec3::from_array(b.min)),
            V::from_xyz(DVec3::from_array(b.max)),
        )
    }
    /// Build a single-area mesh with [`NavAreaId::DEFAULT`] and unit costs.
    /// Supply the actual boundary convention even for a hand-authored mesh.
    /// Use [`Self::new`] for per-face labels or [`Self::new_with_costs`] for weights.
    pub fn from_triangles(
        vertices: impl Into<Vec<V>>,
        triangles: impl Into<Vec<[u32; 3]>>,
        profile: AgentProfile,
        clearance: WallClearanceConvention,
    ) -> Result<Self, SurfaceError> {
        let triangles = triangles.into();
        let areas = vec![NavAreaId::DEFAULT; triangles.len()];
        Self::new(vertices, triangles, areas, profile, clearance)
    }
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
        Self::new_with_surfaces(
            vertices.into(),
            triangles.into(),
            areas.into(),
            costs,
            profile,
            clearance,
            None,
        )
    }

    pub(crate) fn new_with_surfaces(
        mut vertices: Vec<V>,
        mut triangles: Vec<[u32; 3]>,
        areas: Vec<NavAreaId>,
        costs: [f64; AREA_COUNT],
        profile: AgentProfile,
        clearance: WallClearanceConvention,
        surfaces: Option<(Vec<SurfaceSheetId>, Vec<LogicalFaceId>)>,
    ) -> Result<Self, SurfaceError> {
        for v in &mut vertices {
            *v = canonical_point(*v);
        }
        let costs = costs.map(canonicalize_f64);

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
        let mut normals = Vec::with_capacity(triangles.len());
        let max_slope = profile.max_slope_rad().min(core::f64::consts::FRAC_PI_2);
        let min_cos = f64::from(verim::sin_cos(max_slope as f32).1);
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
            let [p, q, r] = points.map(V::xyz);
            let normal = if p.y == q.y && p.y == r.y {
                DVec3::Y
            } else {
                let n = face_normal([p, q, r]);
                if !n.is_finite() || exceeds_slope(n, max_slope, min_cos) {
                    return Err(SurfaceError::ExceedsMaxSlope(i));
                }
                if n.y < 0. { -n } else { n }
            };
            normals.push(normal);
            triangle_areas.push((twice.abs() * 0.5).max(f64::from_bits(1)));
            let mut bounds = Aabb::empty();
            for v in points {
                let p = v.xyz().to_array();
                bounds.include(Aabb { min: p, max: p });
            }
            boxes.push(bounds);
        }
        let opposite = adjacency(&triangles)?;
        let custom = surfaces.is_some();
        let (sheets, faces) = surfaces.unwrap_or_else(|| {
            (
                components(&opposite),
                (0..triangles.len() as u64).map(LogicalFaceId).collect(),
            )
        });
        let tile = Self {
            vertices,
            faces,
            indices: BTreeMap::new(),
            normals,
            triangles,
            sheets,
            opposite,
            areas,
            costs,
            triangle_areas,
            unit_costs: costs.iter().all(|&v| v == 1.),
            profile,
            clearance,
            edge_clearance: BTreeMap::new(),
            epoch: TileEpoch(0),
            bvh: Bvh::build(&boxes),
        };
        if custom {
            tile.index_surfaces()
        } else {
            Ok(tile)
        }
    }
    /// Supply source identities in physical triangle order. Omitted arrays retain
    /// the computed component numbers or face indices. Keys are unique per sheet.
    pub fn with_surface_ids(
        mut self,
        sheets: Option<Vec<SurfaceSheetId>>,
        faces: Option<Vec<LogicalFaceId>>,
    ) -> Result<Self, SurfaceError> {
        if let Some(ids) = sheets {
            self.sheets = ids;
        }
        if let Some(ids) = faces {
            self.faces = ids;
        }
        self.index_surfaces()
    }
    fn index_surfaces(mut self) -> Result<Self, SurfaceError> {
        if self.sheets.len() != self.triangles.len() || self.faces.len() != self.triangles.len() {
            return Err(SurfaceError::InvalidSurfaceIds);
        }
        self.indices.clear();
        let custom = self
            .faces
            .iter()
            .enumerate()
            .any(|(i, id)| id.0 != i as u64);
        for (i, &sheet) in self.sheets.iter().enumerate() {
            if self.opposite[i]
                .iter()
                .flatten()
                .any(|e| self.sheets[(e / 3) as usize] != sheet)
                || custom
                    && self
                        .indices
                        .insert((sheet, self.faces[i]), i as u32)
                        .is_some()
            {
                return Err(SurfaceError::InvalidSurfaceIds);
            }
        }
        Ok(self)
    }
    /// Logical face identifiers in physical triangle order.
    pub fn logical_faces(&self) -> &[LogicalFaceId] {
        &self.faces
    }
    /// Resolve the sheet and logical face within this tile. The world owns
    /// validation of the tile coordinate and island incarnation.
    pub fn resolve_face(&self, key: SurfaceKey) -> Option<u32> {
        let face = if self.indices.is_empty() {
            u32::try_from(key.face.0).ok()?
        } else {
            *self.indices.get(&(key.sheet, key.face))?
        };
        (self.sheets.get(face as usize)? == &key.sheet
            && self.faces.get(face as usize)? == &key.face)
            .then_some(face)
    }
    pub(crate) fn index(&self, key: SurfaceKey) -> u32 {
        self.resolve_face(key).expect("validated surface key")
    }
    pub(crate) fn normal(&self, face: u32) -> DVec3 {
        self.normals[face as usize]
    }
    // A rounded normal cannot prove coplanarity on a nearly degenerate face.
    pub(crate) fn uncertain_plane(&self, face: u32) -> bool {
        let [a, b, c] = self.points(face).map(V::xyz);
        if a.y == b.y && a.y == c.y {
            return false;
        }
        let longest = [b - a, c - a, c - b]
            .map(|d| d.dot(d))
            .into_iter()
            .fold(0., f64::max);
        self.triangle_areas[face as usize] <= longest * (8. * f64::EPSILON)
    }
    /// Override the clearance of a normalized boundary half-edge.
    pub fn with_edge_clearance(
        mut self,
        face: u32,
        side: u8,
        convention: WallClearanceConvention,
    ) -> Result<Self, SurfaceError> {
        if self
            .opposite
            .get(face as usize)
            .and_then(|s| s.get(side as usize))
            != Some(&None)
        {
            return Err(SurfaceError::InvalidSeam);
        }
        self.edge_clearance.insert((face, side), convention);
        Ok(self)
    }
    /// Effective clearance for one half-edge.
    pub fn edge_clearance(&self, face: u32, side: u8) -> WallClearanceConvention {
        self.edge_clearance
            .get(&(face, side))
            .copied()
            .unwrap_or(self.clearance)
    }
    pub(crate) fn set_clearance(&mut self, key: (u32, u8), c: WallClearanceConvention) {
        self.edge_clearance.insert(key, c);
    }
    /// Explicit edge labels for lossless logical export.
    pub fn edge_clearance_overrides(&self) -> &BTreeMap<(u32, u8), WallClearanceConvention> {
        &self.edge_clearance
    }
    pub(crate) fn blocked(&self) -> Self {
        Self {
            vertices: Vec::new(),
            triangles: Vec::new(),
            opposite: Vec::new(),
            sheets: Vec::new(),
            faces: Vec::new(),
            indices: BTreeMap::new(),
            normals: Vec::new(),
            areas: Vec::new(),
            costs: self.costs,
            unit_costs: self.unit_costs,
            triangle_areas: Vec::new(),
            profile: self.profile,
            clearance: self.clearance,
            edge_clearance: BTreeMap::new(),
            epoch: self.epoch,
            bvh: Bvh::build(&[]),
        }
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
    /// Source sheets, defaulting to components numbered by first face.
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
    pub(crate) fn visit_nearest(
        &self,
        p: DVec3,
        lo: DVec3,
        hi: DVec3,
        best: f64,
        visit: impl FnMut(u32) -> f64,
    ) {
        self.bvh
            .visit_nearest(p.to_array(), lo.to_array(), hi.to_array(), best, visit);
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
            face: self.faces[face as usize],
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
        let y = elevation([a, b, c].map(V::xyz), p);
        y.is_finite().then_some(y)
    }
}
