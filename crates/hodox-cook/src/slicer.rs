//! Indexed source compilation. Both halves of a cut receive the same vertex.
//! Coordinates alone never determine adjacency, even within a single tile.
mod orientation;
use crate::{CookError, bundle::*, codec::Result};
use alloc::{collections::BTreeMap, vec, vec::Vec};
use hodox::{
    filter::{AREA_COUNT, NavAreaId},
    identity::*,
    math::{canonicalize_f64 as zero, is_canonical_finite_f64 as finite},
    seam::*,
};
use orientation::orient;
use verim::{DVec2, DVec3};

/// Input surface. The projection is XY for two components and XZ for three.
#[derive(Clone, Debug, PartialEq)]
pub struct RawMesh<const D: usize> {
    /// Local source coordinates.
    pub vertices: Vec<[f64; D]>,
    /// Indexed topology, in source face order.
    pub triangles: Vec<[u32; 3]>,
    /// One traversal area per parent triangle.
    pub areas: Vec<NavAreaId>,
    /// Positive traversal costs.
    pub area_costs: [f64; AREA_COUNT],
    /// Walkable product.
    pub profile: AgentProfile,
    /// Meaning of the supplied walls.
    pub wall_clearance: WallClearanceConvention,
}
/// XY source mesh.
pub type RawMesh2d = RawMesh<2>;
/// XYZ source mesh.
pub type RawMesh3d = RawMesh<3>;

/// Common horizontal grid, in local source units.
#[derive(Clone, Copy, Debug)]
pub struct TileGridSpec {
    /// Lower corner of tile (0,0).
    pub origin: [f64; 2],
    /// Side length in both horizontal directions.
    pub tile_size: f64,
}
// Preserve signed-zero equality and make even unvalidated NaN inputs reflexive.
impl PartialEq for TileGridSpec {
    fn eq(&self, other: &Self) -> bool {
        let same = |a: f64, b: f64| a == b || a.to_bits() == b.to_bits();
        self.origin
            .into_iter()
            .zip(other.origin)
            .all(|(a, b)| same(a, b))
            && same(self.tile_size, other.tile_size)
    }
}
impl Eq for TileGridSpec {}
impl TileGridSpec {
    /// Set the lower corner of tile (0, 0) and the tile side length.
    pub const fn new(origin: [f64; 2], tile_size: f64) -> Self {
        Self { origin, tile_size }
    }

    /// Place the lower corner of tile (0, 0) at the local origin.
    pub const fn origin_zero(tile_size: f64) -> Self {
        Self::new([0.; 2], tile_size)
    }

    pub(crate) fn validate(self) -> Result<()> {
        if self.origin.into_iter().all(finite) && self.tile_size.is_finite() && self.tile_size > 0.
        {
            Ok(())
        } else {
            Err(CookError::InvalidGeometry)
        }
    }
    fn plane(self, axis: usize, index: i64) -> f64 {
        zero(self.origin[axis] + index as f64 * self.tile_size)
    }
    /// Locate a planar point by the grid's rounded half-open tile bounds.
    pub fn coord_at(mut self, point: [f64; 2]) -> Result<TileCoord> {
        self.origin = self.origin.map(zero);
        self.validate()?;
        if !point.iter().all(|x| x.is_finite()) {
            return Err(CookError::InvalidGeometry);
        }
        Ok(TileCoord(
            self.locate(0, point[0])?,
            self.locate(1, point[1])?,
        ))
    }
    /// Exact shared planes as `[[min_x, max_x], [min_y, max_y]]` in projection.
    pub fn bounds(self, coord: TileCoord) -> Result<[[f64; 2]; 2]> {
        let mut bounds = [[0.; 2]; 2];
        for (axis, i) in [coord.0, coord.1].into_iter().enumerate() {
            let a = self.plane(axis, i64::from(i));
            let b = self.plane(axis, i64::from(i) + 1);
            if !a.is_finite() || !b.is_finite() || a >= b {
                return Err(CookError::InvalidGeometry);
            }
            bounds[axis] = [a, b];
        }
        Ok(bounds)
    }
    pub(crate) fn check_cell<const D: usize>(
        self,
        coord: TileCoord,
        vertices: &[[f64; D]],
    ) -> Result<()> {
        self.validate().map_err(|_| CookError::GridMismatch)?;
        let bounds = self.bounds(coord).map_err(|_| CookError::GridMismatch)?;
        if vertices
            .iter()
            .any(|&p| (0..2).any(|i| !(bounds[i][0]..=bounds[i][1]).contains(&xyz(p)[2 * i])))
        {
            return Err(CookError::GridMismatch);
        }
        Ok(())
    }
    // Locate by the actual rounded grid planes. A quotient can round a point
    // immediately below a boundary up to the next integer.
    fn locate(self, axis: usize, x: f64) -> Result<i32> {
        let mut lo = i64::from(i32::MIN);
        let mut hi = i64::from(i32::MAX) + 1;
        while hi - lo > 1 {
            let mid = lo + (hi - lo) / 2;
            if self.plane(axis, mid) <= x {
                lo = mid
            } else {
                hi = mid
            }
        }
        if self.plane(axis, lo) > x || self.plane(axis, hi) <= x {
            return Err(CookError::InvalidGeometry);
        }
        Ok(lo as i32)
    }
}

pub(crate) fn xyz<const D: usize>(p: [f64; D]) -> [f64; 3] {
    if D == 2 {
        [p[0], 0., p[1]]
    } else {
        [p[0], p[1], p[2]]
    }
}
fn plane(p: [f64; 3]) -> DVec2 {
    DVec2::new(p[0], p[2])
}
pub(crate) fn area([a, b, c]: [[f64; 3]; 3]) -> f64 {
    orient(plane(a), plane(b), plane(c))
}

// Match the runtime's binary64 comparison near horizontal and vertical limits.
pub(crate) fn check_face(points: [[f64; 3]; 3], profile: AgentProfile, face: u32) -> Result<f64> {
    let det = area(points);
    if !det.is_finite() || det == 0. {
        return Err(CookError::InvalidGeometry);
    }
    let [a, b, c] = points;
    if a[1] != b[1] || a[1] != c[1] {
        let n = orientation::normal(points);
        let n = n / n.x.abs().max(n.y.abs()).max(n.z.abs());
        let limit = profile.max_slope_rad().min(core::f64::consts::FRAC_PI_2);
        if !n.is_finite() || exceeds_slope(n, limit, f64::from(verim::sin_cos(limit as f32).1)) {
            return Err(CookError::ExceedsMaxSlope(face));
        }
    }
    Ok(det)
}
fn exceeds_slope(n: DVec3, limit: f64, min_cos: f64) -> bool {
    use core::f64::consts::{FRAC_PI_2, FRAC_PI_4};
    if limit >= FRAC_PI_2 {
        return false;
    }
    let length = verim::sqrt_f64(n.dot(n));
    let cos = n.y.abs() / length;
    if (cos - min_cos).abs() > 8. * f64::from(f32::EPSILON) {
        return cos < min_cos;
    }
    // On [0, pi/4] the omitted degree-21 term is below 2e-22.
    let sine = |x: f64| {
        let mut sum = 1.;
        for i in (1..=9).rev() {
            sum = 1. - x * x * sum / f64::from(2 * i * (2 * i + 1));
        }
        x * sum
    };
    if limit <= FRAC_PI_4 {
        let scale = n.x.abs().max(n.z.abs());
        if scale == 0. {
            return false;
        }
        let (x, z) = (n.x / scale, n.z / scale);
        scale * verim::sqrt_f64(x * x + z * z) / length > sine(limit)
    } else {
        // Low part of pi/2 after subtracting the binary64 constant.
        cos < sine((FRAC_PI_2 - limit) + 6.123233995736766e-17)
    }
}

pub(crate) fn edge_id(a: u32, b: u32) -> u64 {
    (u64::from(a.min(b)) << 32) | u64::from(a.max(b))
}
// Repeated index = original vertex. Two distinct indices = indexed edge.
// MAX is reserved for a grid corner strictly inside a source face.
pub(crate) fn common_edge(a: u64, b: u64) -> Option<u64> {
    if a == u64::MAX || b == u64::MAX {
        return None;
    }
    let [i, j, k, l] = [(a >> 32) as u32, a as u32, (b >> 32) as u32, b as u32];
    let low = i.min(k);
    let high = j.max(l);
    (low != high && [i, j, k, l].iter().all(|x| *x == low || *x == high))
        .then(|| edge_id(low, high))
}
fn root(parents: &mut [u32], mut i: u32) -> u32 {
    while parents[i as usize] != i {
        let next = parents[i as usize];
        parents[i as usize] = parents[next as usize];
        i = next;
    }
    i
}
fn sanitize<const D: usize>(mesh: &mut RawMesh<D>) -> Result<Vec<SurfaceSheetId>> {
    if !matches!(D, 2 | 3)
        || mesh.vertices.len() > u32::MAX as usize
        || mesh.triangles.is_empty()
        || mesh.triangles.len() > u32::MAX as usize / 3
        || mesh.areas.len() != mesh.triangles.len()
        || !mesh.area_costs.iter().all(|&x| x.is_finite() && x > 0.)
    {
        return Err(CookError::InvalidGeometry);
    }
    for x in mesh.vertices.iter_mut().flatten() {
        if !x.is_finite() {
            return Err(CookError::InvalidGeometry);
        }
        *x = zero(*x)
    }
    let mut parents: Vec<_> = (0..mesh.triangles.len() as u32).collect();
    let mut edges = BTreeMap::new();
    for (i, t) in mesh.triangles.iter_mut().enumerate() {
        if t.iter().any(|&v| v as usize >= mesh.vertices.len()) {
            return Err(CookError::InvalidReference);
        }
        if check_face(
            t.map(|v| xyz(mesh.vertices[v as usize])),
            mesh.profile,
            i as u32,
        )? < 0.
        {
            t.swap(1, 2)
        }
        for s in 0..3 {
            let a = t[s];
            let b = t[(s + 1) % 3];
            let key = [a.min(b), a.max(b)];
            if let Some((other, start)) = edges.insert(key, (i as u32, Some(a))) {
                if start != Some(b) {
                    return Err(CookError::NonManifoldEdge(key));
                }
                edges.insert(key, (i as u32, None));
                let x = root(&mut parents, other);
                let y = root(&mut parents, i as u32);
                parents[x.max(y) as usize] = x.min(y);
            }
        }
    }
    Ok((0..parents.len())
        .map(|i| SurfaceSheetId(root(&mut parents, i as u32)))
        .collect())
}

const MAX_OUTPUT_TILES: usize = 1 << 19;

mod clip;
use clip::{Cuts, Polygon, Vertex, strips};

#[derive(Default)]
struct Builder<const D: usize> {
    vertices: Vec<[f64; D]>,
    sources: Vec<u64>,
    incidents: Vec<u32>,
    indices: BTreeMap<(u64, u32, [u64; 3]), u32>,
    triangles: Vec<[u32; 3]>,
    areas: Vec<NavAreaId>,
    faces: Vec<LogicalFaceId>,
    sheets: Vec<SurfaceSheetId>,
}
impl<const D: usize> Builder<D> {
    fn fan(
        &mut self,
        poly: &mut [Vertex],
        face: u32,
        sheet: SurfaceSheetId,
        area_id: NavAreaId,
        balance: &mut orientation::Accumulator,
    ) -> Result<()> {
        if poly.len() < 3 {
            return Err(CookError::InvalidGeometry);
        }
        let first = poly
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| a.p[0].total_cmp(&b.p[0]).then(a.p[2].total_cmp(&b.p[2])))
            .ok_or(CookError::InvalidGeometry)?
            .0;
        poly.rotate_left(first);
        let vertex_key = |v: &Vertex| {
            (
                v.source,
                if v.source == u64::MAX { face } else { 0 },
                v.p.map(f64::to_bits),
            )
        };
        if poly.len() >= 4 {
            // Minimize the sum of squared degrees after adding this fan. The
            // root gains n-2 faces, its neighbors one each and all others two.
            // Equal scores keep the first vertex in canonical perimeter order.
            let n = poly.len();
            let degree = |i| {
                self.indices
                    .get(&vertex_key(&poly[i]))
                    .map_or(0, |&idx| i64::from(self.incidents[idx as usize]))
            };
            let root = (0..n)
                .min_by_key(|&i| {
                    (n as i64 - 4) * degree(i) - degree((i + n - 1) % n) - degree((i + 1) % n)
                })
                .unwrap();
            poly.rotate_left(root);
        }
        for pair in poly[1..].windows(2) {
            let tri = [poly[0], pair[0], pair[1]];
            let det = area(tri.map(|v| v.p));
            // Strict cuts of a convex triangle only produce live fans.
            // A zero here means distinct exact vertices collapsed in f64.
            if !det.is_finite() || det <= 0. {
                return Err(CookError::InvalidGeometry);
            }
            balance.add(tri.map(|v| plane(v.p)));
            let mut indices = [0; 3];
            for (idx, v) in indices.iter_mut().zip(tri) {
                let key = vertex_key(&v);
                let next =
                    u32::try_from(self.vertices.len()).map_err(|_| CookError::InvalidGeometry)?;
                *idx = *self.indices.entry(key).or_insert_with(|| {
                    self.vertices.push(core::array::from_fn(|i| {
                        if D == 2 && i == 1 { v.p[2] } else { v.p[i] }
                    }));
                    self.sources.push(v.source);
                    self.incidents.push(0);
                    next
                });
                self.incidents[*idx as usize] += 1;
            }
            let child = self
                .faces
                .last()
                .filter(|id| id.0 as u32 == face)
                .map_or(0, |id| (id.0 >> 32) + 1);
            self.triangles.push(indices);
            self.faces
                .push(LogicalFaceId((child << 32) | u64::from(face)));
            self.sheets.push(sheet);
            self.areas.push(area_id);
        }
        Ok(())
    }
    fn finish(self, area_costs: [f64; AREA_COUNT]) -> CookedTile<D> {
        CookedTile {
            profile_index: 0,
            vertices: self.vertices,
            vertex_sources: self.sources,
            triangles: self.triangles,
            areas: self.areas,
            area_costs,
            logical_faces: self.faces,
            sheets: self.sheets,
        }
    }
}

impl<const D: usize> RawMesh<D> {
    /// Start with solid boundaries, area zero on every face and unit costs.
    /// Geometry and attributes are validated together by [`Self::compile`].
    pub fn new(vertices: Vec<[f64; D]>, triangles: Vec<[u32; 3]>, profile: AgentProfile) -> Self {
        Self {
            vertices,
            areas: vec![NavAreaId::new(0).unwrap(); triangles.len()],
            triangles,
            profile,
            area_costs: [1.; AREA_COUNT],
            wall_clearance: WallClearanceConvention::SolidBoundary,
        }
    }

    /// Assign one traversal area per triangle in source order.
    #[must_use]
    pub fn with_areas(mut self, areas: Vec<NavAreaId>) -> Self {
        self.areas = areas;
        self
    }

    /// Set a finite, positive traversal cost for one area.
    #[must_use]
    pub fn with_area_cost(mut self, area: NavAreaId, cost: f64) -> Self {
        self.area_costs[area.index()] = cost;
        self
    }

    /// Declare whether the source boundary already accounts for agent radius.
    #[must_use]
    pub fn with_wall_clearance(mut self, wall_clearance: WallClearanceConvention) -> Self {
        self.wall_clearance = wall_clearance;
        self
    }

    /// Cook an already indexed, CCW mesh without clipping, fan rotation or compaction.
    /// Every vertex must fit the closed cell, including unused vertices. A nonzero
    /// variant also supplies the identical default product required by HODXBN v1.
    pub fn compile_single_tile(
        &self,
        coord: TileCoord,
        mut grid: TileGridSpec,
        island: IslandId,
        variant: TileVariantId,
    ) -> Result<CookedBundle<D>> {
        grid.origin = grid.origin.map(zero);
        let mut mesh = self.clone();
        let sheets = sanitize(&mut mesh)?;
        if self.triangles != mesh.triangles {
            return Err(CookError::NonCanonical);
        }
        grid.check_cell(coord, &mesh.vertices)?;
        let tile = CookedTile {
            profile_index: 0,
            vertex_sources: (0..mesh.vertices.len() as u32)
                .map(|i| edge_id(i, i))
                .collect(),
            vertices: mesh.vertices,
            logical_faces: (0..mesh.triangles.len() as u64)
                .map(LogicalFaceId)
                .collect(),
            triangles: mesh.triangles,
            areas: mesh.areas,
            area_costs: mesh.area_costs,
            sheets,
        };
        let key = TileKey {
            island,
            coord,
            variant,
        };
        let mut tiles = BTreeMap::new();
        if variant.0 != 0 {
            tiles.insert(
                TileKey {
                    variant: TileVariantId(0),
                    ..key
                },
                tile.clone(),
            );
        }
        tiles.insert(key, tile);
        let bundle = CookedBundle {
            grid,
            profiles: vec![ProfileProduct {
                profile: self.profile,
                wall_clearance: self.wall_clearance,
            }],
            tiles,
            seams: BTreeMap::new(),
            links: BTreeMap::new(),
            debug_symbols: None,
        };
        bundle.validate()?;
        Ok(bundle)
    }

    /// Compile one island and variant (both zero), preserving source indices.
    ///
    /// A sweep may span at most 65,536 cells. The full build supports up to
    /// 2,097,152 strips across both sweeps and 524,288 distinct output tiles.
    /// Exceeding any limit returns [`CookError::InvalidGeometry`].
    pub fn compile(self, grid: TileGridSpec) -> Result<CookedBundle<D>> {
        self.compile_with_parents(grid, None)
    }

    pub(crate) fn compile_with_parents(
        mut self,
        mut grid: TileGridSpec,
        parents: Option<&[LogicalFaceId]>,
    ) -> Result<CookedBundle<D>> {
        grid.origin = grid.origin.map(zero);
        grid.validate()?;
        let sheets = sanitize(&mut self)?;
        let mut builders = BTreeMap::<TileCoord, Builder<D>>::new();
        let mut cuts = Cuts::default();
        for (face, t) in self.triangles.iter().enumerate() {
            let parent_id = match parents {
                Some(ids) => u32::try_from(ids[face].0).map_err(|_| CookError::InvalidGeometry)?,
                None => face as u32,
            };
            cuts.corners.clear();
            let parent = t.map(|i| plane(xyz(self.vertices[i as usize])));
            let mut balance = orientation::Accumulator::new(parent);
            let mut poly = Polygon::default();
            for &i in t {
                poly.push(Vertex {
                    p: xyz(self.vertices[i as usize]),
                    source: edge_id(i, i),
                });
            }
            strips(
                &self.vertices,
                grid,
                &mut cuts,
                &mut poly,
                0,
                |x, column, cuts| {
                    strips(&self.vertices, grid, cuts, column, 1, |y, polygon, _| {
                        let coord = TileCoord(x, y);
                        if builders.len() >= MAX_OUTPUT_TILES && !builders.contains_key(&coord) {
                            return Err(CookError::InvalidGeometry);
                        }
                        builders.entry(coord).or_default().fan(
                            polygon.vertices(),
                            parent_id,
                            sheets[face],
                            self.areas[face],
                            &mut balance,
                        )
                    })
                },
            )?;
            if !balance.conserved(parent) {
                return Err(CookError::InvalidGeometry);
            }
        }
        let tiles = builders
            .into_iter()
            .map(|(coord, b)| {
                (
                    TileKey {
                        coord,
                        ..Default::default()
                    },
                    b.finish(self.area_costs),
                )
            })
            .collect();
        let mut bundle = CookedBundle {
            grid,
            profiles: vec![ProfileProduct {
                profile: self.profile,
                wall_clearance: self.wall_clearance,
            }],
            tiles,
            seams: BTreeMap::new(),
            links: BTreeMap::new(),
            debug_symbols: None,
        };
        bundle.seams = join_borders(&bundle)?;
        bundle.validate()?;
        Ok(bundle)
    }
}
/// Slice a planar mesh into a canonical asset.
pub fn slice_2d(mesh: RawMesh2d, grid: TileGridSpec) -> Result<CookedBundle2d> {
    mesh.compile(grid)
}
/// Slice a spatial mesh into a canonical asset.
pub fn slice_3d(mesh: RawMesh3d, grid: TileGridSpec) -> Result<CookedBundle3d> {
    mesh.compile(grid)
}

fn join_borders<const D: usize>(bundle: &CookedBundle<D>) -> Result<BTreeMap<u64, CookedSeam>> {
    let mut pending = BTreeMap::new();
    let mut seams = BTreeMap::new();
    for (&key, tile) in &bundle.tiles {
        let bounds = bundle.grid.bounds(key.coord)?;
        for (f, t) in tile.triangles.iter().enumerate() {
            for s in 0..3 {
                let indices = [t[s] as usize, t[(s + 1) % 3] as usize];
                let [a, b] = indices.map(|v| xyz(tile.vertices[v]));
                if !(0..2).any(|i| a[i * 2] == b[i * 2] && bounds[i].contains(&a[i * 2])) {
                    continue;
                }
                let [u, v] = indices.map(|i| tile.vertex_sources[i]);
                let source = common_edge(u, v);
                let id = source.unwrap_or(tile.logical_faces[f].0 as u32 as u64);
                let mut points = [a.map(f64::to_bits), b.map(f64::to_bits)];
                points.sort_unstable();
                let witness = (source.is_some(), id, points);
                let edge = (f as u32, s as u8);
                if let Some((tile_a, edge_a)) = pending.remove(&witness) {
                    let border = seams.len() as u64;
                    let heights = SeamHeightProfile::new(vec![(0., b[1]), (1., a[1])])
                        .ok_or(CookError::InvalidSeam)?;
                    let seam = CanonicalSeam {
                        border,
                        interval: [0., 1.],
                        sheet: tile.sheets[f],
                        provenance: if source.is_some() {
                            SeamProvenance::SharedSourceEdge(id)
                        } else {
                            SeamProvenance::ContinuousSourceFace(id)
                        },
                        outgoing: heights.clone(),
                        incoming: heights,
                    };
                    seams.insert(
                        border,
                        CookedSeam {
                            tile_a,
                            edge_a,
                            tile_b: key,
                            edge_b: edge,
                            seam,
                        },
                    );
                } else {
                    pending.insert(witness, (key, edge));
                }
            }
        }
    }
    // Unpaired source edges are walls. Every face-interior cut must have
    // its opposite, otherwise rounding lost a piece of the source surface.
    if pending.keys().any(|(on_edge, _, _)| !on_edge) {
        return Err(CookError::InvalidSeam);
    }
    Ok(seams)
}
