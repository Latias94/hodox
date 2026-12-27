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
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TileGridSpec {
    /// Lower corner of tile (0,0).
    pub origin: [f64; 2],
    /// Side length in both horizontal directions.
    pub tile_size: f64,
}
impl TileGridSpec {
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
    pub(crate) fn bounds(self, coord: TileCoord) -> Result<[[f64; 2]; 2]> {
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
        let minor = |i: usize, j: usize| {
            let [a, b, c] = points.map(|p| DVec2::new(p[i], p[j]));
            orient(a, b, c)
        };
        let n = DVec3::new(minor(1, 2), -det, minor(0, 1));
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

#[derive(Clone, Copy, Debug)]
struct Vertex {
    p: [f64; 3],
    source: u64,
}
#[derive(Default)]
struct Cuts {
    // A shared source edge may be visited in opposite directions and after
    // different earlier cuts. Always interpolate on the unsplit source edge.
    edges: BTreeMap<(u64, usize, i32), Vertex>,
    corners: BTreeMap<(u64, i32), Vertex>,
}
impl Cuts {
    fn intersect<const D: usize>(
        &mut self,
        vertices: &[[f64; D]],
        mut ends: [Vertex; 2],
        axis: usize,
        index: i32,
        line: f64,
    ) -> Result<Vertex> {
        let source = common_edge(ends[0].source, ends[1].source).unwrap_or(u64::MAX);
        let slot = if source != u64::MAX {
            ends = [(source >> 32) as u32, source as u32].map(|v| Vertex {
                p: xyz(vertices[v as usize]),
                source,
            });
            self.edges.entry((source, axis, index))
        } else {
            // The second sweep intersects the first sweep's vertical cuts.
            return match self.corners.entry((ends[0].p[0].to_bits(), index)) {
                alloc::collections::btree_map::Entry::Occupied(e) => Ok(*e.get()),
                alloc::collections::btree_map::Entry::Vacant(e) => {
                    Ok(*e.insert(interpolate(ends, axis, line, source)?))
                }
            };
        };
        match slot {
            alloc::collections::btree_map::Entry::Occupied(e) => Ok(*e.get()),
            alloc::collections::btree_map::Entry::Vacant(e) => {
                Ok(*e.insert(interpolate(ends, axis, line, source)?))
            }
        }
    }
}
fn interpolate([a, b]: [Vertex; 2], axis: usize, line: f64, source: u64) -> Result<Vertex> {
    let k = axis * 2;
    let (a, b) = if (line - a.p[k]).abs() <= (line - b.p[k]).abs() {
        (a.p, b.p)
    } else {
        (b.p, a.p)
    };
    // Solve the affine equation relative to the tentative cut. The exact
    // orientation fallback recovers the residual even when the products
    // cancel at a grid corner. Never snap by a distance tolerance.
    let span = b[k] - a[k];
    if !span.is_finite() || span == 0. {
        return Err(CookError::InvalidGeometry);
    }
    let t = (line - a[k]) / span;
    let mut p = a;
    for i in 0..3 {
        if i == k {
            p[i] = line;
            continue;
        }
        if a[i] == b[i] {
            continue;
        }
        let estimate = a[i] + (b[i] - a[i]) * t;
        if !estimate.is_finite() {
            return Err(CookError::InvalidGeometry);
        }
        let residual = orient(
            DVec2::new(a[k], a[i]),
            DVec2::new(b[k], b[i]),
            DVec2::new(line, estimate),
        );
        p[i] = zero(estimate - residual / span);
    }
    if !p.into_iter().all(finite) {
        return Err(CookError::InvalidGeometry);
    }
    Ok(Vertex { p, source })
}
// Sutherland-Hodgman with two output lists. An on-plane endpoint is copied
// directly. A strict crossing generates one shared intersection.
fn strips<const D: usize>(
    vertices: &[[f64; D]],
    grid: TileGridSpec,
    cuts: &mut Cuts,
    mut poly: Vec<Vertex>,
    axis: usize,
) -> Result<Vec<(i32, Vec<Vertex>)>> {
    let k = axis * 2;
    let min = poly.iter().map(|v| v.p[k]).fold(f64::INFINITY, f64::min);
    let max = poly
        .iter()
        .map(|v| v.p[k])
        .fold(f64::NEG_INFINITY, f64::max);
    if max > grid.plane(axis, i64::from(i32::MAX) + 1) {
        return Err(CookError::InvalidGeometry);
    }
    let mut i = grid.locate(axis, min)?;
    let mut result = Vec::new();
    loop {
        let line = grid.plane(axis, i64::from(i) + 1);
        if !line.is_finite() || line <= grid.plane(axis, i64::from(i)) {
            return Err(CookError::InvalidGeometry);
        }
        if max <= line {
            result.push((i, poly));
            break;
        }
        let next = i.checked_add(1).ok_or(CookError::InvalidGeometry)?;
        let mut left = Vec::new();
        let mut right = Vec::new();
        for n in 0..poly.len() {
            let a = poly[n];
            let b = poly[(n + 1) % poly.len()];
            if a.p[k] <= line {
                left.push(a)
            }
            if a.p[k] >= line {
                right.push(a)
            }
            if a.p[k].min(b.p[k]) < line && line < a.p[k].max(b.p[k]) {
                let cut = cuts.intersect(vertices, [a, b], axis, next, line)?;
                left.push(cut);
                right.push(cut);
            }
        }
        result.push((i, left));
        poly = right;
        i = next;
    }
    Ok(result)
}

#[derive(Default)]
struct Builder<const D: usize> {
    vertices: Vec<[f64; D]>,
    sources: Vec<u64>,
    indices: BTreeMap<(u64, u32, [u64; 3]), u32>,
    triangles: Vec<[u32; 3]>,
    areas: Vec<NavAreaId>,
    faces: Vec<LogicalFaceId>,
    sheets: Vec<SurfaceSheetId>,
}
impl<const D: usize> Builder<D> {
    fn fan(
        &mut self,
        mut poly: Vec<Vertex>,
        face: u32,
        sheet: SurfaceSheetId,
        area_id: NavAreaId,
    ) -> Result<()> {
        let first = poly
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| a.p[0].total_cmp(&b.p[0]).then(a.p[2].total_cmp(&b.p[2])))
            .ok_or(CookError::InvalidGeometry)?
            .0;
        poly.rotate_left(first);
        for pair in poly[1..].windows(2) {
            let tri = [poly[0], pair[0], pair[1]];
            let det = area(tri.map(|v| v.p));
            if det == 0. {
                continue;
            }
            if !det.is_finite() || det < 0. {
                return Err(CookError::InvalidGeometry);
            }
            let mut indices = [0; 3];
            for (idx, v) in indices.iter_mut().zip(tri) {
                let key = (
                    v.source,
                    if v.source == u64::MAX { face } else { 0 },
                    v.p.map(f64::to_bits),
                );
                let next =
                    u32::try_from(self.vertices.len()).map_err(|_| CookError::InvalidGeometry)?;
                *idx = *self.indices.entry(key).or_insert_with(|| {
                    self.vertices.push(core::array::from_fn(|i| {
                        if D == 2 && i == 1 { v.p[2] } else { v.p[i] }
                    }));
                    self.sources.push(v.source);
                    next
                });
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
    /// Compile one island and variant (both zero), preserving source indices.
    pub fn compile(mut self, mut grid: TileGridSpec) -> Result<CookedBundle<D>> {
        grid.origin = grid.origin.map(zero);
        grid.validate()?;
        let sheets = sanitize(&mut self)?;
        let mut builders = BTreeMap::<TileCoord, Builder<D>>::new();
        let mut cuts = Cuts::default();
        for (face, t) in self.triangles.iter().enumerate() {
            cuts.corners.clear();
            let poly = t
                .iter()
                .map(|&i| Vertex {
                    p: xyz(self.vertices[i as usize]),
                    source: edge_id(i, i),
                })
                .collect();
            for (x, column) in strips(&self.vertices, grid, &mut cuts, poly, 0)? {
                for (y, polygon) in strips(&self.vertices, grid, &mut cuts, column, 1)? {
                    builders.entry(TileCoord(x, y)).or_default().fan(
                        polygon,
                        face as u32,
                        sheets[face],
                        self.areas[face],
                    )?;
                }
            }
        }
        let tiles = builders
            .into_iter()
            .filter(|(_, b)| !b.triangles.is_empty())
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
                points.sort();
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
