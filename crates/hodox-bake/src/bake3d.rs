//! Voxelization and detail extraction shared by whole-world and tiled builds.
use crate::*;
use hodox_cook::{CookedBundle3d, RawMesh3d, orient_2d, walkable_3d};
use rerecast::{
    AreaType, CompactHeightfield, Config, ConfigBuilder, DetailNavmesh, HeightfieldBuilder, TriMesh,
};
use std::collections::{BTreeMap, BTreeSet};

/// Offline resolution, simplification and profile product.
///
/// Use [`bake_trimesh_3d_to_bundle`] for a single voxelization pass or
/// [`bake_tiled_3d_to_bundle`] for tile-local rasterization.
#[derive(Debug, Clone)]
pub struct Bake3dSettings {
    /// Sampling, regions, contours, detail and area volumes. The input bounds,
    /// tiling mode and agent parameters are derived at bake time. For volumes,
    /// use Recast area 0 to block or 1..=64 for navigation areas 0..=63.
    /// Blocking volumes always win. Later tags override earlier tags on
    /// spans that survive blocking and radius erosion.
    pub builder: ConfigBuilder,
    /// Authoritative radius, height, climb and slope.
    pub profile: AgentProfile,
    /// Radius erosion runs only for `ErodedAgentCenter`.
    pub wall_clearance: WallClearanceConvention,
    /// Positive cost per traversal area.
    pub area_costs: [f64; AREA_COUNT],
}
impl Default for Bake3dSettings {
    fn default() -> Self {
        let b = ConfigBuilder::default();
        let profile = AgentProfile::new(
            b.agent_radius.into(),
            b.agent_height.into(),
            b.walkable_climb.into(),
            b.walkable_slope_angle.into(),
        )
        .unwrap();
        Self {
            builder: b,
            profile,
            wall_clearance: WallClearanceConvention::ErodedAgentCenter,
            area_costs: [1.; AREA_COUNT],
        }
    }
}
/// Two-sided triangle soup in world XYZ. Vertical faces remain solid obstacles.
/// Closed shells can still enclose walkable floors. Use a blocking area volume
/// in [`Bake3dSettings::builder`] to declare a solid interior.
#[derive(Debug, Clone, Default)]
pub struct RawSurface3d {
    /// Three world positions per input face.
    pub triangles: Vec<[[f32; 3]; 3]>,
    /// Optional per-face navigation area, defaulting to zero.
    pub areas: Option<Vec<NavAreaId>>,
}

fn compare_vertex(a: &[f32; 3], b: &[f32; 3]) -> core::cmp::Ordering {
    a[0].total_cmp(&b[0])
        .then_with(|| a[1].total_cmp(&b[1]))
        .then_with(|| a[2].total_cmp(&b[2]))
}

pub(crate) fn prepare(
    input: &RawSurface3d,
    settings: &Bake3dSettings,
) -> Result<(TriMesh, Config, f64), BakeError> {
    check_costs(&settings.area_costs)?;
    let n = input.triangles.len();
    if n == 0 {
        return Err(BakeError::EmptySurface);
    }
    if n > u32::MAX as usize / 3 || input.areas.as_ref().is_some_and(|a| a.len() != n) {
        return Err(BakeError::InvalidSurface);
    }
    let p = settings.profile;
    let mut b = settings.builder.clone();
    b.agent_radius = p.radius() as f32;
    b.agent_height = p.height() as f32;
    b.walkable_climb = p.max_climb() as f32;
    b.walkable_slope_angle = p.max_slope_rad().min(core::f64::consts::FRAC_PI_2) as f32;
    b.tiling = false;
    let cs = b.agent_radius / b.cell_size_fraction;
    let ch = b.agent_radius / b.cell_height_fraction;
    let radius = (b.agent_radius / cs).ceil();
    if ![
        cs,
        ch,
        b.agent_radius,
        b.agent_height,
        b.cell_size_fraction,
        b.cell_height_fraction,
    ]
    .into_iter()
    .all(|v| v.is_normal() && v > 0.)
        || ![
            b.walkable_climb,
            b.detail_sample_dist,
            b.detail_sample_max_error,
            b.max_simplification_error,
        ]
        .into_iter()
        .all(|v| v.is_finite() && v >= 0.)
        || b.agent_height / ch > 255.
        || b.walkable_climb / ch > u16::MAX as f32
        || radius > 127.
        || b.min_region_size > 255
        || b.merge_region_size > 255
        || (radius as u16).checked_mul(b.edge_max_len_factor).is_none()
        || !(3..=12).contains(&b.max_vertices_per_polygon)
        || b.max_simplification_error > u16::MAX as f32
        || b.area_volumes.iter().any(|v| {
            v.vertices.len() < 3
                || v.vertices.iter().any(|p| !p.is_finite())
                || !v.min_y.is_finite()
                || !v.max_y.is_finite()
                || v.min_y > v.max_y
                || v.area.0 > AREA_COUNT as u8 && v.area != AreaType::DEFAULT_WALKABLE
        })
    {
        return Err(BakeError::InvalidSettings);
    }
    let mut faces = Vec::with_capacity(n);
    for (i, tri) in input.triangles.iter().enumerate() {
        if !tri.iter().flatten().all(|v| v.is_finite()) {
            return Err(BakeError::InvalidSurface);
        }
        let mut tri = tri.map(|p| p.map(|x| if x == 0. { 0. } else { x }));
        // Give two-sided faces a canonical first vertex and winding, even
        // for vertical walls where the XZ determinant is zero.
        tri.sort_unstable_by(compare_vertex);
        let points = tri.map(|v| v.map(f64::from));
        let xz = orient_2d(points.map(|[x, _, z]| [x, z]));
        if xz == 0.
            && orient_2d(points.map(|[x, y, _]| [x, y])) == 0.
            && orient_2d(points.map(|[_, y, z]| [y, z])) == 0.
        {
            continue;
        }
        // A negative XZ determinant gives Recast an upward Y normal.
        if xz > 0. {
            tri.swap(1, 2);
        }
        // A binary32 cosine can round to one even for a positive slope limit.
        let area = if !walkable_3d(points, p) {
            AreaType::NOT_WALKABLE
        } else if let Some(areas) = &input.areas {
            AreaType(1 + areas[i].index() as u8)
        } else {
            AreaType::DEFAULT_WALKABLE
        };
        faces.push((tri, area));
    }
    if !faces.iter().any(|(_, area)| area.is_walkable()) {
        return Err(BakeError::EmptySurface);
    }
    // Overlapping spans merge in insertion order. Both rasterizers must
    // receive the same sequence, including coincident faces with area tags.
    // Equal geometry enters in ascending area order. Recast merges coincident
    // spans with max(area), so higher navigation tags win ties.
    faces.sort_unstable_by(|(a, left), (b, right)| {
        compare_vertex(&a[0], &b[0])
            .then_with(|| compare_vertex(&a[1], &b[1]))
            .then_with(|| compare_vertex(&a[2], &b[2]))
            .then_with(|| left.0.cmp(&right.0))
    });
    faces.dedup();
    let mut mesh = TriMesh::default();
    for (tri, area) in faces {
        let base = mesh.vertices.len() as u32;
        for v in tri {
            mesh.vertices.push(v.into());
        }
        mesh.indices.push([base, base + 1, base + 2].into());
        mesh.area_types.push(area);
    }
    b.aabb = mesh.compute_aabb().ok_or(BakeError::EmptySurface)?;
    // All tiles share the same vertical voxel lattice. Subtract in binary64
    // before rasterization so the two cell-height offsets remain representable.
    let origin_y = f64::from(b.aabb.min.y);
    let local_y = |y: f32| {
        let local = (f64::from(y) - origin_y) as f32;
        local
            .is_finite()
            .then_some(local)
            .ok_or(BakeError::InvalidSettings)
    };
    b.aabb.min.y = 0.;
    b.aabb.max.y = local_y(b.aabb.max.y)?;
    for vertex in &mut mesh.vertices {
        vertex.y = local_y(vertex.y)?;
    }
    for volume in &mut b.area_volumes {
        volume.min_y = local_y(volume.min_y)?;
        volume.max_y = local_y(volume.max_y)?;
    }
    if b.aabb.max.y / ch > 65000. {
        return Err(BakeError::InvalidSettings);
    }
    let mut cfg = b.build();
    cfg.walkable_height = cfg.walkable_height.max(3);
    if settings.wall_clearance == WallClearanceConvention::SolidBoundary {
        cfg.walkable_radius = 0;
    }
    if !cfg.detail_sample_dist.is_finite() || !cfg.detail_sample_max_error.is_finite() {
        return Err(BakeError::InvalidSettings);
    }
    Ok((mesh, cfg, origin_y))
}

/// One detail triangle and the area of its parent polygon.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Face {
    pub points: [[f64; 3]; 3],
    pub area: NavAreaId,
}

fn voxel(stage: &'static str) -> BakeError {
    BakeError::Voxelization(stage)
}

pub(crate) fn pipeline(
    mesh: &TriMesh,
    c: &Config,
    origin_y: f64,
) -> Result<(CompactHeightfield, Vec<Face>), BakeError> {
    let extent = (c.aabb.max - c.aabb.min) / c.cell_size;
    let [w, h] = [extent.x, extent.z].map(|v| (v + 0.5) as usize);
    // Limit temporary storage to a 24-bit column count and check the
    // dimensions before Recast narrows coordinates and neighbor indices.
    if w <= 2 * c.border_size as usize
        || h <= 2 * c.border_size as usize
        || w > 32767
        || h > 32767
        || w * h > 0xff_ffff
    {
        return Err(BakeError::InvalidSettings);
    }
    // DetailNavmesh squares binary32 edge lengths before dividing by the
    // sample spacing. An infinite length would overflow its sample count.
    let [dx, dz] = [w, h].map(|n| n as f32 * c.cell_size);
    let diagonal_squared = dx * dx + dz * dz;
    let span = (w + h) as f32 * c.cell_size;
    // Recast 1.0.0 still needs a positive distance to build the hull when
    // sampling is disabled. A distance beyond the diagonal gives one segment.
    let distance = if c.detail_sample_dist > 0. {
        c.detail_sample_dist
    } else {
        span
    };
    if !span.is_normal()
        || !diagonal_squared.is_normal()
        || !distance.is_normal()
        || distance <= 0.
        || span / distance >= usize::MAX as f32
    {
        return Err(BakeError::InvalidSettings);
    }
    // Repeated binary32 clipping planes can overflow rerecast's fixed polygon
    // buffer. Check the largest spacing on each axis after any tile rebasing.
    for axis in [0, 2] {
        let limit = c.aabb.min[axis].abs().max(c.aabb.max[axis].abs());
        if limit - limit.next_down() > c.cell_size {
            return Err(BakeError::InvalidSettings);
        }
    }
    let mut field = HeightfieldBuilder {
        aabb: c.aabb,
        cell_size: c.cell_size,
        cell_height: c.cell_height,
    }
    .build()
    .map_err(|_| voxel("heightfield"))?;
    field
        .rasterize_triangles(mesh, c.walkable_climb)
        .map_err(|_| voxel("rasterization"))?;
    field.filter_low_hanging_walkable_obstacles(c.walkable_climb);
    field.filter_ledge_spans(c.walkable_height, c.walkable_climb);
    field.filter_walkable_low_height_spans(c.walkable_height);
    if mesh.indices.len() > 62 {
        for &first in &field.spans {
            let mut span = first;
            let mut layers = 0;
            while let Some(k) = span {
                let s = field.span(k);
                layers += usize::from(s.area.is_walkable());
                if layers > 62 {
                    return Err(voxel("layer count"));
                }
                span = s.next;
            }
        }
    }
    let mut compact = field
        .into_compact(c.walkable_height, c.walkable_climb)
        .map_err(|_| voxel("compact heightfield"))?;
    for volume in c.area_volumes.iter().filter(|v| !v.area.is_walkable()) {
        compact.mark_convex_poly_area(volume);
    }
    if c.walkable_radius > 0 {
        compact.erode_walkable_area(c.walkable_radius)
    }
    // Recast skips removed spans, so no tag can reopen a blocked cell.
    for volume in c.area_volumes.iter().filter(|v| v.area.is_walkable()) {
        compact.mark_convex_poly_area(volume);
    }
    if !compact.areas.iter().any(AreaType::is_walkable) {
        return Ok((compact, vec![]));
    }
    compact.build_distance_field();
    compact
        .build_regions(c.border_size, c.min_region_area, c.merge_region_area)
        .map_err(|_| voxel("regions"))?;
    let contours =
        compact.build_contours(c.max_simplification_error, c.max_edge_len, c.contour_flags);
    let poly = contours
        .into_polygon_mesh(c.max_vertices_per_polygon)
        .map_err(|_| voxel("polygon mesh"))?;
    let detail = DetailNavmesh::new(&poly, &compact, distance, c.detail_sample_max_error)
        .map_err(|_| voxel("detail mesh"))?;
    let mut faces = Vec::new();
    for (i, sub) in detail.meshes.iter().enumerate() {
        let a = poly.areas[i];
        if !a.is_walkable() {
            continue;
        }
        let area = NavAreaId::new(if a == AreaType::DEFAULT_WALKABLE {
            0
        } else {
            a.0 - 1
        })
        .ok_or(voxel("area"))?;
        let start = sub.base_triangle_index as usize;
        for triangle in &detail.triangles[start..start + sub.triangle_count as usize] {
            if triangle.iter().any(|&v| u32::from(v) >= sub.vertex_count) {
                return Err(voxel("detail index"));
            }
            let points = triangle.map(|v| {
                let p = detail.vertices[sub.base_vertex_index as usize + v as usize];
                // Recast adds a cell after rasterizing at the top of the solid
                // span. Express samples relative to the source floor again.
                [
                    f64::from(p.x),
                    origin_y + (f64::from(p.y) - 2. * f64::from(c.cell_height)),
                    f64::from(p.z),
                ]
                .map(zero)
            });
            faces.push(Face { points, area });
        }
    }
    Ok((compact, faces))
}

/// Deduplicate complete XYZ tuples only. Equal XZ projections on different
/// stories never share an index. Reject conflicting incident slivers.
#[derive(Default)]
pub(crate) struct SurfaceBuilder {
    pub vertices: Vec<[f64; 3]>,
    pub triangles: Vec<[u32; 3]>,
    pub areas: Vec<NavAreaId>,
    index: BTreeMap<[u64; 3], u32>,
    edges: BTreeSet<(u32, u32)>,
}
impl SurfaceBuilder {
    pub fn add(&mut self, face: Face, profile: AgentProfile) -> Result<(), BakeError> {
        let mut p = face.points.map(|v| v.map(zero));
        if !walkable_3d(p, profile) {
            return Ok(());
        }
        if orient_2d(p.map(|[x, _, z]| [x, z])) < 0. {
            p.swap(1, 2)
        }
        let mut t = [0; 3];
        for (i, v) in p.into_iter().enumerate() {
            let next = u32::try_from(self.vertices.len()).map_err(|_| BakeError::InvalidSurface)?;
            t[i] = *self.index.entry(v.map(f64::to_bits)).or_insert_with(|| {
                self.vertices.push(v);
                next
            });
        }
        let edges = [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
        if edges.iter().any(|e| self.edges.contains(e)) {
            return Ok(());
        }
        self.edges.extend(edges);
        self.triangles.push(t);
        self.areas.push(face.area);
        Ok(())
    }
    pub fn finish(self, s: &Bake3dSettings) -> Result<RawMesh3d, BakeError> {
        if self.triangles.is_empty() {
            return Err(BakeError::EmptySurface);
        }
        Ok(RawMesh3d {
            vertices: self.vertices,
            triangles: self.triangles,
            areas: self.areas,
            area_costs: s.area_costs,
            profile: s.profile,
            wall_clearance: s.wall_clearance,
        })
    }
}
/// Voxelize the entire soup once and extract the detail triangulation.
/// Coordinates inherit the resolution of the binary32 rasterizer. The
/// returned Y samples are relative to the source datum after compensating
/// for the solid-span and detail-mesh offsets. Use direct heightfields when
/// every original binary64 elevation must be preserved.
pub fn bake_trimesh_3d(
    input: &RawSurface3d,
    settings: &Bake3dSettings,
) -> Result<RawMesh3d, BakeError> {
    let (mesh, mut c, origin_y) = prepare(input, settings)?;
    c.border_size = 0;
    let (_, faces) = pipeline(&mesh, &c, origin_y)?;
    let mut out = SurfaceBuilder::default();
    for face in faces {
        out.add(face, settings.profile)?
    }
    out.finish(settings)
}
/// Slice the standalone detail mesh with source connectivity intact.
pub fn bake_trimesh_3d_to_bundle(
    input: &RawSurface3d,
    settings: &Bake3dSettings,
    grid: TileGridSpec,
) -> Result<CookedBundle3d, BakeError> {
    Ok(bake_trimesh_3d(input, settings)?.compile(grid)?)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn canonical_soup_keeps_exact_winding_and_one_record_per_tag() {
        let eps = 2f32.powi(-60);
        let [a, b, c] = [[-0., 0., 1.], [1., 0., 0.], [1., 0., eps]];
        let wall = [[0., 1., 0.], [1., 0., 0.], [1., eps, 0.]];
        let soup = RawSurface3d {
            triangles: vec![[a, b, c], [c, b, a], [a, c, b], wall],
            areas: Some([7, 7, 1, 7].map(|id| NavAreaId::new(id).unwrap()).to_vec()),
        };
        let (mesh, _, _) = prepare(&soup, &Bake3dSettings::default()).unwrap();
        assert_eq!(
            mesh.area_types,
            [AreaType(2), AreaType(8), AreaType::NOT_WALKABLE]
        );
        for tri in &mesh.indices[..2] {
            let xz = tri.to_array().map(|i| {
                let v = mesh.vertices[i as usize];
                [f64::from(v.x), f64::from(v.z)]
            });
            assert!(orient_2d(xz) < 0.);
            assert!(xz[0][0].is_sign_positive());
        }
    }
}
