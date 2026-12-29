//! Voxelization and detail extraction shared by whole-world and tiled builds.
use crate::*;
use hodox_cook::{CookedBundle3d, RawMesh3d, hodox::spatial::Aabb, orient_2d, walkable_3d};
use rerecast::{AreaType, CompactHeightfield, Config, DetailNavmesh, HeightfieldBuilder, TriMesh};
use std::collections::{BTreeMap, BTreeSet};

/// Winding policy for walkable input faces. Both modes rasterize solid walls.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum FaceSidedness {
    /// Normalize winding to face up before slope testing.
    #[default]
    DoubleSided,
    /// Only a positive Y normal can support a floor.
    UpwardOnly,
}

/// Operation on compact spans in a volume.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AreaModifier3d {
    /// Remove spans before radius erosion.
    Block,
    /// Tag surviving spans after erosion. Later tags win.
    Area(NavAreaId),
}

/// World-space polygonal prism, sampled at cell centers.
#[derive(Debug, Clone, PartialEq)]
pub struct AreaVolume3d {
    /// Perimeter in XZ order, in either winding.
    pub vertices: Vec<[f64; 2]>,
    /// Lowest affected floor height, inclusive.
    pub min_y: f64,
    /// Highest affected floor height, inclusive.
    pub max_y: f64,
    /// Blocking or navigation area assignment.
    pub modifier: AreaModifier3d,
}

impl AreaVolume3d {
    fn valid(&self) -> bool {
        let points = &self.vertices;
        points.len() >= 3
            && points.iter().flatten().all(|x| x.is_finite())
            && self.min_y.is_finite()
            && self.max_y.is_finite()
            && self.min_y <= self.max_y
            && points[1..].windows(2).any(|p| {
                let area = orient_2d([points[0], p[0], p[1]]);
                area.is_finite() && area != 0.
            })
    }
}

/// Explicit sampling and profile settings for offline voxel builds.
#[derive(Debug, Clone, PartialEq)]
pub struct Bake3dSettings {
    /// Authoritative radius, height, climb and slope.
    pub profile: AgentProfile,
    /// Radius erosion runs only for `ErodedAgentCenter`.
    pub wall_clearance: WallClearanceConvention,
    /// Positive cost per traversal area.
    pub area_costs: [f64; AREA_COUNT],
    /// How to interpret triangle winding.
    pub face_sidedness: FaceSidedness,
    /// Horizontal spacing in world units. Tiled builds fit an integral cell count.
    pub cell_size: f32,
    /// Vertical spacing in world units. Height must occupy 3..=255 cells and climb at most 255.
    pub cell_height: f32,
    /// Minimum isolated region size in cells (already an area).
    pub min_region_area: u16,
    /// Merge regions below this cell count when possible.
    pub merge_region_area: u16,
    /// Contour edge limit in horizontal cells (0..=255). Zero disables subdivision.
    pub max_edge_len: u16,
    /// Contour deviation in horizontal cells.
    pub max_simplification_error: f32,
    /// Detail spacing in horizontal cells. Values below 0.9 disable sampling.
    pub detail_sample_dist: f32,
    /// Detail elevation tolerance in vertical cells.
    pub detail_sample_max_error: f32,
    /// Ordered world-space modifiers. Blocking always wins.
    pub area_volumes: Vec<AreaVolume3d>,
}
impl Default for Bake3dSettings {
    fn default() -> Self {
        Self {
            profile: AgentProfile::humanoid_default(),
            wall_clearance: WallClearanceConvention::ErodedAgentCenter,
            area_costs: [1.; AREA_COUNT],
            face_sidedness: FaceSidedness::DoubleSided,
            cell_size: 0.125,
            cell_height: 0.0625,
            min_region_area: 64,
            merge_region_area: 400,
            max_edge_len: 24,
            max_simplification_error: 1.3,
            detail_sample_dist: 6.,
            detail_sample_max_error: 1.,
            area_volumes: Vec::new(),
        }
    }
}
impl Bake3dSettings {
    pub(crate) fn config(&self, grid: Option<TileGridSpec>) -> Result<Config, BakeError> {
        check_costs(&self.area_costs).map_err(|_| BakeError::InvalidSettings)?;
        let sampling = [
            self.max_simplification_error,
            self.detail_sample_dist,
            self.detail_sample_max_error,
        ];
        let spacing = [self.cell_size, self.cell_height];
        // rerecast 1.0 squares the maximum edge length in u16.
        if !spacing.into_iter().all(|v| v.is_normal() && v > 0.)
            || !sampling.into_iter().all(|v| v.is_finite() && v >= 0.)
            || self.max_simplification_error > u16::MAX as f32
            || self.max_edge_len.checked_mul(self.max_edge_len).is_none()
            || !self.area_volumes.iter().all(AreaVolume3d::valid)
        {
            return Err(BakeError::InvalidSettings);
        }
        let (tile_size, spacing) = if let Some(g) = grid {
            let n = (g.tile_size / f64::from(self.cell_size)).round();
            if !g.origin.into_iter().all(f64::is_finite) || !(1.0..=32767.0).contains(&n) {
                return Err(BakeError::InvalidSettings);
            }
            (n as u16, g.tile_size / n)
        } else {
            (0, f64::from(self.cell_size))
        };
        let cell_size = spacing as f32;
        let cell_height = self.cell_height;
        let vertical = f64::from(cell_height);
        let p = self.profile;
        // Division can round a value just across a threshold to an integer.
        // Check the represented clearance before narrowing to Recast units.
        let clearance = |distance: f64, step: f64| {
            let cells = (distance / step).ceil();
            if cells * step < distance {
                cells + 1.
            } else {
                cells
            }
        };
        let height = clearance(p.height(), vertical);
        let mut climb = (p.max_climb() / vertical).floor();
        if climb * vertical > p.max_climb() {
            climb -= 1.;
        }
        let radius = match self.wall_clearance {
            WallClearanceConvention::SolidBoundary => 0.,
            WallClearanceConvention::ErodedAgentCenter => clearance(p.radius(), spacing),
        };
        let dist = if self.detail_sample_dist < 0.9 {
            0.
        } else {
            cell_size * self.detail_sample_dist
        };
        let error = cell_height * self.detail_sample_max_error;
        if !cell_size.is_normal()
            || !(3.0..=255.0).contains(&height)
            || !(0.0..=255.0).contains(&climb)
            || !(0.0..=127.0).contains(&radius)
            || !dist.is_finite()
            || (self.detail_sample_dist >= 0.9 && !dist.is_normal())
            || (self.wall_clearance == WallClearanceConvention::ErodedAgentCenter && radius == 0.)
            || !(error * error).is_finite()
        {
            return Err(BakeError::InvalidSettings);
        }
        let border_size = if grid.is_some() { radius as u16 + 3 } else { 0 };
        let width = tile_size + 2 * border_size;
        if u32::from(width).pow(2) > 0xff_ffff {
            return Err(BakeError::InvalidSettings);
        }
        Ok(Config {
            cell_size,
            cell_height,
            tile_size,
            border_size,
            width,
            height: width,
            aabb: Default::default(),
            walkable_slope_angle: p.max_slope_rad().min(core::f64::consts::FRAC_PI_2) as f32,
            walkable_height: height as u16,
            walkable_climb: climb as u16,
            walkable_radius: radius as u16,
            min_region_area: self.min_region_area,
            merge_region_area: self.merge_region_area,
            max_edge_len: self.max_edge_len,
            max_simplification_error: self.max_simplification_error,
            detail_sample_dist: dist,
            detail_sample_max_error: error,
            max_vertices_per_polygon: 6,
            contour_flags: Default::default(),
            area_volumes: Vec::new(),
        })
    }
}

/// Triangle soup in world XYZ. Vertical faces remain solid obstacles.
#[derive(Debug, Clone, Default)]
pub struct RawSurface3d {
    /// Three world positions per input face.
    pub triangles: Vec<[[f32; 3]; 3]>,
    /// Optional per-face navigation area, defaulting to zero.
    pub areas: Option<Vec<NavAreaId>>,
}

pub(crate) fn encode_area(area: NavAreaId) -> AreaType {
    AreaType(1 + area.index() as u8)
}

#[derive(Debug)]
pub(crate) struct PreparedMesh {
    pub vertices: Vec<[f64; 3]>,
    pub faces: Vec<PreparedFace>,
}

#[derive(Debug)]
pub(crate) struct PreparedFace {
    pub indices: [u32; 3],
    pub tag: NavAreaId,
    pub area: AreaType,
}

impl PreparedMesh {
    pub fn points(&self, face: &PreparedFace) -> [[f64; 3]; 3] {
        face.indices.map(|i| self.vertices[i as usize])
    }
}

/// Normalize input order once. Keep indexed vertices shared across faces and
/// retain the source tags even for faces excluded by winding or slope.
pub(crate) fn prepare(
    input: IndexedSurface3d,
    settings: &Bake3dSettings,
) -> Result<PreparedMesh, BakeError> {
    let n = input.triangles.len();
    let mut vertices = input.vertices;
    if input.areas.as_ref().is_some_and(|a| a.len() != n) || vertices.len() > u32::MAX as usize {
        return Err(BakeError::InvalidSurface);
    }
    for x in vertices.iter_mut().flatten() {
        if !x.is_finite() {
            return Err(BakeError::InvalidSurface);
        }
        *x = zero(*x);
    }
    let point = |i: u32| vertices[i as usize];
    let compare = |a: &u32, b: &u32| point(*a).partial_cmp(&point(*b)).unwrap();
    let mut faces = Vec::with_capacity(n);
    for (i, mut tri) in input.triangles.into_iter().enumerate() {
        if tri.iter().any(|&v| v as usize >= vertices.len()) {
            return Err(BakeError::InvalidSurface);
        }
        match settings.face_sidedness {
            FaceSidedness::DoubleSided => tri.sort_unstable_by(compare),
            FaceSidedness::UpwardOnly => {
                let first = (0..3).min_by(|&a, &b| compare(&tri[a], &tri[b])).unwrap();
                tri.rotate_left(first);
            }
        }
        let points = tri.map(point);
        let xz = orient_2d(points.map(|[x, _, z]| [x, z]));
        if xz == 0.
            && orient_2d(points.map(|[x, y, _]| [x, y])) == 0.
            && orient_2d(points.map(|[_, y, z]| [y, z])) == 0.
        {
            continue;
        }
        if xz > 0. && settings.face_sidedness == FaceSidedness::DoubleSided {
            tri.swap(1, 2);
        }
        let area = input
            .areas
            .as_ref()
            .map_or(NavAreaId::new(0).unwrap(), |a| a[i]);
        faces.push((tri, area));
    }
    // Coincident spans merge in insertion order. Never sort on vertex IDs.
    let order = |(a, left): &([u32; 3], NavAreaId), (b, right): &([u32; 3], NavAreaId)| {
        a.map(point)
            .partial_cmp(&b.map(point))
            .unwrap()
            .then(left.index().cmp(&right.index()))
    };
    faces.sort_unstable_by(order);
    faces.dedup_by(|a, b| order(a, b).is_eq());
    let faces = faces
        .into_iter()
        .map(|(indices, tag)| {
            let points = indices.map(point);
            // The Y component of the normal is the negative XZ determinant.
            // Double-sided faces have already been normalized to face up.
            let upward = orient_2d(points.map(|[x, _, z]| [x, z])) < 0.;
            let area = if upward && walkable_3d(points, settings.profile) {
                encode_area(tag)
            } else {
                AreaType::NOT_WALKABLE
            };
            PreparedFace { indices, tag, area }
        })
        .collect();
    Ok(PreparedMesh { vertices, faces })
}

/// Horizontal origin of the unpadded raster and its actual world spacing.
pub(crate) struct RasterFrame {
    pub origin: [f64; 2],
    pub planes: [Vec<f64>; 2],
    pub vertical: TileVerticalFrame,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct TileVerticalFrame {
    pub base_cell: i64,
}
impl TileVerticalFrame {
    pub fn new(low: f64, high: f64, ch: f32) -> Result<Self, BakeError> {
        let step = f64::from(ch);
        let base = (low / step).floor();
        // Reject unrepresentable cell IDs and coordinates too coarse to
        // distinguish neighboring floors. Reserve headroom for compact spans.
        if !(i64::MIN as f64..i64::MAX as f64).contains(&base)
            || base.abs() + f64::from(u16::MAX) >= (1u64 << 53) as f64
            || high / step - base > 65000.
        {
            return Err(BakeError::InvalidSettings);
        }
        let base_cell = base as i64;
        base_cell
            .checked_add(i64::from(u16::MAX))
            .ok_or(BakeError::InvalidSettings)?;
        Ok(Self { base_cell })
    }
    pub fn origin(self, ch: f32) -> f64 {
        self.base_cell as f64 * f64::from(ch)
    }
    pub fn global(self, y: u16) -> Option<i64> {
        self.base_cell.checked_add(i64::from(y))
    }
}

impl RasterFrame {
    fn modify(
        &self,
        h: &mut CompactHeightfield,
        c: &Config,
        s: &Bake3dSettings,
        obstacles: &[&dyn VoxelObstacle3d],
    ) {
        let origin_y = self.vertical.origin(h.cell_height);
        let plane = |axis: usize, i: u16| {
            if c.tile_size == 0 {
                self.origin[axis] + f64::from(i) * f64::from(c.cell_size)
            } else {
                self.planes[axis][i as usize]
            }
        };
        let step = f64::from(h.cell_height);
        let volumes = s
            .area_volumes
            .iter()
            .map(|v| {
                let ring: Vec<_> = v
                    .vertices
                    .iter()
                    .map(|p| [p[0] - self.origin[0], p[1] - self.origin[1]])
                    .collect();
                (ring, v.min_y - origin_y, v.max_y - origin_y, v.modifier)
            })
            .collect::<Vec<_>>();
        let obstacles = obstacles
            .iter()
            .map(|o| (o.bounds(), o))
            .collect::<Vec<_>>();
        for block in [true, false] {
            if !block && c.walkable_radius > 0 {
                h.erode_walkable_area(c.walkable_radius);
            }
            if volumes.is_empty() && (!block || obstacles.is_empty()) {
                continue;
            }
            for z in 0..h.height {
                for x in 0..h.width {
                    let [x0, x1] = [plane(0, x), plane(0, x + 1)];
                    let [z0, z1] = [plane(1, z), plane(1, z + 1)];
                    let center = [
                        (x0 - self.origin[0]).midpoint(x1 - self.origin[0]),
                        (z0 - self.origin[1]).midpoint(z1 - self.origin[1]),
                    ];
                    for i in h.cell_at(x, z).index_range() {
                        if !h.areas[i].is_walkable() {
                            continue;
                        }
                        let y = (f64::from(h.spans[i].y) - 1.) * step;
                        if block && !obstacles.is_empty() {
                            // The frame constructor reserved the full u16 span range.
                            let global = self.vertical.base_cell + i64::from(h.spans[i].y);
                            let world_y = (global as f64 - 1.) * step;
                            let column = Aabb {
                                min: [x0, world_y - step, z0],
                                max: [x1, world_y + s.profile.height(), z1],
                            };
                            if obstacles.iter().any(|(b, o)| {
                                b.overlaps(column.min, column.max) && o.intersects_box(column)
                            }) {
                                h.areas[i] = AreaType::NOT_WALKABLE;
                                continue;
                            }
                        }
                        for (ring, lo, hi, modifier) in &volumes {
                            if block != (*modifier == AreaModifier3d::Block)
                                || y < *lo
                                || y > *hi
                                || !inside(center, ring)
                            {
                                continue;
                            }
                            h.areas[i] = match modifier {
                                AreaModifier3d::Block => AreaType::NOT_WALKABLE,
                                AreaModifier3d::Area(area) => encode_area(*area),
                            };
                        }
                    }
                }
            }
        }
    }
}

fn inside([x, z]: [f64; 2], ring: &[[f64; 2]]) -> bool {
    let mut inside = false;
    let mut a = ring[ring.len() - 1];
    for &b in ring {
        if (a[1] > z) != (b[1] > z) && x < (b[0] - a[0]) * ((z - a[1]) / (b[1] - a[1])) + a[0] {
            inside = !inside;
        }
        a = b;
    }
    inside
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
    rasterize: impl FnOnce(&mut rerecast::Heightfield) -> Result<(), BakeError>,
    c: &Config,
    frame: &RasterFrame,
    settings: &Bake3dSettings,
    obstacles: &[&dyn VoxelObstacle3d],
) -> Result<(CompactHeightfield, Vec<Face>), BakeError> {
    let origin_y = frame.vertical.origin(c.cell_height);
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
    rasterize(&mut field)?;
    if settings.face_sidedness == FaceSidedness::DoubleSided {
        field.filter_low_hanging_walkable_obstacles(c.walkable_climb);
    }
    field.filter_ledge_spans(c.walkable_height, c.walkable_climb);
    field.filter_walkable_low_height_spans(c.walkable_height);
    {
        // Compact cells store 24-bit offsets and six-bit neighbor indices.
        let mut total = 0usize;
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
            total += layers;
            if total > 0xff_ffff {
                return Err(voxel("span count"));
            }
        }
    }
    let mut compact = field
        .into_compact(c.walkable_height, c.walkable_climb)
        .map_err(|_| voxel("compact heightfield"))?;
    frame.modify(&mut compact, c, settings, obstacles);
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
        let area = NavAreaId::new(a.0 - 1).ok_or(voxel("area"))?;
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
    let mut c = settings.config(None)?;
    let source = prepare(IndexedSurface3d::from_soup(input)?, settings)?;
    if !source.faces.iter().any(|f| f.area.is_walkable()) {
        return Err(BakeError::EmptySurface);
    }
    // Unreferenced vertices from degenerate faces do not affect the raster bounds.
    let mut bounds = Aabb::empty();
    for face in &source.faces {
        for point in source.points(face) {
            bounds.include(Aabb {
                min: point,
                max: point,
            });
        }
    }
    let vertical = TileVerticalFrame::new(bounds.min[1], bounds.max[1], c.cell_height)?;
    let origin_y = vertical.origin(c.cell_height);
    let local = |[x, y, z]: [f64; 3]| [x as f32, (y - origin_y) as f32, z as f32];
    c.aabb.min = local(bounds.min).into();
    c.aabb.min.y = 0.;
    c.aabb.max = local(bounds.max).into();
    // Only the standalone binary32 soup uses Recast's triangle rasterizer.
    let mesh = TriMesh {
        vertices: source
            .vertices
            .into_iter()
            .map(|p| local(p).into())
            .collect(),
        indices: source.faces.iter().map(|f| f.indices.into()).collect(),
        area_types: source.faces.iter().map(|f| f.area).collect(),
    };
    let frame = RasterFrame {
        origin: [c.aabb.min.x.into(), c.aabb.min.z.into()],
        planes: Default::default(),
        vertical,
    };
    let rasterize = |field: &mut rerecast::Heightfield| {
        field
            .rasterize_triangles(&mesh, c.walkable_climb)
            .map_err(|_| voxel("rasterization"))
    };
    let (_, faces) = pipeline(rasterize, &c, &frame, settings, &[])?;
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
    fn profile_quantization_preserves_binary64_clearance_and_climb() {
        let s = Bake3dSettings {
            profile: AgentProfile::new(0.3750000001, 1.5000000001, 0.249999999, 1.).unwrap(),
            cell_height: 0.0625,
            cell_size: 0.125,
            ..Default::default()
        };
        for grid in [None, Some(TileGridSpec::origin_zero(1.))] {
            let c = s.config(grid).unwrap();
            assert_eq!(
                (c.walkable_height, c.walkable_climb, c.walkable_radius),
                (25, 3, 4)
            );
        }
    }

    #[test]
    fn aligned_radius_survives_division_rounding_to_an_integer() {
        let grid = TileGridSpec::origin_zero(0.502);
        let spacing = grid.tile_size / 4.;
        let radius = (5. * spacing).next_up();
        assert_eq!(radius / spacing, 5.);
        let s = Bake3dSettings {
            profile: AgentProfile::new(radius, 1.75, 0.25, 1.).unwrap(),
            ..Default::default()
        };
        let c = s.config(Some(grid)).unwrap();
        assert_eq!((c.tile_size, c.walkable_radius, c.border_size), (4, 6, 9));
    }

    #[test]
    fn typed_voxel_knobs_are_scaled_once_after_tile_alignment() {
        let s = Bake3dSettings {
            profile: AgentProfile::new(0.375, 1.8125, 0.1, 1.).unwrap(),
            cell_size: 0.2,
            cell_height: 0.0625,
            min_region_area: 11,
            merge_region_area: 79,
            max_edge_len: 18,
            max_simplification_error: 0.25,
            detail_sample_dist: 2.,
            detail_sample_max_error: 3.,
            ..Default::default()
        };
        let c = s.config(Some(TileGridSpec::origin_zero(5.25))).unwrap();
        assert_eq!(
            (
                c.tile_size,
                c.walkable_height,
                c.walkable_climb,
                c.walkable_radius
            ),
            (26, 29, 1, 2)
        );
        assert_eq!(
            (c.min_region_area, c.merge_region_area, c.max_edge_len),
            (11, 79, 18)
        );
        assert_eq!(c.max_simplification_error, 0.25);
        assert_eq!(c.detail_sample_dist, 2. * (5.25 / 26.));
        assert_eq!(c.detail_sample_max_error, 0.1875);
    }

    #[test]
    fn canonical_soup_keeps_exact_winding_and_one_record_per_tag() {
        let eps = 2f32.powi(-60);
        let [a, b, c] = [[-0., 0., 1.], [1., 0., 0.], [1., 0., eps]];
        let wall = [[0., 1., 0.], [1., 0., 0.], [1., eps, 0.]];
        let soup = RawSurface3d {
            triangles: vec![[a, b, c], [c, b, a], [a, c, b], wall],
            areas: Some([7, 7, 1, 7].map(|id| NavAreaId::new(id).unwrap()).to_vec()),
        };
        let s = Bake3dSettings::default();
        let mesh = prepare(IndexedSurface3d::from_soup(&soup).unwrap(), &s).unwrap();
        assert_eq!(
            mesh.faces.iter().map(|f| f.area).collect::<Vec<_>>(),
            [AreaType(2), AreaType(8), AreaType::NOT_WALKABLE]
        );
        for face in &mesh.faces[..2] {
            let xz = mesh.points(face).map(|[x, _, z]| [x, z]);
            assert!(orient_2d(xz) < 0.);
            assert!(xz[0][0].is_sign_positive());
        }
    }
}
