//! Each tile owns its detail faces. The overlap supplies compact-span evidence
//! on both sides of a border. Only reciprocal spans can share source indices.
use crate::{
    bake3d::{SurfaceBuilder, pipeline, prepare},
    *,
};
use hodox_cook::{CookedBundle3d, RawMesh3d, walkable_3d};
use rerecast::{CompactHeightfield, Config, RegionId, TriMesh};
use std::collections::{BTreeMap, BTreeSet};

mod heights;
use heights::BorderSamples;

type Point = [f64; 3];
type Coord = [i32; 2];
// Normal axis, grid plane and along-border tile coordinate.
type Line = (usize, i32, i32);
#[derive(Debug)]
struct Border {
    ids: [usize; 2],
    upper: bool,
    // Reciprocal span elevations ordered from the lower to higher tile.
    samples: Vec<Option<[u16; 2]>>,
}
#[derive(Default)]
struct Stitch {
    origin_y: f64,
    vertices: Vec<Point>,
    faces: Vec<([usize; 3], NavAreaId)>,
    lines: BTreeMap<Line, Vec<Border>>,
    splits: BTreeMap<[usize; 2], Vec<usize>>,
    profiles: Vec<([usize; 2], BorderSamples)>,
}

fn bounds(grid: TileGridSpec, coord: Coord) -> [[f64; 2]; 2] {
    core::array::from_fn(|i| {
        [0., 1.].map(|d| zero(grid.origin[i] + (f64::from(coord[i]) + d) * grid.tile_size))
    })
}
fn range(
    grid: TileGridSpec,
    c: &Config,
    axis: usize,
) -> Result<core::ops::RangeInclusive<i32>, BakeError> {
    let origin = grid.origin[axis];
    let size = grid.tile_size;
    if !origin.is_finite() || !size.is_finite() || size <= 0. {
        return Err(BakeError::InvalidSettings);
    }
    let lo = ((f64::from(c.aabb.min[axis * 2]) - origin) / size).floor();
    let hi = ((f64::from(c.aabb.max[axis * 2]) - origin) / size).ceil() - 1.;
    if lo < f64::from(i32::MIN) || hi >= f64::from(i32::MAX) || hi < lo {
        return Err(BakeError::InvalidSettings);
    }
    Ok(lo as i32..=hi as i32)
}
// Split X before Z to preserve lexicographic tile and source face order.
// Keep padded contributors in original soup order, including vertical walls.
fn visit_tiles(
    grid: TileGridSpec,
    mesh: &TriMesh,
    pad: f64,
    [lo, hi]: [Coord; 2],
    candidates: &[usize],
    visit: &mut impl FnMut(Coord, &[usize]) -> Result<(), BakeError>,
) -> Result<(), BakeError> {
    let lower = bounds(grid, lo);
    let upper = bounds(grid, hi);
    let mut active = false;
    let mut nearby = Vec::new();
    for &id in candidates {
        let points = mesh.indices[id].to_array().map(|i| {
            let v = mesh.vertices[i as usize];
            [f64::from(v.x), f64::from(v.z)]
        });
        let separated = |axis: usize| {
            points.iter().all(|p| p[axis] < lower[axis][0] - pad)
                || points.iter().all(|p| p[axis] > upper[axis][1] + pad)
        };
        if (0..2).any(separated) {
            continue;
        }
        nearby.push(id);
        if !active
            && mesh.area_types[id].is_walkable()
            && (0..2).all(|axis| {
                points.iter().any(|p| p[axis] > lower[axis][0])
                    && points.iter().any(|p| p[axis] < upper[axis][1])
            })
        {
            // The box axes overlap. For each clockwise edge, its most
            // interior box corner must also lie strictly to its right.
            active = (0..3).all(|i| {
                let a = points[i];
                let b = points[(i + 1) % 3];
                let x = if b[1] > a[1] {
                    upper[0][1]
                } else {
                    lower[0][0]
                };
                let z = if b[0] < a[0] {
                    upper[1][1]
                } else {
                    lower[1][0]
                };
                hodox_cook::orient_2d([a, b, [x, z]]) < 0.
            });
        }
    }
    if !active {
        return Ok(());
    }
    if lo == hi {
        return visit(lo, &nearby);
    }
    let axis = usize::from(lo[0] == hi[0]);
    let mut left = hi;
    let mut right = lo;
    left[axis] = lo[axis] + (hi[axis].abs_diff(lo[axis]) / 2) as i32;
    right[axis] = left[axis] + 1;
    visit_tiles(grid, mesh, pad, [lo, left], &nearby, visit)?;
    visit_tiles(grid, mesh, pad, [right, hi], &nearby, visit)
}

// Rebase before rasterization. A tile spans exactly n voxels, with the same
// resolution and vertical datum for every independent run.
fn tile_input(
    mesh: &TriMesh,
    config: &Config,
    box_: [[f64; 2]; 2],
    nearby: &[usize],
) -> Result<(TriMesh, Config), BakeError> {
    let mut c = config.clone();
    let pad = f32::from(c.border_size) * c.cell_size;
    let side = f32::from(c.tile_size) * c.cell_size;
    c.aabb.min.x = -pad;
    c.aabb.min.z = -pad;
    c.aabb.max.x = side + pad;
    c.aabb.max.z = side + pad;
    let local_axis = |value: f32, axis: usize| {
        let offset = (f64::from(value) - box_[axis][0]) as f32;
        offset
            .is_finite()
            .then_some(offset)
            .ok_or(BakeError::InvalidSettings)
    };
    for volume in &mut c.area_volumes {
        for p in &mut volume.vertices {
            p.x = local_axis(p.x, 0)?;
            p.y = local_axis(p.y, 1)?;
        }
    }
    let mut local = TriMesh::default();
    for &id in nearby {
        let area = mesh.area_types[id];
        let mut points = mesh.indices[id]
            .to_array()
            .map(|id| mesh.vertices[id as usize]);
        let base = local.vertices.len() as u32;
        for p in &mut points {
            p.x = local_axis(p.x, 0)?;
            p.z = local_axis(p.z, 1)?;
        }
        local.vertices.extend(points);
        local.indices.push([base, base + 1, base + 2].into());
        local.area_types.push(area);
    }
    Ok((local, c))
}

fn witness(
    h: &CompactHeightfield,
    axis: usize,
    upper: bool,
    offset: u16,
    y: f64,
) -> Option<[u16; 2]> {
    let b = h.border_size;
    let outer = if upper { h.width - b - 1 } else { b };
    let (x, z, dir) = if axis == 0 {
        (outer, b + offset, if upper { 2 } else { 0 })
    } else {
        (b + offset, outer, if upper { 1 } else { 3 })
    };
    let cell = h.cell_at(x, z);
    let target = (y - f64::from(h.aabb.min.y)) / f64::from(h.cell_height) + 1.;
    let i = cell.index_range().min_by(|&i, &j| {
        let distance = |k: usize| (f64::from(h.spans[k].y) - target).abs();
        distance(i).total_cmp(&distance(j))
    })?;
    let span = &h.spans[i];
    if !h.areas[i].is_walkable()
        || span.region == RegionId::NONE
        || (f64::from(span.y) - target).abs() > f64::from(h.walkable_climb) + 2.
    {
        return None;
    }
    let (_, _, j) = h.con_indices(x.into(), z.into(), dir, span.con(dir)?);
    let other = &h.spans[j];
    if !h.areas[j].is_walkable()
        || usize::from(other.con((dir + 2) % 4)?) != i - cell.index() as usize
    {
        return None;
    }
    Some(if upper {
        [span.y, other.y]
    } else {
        [other.y, span.y]
    })
}
fn lerp(mut a: Point, b: Point, k: usize, x: f64) -> Point {
    let t = (x - a[k]) / (b[k] - a[k]);
    a[1] = zero(a[1] + (b[1] - a[1]) * t);
    a[k] = x;
    a
}
impl Stitch {
    fn append(
        &mut self,
        grid: TileGridSpec,
        coord: Coord,
        tile: SurfaceBuilder,
        h: &CompactHeightfield,
    ) {
        let limits = bounds(grid, coord);
        let n = h.width - 2 * h.border_size;
        let base = self.vertices.len();
        self.vertices.extend(tile.vertices);
        for (t, area) in tile.triangles.into_iter().zip(tile.areas) {
            let t = t.map(|i| i as usize + base);
            self.faces.push((t, area));
            for side in 0..3 {
                let ids = [t[side], t[(side + 1) % 3]];
                let [a, b] = ids.map(|i| self.vertices[i]);
                for axis in 0..2 {
                    let k = axis * 2;
                    let u = 2 - k;
                    if a[k] != b[k] || !limits[axis].contains(&a[k]) {
                        continue;
                    }
                    let upper = a[k] == limits[axis][1];
                    let line = (axis, coord[axis] + i32::from(upper), coord[1 - axis]);
                    let samples = (0..n)
                        .map(|offset| {
                            let x = limits[1 - axis][0]
                                + (f64::from(offset) + 0.5) * grid.tile_size / f64::from(n);
                            let y = lerp(a, b, u, x.clamp(a[u].min(b[u]), a[u].max(b[u])))[1];
                            witness(h, axis, upper, offset, y - self.origin_y)
                        })
                        .collect();
                    self.lines.entry(line).or_default().push(Border {
                        ids,
                        upper,
                        samples,
                    });
                }
            }
        }
    }
    // Independent simplification may have left different breakpoints on the
    // two sides. Split both sides on the union before pairing sub-intervals.
    fn reconcile(&mut self, grid: TileGridSpec, c: &Config) -> Vec<usize> {
        let mut joins = Vec::new();
        let mut borders = Vec::new();
        for ((axis, _, along), edges) in core::mem::take(&mut self.lines) {
            let k = 2 - 2 * axis;
            let origin = grid.origin[1 - axis] + f64::from(along) * grid.tile_size;
            let mut knots: Vec<_> = edges
                .iter()
                .flat_map(|e| e.ids.map(|i| self.vertices[i][k]))
                .collect();
            let cell = grid.tile_size / f64::from(c.tile_size);
            let mut planes: Vec<_> = (0..=c.tile_size)
                .map(|i| origin + f64::from(i) * cell)
                .collect();
            planes[c.tile_size as usize] =
                grid.origin[1 - axis] + (f64::from(along) + 1.) * grid.tile_size;
            // Split wherever admission changes, including the ends of a wall.
            for edge in &edges {
                for (i, pair) in edge.samples.windows(2).enumerate() {
                    if pair[0].is_some() != pair[1].is_some() {
                        knots.push(planes[i + 1])
                    }
                }
            }
            knots.sort_unstable_by(f64::total_cmp);
            knots.dedup();
            let mut spans = BTreeMap::new();
            for edge in &edges {
                borders.push(edge.ids);
                let mut ids = edge.ids;
                let reversed = self.vertices[ids[0]][k] > self.vertices[ids[1]][k];
                if reversed {
                    ids.reverse()
                }
                let [a, b] = ids.map(|i| self.vertices[i]);
                let mut interior = Vec::new();
                let mut prev = ids[0];
                for (index, &x) in knots.iter().enumerate() {
                    if x <= a[k] || x > b[k] {
                        continue;
                    }
                    let next = if x == b[k] {
                        ids[1]
                    } else {
                        let i = self.vertices.len();
                        self.vertices.push(lerp(a, b, k, x));
                        interior.push(i);
                        i
                    };
                    let lo = self.vertices[prev][k];
                    // Use the same planes as subdivision. Reversing the affine
                    // transform with floor/ceil can include an adjacent wall.
                    let i = planes[1..].partition_point(|&p| p <= lo);
                    let j = planes[..edge.samples.len()].partition_point(|&p| p < x);
                    if i >= j {
                        prev = next;
                        continue;
                    }
                    let samples = &edge.samples[i..j];
                    if samples.iter().all(Option::is_some) {
                        let signature = (index, samples);
                        if let Some((other, opposite)) = spans.remove(&signature) {
                            if opposite != edge.upper {
                                let profile = BorderSamples::capture(
                                    samples,
                                    &planes[i..=j],
                                    [lo, x],
                                    k,
                                    c,
                                    self.origin_y,
                                );
                                joins.push(([prev, next], other, profile))
                            }
                        } else {
                            spans.insert(signature, ([prev, next], edge.upper));
                        }
                    }
                    prev = next;
                }
                if reversed {
                    interior.reverse()
                }
                if !interior.is_empty() {
                    self.splits.insert(edge.ids, interior);
                }
            }
        }
        let mut parent: Vec<_> = (0..self.vertices.len()).collect();
        let mut connected = BTreeSet::new();
        let mut shared = BTreeSet::new();
        for (a, b, profile) in joins {
            if a.iter().zip(b).any(|(&i, j)| {
                (self.vertices[i][1] - self.vertices[j][1]).abs() > f64::from(c.cell_height) * 2.
            }) {
                continue;
            }
            // Weld geometry for indexed connectivity only. Keep both
            // reciprocal height channels before the union loses side identity.
            self.profiles.push((a, profile));
            for [i, j] in [a, b] {
                connected.insert([i.min(j), i.max(j)]);
                shared.extend([i, j]);
            }
            for (i, j) in a.into_iter().zip(b) {
                let i = root(&mut parent, i);
                let j = root(&mut parent, j);
                parent[i.max(j)] = i.min(j);
            }
        }
        // Two adjacent portals can share the two ends of a wall. Preserve
        // a private midpoint so the indexed compiler cannot infer an edge
        // connection from the transitive equivalence of just those ends.
        for edge in borders {
            let interior = self.splits.remove(&edge).unwrap_or_default();
            let mut prev = edge[0];
            let mut cuts = Vec::new();
            for next in interior.into_iter().chain([edge[1]]) {
                if shared.contains(&prev)
                    && shared.contains(&next)
                    && !connected.contains(&[prev.min(next), prev.max(next)])
                {
                    let i = self.vertices.len();
                    let [a, b] = [prev, next].map(|id| self.vertices[id]);
                    self.vertices
                        .push(core::array::from_fn(|k| a[k].midpoint(b[k])));
                    parent.push(i);
                    cuts.push(i);
                }
                if next != edge[1] {
                    cuts.push(next);
                }
                prev = next;
            }
            if !cuts.is_empty() {
                self.splits.insert(edge, cuts);
            }
        }
        for i in 0..parent.len() {
            parent[i] = root(&mut parent, i)
        }
        parent
    }
    fn finish(
        mut self,
        grid: TileGridSpec,
        c: &Config,
        s: &Bake3dSettings,
    ) -> Result<CookedBundle3d, BakeError> {
        let parent = self.reconcile(grid, c);
        let mut triangles = Vec::new();
        let mut areas = Vec::new();
        for (t, area) in self.faces {
            let mut polygon = Vec::new();
            for i in 0..3 {
                polygon.push(t[i]);
                if let Some(extra) = self.splits.get(&[t[i], t[(i + 1) % 3]]) {
                    polygon.extend(extra)
                }
            }
            let mut emit = |tri: [usize; 3], vertices: &[Point]| {
                if walkable_3d(tri.map(|i| vertices[i]), s.profile) {
                    triangles.push(tri.map(|i| i as u32));
                    areas.push(area);
                }
            };
            if polygon.len() == 3 {
                emit(t.map(|i| parent[i]), &self.vertices);
                continue;
            }
            // A center fan retains every collinear subdivision on all sides.
            let center = core::array::from_fn(|axis| {
                t.iter()
                    .map(|&i| self.vertices[parent[i]][axis])
                    .sum::<f64>()
                    / 3.
            });
            let id = self.vertices.len();
            self.vertices.push(center);
            for i in 0..polygon.len() {
                emit(
                    [
                        id,
                        parent[polygon[i]],
                        parent[polygon[(i + 1) % polygon.len()]],
                    ],
                    &self.vertices,
                )
            }
        }
        if self.vertices.len() > u32::MAX as usize {
            return Err(BakeError::InvalidSurface);
        }
        if triangles.is_empty() {
            return Err(BakeError::EmptySurface);
        }
        let mesh = RawMesh3d {
            vertices: self.vertices,
            triangles,
            areas,
            profile: s.profile,
            wall_clearance: s.wall_clearance,
            area_costs: s.area_costs,
        };
        let mut bundle = mesh.compile(grid)?;
        heights::apply(&mut bundle, self.profiles, &parent)?;
        Ok(bundle)
    }
}
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i]
    }
    i
}

/// Bake padded, independently voxelized tiles, match reciprocal compact spans,
/// then compile the reconciled indexed mesh with one global sheet assignment.
/// The horizontal voxel count is rounded to fit an integral number of cells
/// in each tile. Ambiguous span matches stay closed. The vertical resolution
/// and datum are shared across all tiles.
pub fn bake_tiled_3d_to_bundle(
    input: &RawSurface3d,
    settings: &Bake3dSettings,
    grid: TileGridSpec,
) -> Result<CookedBundle3d, BakeError> {
    let (mesh, mut c, origin_y) = prepare(input, settings)?;
    let xs = range(grid, &c, 0)?;
    let zs = range(grid, &c, 1)?;
    let n = (grid.tile_size / f64::from(c.cell_size)).round();
    if !(1.0..=32767.).contains(&n) {
        return Err(BakeError::InvalidSettings);
    }
    let old = c.cell_size;
    c.tile_size = n as u16;
    c.cell_size = (grid.tile_size / n) as f32;
    if !c.cell_size.is_normal() {
        return Err(BakeError::InvalidSettings);
    }
    c.detail_sample_dist *= c.cell_size / old;
    if c.walkable_radius != 0 {
        c.walkable_radius = ((settings.profile.radius() as f32) / c.cell_size).ceil() as u16;
    }
    if c.walkable_radius > 127 {
        return Err(BakeError::InvalidSettings);
    }
    c.border_size = c.walkable_radius + 3;
    let mut stitched = Stitch {
        origin_y,
        ..Default::default()
    };
    let region = [[*xs.start(), *zs.start()], [*xs.end(), *zs.end()]];
    let pad = f64::from(f32::from(c.border_size) * c.cell_size);
    let ids: Vec<_> = (0..mesh.indices.len()).collect();
    visit_tiles(grid, &mesh, pad, region, &ids, &mut |coord, nearby| {
        let limits = bounds(grid, coord);
        if limits
            .iter()
            .any(|b| !b[0].is_finite() || !b[1].is_finite() || b[0] >= b[1])
        {
            return Err(BakeError::InvalidSettings);
        }
        let (local, config) = tile_input(&mesh, &c, limits, nearby)?;
        let (compact, faces) = pipeline(&local, &config, origin_y)?;
        if faces.is_empty() {
            return Ok(());
        }
        if compact.width != c.tile_size + 2 * c.border_size || compact.height != compact.width {
            return Err(BakeError::InvalidSettings);
        }
        let mut tile = SurfaceBuilder::default();
        let side = f64::from(c.cell_size * f32::from(c.tile_size));
        for mut face in faces {
            for p in &mut face.points {
                for (axis, limit) in limits.iter().enumerate() {
                    let value = p[axis * 2];
                    p[axis * 2] = if value <= 0. {
                        limit[0]
                    } else if value >= side {
                        limit[1]
                    } else {
                        // Original contour vertices come from integer voxel
                        // coordinates. Recover those exact knots without
                        // snapping off-grid detail samples by tolerance.
                        let index = (value / f64::from(c.cell_size)).round();
                        let offset = if f64::from(index as f32 * c.cell_size) == value {
                            index * (grid.tile_size / n)
                        } else {
                            grid.tile_size * (value / side)
                        };
                        (limit[0] + offset).min(limit[1])
                    };
                }
            }
            tile.add(face, settings.profile)?;
        }
        stitched.append(grid, coord, tile, &compact);
        Ok(())
    })?;
    stitched.finish(grid, &c, settings)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_wall_between_two_openings_keeps_a_private_edge() {
        let grid = TileGridSpec {
            origin: [0.; 2],
            tile_size: 3.,
        };
        let mut c = rerecast::ConfigBuilder::default().build();
        c.tile_size = 3;
        let mut stitch = Stitch::default();
        // Both neighboring tiles report two portals separated by one wall.
        // The wall endpoints each belong to a different portal.
        for upper in [true, false] {
            let id = stitch.vertices.len();
            stitch.vertices.extend([[3., 0., 0.], [3., 0., 3.]]);
            stitch.lines.entry((0, 1, 0)).or_default().push(Border {
                ids: if upper { [id, id + 1] } else { [id + 1, id] },
                upper,
                samples: vec![Some([1, 1]), None, Some([1, 1])],
            });
        }
        let parents = stitch.reconcile(grid, &c);
        let a = &stitch.splits[&[0, 1]];
        let b = &stitch.splits[&[3, 2]];
        assert_eq!(a.len(), 3);
        assert_eq!(b.len(), 3);
        assert_eq!(parents[a[0]], parents[b[2]]);
        assert_ne!(parents[a[1]], parents[b[1]]);
        assert_eq!(parents[a[2]], parents[b[0]]);
    }
}
