//! Match reciprocal global span pairs before constructing any indexed adjacency.
use super::*;
use heights::BorderSamples;
use hodox_cook::{RawMesh3d, walkable_3d};
use rerecast::{CompactHeightfield, RegionId};
use std::collections::BTreeSet;

type Line = (usize, i64, i32);
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct BorderWitness {
    pub lower_cell: i64,
    pub upper_cell: i64,
}
#[derive(Debug, Clone)]
struct Border {
    ids: [usize; 2],
    upper: bool,
    samples: Arc<[Option<BorderWitness>]>,
}
#[derive(Debug, Clone)]
pub(super) struct BorderEvidence(Vec<(usize, Border)>);
#[derive(Default)]
pub(super) struct Stitch {
    vertices: Vec<Point>,
    faces: Vec<([usize; 3], NavAreaId)>,
    lines: BTreeMap<Line, Vec<Border>>,
    splits: BTreeMap<[usize; 2], Vec<usize>>,
    profiles: Vec<([usize; 2], BorderSamples)>,
}
fn witness(
    h: &CompactHeightfield,
    axis: usize,
    upper: bool,
    offset: u16,
    y: f64,
    frame: TileVerticalFrame,
) -> Option<BorderWitness> {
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
    let [lower, upper] = if upper {
        [span.y, other.y]
    } else {
        [other.y, span.y]
    };
    Some(BorderWitness {
        lower_cell: frame.global(lower)?,
        upper_cell: frame.global(upper)?,
    })
}
fn lerp(mut a: Point, b: Point, k: usize, x: f64) -> Point {
    let t = (x - a[k]) / (b[k] - a[k]);
    a[1] = zero(a[1] + (b[1] - a[1]) * t);
    a[k] = x;
    a
}
impl BorderEvidence {
    pub(super) fn has_width(&self, cells: u16) -> bool {
        self.0
            .iter()
            .all(|(_, edge)| edge.samples.len() == usize::from(cells))
    }

    pub(super) fn capture(
        tile: &LocalSurface,
        limits: Limits,
        cell_size: f64,
        h: &CompactHeightfield,
        frame: TileVerticalFrame,
    ) -> Self {
        let mut edges = Vec::new();
        let n = h.width - 2 * h.border_size;
        for t in &tile.triangles {
            for side in 0..3 {
                let ids = [t[side] as usize, t[(side + 1) % 3] as usize];
                let [a, b] = ids.map(|i| tile.vertices[i]);
                for axis in 0..2 {
                    let k = axis * 2;
                    let u = 2 - k;
                    if a[k] != b[k] || !limits[axis].contains(&a[k]) {
                        continue;
                    }
                    let upper = a[k] == limits[axis][1];
                    let samples = (0..n)
                        .map(|offset| {
                            let x = limits[1 - axis][0] + (f64::from(offset) + 0.5) * cell_size;
                            let y = lerp(a, b, u, x.clamp(a[u].min(b[u]), a[u].max(b[u])))[1];
                            witness(
                                h,
                                axis,
                                upper,
                                offset,
                                y - frame.origin(h.cell_height),
                                frame,
                            )
                        })
                        .collect();
                    edges.push((
                        axis,
                        Border {
                            ids,
                            upper,
                            samples,
                        },
                    ));
                }
            }
        }
        Self(edges)
    }
}
impl Stitch {
    pub(super) fn append(&mut self, coord: TileCoord, tile: &BakedTile3d) {
        let coord = [coord.0, coord.1];
        let base = self.vertices.len();
        let surface = &tile.surface;
        self.vertices.extend(&surface.vertices);
        for (t, &area) in surface.triangles.iter().zip(&surface.areas) {
            self.faces.push((t.map(|i| i as usize + base), area));
        }
        for &(axis, ref edge) in &tile.evidence.0 {
            let line = (
                axis,
                i64::from(coord[axis]) + i64::from(edge.upper),
                coord[1 - axis],
            );
            let ids = edge.ids.map(|i| base + i);
            self.lines.entry(line).or_default().push(Border {
                ids,
                ..edge.clone()
            });
        }
    }
    // Independent simplification may have left different breakpoints on the
    // two sides. Split both sides on the union before pairing sub-intervals.
    fn reconcile(&mut self, grid: TileGridSpec, c: &Config) -> Vec<usize> {
        let mut joins = Vec::new();
        let mut borders = Vec::new();
        for ((axis, _, along), edges) in core::mem::take(&mut self.lines) {
            let k = 2 - 2 * axis;
            let origin = grid.origin[1 - axis] + along as f64 * grid.tile_size;
            let mut knots: Vec<_> = edges
                .iter()
                .flat_map(|e| e.ids.map(|i| self.vertices[i][k]))
                .collect();
            let cell = grid.tile_size / f64::from(c.tile_size);
            let mut planes: Vec<_> = (0..=c.tile_size)
                .map(|i| origin + f64::from(i) * cell)
                .collect();
            planes[c.tile_size as usize] =
                grid.origin[1 - axis] + (along as f64 + 1.) * grid.tile_size;
            // Split where a reciprocal match appears or disappears. Independent
            // rasterization can disagree in a single cell on a voxel plane.
            // Keep matched steps together so both profiles retain their bends.
            for i in 1..usize::from(c.tile_size) {
                let mut forward = BTreeMap::new();
                let mut backward = BTreeMap::new();
                if edges
                    .iter()
                    .any(|edge| match (edge.samples[i - 1], edge.samples[i]) {
                        (None, None) => false,
                        (Some(a), Some(b)) => {
                            forward.insert(a, b).is_some_and(|v| v != b)
                                || backward.insert(b, a).is_some_and(|v| v != a)
                        }
                        _ => true,
                    })
                {
                    knots.push(planes[i]);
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
                                let profile =
                                    BorderSamples::capture(samples, &planes[i..=j], [lo, x], k, c);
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
    pub(super) fn finish(
        mut self,
        grid: TileGridSpec,
        c: &Config,
        s: &Bake3dSettings,
    ) -> Result<Option<CookedBundle3d>, BakeError> {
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
            return Ok(None);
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
        Ok(Some(bundle))
    }
}
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i]
    }
    i
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn replace_rejects_transplanted_products_and_malformed_border_evidence() {
        let source = RawSurface3d {
            triangles: vec![
                [[-4., 0., -4.], [12., 0., 12.], [12., 0., -4.]],
                [[-4., 0., -4.], [-4., 0., 12.], [12., 0., 12.]],
            ],
            areas: None,
        };
        let baker = |cell_size: f32| {
            let settings = Bake3dSettings {
                cell_size,
                min_region_area: 0,
                wall_clearance: WallClearanceConvention::SolidBoundary,
                ..Default::default()
            };
            TiledBaker3d::from_soup(&source, settings, TileGridSpec::origin_zero(8.)).unwrap()
        };
        let fine = baker(0.125);
        let coord = TileCoord(0, 0);
        let result = fine.bake_tile(coord, 1, &[]).unwrap();
        let mut build = TiledBuild3d::new(&fine);
        build.replace(result.clone()).unwrap();
        let expected = build.compile().unwrap().unwrap();
        let coarse = baker(1.).bake_tile(coord, 2, &[]).unwrap();
        assert_eq!(coarse.product().unwrap().border_cells, 8);
        assert_eq!(result.product().unwrap().border_cells, 64);

        // Simulate internal corruption behind the public read-only API. Check
        // each part independently, even when the job envelope is genuine.
        let mut transplanted = result.clone();
        transplanted.product = coarse.product().cloned();
        assert_eq!(build.replace(transplanted), Err(BakeError::SourceMismatch));
        let mut foreign = result.clone();
        foreign.product.as_mut().unwrap().source_fingerprint = coarse.source_fingerprint();
        assert_eq!(build.replace(foreign), Err(BakeError::SourceMismatch));
        let mut wrong_width = result.clone();
        wrong_width.product.as_mut().unwrap().border_cells = 8;
        assert_eq!(build.replace(wrong_width), Err(BakeError::SourceMismatch));
        let mut truncated = result.clone();
        truncated.product.as_mut().unwrap().evidence = coarse.product().unwrap().evidence.clone();
        assert_eq!(build.replace(truncated), Err(BakeError::SourceMismatch));
        let mut misplaced = result;
        misplaced.coord = TileCoord(1, 0);
        assert_eq!(build.replace(misplaced), Err(BakeError::SourceMismatch));
        assert_eq!(build.compile().unwrap(), Some(expected));
    }

    #[test]
    fn coincident_detail_edges_cannot_weld_equal_local_heights_from_different_frames() {
        let grid = TileGridSpec::origin_zero(3.);
        let c = Bake3dSettings::default().config(Some(grid)).unwrap();
        let mut stitch = Stitch::default();
        for (upper, base_cell) in [(true, -1), (false, 0)] {
            let frame = TileVerticalFrame { base_cell };
            let cell = frame.global(1).unwrap();
            let id = stitch.vertices.len();
            stitch.vertices.extend([[3., 0., 0.], [3., 0., 3.]]);
            stitch.lines.entry((0, 1, 0)).or_default().push(Border {
                ids: if upper { [id, id + 1] } else { [id + 1, id] },
                upper,
                samples: vec![
                    Some(BorderWitness {
                        lower_cell: cell,
                        upper_cell: cell
                    });
                    c.tile_size.into()
                ]
                .into(),
            });
        }
        assert_eq!(stitch.reconcile(grid, &c), [0, 1, 2, 3]);
        assert!(stitch.profiles.is_empty());
    }

    #[test]
    fn a_wall_between_two_openings_keeps_a_private_edge() {
        let grid = TileGridSpec {
            origin: [0.; 2],
            tile_size: 3.,
        };
        let mut c = Bake3dSettings::default().config(None).unwrap();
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
                samples: vec![
                    Some(BorderWitness {
                        lower_cell: 1,
                        upper_cell: 1,
                    }),
                    None,
                    Some(BorderWitness {
                        lower_cell: 1,
                        upper_cell: 1,
                    }),
                ]
                .into(),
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
