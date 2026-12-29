//! Clip before quantization. Rounding a ramp in two local binary32 frames
//! can put a shared cell on opposite sides of an integer height threshold.
use super::*;
use rerecast::{AreaType, Heightfield, Span};

pub(super) struct TileInput {
    faces: Vec<([Point; 3], AreaType)>,
}

impl TiledBaker3d {
    pub(super) fn tile_input(
        &self,
        coord: TileCoord,
        limits: Limits,
    ) -> Result<Option<(TileInput, Config, RasterFrame)>, BakeError> {
        let mut c = self.config.clone();
        // Every padded plane uses its owning tile's arithmetic, even when
        // reached from a different tile or a negative coordinate.
        let planes: [Vec<f64>; 2] = core::array::from_fn(|axis| {
            let n = i64::from(c.tile_size);
            let tile = i64::from([coord.0, coord.1][axis]);
            (0..=c.width)
                .map(|i| {
                    let j = i64::from(i) - i64::from(c.border_size);
                    self.grid.origin[axis]
                        + (tile + j.div_euclid(n)) as f64 * self.grid.tile_size
                        + j.rem_euclid(n) as f64 * self.cell_size()
                })
                .collect()
        });
        if planes.iter().any(|p| {
            p.windows(2)
                .any(|w| !w[0].is_finite() || !w[1].is_finite() || w[0] >= w[1])
        }) {
            return Err(BakeError::InvalidSettings);
        }
        let min = planes.each_ref().map(|p| p[0]);
        let max = planes.each_ref().map(|p| p[c.width as usize]);
        let mut ids = Vec::new();
        self.index.visit(min, max, |i| ids.push(i as usize));
        if !ids.iter().any(|&i| {
            self.mesh.area_types[i].is_walkable() && source::overlaps(self.points(i), limits)
        }) {
            return Ok(None);
        }
        ids.sort_unstable();
        let mut faces = Vec::new();
        let mut low = f64::INFINITY;
        let mut high = f64::NEG_INFINITY;
        let mut row = Vec::with_capacity(5);
        let mut polygon = Vec::with_capacity(7);
        for id in ids {
            let tri = self.points(id);
            clip(&tri, 2, min[1], max[1], &mut row);
            clip(&row, 0, min[0], max[0], &mut polygon);
            if polygon.len() < 3 {
                continue;
            }
            for p in &polygon {
                low = low.min(p[1]);
                high = high.max(p[1]);
            }
            faces.push((tri, self.mesh.area_types[id]));
        }
        if faces.is_empty() {
            return Ok(None);
        }
        let vertical = TileVerticalFrame::new(low, high, c.cell_height)?;
        let border = f32::from(c.border_size) * c.cell_size;
        let end = f32::from(c.tile_size) * c.cell_size + border;
        c.aabb.min = [-border, 0., -border].into();
        c.aabb.max = [end, (high - vertical.origin(c.cell_height)) as f32, end].into();
        let frame = RasterFrame {
            origin: limits.map(|p| p[0]),
            planes,
            vertical,
        };
        Ok(Some((TileInput { faces }, c, frame)))
    }
}

// Intersect each edge with a closed slab, preserving XYZ and winding even
// for a vertical wall. Always interpolate in increasing coordinate order.
fn clip(input: &[Point], k: usize, lo: f64, hi: f64, out: &mut Vec<Point>) {
    out.clear();
    if input.len() < 3 {
        return;
    }
    let mut a = input[input.len() - 1];
    for &b in input {
        let (l, r, planes) = if a[k] < b[k] {
            (a, b, [lo, hi])
        } else {
            (b, a, [hi, lo])
        };
        for plane in planes {
            if l[k] < plane && plane < r[k] {
                let t = (plane - l[k]) / (r[k] - l[k]);
                let mut p: Point = core::array::from_fn(|i| l[i] + (r[i] - l[i]) * t);
                p[k] = plane;
                out.push(p);
            }
        }
        if lo <= b[k] && b[k] <= hi {
            out.push(b);
        }
        a = b;
    }
}

fn cells(planes: &[f64], points: &[Point], axis: usize) -> core::ops::Range<usize> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for p in points {
        lo = lo.min(p[axis]);
        hi = hi.max(p[axis]);
    }
    // A vertical wall on a plane belongs to the cell starting there.
    let first = planes[1..].partition_point(|&p| p <= lo);
    let end = planes[..planes.len() - 1].partition_point(|&p| p <= hi);
    first..end
}

impl TileInput {
    pub(super) fn rasterize(
        &self,
        field: &mut Heightfield,
        c: &Config,
        frame: &RasterFrame,
    ) -> Result<(), BakeError> {
        if field.width != c.width || field.height != c.height {
            return Err(BakeError::InvalidSettings);
        }
        let [xs, zs] = &frame.planes;
        let mut row = Vec::with_capacity(5);
        let mut polygon = Vec::with_capacity(7);
        for (tri, area) in &self.faces {
            for z in cells(zs, tri, 2) {
                clip(tri, 2, zs[z], zs[z + 1], &mut row);
                if row.len() < 3 {
                    continue;
                }
                for x in cells(xs, &row, 0) {
                    clip(&row, 0, xs[x], xs[x + 1], &mut polygon);
                    if polygon.len() < 3 {
                        continue;
                    }
                    let mut low = f64::INFINITY;
                    let mut high = f64::NEG_INFINITY;
                    for p in &polygon {
                        low = low.min(p[1]);
                        high = high.max(p[1]);
                    }
                    // Round in the shared phase before subtracting the local base.
                    let step = f64::from(c.cell_height);
                    // An extra row clip can round one ULP below the padded
                    // polygon minimum. The field starts at the padded base.
                    let min = ((low / step).floor() - frame.vertical.base_cell as f64).max(0.);
                    let max =
                        ((high / step).ceil() - frame.vertical.base_cell as f64).max(min + 1.);
                    if max > 65001. {
                        return Err(BakeError::InvalidSettings);
                    }
                    let span = Span {
                        min: min as u16,
                        max: max as u16,
                        area: *area,
                        next: None,
                    };
                    insert(field, z * usize::from(c.width) + x, span, c.walkable_climb);
                }
            }
        }
        Ok(())
    }
}

// Recast's span insertion API is private. Maintain the same sorted, disjoint
// solid runs and area priority for touching surfaces within one climb.
fn insert(field: &mut Heightfield, column: usize, mut span: Span, climb: u16) {
    let mut prev = None;
    let mut link = field.spans[column];
    let spans = &mut field.allocated_spans;
    while let Some(key) = link {
        if spans[key].min > span.max {
            break;
        }
        if spans[key].max < span.min {
            prev = Some(key);
            link = spans[key].next;
            continue;
        }
        let old = spans.remove(key).unwrap();
        link = old.next;
        span.min = span.min.min(old.min);
        span.max = span.max.max(old.max);
        if span.max - old.max <= climb {
            span.area.0 = span.area.0.max(old.area.0);
        }
    }
    span.next = link;
    let key = Some(spans.insert(span));
    if let Some(prev) = prev {
        spans[prev].next = key;
    } else {
        field.spans[column] = key;
    }
}
