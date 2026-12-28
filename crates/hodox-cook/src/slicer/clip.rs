use super::*;

#[derive(Clone, Copy, Debug)]
pub(super) struct Vertex {
    pub(super) p: [f64; 3],
    pub(super) source: u64,
}
#[derive(Default)]
pub(super) struct Cuts {
    // Count both sweeps across the entire build, including repeated visits
    // to an existing tile. Each strip introduces at most two intersections.
    strips: usize,
    // A shared source edge may be visited in opposite directions and after
    // different earlier cuts. Always interpolate on the unsplit source edge.
    edges: BTreeMap<(u64, usize, i32), Vertex>,
    pub(super) corners: BTreeMap<(u64, i32), Vertex>,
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
            if axis != 1 || ends[0].p[0] != ends[1].p[0] {
                return Err(CookError::InvalidGeometry);
            }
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
pub(super) fn strips<const D: usize>(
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
    // Bound the temporary polygon lists before allocating even the first
    // cut. Compare against actual grid planes, including on-plane maxima.
    const MAX_SPAN: i64 = 1 << 16;
    const MAX_STRIPS: usize = 1 << 21;
    let available = MAX_SPAN.min((MAX_STRIPS - cuts.strips) as i64);
    if available == 0 || max > grid.plane(axis, i64::from(i) + available) {
        return Err(CookError::InvalidGeometry);
    }
    let mut result = Vec::new();
    loop {
        cuts.strips += 1;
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
                if axis == 0 {
                    verify_second_sweep(vertices, grid, cut)?;
                }
                left.push(cut);
                right.push(cut);
            }
        }
        // The plane is strictly inside the projected range, so convexity
        // guarantees two distinct exact endpoints, even at a vertex cut.
        let mut endpoints = left.iter().filter(|v| v.p[k] == line);
        match (endpoints.next(), endpoints.next(), endpoints.next()) {
            (Some(a), Some(b), None) if a.p[2 - k] != b.p[2 - k] => {}
            _ => return Err(CookError::InvalidGeometry),
        }
        result.push((i, left));
        poly = right;
        i = next;
    }
    Ok(result)
}

// Before the second sweep, compare each rounded first-sweep intersection
// with its two enclosing grid planes. The signed determinant at the grid
// corner gives the exact side of the rational intersection, including
// equality. A false on-plane endpoint could otherwise suppress a whole cut.
fn verify_second_sweep<const D: usize>(
    vertices: &[[f64; D]],
    grid: TileGridSpec,
    cut: Vertex,
) -> Result<()> {
    let [mut a, mut b] =
        [(cut.source >> 32) as u32, cut.source as u32].map(|id| plane(xyz(vertices[id as usize])));
    if a.x > b.x {
        core::mem::swap(&mut a, &mut b);
    }
    let z = cut.p[2];
    let index = if z == grid.plane(1, i64::from(i32::MAX) + 1) {
        i32::MAX
    } else {
        grid.locate(1, z)?
    };
    for i in [i64::from(index), i64::from(index) + 1] {
        let line = grid.plane(1, i);
        let side = orient(a, b, DVec2::new(cut.p[0], line));
        if side.partial_cmp(&0.) != line.partial_cmp(&z) {
            return Err(CookError::InvalidGeometry);
        }
    }
    Ok(())
}
