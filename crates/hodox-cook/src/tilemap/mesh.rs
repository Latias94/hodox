//! Integer grid decomposition. No comparison of projected points determines topology.
use super::*;

pub(super) type Point = [usize; 2];

#[derive(Default)]
pub(super) struct Mesh {
    pub points: Vec<Point>,
    pub triangles: Vec<[u32; 3]>,
    pub areas: Vec<NavAreaId>,
    pub faces: Vec<LogicalFaceId>,
}
impl Mesh {
    pub fn vertices(&self, xs: &[f64], ys: &[f64]) -> Vec<[f64; 2]> {
        self.points.iter().map(|&[x, y]| [xs[x], ys[y]]).collect()
    }
}

struct Builder<'a> {
    size: Point,
    cells: &'a [Option<NavAreaId>],
    // The second slot separates the two disconnected fans at a saddle.
    corners: Vec<[u32; 2]>,
    mesh: Mesh,
}
impl Builder<'_> {
    fn vertex(&mut self, [x, y]: Point, from_east: bool) -> u32 {
        let [w, h] = self.size;
        let open = |x: usize, y: usize| self.cells[y * w + x].is_some();
        let split = from_east
            && x > 0
            && x < w
            && y > 0
            && y < h
            && open(x - 1, y - 1) == open(x, y)
            && open(x - 1, y) == open(x, y - 1)
            && open(x, y) != open(x - 1, y);
        let index = &mut self.corners[y * (w + 1) + x][usize::from(split)];
        if *index == u32::MAX {
            *index = self.mesh.points.len() as u32;
            self.mesh.points.push([x, y]);
        }
        *index
    }

    fn cell(&mut self, slot: usize, stride: usize, area: NavAreaId) {
        let (x, y) = (slot % self.size[0], slot / self.size[0]);
        let slot = y * stride + x;
        let [a, b, c, d] =
            [[x, y], [x + 1, y], [x + 1, y + 1], [x, y + 1]].map(|p| self.vertex(p, p[0] == x));
        self.mesh.triangles.extend([[a, b, c], [a, c, d]]);
        self.mesh.areas.extend([area; 2]);
        self.mesh
            .faces
            .extend([0, 1].map(|half| LogicalFaceId((2 * slot + half) as u64)));
    }

    fn strip(&mut self, rect: Rect, cuts: &[bool]) {
        let Rect {
            min: [x, y],
            max: [u, v],
            area,
        } = rect;
        // Both chains run from SW to NE. The first and last triangles
        // consume two perimeter edges. Elsewhere alternate one edge at a time.
        // SW/NE contribute one face, SE/NW at most three, straight runs at
        // most three. Four meeting corners thus cost at most 1+3+1+3 faces.
        let stride = self.size[0] + 1;
        let marked = |&[x, y]: &Point| cuts[y * stride + x];
        let right = (x + 1..=u)
            .map(|i| [i, y])
            .chain((y + 1..=v).map(|j| [u, j]))
            .filter(marked);
        let left = (y + 1..=v)
            .map(|j| [x, j])
            .chain((x + 1..=u).map(|i| [i, v]))
            .filter(marked);
        let mut emit = |points: [Point; 3]| {
            // Name geometry independently of rectangle discovery and vertex compaction.
            let mut bytes = [0; 24];
            for (dst, n) in bytes
                .as_chunks_mut::<4>()
                .0
                .iter_mut()
                .zip(points.into_iter().flatten())
            {
                dst.copy_from_slice(&(n as u32).to_le_bytes());
            }
            let hash = blake3::hash(&bytes);
            let id = u64::from_le_bytes(hash.as_bytes()[..8].try_into().unwrap());
            let triangle = points.map(|p| self.vertex(p, p[0] == x));
            self.mesh.triangles.push(triangle);
            self.mesh.areas.push(area);
            self.mesh.faces.push(LogicalFaceId(id));
        };
        let mut chains = right.zip(left);
        let (mut r, mut l) = chains.next().unwrap();
        emit([[x, y], r, l]);
        for (next_r, next_l) in chains {
            emit([r, next_r, l]);
            if next_r != next_l {
                emit([l, next_r, next_l]);
            }
            (r, l) = (next_r, next_l);
        }
        debug_assert_eq!((r, l), ([u, v], [u, v]));
    }
}

#[derive(Clone, Copy)]
struct Rect {
    min: Point,
    max: Point,
    area: NavAreaId,
}

fn dense<T: Clone>(count: usize, value: T) -> Result<Vec<T>> {
    let mut buffer = Vec::new();
    buffer
        .try_reserve_exact(count)
        .map_err(|_| CookError::InvalidGeometry)?;
    buffer.resize(count, value);
    Ok(buffer)
}

fn rectangles([w, h]: Point, cells: &[Option<NavAreaId>]) -> Result<Vec<Rect>> {
    let mut result = Vec::new();
    let mut used = dense(cells.len(), false)?;
    for (slot, &area) in cells.iter().enumerate() {
        let Some(area) = area else { continue };
        if used[slot] {
            continue;
        }
        let (x, y) = (slot % w, slot / w);
        let available = |i: usize, j: usize| !used[j * w + i] && cells[j * w + i] == Some(area);
        let u = (x + 1..w).find(|&i| !available(i, y)).unwrap_or(w);
        let v = (y + 1..h)
            .find(|&j| !(x..u).all(|i| available(i, j)))
            .unwrap_or(h);
        for j in y..v {
            used[j * w + x..j * w + u].fill(true);
        }
        result
            .try_reserve(1)
            .map_err(|_| CookError::InvalidGeometry)?;
        result.push(Rect {
            min: [x, y],
            max: [u, v],
            area,
        });
    }
    Ok(result)
}

fn breakpoints(
    [w, h]: Point,
    [full_w, full_h]: Point,
    rects: &[Rect],
    count: usize,
) -> Result<Vec<bool>> {
    let slot = |[x, y]: Point| y * (w + 1) + x;
    let mut cuts = dense(count, false)?;
    // A partial page has no border witnesses on its implicitly padded sides.
    for x in 0..=w {
        cuts[slot([x, 0])] = true;
        if h == full_h {
            cuts[slot([x, h])] = true;
        }
    }
    for y in 0..=h {
        cuts[slot([0, y])] = true;
        if w == full_w {
            cuts[slot([w, y])] = true;
        }
    }
    for &Rect {
        min: [x, y],
        max: [u, v],
        ..
    } in rects
    {
        for p in [[x, y], [u, y], [u, v], [x, v]] {
            cuts[slot(p)] = true;
        }
    }
    // Propagate T-junctions across opposite sides in both sweep directions.
    // A projected point strictly inside a side can only continue straight
    // or meet an existing corner. No fixed-point iteration is needed.
    let mut order = Vec::new();
    order
        .try_reserve_exact(rects.len())
        .map_err(|_| CookError::InvalidGeometry)?;
    order.extend_from_slice(rects);
    for axis in [0, 1] {
        order.sort_unstable_by_key(|r| r.min[axis]);
        let along = 1 - axis;
        for reverse in [false, true] {
            if reverse {
                order.reverse();
            }
            for r in &order {
                for i in r.min[along] + 1..r.max[along] {
                    let [mut a, mut b] = [r.min, r.max];
                    a[along] = i;
                    b[along] = i;
                    if reverse {
                        core::mem::swap(&mut a, &mut b);
                    }
                    if cuts[slot(a)] {
                        cuts[slot(b)] = true;
                    }
                }
            }
        }
    }
    Ok(cuts)
}

pub(super) fn build(
    size: Point,
    resolution: Point,
    cells: &[Option<NavAreaId>],
    mode: TilemapMeshMode,
) -> Result<Mesh> {
    // At most two triangles per open cell. HODXBN also indexes half-edges in u32.
    if cells.iter().filter(|c| c.is_some()).count() > u32::MAX as usize / 6 {
        return Err(CookError::InvalidGeometry);
    }
    let count = size[0]
        .checked_add(1)
        .and_then(|w| w.checked_mul(size[1].checked_add(1)?))
        .ok_or(CookError::InvalidGeometry)?;
    let corners = dense(count, [u32::MAX; 2])?;
    let mut builder = Builder {
        size,
        cells,
        corners,
        mesh: Mesh::default(),
    };
    match mode {
        TilemapMeshMode::PerCell => {
            for (slot, &area) in cells.iter().enumerate() {
                if let Some(area) = area {
                    builder.cell(slot, resolution[0], area);
                }
            }
        }
        TilemapMeshMode::GreedyRectMerged => {
            let rects = rectangles(size, cells)?;
            let cuts = breakpoints(size, resolution, &rects, count)?;
            for rect in rects {
                builder.strip(rect, &cuts);
            }
        }
    }
    Ok(builder.mesh)
}

#[test]
fn oversized_dense_buffers_fail_before_initialization() {
    assert_eq!(dense(usize::MAX, false), Err(CookError::InvalidGeometry));
    assert_eq!(
        dense(usize::MAX, [u32::MAX; 2]),
        Err(CookError::InvalidGeometry)
    );
}
