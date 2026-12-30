//! Integer grid decomposition. No comparison of projected points determines topology.
use super::*;
use alloc::collections::BTreeSet;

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
    corners: BTreeMap<(Point, bool), u32>,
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
        *self.corners.entry(([x, y], split)).or_insert_with(|| {
            let index = self.mesh.points.len() as u32;
            self.mesh.points.push([x, y]);
            index
        })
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

    fn strip(&mut self, rect: Rect, cuts: &BTreeSet<Point>) {
        let Rect {
            min: [x, y],
            max: [u, v],
            area,
        } = rect;
        // Both chains run from SW to NE. The first and last triangles
        // consume two perimeter edges. Elsewhere alternate one edge at a time.
        // SW/NE contribute one face, SE/NW at most three, straight runs at
        // most three. Four meeting corners thus cost at most 1+3+1+3 faces.
        let right: Vec<_> = (x + 1..=u)
            .map(|i| [i, y])
            .chain((y + 1..=v).map(|j| [u, j]))
            .filter(|p| cuts.contains(p))
            .collect();
        let left: Vec<_> = (y + 1..=v)
            .map(|j| [x, j])
            .chain((x + 1..=u).map(|i| [i, v]))
            .filter(|p| cuts.contains(p))
            .collect();
        debug_assert_eq!(right.len(), left.len());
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
        emit([[x, y], right[0], left[0]]);
        for i in 1..right.len() {
            emit([right[i - 1], right[i], left[i - 1]]);
            if i + 1 < right.len() {
                emit([left[i - 1], right[i], left[i]]);
            }
        }
    }
}

#[derive(Clone, Copy)]
struct Rect {
    min: Point,
    max: Point,
    area: NavAreaId,
}

fn rectangles([w, h]: Point, cells: &[Option<NavAreaId>]) -> Vec<Rect> {
    let mut result = Vec::new();
    let mut used = vec![false; cells.len()];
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
        result.push(Rect {
            min: [x, y],
            max: [u, v],
            area,
        });
    }
    result
}

fn breakpoints([w, h]: Point, [full_w, full_h]: Point, rects: &[Rect]) -> BTreeSet<Point> {
    let mut cuts = BTreeSet::new();
    for x in 0..=w {
        cuts.extend([[x, 0], [x, full_h]]);
    }
    for y in 0..=h {
        cuts.extend([[0, y], [full_w, y]]);
    }
    for &Rect {
        min: [x, y],
        max: [u, v],
        ..
    } in rects
    {
        cuts.extend([[x, y], [u, y], [u, v], [x, v]]);
    }
    // Propagate T-junctions across opposite sides in both sweep directions.
    // A projected point strictly inside a side can only continue straight
    // or meet an existing corner. No fixed-point iteration is needed.
    let mut order = rects.to_vec();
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
                    if cuts.contains(&a) {
                        cuts.insert(b);
                    }
                }
            }
        }
    }
    cuts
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
    let mut builder = Builder {
        size,
        cells,
        corners: BTreeMap::new(),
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
            let rects = rectangles(size, cells);
            let cuts = breakpoints(size, resolution, &rects);
            for rect in rects {
                builder.strip(rect, &cuts);
            }
        }
    }
    Ok(builder.mesh)
}
