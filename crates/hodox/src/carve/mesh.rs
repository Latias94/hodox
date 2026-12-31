use super::{
    CarveError, CarveResult,
    planar::{self, Line, Point, Polygon},
    scene::Parent,
};
use alloc::{
    collections::{BTreeMap, BTreeSet},
    vec::Vec,
};
use verim::DVec2;

pub(super) struct Mesh {
    pub points: Vec<Point>,
    pub incidence: Vec<u8>,
    pub triangles: Vec<[usize; 3]>,
}

fn order_along<'a>(
    from: &Point,
    to: &Point,
    points: impl Iterator<Item = &'a Point>,
    limit: usize,
) -> CarveResult<Vec<&'a Point>> {
    let axis = usize::from(from[0] == to[0]);
    let forward = from[axis].compare(&to[axis], limit)?;
    let line = Line::side(from, to, limit)?;
    let mut split: Vec<&Point> = Vec::new();
    for candidate in points {
        if candidate == to
            || !planar::between(&candidate[axis], &from[axis], &to[axis], limit)?
            || line.side_sign(candidate, limit)? != 0
        {
            continue;
        }
        split.push(candidate);
    }
    crate::geometry::try_sort_by(&mut split, |a, b| {
        let order = a[axis].compare(&b[axis], limit)?;
        Ok(if forward.is_lt() {
            order
        } else {
            order.reverse()
        })
    })?;
    Ok(split)
}

fn triangulate(
    points: &[Point],
    mut ring: Vec<usize>,
    triangles: &mut Vec<[usize; 3]>,
    max_faces: usize,
    limit: usize,
) -> CarveResult<()> {
    if ring.len() < 3 {
        return Err(CarveError::PrecisionLoss);
    }
    if triangles.len().saturating_add(ring.len() - 2) > max_faces {
        return Err(CarveError::BudgetExceeded);
    }
    while ring.len() > 3 {
        let len = ring.len();
        let mut ear = None;
        'ears: for (index, &vertex) in ring.iter().enumerate() {
            let left = ring[(index + len - 1) % len];
            let right = ring[(index + 1) % len];
            let [a, b, c] = [left, vertex, right].map(|i| &points[i]);
            let ab = Line::side(a, b, limit)?;
            if ab.side_sign(c, limit)? <= 0 {
                continue;
            }
            let ca = Line::side(c, a, limit)?;
            let bc = Line::side(b, c, limit)?;
            // A boundary star can be concave. Points on the diagonal also
            // disqualify an ear, preserving all retained edge constraints.
            for &other in &ring {
                if other == left || other == vertex || other == right {
                    continue;
                }
                let p = &points[other];
                if ca.side_sign(p, limit)? >= 0
                    && ab.side_sign(p, limit)? >= 0
                    && bc.side_sign(p, limit)? >= 0
                {
                    continue 'ears;
                }
            }
            ear = Some((index, [left, vertex, right]));
            break;
        }
        let (index, triangle) = ear.ok_or(CarveError::PrecisionLoss)?;
        triangles.push(triangle);
        ring.remove(index);
    }
    let [a, b, c] = <[usize; 3]>::try_from(ring).map_err(|_| CarveError::PrecisionLoss)?;
    if planar::orient_sign(&points[a], &points[b], &points[c], limit)? <= 0 {
        return Err(CarveError::PrecisionLoss);
    }
    triangles.push([a, b, c]);
    Ok(())
}

impl Mesh {
    pub(super) fn new(
        parent: &Parent,
        pieces: &[Polygon],
        extra_points: impl Iterator<Item = Point>,
        max_faces: usize,
        limit: usize,
    ) -> CarveResult<Self> {
        let unique: BTreeSet<_> = pieces
            .iter()
            .flatten()
            .cloned()
            .chain(extra_points)
            .collect();
        let indices: BTreeMap<_, _> = unique
            .iter()
            .enumerate()
            .map(|(index, point)| (point, index))
            .collect();
        let points: Vec<_> = unique.iter().cloned().collect();
        let incidence = points
            .iter()
            .map(|point| parent.incident(point, limit))
            .collect::<CarveResult<_>>()?;
        let mut triangles = Vec::new();
        for piece in pieces {
            let mut ring = Vec::new();
            for (from, to) in piece.iter().zip(piece.iter().cycle().skip(1)) {
                for split in order_along(from, to, unique.iter(), limit)? {
                    ring.push(indices[split]);
                }
            }
            if ring.len() < 3 {
                return Err(CarveError::PrecisionLoss);
            }
            triangulate(&points, ring, &mut triangles, max_faces, limit)?;
        }
        Ok(Self {
            points,
            incidence,
            triangles,
        })
    }

    // Subtraction extends each clip line past the blocker. Undo only the
    // artificial vertices where both incident boundary edges follow the same
    // exterior parent side. A real corner or a disconnected fan stays intact.
    pub(super) fn simplify_boundary(
        &mut self,
        exterior: [bool; 3],
        keep: &BTreeSet<&Point>,
        limit: usize,
    ) -> CarveResult<()> {
        for (v, &on) in self.incidence.iter().enumerate() {
            if on.count_ones() != 1
                || !exterior[on.trailing_zeros() as usize]
                || keep.contains(&self.points[v])
            {
                continue;
            }
            // Opposite edges, in CCW order, form the open chain of the star.
            let mut next = BTreeMap::new();
            let mut incoming = BTreeSet::new();
            for tri in &self.triangles {
                if let Some(i) = tri.iter().position(|&x| x == v) {
                    let (a, b) = (tri[(i + 1) % 3], tri[(i + 2) % 3]);
                    if next.insert(a, b).is_some() || !incoming.insert(b) {
                        return Err(CarveError::PrecisionLoss);
                    }
                }
            }
            let Some(&start) = next.keys().find(|a| !incoming.contains(a)) else {
                continue;
            };
            let mut ring = alloc::vec![start];
            let mut end = start;
            while let Some(vertex) = next.remove(&end) {
                ring.push(vertex);
                end = vertex;
            }
            if !next.is_empty() || self.incidence[start] & self.incidence[end] & on == 0 {
                continue;
            }
            let before = self.triangles.len();
            self.triangles.retain(|tri| !tri.contains(&v));
            triangulate(&self.points, ring, &mut self.triangles, before, limit)?;
        }
        Ok(())
    }

    pub(super) fn source_side(&self, [a, b]: [usize; 2]) -> Option<u8> {
        let shared = self.incidence[a] & self.incidence[b];
        (shared.count_ones() == 1).then_some(shared.trailing_zeros() as u8)
    }

    pub(super) fn boundary(&self) -> CarveResult<Vec<[usize; 2]>> {
        let mut edges = BTreeMap::new();
        for &triangle in &self.triangles {
            for [a, b] in triangle_edges(triangle) {
                let key = [a.min(b), a.max(b)];
                match edges.entry(key) {
                    alloc::collections::btree_map::Entry::Vacant(entry) => {
                        entry.insert(Some([a, b]));
                    }
                    alloc::collections::btree_map::Entry::Occupied(mut entry)
                        if *entry.get() == Some([b, a]) =>
                    {
                        entry.insert(None);
                    }
                    _ => return Err(CarveError::PrecisionLoss),
                }
            }
        }
        Ok(edges.into_values().flatten().collect())
    }

    pub(super) fn check_boundary(&self, rounded: &[Option<DVec2>]) -> CarveResult<()> {
        let bounds = self.boundary()?;
        for (index, first) in bounds.iter().enumerate() {
            for second in &bounds[index + 1..] {
                if first.iter().any(|a| second.contains(a)) {
                    continue;
                }
                let [Some(a), Some(b)] = first.map(|vertex| rounded[vertex]) else {
                    return Err(CarveError::PrecisionLoss);
                };
                let [Some(c), Some(d)] = second.map(|vertex| rounded[vertex]) else {
                    return Err(CarveError::PrecisionLoss);
                };
                if !planar::box_contact([a.min(b), a.max(b)], [c.min(d), c.max(d)]) {
                    continue;
                }
                let orient = crate::math::orient;
                let (ac, ad, ca, cb) = (
                    orient(a, b, c),
                    orient(a, b, d),
                    orient(c, d, a),
                    orient(c, d, b),
                );
                let crosses = |u: f64, v: f64| u > 0. && v < 0. || u < 0. && v > 0.;
                let interior_touch = |side: f64, point: DVec2, from: DVec2, to: DVec2| {
                    side == 0.
                        && point != from
                        && point != to
                        && point.min(from.min(to)) == from.min(to)
                        && point.max(from.max(to)) == from.max(to)
                };
                if crosses(ac, ad) && crosses(ca, cb)
                    || interior_touch(ac, c, a, b)
                    || interior_touch(ad, d, a, b)
                    || interior_touch(ca, a, c, d)
                    || interior_touch(cb, b, c, d)
                {
                    return Err(CarveError::PrecisionLoss);
                }
            }
        }
        Ok(())
    }
}

pub(super) fn triangle_edges<T: Copy>([a, b, c]: [T; 3]) -> [[T; 2]; 3] {
    [[a, b], [b, c], [c, a]]
}

#[test]
fn many_collinear_cuts_propagate_comparison_budget() {
    let limit = 1;
    let point = |x| planar::point(DVec2::new(x, 0.), limit).unwrap();
    let (from, to) = (point(0.), point(32.));
    // Each cut fits against both endpoints, but comparing these adjacent
    // cuts requires cross products wider than one 64-bit limb.
    let mut cuts: Vec<_> = (0..25).map(|i| point(f64::from(i))).collect();
    cuts.extend([
        point(12.0_f64.next_up()),
        point(12.0_f64.next_up().next_up()),
    ]);
    for cut in &cuts[25..] {
        assert_eq!(
            order_along(&from, &to, [cut].into_iter(), limit).unwrap(),
            [cut]
        );
    }
    assert_eq!(
        cuts[25][0].compare(&cuts[26][0], limit),
        Err(CarveError::BudgetExceeded)
    );
    assert_eq!(order_along(&from, &to, cuts.iter(), 2).unwrap().len(), 27);
    assert_eq!(
        order_along(&from, &to, cuts.iter(), limit),
        Err(CarveError::BudgetExceeded)
    );
}
