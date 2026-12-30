use super::{Point, Role};
use crate::{BakeError, RawSurface2d, TileGridSpec, zero};
use hodox_cook::{
    hodox::{
        geometry::{IntersectionError, IntersectionLimits, split_segments_2d},
        spatial::{Aabb, Bvh},
    },
    orient_2d,
};
use std::collections::{BTreeMap, BTreeSet};

impl From<IntersectionError> for BakeError {
    fn from(error: IntersectionError) -> Self {
        match error {
            IntersectionError::InvalidSegment => Self::InvalidConstraint,
            IntersectionError::PrecisionLoss => Self::PrecisionLoss,
            IntersectionError::BudgetExceeded => Self::BudgetExceeded,
        }
    }
}

fn bounds([a, b]: [Point; 2]) -> Aabb<2> {
    Aabb {
        min: [a[0].min(b[0]), a[1].min(b[1])],
        max: [a[0].max(b[0]), a[1].max(b[1])],
    }
}

fn straddles([a, b]: [Point; 2], [c, d]: [Point; 2]) -> bool {
    let [s, t] = [c, d].map(|p| orient_2d([a, b, p]));
    s.min(t) <= 0. && s.max(t) >= 0.
}

// Test simplicity before mixing rings. Adjacent segments may only meet at
// their common endpoint. Non-neighbors cannot meet even at a single point.
fn validate(edges: &[[Point; 2]]) -> Result<(), BakeError> {
    let boxes: Vec<_> = edges.iter().copied().map(bounds).collect();
    let bvh = Bvh::try_build(&boxes).map_err(|_| BakeError::BudgetExceeded)?;
    for (i, &[a, b]) in edges.iter().enumerate() {
        let c = edges[(i + 1) % edges.len()][1];
        if orient_2d([a, b, c]) == 0. && !bounds([a, c]).overlaps(b, b) {
            return Err(BakeError::InvalidConstraint);
        }
        let mut intersects = false;
        bvh.visit(boxes[i].min, boxes[i].max, |j| {
            let j = j as usize;
            if j > i + 1 && !(i == 0 && j == edges.len() - 1) {
                intersects |= straddles(edges[i], edges[j]) && straddles(edges[j], edges[i]);
            }
        });
        if intersects {
            return Err(BakeError::InvalidConstraint);
        }
    }
    Ok(())
}

pub(crate) fn canonical_ring(points: &[Point]) -> Result<Vec<Point>, BakeError> {
    append_ring(points, &mut Vec::new())
}

fn append_ring(points: &[Point], segments: &mut Vec<[Point; 2]>) -> Result<Vec<Point>, BakeError> {
    let mut ring: Vec<_> = points.iter().map(|p| p.map(zero)).collect();
    if ring.first() == ring.last() {
        ring.pop();
    }
    if ring.len() < 3 {
        return Err(BakeError::InvalidSurface);
    }
    let mut unique = BTreeSet::new();
    let mut first = 0;
    for (i, &p) in ring.iter().enumerate() {
        if !p.iter().all(|x| x.is_finite()) || !unique.insert(p.map(f64::to_bits)) {
            return Err(BakeError::InvalidSurface);
        }
        if p < ring[first] {
            first = i;
        }
    }
    // The lexicographic minimum of a simple ring is a convex corner. Its
    // exact turn fixes the winding without summing rounded signed areas.
    ring.rotate_left(first);
    if orient_2d([ring[ring.len() - 1], ring[0], ring[1]]) < 0. {
        ring[1..].reverse();
    }
    let start = segments.len();
    segments.extend(
        ring.iter()
            .zip(ring.iter().cycle().skip(1))
            .map(|(&a, &b)| [a, b]),
    );
    validate(&segments[start..])?;
    Ok(ring)
}

pub(super) struct Arrangement {
    pub vertices: Vec<Point>,
    pub roles: Vec<Role>,
    // Simple rings cross each atomic edge at most once. Parity is independent
    // of direction, including when neighboring domains traverse it oppositely.
    pub edges: BTreeMap<[u32; 2], Vec<usize>>,
}

// Insert grid cuts into the same exact arrangement as the source rings.
// These constraints carry no membership and never toggle domain coverage.
fn add_grid(
    segments: &mut Vec<[Point; 2]>,
    grid: TileGridSpec,
    limits: IntersectionLimits,
) -> Result<(), BakeError> {
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for p in segments.iter().flatten() {
        for i in 0..2 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    let first = grid.coord_at(lo)?;
    let last = grid.coord_at(hi)?;
    let counts = [
        first.0.abs_diff(last.0) as usize,
        first.1.abs_diff(last.1) as usize,
    ];
    if counts[0].saturating_mul(counts[1]) > limits.max_vertices
        || counts[0].saturating_add(counts[1])
            > limits.max_subdivisions.saturating_sub(segments.len())
    {
        return Err(BakeError::BudgetExceeded);
    }
    for axis in 0..2 {
        let mut coord = first;
        for _ in 0..counts[axis] {
            let line = grid.bounds(coord)?[axis][1];
            if line >= hi[axis] {
                break;
            }
            let mut pair = [lo, hi];
            for p in &mut pair {
                p[axis] = line;
            }
            segments.push(pair);
            if axis == 0 {
                coord.0 += 1;
            } else {
                coord.1 += 1;
            }
        }
    }
    Ok(())
}

pub(super) fn split(
    input: &RawSurface2d,
    limits: IntersectionLimits,
) -> Result<Arrangement, BakeError> {
    let mut segments = Vec::new();
    let mut roles = Vec::new();
    let mut owners = Vec::new();
    let mut add = |role, ring: &[Point]| {
        append_ring(ring, &mut segments)?;
        if segments.len() > limits.max_subdivisions {
            return Err(BakeError::BudgetExceeded);
        }
        owners.resize(segments.len(), roles.len());
        roles.push(role);
        Ok(())
    };
    for (i, domain) in input.domains.iter().enumerate() {
        add(Role::Outer(i), &domain.outer)?;
        for hole in &domain.holes {
            add(Role::Hole(i), hole)?;
        }
    }
    for obstacle in &input.obstacles {
        add(Role::Obstacle, obstacle)?;
    }
    for (i, region) in input.regions.iter().enumerate() {
        add(Role::Region(i), &region.contour)?;
    }
    split_edges(&segments, roles, &owners, limits)
}

pub(super) fn cut_union(
    boundary: &Arrangement,
    grid: TileGridSpec,
) -> Result<Arrangement, BakeError> {
    let mut segments: Vec<_> = boundary
        .edges
        .keys()
        .map(|pair| pair.map(|i| boundary.vertices[i as usize]))
        .collect();
    let owners = vec![0; segments.len()];
    let limits = IntersectionLimits::default();
    add_grid(&mut segments, grid, limits)?;
    split_edges(&segments, vec![Role::Outer(0)], &owners, limits)
}

fn split_edges(
    segments: &[[Point; 2]],
    roles: Vec<Role>,
    owners: &[usize],
    limits: IntersectionLimits,
) -> Result<Arrangement, BakeError> {
    let split = split_segments_2d(segments, limits)?;
    let mut edges = BTreeMap::<_, Vec<_>>::new();
    for (i, chain) in split.segments.iter().enumerate() {
        for edge in chain.windows(2) {
            let (a, b) = (edge[0], edge[1]);
            let rings = edges.entry([a.min(b), a.max(b)]).or_default();
            if let Some(&owner) = owners.get(i) {
                rings.push(owner);
            }
        }
    }
    Ok(Arrangement {
        vertices: split.vertices,
        roles,
        edges,
    })
}

#[test]
fn exact_split_budget_exhaustion_reaches_the_bake_boundary() {
    let input = RawSurface2d::from_contour(vec![[0., 0.], [1., 0.], [1., 1.], [0., 1.]]);
    let limits = IntersectionLimits {
        max_vertices: 3,
        ..IntersectionLimits::default()
    };
    assert!(matches!(
        split(&input, limits),
        Err(BakeError::BudgetExceeded)
    ));
}
