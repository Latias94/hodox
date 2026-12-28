use crate::*;
use hodox_cook::{CookedBundle2d, RawMesh2d, orient_2d};
use spade::{ConstrainedDelaunayTriangulation, Triangulation};
use std::collections::{BTreeMap, BTreeSet};

/// A simple closed ring. The last point may repeat the first.
pub type Contour2d = Vec<Point2<f64>>;
/// An area override. Larger priority wins, with later entries winning ties.
#[derive(Debug, Clone)]
pub struct AreaRegion2d {
    /// Boundary inside the outer domain.
    pub contour: Contour2d,
    /// Traversal area for interior faces.
    pub area: NavAreaId,
    /// Precedence for nested regions.
    pub priority: i32,
}
/// Planar walkable domains. Distinct rings cannot cross or touch.
#[derive(Debug, Clone)]
pub struct RawSurface2d {
    /// Primary outer boundary.
    pub contour: Contour2d,
    /// Additional disjoint outer boundaries.
    pub additional_contours: Vec<Contour2d>,
    /// Strictly interior exclusion rings.
    pub holes: Vec<Contour2d>,
    /// Optional nested area overrides.
    pub regions: Vec<AreaRegion2d>,
    /// Traversal area outside overrides.
    pub default_area: NavAreaId,
    /// Positive traversal costs.
    pub area_costs: [f64; AREA_COUNT],
    /// Target agent.
    pub profile: AgentProfile,
    /// Interpretation of the supplied boundaries.
    pub wall_clearance: WallClearanceConvention,
}
impl Default for RawSurface2d {
    fn default() -> Self {
        Self {
            contour: vec![],
            additional_contours: vec![],
            holes: vec![],
            regions: vec![],
            default_area: NavAreaId::new(0).unwrap(),
            area_costs: [1.; AREA_COUNT],
            profile: AgentProfile::new(0.3, 1.75, 0.4, core::f64::consts::FRAC_PI_4).unwrap(),
            wall_clearance: WallClearanceConvention::SolidBoundary,
        }
    }
}
type Point = [f64; 2];
// Keys are constructed only after finite validation and zero normalization.
#[derive(Clone, Copy, PartialEq)]
struct Key(Point);
impl Eq for Key {}
impl PartialOrd for Key {
    fn partial_cmp(&self, other: &Self) -> Option<core::cmp::Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Key {
    fn cmp(&self, other: &Self) -> core::cmp::Ordering {
        self.0[0]
            .total_cmp(&other.0[0])
            .then_with(|| self.0[1].total_cmp(&other.0[1]))
    }
}
fn edges(ring: &[Point]) -> impl Iterator<Item = (Point, Point)> + '_ {
    ring.iter()
        .copied()
        .zip(ring.iter().copied().cycle().skip(1))
}
fn on(a: Point, b: Point, p: Point) -> bool {
    (0..2).all(|i| p[i] >= a[i].min(b[i]) && p[i] <= a[i].max(b[i]))
}
fn intersect((a, b): (Point, Point), (c, d): (Point, Point)) -> bool {
    let [l, r] = [c, d].map(|p| orient_2d([a, b, p]));
    let [s, t] = [a, b].map(|p| orient_2d([c, d, p]));
    (l == 0. && on(a, b, c))
        || (r == 0. && on(a, b, d))
        || (s == 0. && on(c, d, a))
        || (t == 0. && on(c, d, b))
        || (l.min(r) < 0. && l.max(r) > 0. && s.min(t) < 0. && s.max(t) > 0.)
}
fn ring(points: &Contour2d) -> Result<Vec<Point>, BakeError> {
    let mut r = Vec::new();
    for p in points {
        spade::validate_vertex(p).map_err(|_| BakeError::InvalidSurface)?;
        r.push([zero(p.x), zero(p.y)])
    }
    if r.first() == r.last() {
        r.pop();
    }
    if r.len() < 3 || r.iter().copied().map(Key).collect::<BTreeSet<_>>().len() != r.len() {
        return Err(BakeError::InvalidSurface);
    }
    let mut bent = false;
    for (i, (a, b)) in edges(&r).enumerate() {
        let c = r[(i + 2) % r.len()];
        if orient_2d([a, b, c]) != 0. {
            bent = true
        } else if !on(a, c, b) {
            return Err(BakeError::InvalidConstraint);
        }
        for (j, other) in edges(&r).enumerate().skip(i + 2) {
            if !(i == 0 && j == r.len() - 1) && intersect((a, b), other) {
                return Err(BakeError::InvalidConstraint);
            }
        }
    }
    if !bent {
        return Err(BakeError::InvalidSurface);
    }
    Ok(r)
}
// A symbolic interior sample has positive weights (1, epsilon, epsilon²).
// For any linear side or height test the first nonzero sign decides. This
// avoids rounding the centroid of a thin face onto one of its constraints.
fn inside(ring: &[Point], sample: &[Point]) -> bool {
    let above = |y: f64| sample.iter().find(|p| p[1] != y).is_some_and(|p| p[1] > y);
    let mut odd = false;
    for (a, b) in edges(ring) {
        if above(a[1]) == above(b[1]) {
            continue;
        }
        let sign = sample
            .iter()
            .map(|&p| orient_2d([a, b, p]))
            .find(|&v| v != 0.)
            .unwrap_or(0.);
        if (sign > 0.) == (b[1] > a[1]) {
            odd = !odd
        }
    }
    odd
}
fn validate(rings: &[Vec<Point>], outer: usize, regions: usize) -> Result<(), BakeError> {
    for (i, r) in rings.iter().enumerate() {
        for other in &rings[..i] {
            if edges(r).any(|a| edges(other).any(|b| intersect(a, b))) {
                return Err(BakeError::InvalidConstraint);
            }
        }
    }
    for (i, r) in rings.iter().enumerate() {
        let contained = |range: core::ops::Range<usize>| {
            range
                .filter(|&j| i != j && inside(&rings[j], &r[..1]))
                .count()
        };
        if contained(0..outer) != usize::from(i >= outer) || contained(outer..regions) != 0 {
            return Err(BakeError::OutsideContour);
        }
    }
    Ok(())
}
/// Validate and triangulate using deterministic vertex and constraint ordering.
pub fn bake_surface_2d(input: &RawSurface2d) -> Result<RawMesh2d, BakeError> {
    check_costs(&input.area_costs)?;
    let rings = core::iter::once(&input.contour)
        .chain(&input.additional_contours)
        .chain(&input.holes)
        .chain(input.regions.iter().map(|r| &r.contour))
        .map(ring)
        .collect::<Result<Vec<_>, _>>()?;
    let outer = 1 + input.additional_contours.len();
    let regions = outer + input.holes.len();
    validate(&rings, outer, regions)?;
    let mut cdt = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
    let points: BTreeSet<_> = rings.iter().flatten().copied().map(Key).collect();
    if points.len() > u32::MAX as usize {
        return Err(BakeError::InvalidSurface);
    }
    let mut handles = BTreeMap::new();
    let mut vertices = Vec::new();
    for k @ Key(p) in points {
        let h = cdt
            .insert(Point2::new(p[0], p[1]))
            .map_err(|_| BakeError::InvalidSurface)?;
        handles.insert(k, h);
        vertices.push(p);
    }
    let mut constraints = BTreeSet::new();
    for r in &rings {
        for (a, b) in edges(r) {
            let mut e = [Key(a), Key(b)];
            e.sort_unstable();
            constraints.insert(e);
        }
    }
    for [a, b] in constraints {
        if cdt.try_add_constraint(handles[&a], handles[&b]).is_empty() {
            return Err(BakeError::InvalidConstraint);
        }
    }
    let mut faces = Vec::new();
    for face in cdt.inner_faces() {
        let mut t = face.vertices().map(|v| v.index() as u32);
        let p = t.map(|v| vertices[v as usize]);
        if !rings[..outer].iter().any(|r| inside(r, &p))
            || rings[outer..regions].iter().any(|r| inside(r, &p))
        {
            continue;
        }
        let area = input
            .regions
            .iter()
            .zip(&rings[regions..])
            .filter(|(_, r)| inside(r, &p))
            .max_by_key(|(r, _)| r.priority)
            .map_or(input.default_area, |(r, _)| r.area);
        let det = orient_2d(p);
        if det == 0. || !det.is_finite() {
            return Err(BakeError::InvalidSurface);
        }
        if det < 0. {
            t.swap(1, 2)
        }
        if t[1] < t[0] && t[1] < t[2] {
            t.rotate_left(1)
        } else if t[2] < t[0] {
            t.rotate_left(2)
        }
        faces.push((t, area));
    }
    if faces.is_empty() {
        return Err(BakeError::EmptySurface);
    }
    faces.sort_unstable_by_key(|p| p.0);
    let (triangles, areas) = faces.into_iter().unzip();
    Ok(RawMesh2d {
        vertices,
        triangles,
        areas,
        area_costs: input.area_costs,
        profile: input.profile,
        wall_clearance: input.wall_clearance,
    })
}
/// Compile the constrained surface and slice it on the requested grid.
pub fn bake_surface_2d_to_bundle(
    input: &RawSurface2d,
    grid: TileGridSpec,
) -> Result<CookedBundle2d, BakeError> {
    Ok(bake_surface_2d(input)?.compile(grid)?)
}
