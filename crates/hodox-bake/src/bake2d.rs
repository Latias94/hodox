use crate::*;
use hodox_cook::{CookedBundle2d, RawMesh2d};

/// Simple XY ring in either winding. The final vertex may repeat the first once.
pub type Contour2d = Vec<[f64; 2]>;

/// An outer ring minus the union of its own holes.
#[derive(Debug, Clone, PartialEq)]
pub struct WalkableDomain2d {
    /// Walkable boundary before local exclusions.
    pub outer: Contour2d,
    /// Local exclusions. These may overlap, touch or extend beyond the boundary.
    pub holes: Vec<Contour2d>,
}

impl WalkableDomain2d {
    /// Start a domain without holes.
    pub fn new(outer: Contour2d) -> Self {
        Self {
            outer,
            holes: Vec::new(),
        }
    }

    /// Replace this domain's local exclusions.
    pub fn with_holes(mut self, holes: Vec<Contour2d>) -> Self {
        self.holes = holes;
        self
    }
}

/// An area override clipped to the walkable surface. Later entries win ties.
#[derive(Debug, Clone, PartialEq)]
pub struct AreaRegion2d {
    /// Boundary of the override.
    pub contour: Contour2d,
    /// Traversal area for interior faces.
    pub area: NavAreaId,
    /// Larger priorities take precedence.
    pub priority: i32,
}

/// Union of walkable domains minus all global obstacles.
///
/// Add another domain to place a walkable island inside a hole. Each domain
/// can have its own holes, so nesting depth is independent of winding.
///
/// ```
/// use hodox_bake::{RawSurface2d, WalkableDomain2d, bake_surface_2d};
///
/// let square = |a, b| vec![[a, a], [b, a], [b, b], [a, b]];
/// let shore = WalkableDomain2d::new(square(0., 10.)).with_holes(vec![square(2., 8.)]);
/// let island = WalkableDomain2d::new(square(4., 6.));
/// let input = RawSurface2d::from_domains(vec![shore, island]);
/// let mesh = bake_surface_2d(&input).unwrap();
/// assert_eq!(mesh.triangles.len(), 10);
/// ```
#[derive(Debug, Clone, PartialEq)]
pub struct RawSurface2d {
    /// Independently walkable domains.
    pub domains: Vec<WalkableDomain2d>,
    /// Global exclusions, including across overlapping domains.
    pub obstacles: Vec<Contour2d>,
    /// Area overrides in declaration order.
    pub regions: Vec<AreaRegion2d>,
    /// Traversal area outside overrides.
    pub default_area: NavAreaId,
    /// Positive traversal costs.
    pub area_costs: [f64; AREA_COUNT],
    /// Target agent, defaulting to [`AgentProfile::humanoid_default`].
    pub profile: AgentProfile,
    /// Interpretation of the supplied boundaries.
    pub wall_clearance: WallClearanceConvention,
}

impl Default for RawSurface2d {
    fn default() -> Self {
        Self {
            domains: Vec::new(),
            obstacles: Vec::new(),
            regions: Vec::new(),
            default_area: NavAreaId::new(0).unwrap(),
            area_costs: [1.; AREA_COUNT],
            profile: AgentProfile::humanoid_default(),
            wall_clearance: WallClearanceConvention::SolidBoundary,
        }
    }
}

impl RawSurface2d {
    /// Create a surface with one walkable contour.
    pub fn from_contour(outer: Contour2d) -> Self {
        Self::from_domains(vec![WalkableDomain2d::new(outer)])
    }

    /// Create a surface from a union of domains with unit traversal costs.
    pub fn from_domains(domains: Vec<WalkableDomain2d>) -> Self {
        Self {
            domains,
            ..Self::default()
        }
    }
}

/// Split intersecting rings and emit CCW triangles with edge-connected vertex fans.
/// For unions without area regions, discard constraints internal to the union
/// before producing the final triangles.
pub fn bake_surface_2d(input: &RawSurface2d) -> Result<RawMesh2d, BakeError> {
    check_costs(&input.area_costs)?;
    arrangement::triangulate(input, None)
}

/// Compile the constrained surface and slice it on the requested grid.
/// For multi-domain unions without area regions, a failed geometric cut is
/// retried with grid lines included in the exact boundary arrangement.
pub fn bake_surface_2d_to_bundle(
    input: &RawSurface2d,
    grid: TileGridSpec,
) -> Result<CookedBundle2d, BakeError> {
    match bake_surface_2d(input)?.compile(grid) {
        // A thin triangle cut can exceed the slicer's area error bound.
        // Split constraints on exact grid lines first, preserving that bound.
        Err(hodox_cook::CookError::InvalidGeometry)
            if input.domains.len() > 1 && input.regions.is_empty() =>
        {
            Ok(arrangement::triangulate(input, Some(grid))?.compile(grid)?)
        }
        result => Ok(result?),
    }
}
