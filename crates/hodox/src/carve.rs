//! Clean-slate Tier 1 carving in a tile's local frame.
//!
//! Start with [`crate::NavWorld::step_tier1_carving_at`] for box obstacles.
//! A [`CarveBudget`] bounds each attempt. Consume every publication in the
//! [`StepCarveReport`] and keep deferred groups masked. Custom builders use
//! [`carve_dirty_tile`] with the selected base and its incident seams.

mod containment;
pub(crate) use containment::contained;
mod mesh;
mod planar;
pub(crate) mod rational;
mod scene;
pub(crate) use scene::shape_intrudes;
mod seams;
mod tile;

use crate::{
    DirtyTile, DynamicObstacle, NavPublication, NavTile, SurfacePoint, TileReplacement,
    dynamic::CoupledGroupId, math::orient, seam::SeamBinding,
};
use alloc::{sync::Arc, vec::Vec};
use verim::DVec2;

/// Deterministic construction limits for one tile rebuild.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CarveBudget {
    /// Maximum surviving convex pieces at any subtraction step for one parent.
    pub max_pieces_per_face: usize,
    /// Maximum triangles in the working and output tessellations.
    pub max_output_faces: usize,
    /// Maximum 64-bit limbs in any exact integer, including intermediate values.
    pub max_limbs: usize,
}

impl Default for CarveBudget {
    fn default() -> Self {
        Self {
            max_pieces_per_face: 128,
            max_output_faces: 32_768,
            max_limbs: 64,
        }
    }
}

/// Failure to construct a safe replacement. No partial geometry is returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CarveError {
    /// The construction or arithmetic exceeded a deterministic work limit.
    BudgetExceeded,
    /// A supplied center-space footprint is not a finite CCW convex polygon.
    InvalidPolygon,
    /// An input box has invalid bounds or padding.
    InvalidObstacle,
    /// The supplied peer and binding do not identify corresponding base edges.
    InvalidSeam,
    /// Binary64 could not represent the cut without changing its safe topology.
    PrecisionLoss,
}

type CarveResult<T> = Result<T, CarveError>;

/// Failure at construction or at the final coupled publication check.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CarveFailure {
    /// Deterministic geometric construction failed.
    Construction(CarveError),
    /// The candidate failed joint world validation.
    Validation(crate::TransactionError),
}
/// One failed attempt. The whole group stays masked until publication.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeferredCarve {
    /// Coupled input revision.
    pub group: CoupledGroupId,
    /// Tile whose attempt failed.
    pub tile: crate::TileKey,
    /// Specific failure reported by the builder or publisher.
    pub reason: CarveFailure,
}
/// Outcome of one Tier 1 queue step. Unpublished work stays conservatively masked.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct StepCarveReport {
    /// Host tick shared by all publications and failures.
    pub tick: u64,
    /// Atomic publications in execution order.
    pub publications: Vec<NavPublication>,
    /// Coupled groups that failed construction or validation this step.
    pub deferred: Vec<DeferredCarve>,
}

/// Convex agent-center blocker in facade XY (or projected XZ for a 3D tile).
/// The caller supplies any desired radius expansion of this footprint.
#[derive(Clone, Debug, PartialEq)]
pub struct CarvePolygon2d(Vec<DVec2>);

impl CarvePolygon2d {
    /// Validate an open CCW ring. Consecutive collinear edges are permitted.
    pub fn new(vertices: impl Into<Vec<DVec2>>) -> Result<Self, CarveError> {
        let mut vertices = vertices.into();
        if vertices.len() < 3 || !vertices.iter().all(|point| point.is_finite()) {
            return Err(CarveError::InvalidPolygon);
        }
        let order = |left: &DVec2, right: &DVec2| {
            left.x
                .total_cmp(&right.x)
                .then_with(|| left.y.total_cmp(&right.y))
        };
        for point in &mut vertices {
            *point = DVec2::from_array(point.to_array().map(crate::math::canonicalize_f64));
        }
        let mut sorted = vertices.clone();
        sorted.sort_unstable_by(order);
        if sorted.windows(2).any(|pair| pair[0] == pair[1]) {
            return Err(CarveError::InvalidPolygon);
        }
        let mut hull = Vec::new();
        let mut extend = |chain: &mut dyn Iterator<Item = &DVec2>| {
            let start = hull.len();
            for &point in chain {
                while hull.len() >= start + 2
                    && orient(hull[hull.len() - 2], hull[hull.len() - 1], point) < 0.
                {
                    hull.pop();
                }
                hull.push(point);
            }
            hull.pop();
        };
        extend(&mut sorted.iter());
        extend(&mut sorted.iter().rev());
        let first = vertices
            .iter()
            .position(|point| *point == sorted[0])
            .ok_or(CarveError::InvalidPolygon)?;
        vertices.rotate_left(first);
        if hull != vertices {
            return Err(CarveError::InvalidPolygon);
        }
        Ok(Self(vertices))
    }

    /// Generate a deterministic inscribed polygon using `verim` trigonometry.
    /// The side count is limited to 3..=4096; unrepresentable rings are rejected.
    pub fn regular_ngon(center: DVec2, radius: f64, sides: usize) -> Result<Self, CarveError> {
        if !(3..=4096).contains(&sides)
            || !center.is_finite()
            || !radius.is_finite()
            || radius <= 0.
        {
            return Err(CarveError::InvalidPolygon);
        }
        Self::new(
            (0..sides)
                .map(|side| {
                    let angle = (core::f64::consts::TAU * side as f64 / sides as f64) as f32;
                    let (sin, cos) = verim::sin_cos(angle);
                    center + DVec2::new(f64::from(cos), f64::from(sin)) * radius
                })
                .collect::<Vec<_>>(),
        )
    }

    /// Validated vertices, beginning at the lexicographically smallest point.
    pub fn vertices(&self) -> &[DVec2] {
        &self.0
    }
}

/// Carve standalone geometry from its immutable base. Input order is the stable
/// obstacle order; no world seam bindings are inferred from coincident edges.
pub fn carve_tile<V: SurfacePoint>(
    base: &Arc<NavTile<V>>,
    obstacles: impl IntoIterator<Item = DynamicObstacle<V>>,
    budget: CarveBudget,
) -> Result<TileReplacement<V>, CarveError> {
    carve_tile_with_polygons(base, obstacles, &[], budget)
}

/// Subtract boxes and full-height convex center-space blockers from a standalone tile.
pub fn carve_tile_with_polygons<V: SurfacePoint>(
    base: &Arc<NavTile<V>>,
    obstacles: impl IntoIterator<Item = DynamicObstacle<V>>,
    polygons: &[CarvePolygon2d],
    budget: CarveBudget,
) -> Result<TileReplacement<V>, CarveError> {
    tile::carve(base, obstacles, polygons, None, budget)
}

/// Build scheduled work from its immutable selection. Supply each original
/// binding and the peer's immutable selection, not its currently visible overlay.
pub fn carve_dirty_tile<'a, V: SurfacePoint + 'a>(
    input: DirtyTile<'_, V>,
    seams: impl IntoIterator<Item = (&'a SeamBinding, &'a NavTile<V>)>,
    budget: CarveBudget,
) -> Result<TileReplacement<V>, CarveError> {
    let seams = seams.into_iter().collect::<Vec<_>>();
    tile::carve(
        input.base,
        input
            .obstacles
            .values()
            .filter(|o| o.island == input.key.0)
            .cloned(),
        &[],
        Some((input.key.1, &seams)),
        budget,
    )
}

/// Subtract convex center-space footprints from one 2D parent triangle.
/// Returned triangles are CCW and use the same construction as tile carving.
#[cfg(feature = "2d")]
pub fn carve_single_face_2d(
    triangle: [DVec2; 3],
    polygons: &[CarvePolygon2d],
    budget: CarveBudget,
) -> Result<Vec<[DVec2; 3]>, CarveError> {
    use crate::{
        filter::NavAreaId,
        identity::{AgentProfile, WallClearanceConvention},
    };
    let profile = AgentProfile::new(1., 1., 1., 1.).ok_or(CarveError::PrecisionLoss)?;
    let area = NavAreaId::new(0).ok_or(CarveError::PrecisionLoss)?;
    let base = Arc::new(
        NavTile::new(
            triangle,
            [[0, 1, 2]],
            [area],
            profile,
            WallClearanceConvention::SolidBoundary,
        )
        .map_err(|_| CarveError::PrecisionLoss)?,
    );
    match carve_tile_with_polygons(&base, [], polygons, budget)? {
        TileReplacement::FullyBlocked => Ok(Vec::new()),
        TileReplacement::Inherited { tile, .. } | TileReplacement::Surface { tile, .. } => Ok((0
            ..tile.triangles().len() as u32)
            .map(|face| tile.points(face))
            .collect()),
    }
}
