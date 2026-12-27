//! Offline geometry producers for the canonical hodox surface compiler.
//!
//! Enable `2d` for constrained polygon domains and orthogonal cell maps.
//! Enable `3d-rerecast` for triangle soups and direct binary64 terrain.
//! The features can be combined. Producers return indexed surfaces or
//! compile them directly into HODXBN assets via `hodox-cook`.
//!
//! Planar domains and direct heightfields use the supplied clearance
//! convention without modifying the footprint. Voxel builds erode by the
//! profile radius only when targeting an agent-center boundary.
#![forbid(unsafe_code)]

#[cfg(feature = "2d")]
mod bake2d;
#[cfg(feature = "2d")]
mod tilemap2d;
#[cfg(feature = "2d")]
pub use {bake2d::*, spade::Point2, tilemap2d::*};

#[cfg(feature = "3d-rerecast")]
mod bake3d;
#[cfg(feature = "3d-rerecast")]
mod heightfield3d;
#[cfg(feature = "3d-rerecast")]
mod tiled;
#[cfg(feature = "3d-rerecast")]
pub use {bake3d::*, heightfield3d::*, tiled::bake_tiled_3d_to_bundle};

pub use hodox_cook::{
    TileGridSpec,
    hodox::{
        filter::{AREA_COUNT, NavAreaId},
        identity::{AgentProfile, WallClearanceConvention},
    },
};

/// Failure at the offline geometry boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BakeError {
    /// Invalid geometry, dimensions or attribute count.
    InvalidSurface,
    /// A constraint crosses, touches or overlaps an incompatible ring.
    InvalidConstraint,
    /// A hole or area override lies outside the walkable domain.
    OutsideContour,
    /// No walkable triangles remain.
    EmptySurface,
    /// Invalid sampling settings or unrepresentable voxel extent.
    InvalidSettings,
    /// The voxelizer failed at the named stage.
    Voxelization(&'static str),
    /// Canonical validation failed.
    Cook(hodox_cook::CookError),
}
impl core::fmt::Display for BakeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidSurface => f.write_str("invalid geometry or surface attributes"),
            Self::InvalidConstraint => {
                f.write_str("intersecting or degenerate contour constraints")
            }
            Self::OutsideContour => f.write_str("invalid containment of surface rings"),
            Self::EmptySurface => f.write_str("no walkable triangles"),
            Self::InvalidSettings => f.write_str("invalid sampling settings or grid extent"),
            Self::Voxelization(stage) => write!(f, "rerecast failed during {stage}"),
            Self::Cook(error) => write!(f, "surface compilation failed with {error:?}"),
        }
    }
}
impl core::error::Error for BakeError {}
impl From<hodox_cook::CookError> for BakeError {
    fn from(value: hodox_cook::CookError) -> Self {
        Self::Cook(value)
    }
}

#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
fn check_costs(costs: &[f64; AREA_COUNT]) -> Result<(), BakeError> {
    if costs.iter().all(|&v| v.is_finite() && v > 0.) {
        Ok(())
    } else {
        Err(BakeError::InvalidSurface)
    }
}
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
fn zero(v: f64) -> f64 {
    if v == 0. { 0. } else { v }
}
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
fn check_grid(width: usize, height: usize, step: f64) -> Result<usize, BakeError> {
    if width == 0 || height == 0 || !step.is_finite() || step <= 0. {
        return Err(BakeError::InvalidSurface);
    }
    width
        .checked_mul(height)
        .filter(|&n| n <= u32::MAX as usize / 6)
        .ok_or(BakeError::InvalidSurface)
}
#[cfg(any(feature = "2d", feature = "3d-rerecast"))]
fn axis(origin: f64, step: f64, n: usize) -> Result<Vec<f64>, BakeError> {
    let coords: Vec<_> = (0..=n).map(|i| zero(origin + step * i as f64)).collect();
    if !coords.iter().all(|x| x.is_finite()) || coords.windows(2).any(|p| p[0] >= p[1]) {
        return Err(BakeError::InvalidSurface);
    }
    Ok(coords)
}
