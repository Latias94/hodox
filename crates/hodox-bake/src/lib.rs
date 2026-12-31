//! Bake tilemaps, contours, terrain and triangle soups into walkable surfaces offline.
//!
//! [Website](https://frankorz.com/hodox/) · [Interactive sandbox](https://frankorz.com/hodox/sandbox/) ·
//! [Source](https://github.com/Latias94/hodox) · [Host integration](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md)
//!
//! Run this crate in the editor or asset pipeline. Ship HODXBN v1 bytes to
//! [`hodox_cook`] for validation and mounting. The offline build pins `rerecast`
//! to `=1.0.0` so a voxelizer upgrade is an explicit asset change. Keeping it and
//! `spade` here isolates their standard-library dependencies and build costs from
//! the deterministic runtime.
//!
//! | Feature | Input | Entry points & output |
//! | --- | --- | --- |
//! | `2d` | Nested `WalkableDomain2d` regions, obstacles, area regions, sampled splines or rectangular tilemaps | `bake_surface_2d`, `contour_from_closed_polyline`, `domains_from_stroked_polyline`, `bake_tilemap_2d_to_bundle` (exact planar arrangement / `spade` triangulation). |
//! | `3d-rerecast` | Local XYZ triangle soups, incremental dirty voxel tiles or binary64 heightfields | `bake_trimesh_3d_to_bundle`, `TiledBaker3d` + `TiledBuild3d`, `bake_heightfield_3d_to_bundle` (voxelized detail mesh or direct terrain). |
//!
//! Features are additive and disabled by default. Functions ending in `_to_bundle`
//! also slice the mesh on a [`TileGridSpec`]. Other producers return an indexed
//! mesh that the host can inspect first.
//!
//! # Bake a grid (`2d`)
//!
//! ```
//! # #[cfg(feature = "2d")]
//! # {
//! use hodox_bake::{AgentProfile, Tilemap2d, TileGridSpec, bake_tilemap_2d_to_bundle};
//!
//! let map = Tilemap2d::from_bool_grid(2, 2, 1., &[true, true, false, true],
//!     AgentProfile::humanoid_default());
//! let bundle = bake_tilemap_2d_to_bundle(&map, TileGridSpec::origin_zero(2.)).unwrap();
//! assert_eq!(bundle.tiles.len(), 1);
//! # }
//! ```
//!
//! # Voxelize a ramp (`3d-rerecast`)
//!
//! ```
//! # #[cfg(feature = "3d-rerecast")]
//! # {
//! use hodox_bake::{Bake3dSettings, RawSurface3d, TileGridSpec, bake_trimesh_3d_to_bundle};
//!
//! let [a, b, c, d] = [[0., 0., 0.], [12., 3., 0.], [12., 3., 8.], [0., 0., 8.]];
//! let ramp = RawSurface3d { triangles: vec![[a, c, b], [a, d, c]], areas: None };
//! let settings = Bake3dSettings::default();
//! let bundle = bake_trimesh_3d_to_bundle(&ramp, &settings, TileGridSpec::origin_zero(6.)).unwrap();
//! assert!(!bundle.seams.is_empty());
//! # }
//! ```
//!
//! # Clearance at the source
//!
//! Planar domains and direct heightfields carry the supplied
//! [`WallClearanceConvention`] without changing the footprint. Voxel builds erode
//! by the profile radius only for [`WallClearanceConvention::ErodedAgentCenter`].
//! Pass the resulting per-edge convention through to local avoidance.

#![forbid(unsafe_code)]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![doc(
    html_logo_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark-512.png",
    html_favicon_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark.svg"
)]

#[cfg(feature = "2d")]
mod arrangement;
#[cfg(feature = "2d")]
mod bake2d;
#[cfg(feature = "2d")]
mod spline2d;
#[cfg(feature = "2d")]
mod tilemap2d;
#[cfg(feature = "2d")]
#[cfg_attr(docsrs, doc(cfg(feature = "2d")))]
pub use {bake2d::*, spline2d::*, tilemap2d::*};

#[cfg(feature = "3d-rerecast")]
mod bake3d;
#[cfg(feature = "3d-rerecast")]
mod heightfield3d;
#[cfg(feature = "3d-rerecast")]
mod tiled;
#[cfg(feature = "3d-rerecast")]
#[cfg_attr(docsrs, doc(cfg(feature = "3d-rerecast")))]
pub use {bake3d::*, heightfield3d::*, tiled::*};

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
    /// A ring intersects itself or contains a degenerate constraint.
    InvalidConstraint,
    /// The exact arrangement cannot be embedded faithfully in binary64.
    PrecisionLoss,
    /// The arrangement or tile discovery exceeds its resource limits.
    BudgetExceeded,
    /// No walkable triangles remain.
    EmptySurface,
    /// Invalid sampling settings or unrepresentable voxel extent.
    InvalidSettings,
    /// A result came from a different source, grid or bake configuration.
    SourceMismatch,
    /// A newer request already replaced this tile, possibly with an empty result.
    StaleRevision,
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
            Self::PrecisionLoss => f.write_str("planar arrangement loses precision in binary64"),
            Self::BudgetExceeded => f.write_str("bake exceeds resource limits"),
            Self::EmptySurface => f.write_str("no walkable triangles"),
            Self::InvalidSettings => f.write_str("invalid sampling settings or grid extent"),
            Self::SourceMismatch => f.write_str("tile source fingerprint mismatch"),
            Self::StaleRevision => f.write_str("stale tile bake revision"),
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
#[cfg(feature = "3d-rerecast")]
fn faithful_delta(actual: f64, expected: f64) -> bool {
    // Leave room for rounding a long decimal grid, while bounding the
    // relative error of each individual cell, independent of world offset.
    actual.is_finite() && (actual - expected).abs() <= expected.abs() * 1e-9
}
#[cfg(feature = "3d-rerecast")]
fn axis(origin: f64, step: f64, n: usize) -> Result<Vec<f64>, BakeError> {
    if !step.is_finite() || step <= 0. {
        return Err(BakeError::InvalidSurface);
    }
    let coords: Vec<_> = (0..=n).map(|i| zero(origin + step * i as f64)).collect();
    if coords
        .windows(2)
        .any(|p| p[0] >= p[1] || !faithful_delta(p[1] - p[0], step))
    {
        return Err(BakeError::InvalidSettings);
    }
    Ok(coords)
}
