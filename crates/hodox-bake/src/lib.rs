//! Offline surface baking for hodox.

#![forbid(unsafe_code)]

/// Failure at the offline geometry boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BakeError {
    /// An input contour or mesh is malformed.
    InvalidSurface,
    /// Canonical validation failed.
    Cook(hodox_cook::CookError),
}

/// Planar contour and interior holes, ready for constrained triangulation.
#[cfg(feature = "2d")]
#[derive(Debug, Clone, Default)]
pub struct RawSurface2d {
    /// Outer boundary in source order.
    pub contour: Vec<spade::Point2<f64>>,
    /// Inner exclusion contours.
    pub holes: Vec<Vec<spade::Point2<f64>>>,
}

/// Offline heightfield and voxelization parameters.
#[cfg(feature = "3d-rerecast")]
#[derive(Debug, Clone, Default)]
pub struct Bake3dSettings {
    /// Rerecast configuration before deriving grid dimensions.
    pub builder: rerecast::ConfigBuilder,
}

/// Triangle soup supplied to the offline heightfield builder.
#[cfg(feature = "3d-rerecast")]
#[derive(Debug, Clone, Default)]
pub struct RawSurface3d {
    /// Three world positions per triangle.
    pub triangles: Vec<[[f32; 3]; 3]>,
}
