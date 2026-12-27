//! Deterministic navigation on 2D and 3D walkable surfaces.

#![forbid(unsafe_code)]
#![no_std]

extern crate alloc;

#[cfg(any(feature = "2d", feature = "3d"))]
pub mod carve;
#[cfg(any(feature = "2d", feature = "3d"))]
pub use carve::*;
pub mod cow;
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod dynamic;
#[cfg(any(feature = "2d", feature = "3d"))]
pub use dynamic::*;
pub mod filter;
pub mod hash;
pub mod identity;
pub mod math;
pub mod query;
pub mod seam;
pub mod wire;

pub use query::*;

#[cfg(any(feature = "2d", feature = "3d"))]
pub mod island;
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod link;
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod spatial;
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod surface;
#[cfg(any(feature = "2d", feature = "3d"))]
pub use {island::*, link::*, surface::*};
