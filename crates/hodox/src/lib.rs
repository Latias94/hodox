//! Deterministic navigation on 2D and 3D walkable surfaces.

#![forbid(unsafe_code)]
#![no_std]

extern crate alloc;

pub mod filter;
pub mod hash;
pub mod identity;
pub mod math;
pub mod query;
pub mod seam;
pub mod wire;

pub use query::*;

#[cfg(any(feature = "2d", feature = "3d"))]
pub mod link;
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod spatial;
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod surface;
#[cfg(any(feature = "2d", feature = "3d"))]
pub use {link::*, surface::*};
