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
