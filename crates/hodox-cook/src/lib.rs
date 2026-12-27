//! Canonical surface compilation and HODX wire formats.
//!
//! [`RawMesh2d::compile`] and [`RawMesh3d::compile`] produce indexed assets
//! without enabling either runtime facade. Features `2d` and `3d` add tile
//! conversion. Register each selected [`CookedSeam`] once in the transaction
//! that mounts its endpoints.
//!
//! # Wire v1
//!
//! After the 16-byte HODX header, a `u8` count precedes a sorted directory
//! of `(u8 tag, u64 byte_length)` entries. Bodies follow contiguously in
//! directory order. All integers and binary64 bits are little endian. Maps,
//! vectors and UTF-8 strings start with a `u64` count. Maps use strictly
//! increasing logical keys. Booleans and option discriminants use `0` or `1`.
//!
//! * HODXBN tags 1–5 hold dimension/grid/flags, profiles, tiles, seams and
//!   links. Flag bit zero selects the optional debug string table at tag 6.
//! * HODXCP tags 1–11 follow the field order of [`PortableCheckpoint`].
//!   The optional candidate stores the same ordered fields inline, with no
//!   section directory and a mandatory absent candidate flag of its own.
//! * HODXDL tag 1 holds the base and target digests. Remaining tags are the
//!   checkpoint tags plus one, omitting sections without changes.
//!
//! The default decoders start a fresh [`BinaryBudget`]. For concatenated
//! streams pass each exact frame to `decode_with_budget` with the same
//! counter. The total covers frame bytes, decoded collections and topology
//! validation storage. Asset-owned references resolve against the named
//! bundle when loading a checkpoint.

#![forbid(unsafe_code)]
#![no_std]

extern crate alloc;

use alloc::vec::Vec;
use hodox::wire::{EnvelopeHeader, WireError, WireProtocol};

pub use hodox::wire::{BinaryBudget, BinaryLimits};
#[cfg(any(feature = "2d", feature = "3d"))]
pub mod bridge;
#[cfg(any(feature = "2d", feature = "3d"))]
pub use bridge::*;
pub mod bundle;
pub mod checkpoint;
mod codec;
pub mod delta;
pub mod diff;
pub mod slicer;
pub use bundle::*;
pub use checkpoint::*;
pub use delta::*;
pub use slicer::*;
mod quantization;
pub use quantization::*;

/// Validation failure at the compiler boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CookError {
    /// A coordinate, grid or passage is invalid.
    InvalidGeometry,
    /// A source edge has incompatible incident faces.
    NonManifoldEdge([u32; 2]),
    /// A source triangle is steeper than its product permits.
    ExceedsMaxSlope(u32),
    /// The frame belongs to a different HODX protocol.
    WrongProtocol,
    /// Missing, unknown or repeated section identifier.
    InvalidSection,
    /// Invalid scalar encoding, duplicate logical key or out-of-order data.
    NonCanonical,
    /// Dangling logical key, index or incompatible products.
    InvalidReference,
    /// A seam lacks matching boundary geometry or source evidence.
    InvalidSeam,
    /// Delta belongs to a different base.
    BaseDigestMismatch,
    /// Reconstructed state does not match the declared target.
    TargetDigestMismatch,
    /// Checkpoint was captured against a different stripped bundle.
    BundleDigestMismatch,
    /// The bound logical state violates a runtime invariant.
    #[cfg(any(feature = "2d", feature = "3d"))]
    World(hodox::TransactionError),
    /// Compact output would change a protected property.
    QuantizationLoss(QuantizationLoss),
    /// HODX framing or budget failure.
    Wire(WireError),
}

impl From<WireError> for CookError {
    fn from(error: WireError) -> Self {
        Self::Wire(error)
    }
}
#[cfg(any(feature = "2d", feature = "3d"))]
impl From<hodox::TransactionError> for CookError {
    fn from(error: hodox::TransactionError) -> Self {
        Self::World(error)
    }
}

/// A borrowed, validated frame. M0 treats payload contents as opaque bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CookedEnvelope<'a> {
    /// Schema selected by the frame magic.
    pub protocol: WireProtocol,
    /// Canonical section bytes supplied by the producer.
    pub payload: &'a [u8],
}
impl<'a> CookedEnvelope<'a> {
    /// Compute the unique header from the actual bytes.
    pub fn header(self) -> EnvelopeHeader {
        EnvelopeHeader {
            protocol: self.protocol,
            payload_len: self.payload.len() as u64,
        }
    }

    /// Encode a complete canonical frame.
    pub fn encode(self) -> Result<Vec<u8>, CookError> {
        let h = self.header();
        let mut result = Vec::with_capacity(h.frame_len()?);
        result.extend_from_slice(&h.encode());
        result.extend_from_slice(self.payload);
        Ok(result)
    }

    /// Decode exactly one frame using the stream's shared limits and counter.
    pub fn decode(bytes: &'a [u8], budget: &mut BinaryBudget) -> Result<Self, CookError> {
        let (header, payload) = EnvelopeHeader::decode_frame(bytes, budget)?;
        Ok(Self {
            protocol: header.protocol,
            payload,
        })
    }

    /// Hash the canonical frame without constructing a temporary buffer.
    pub fn digest(self) -> [u8; 32] {
        let mut h = blake3::Hasher::new_derive_key("hodox cooked envelope v1");
        h.update(&self.header().encode()).update(self.payload);
        *h.finalize().as_bytes()
    }
}

/// Runtime types used by producers and by the optional tile conversions.
pub use hodox;
/// Coordinate types used by the runtime facades.
pub use verim::{DVec2, DVec3};

/// Signed projected double area with the compiler's exact orientation fallback.
pub fn orient_2d(points: [[f64; 2]; 3]) -> f64 {
    slicer::area(points.map(|[x, y]| [x, 0., y]))
}

/// Test an offline triangle with the same degeneracy and slope rules as cooking.
pub fn walkable_3d(points: [[f64; 3]; 3], profile: hodox::identity::AgentProfile) -> bool {
    points.iter().flatten().all(|x| x.is_finite()) && slicer::check_face(points, profile, 0).is_ok()
}
