//! Compile indexed walkable surfaces into tiled assets and exchange portable navigation state.
//!
//! [Website](https://frankorz.com/hodox/) · [Interactive sandbox](https://frankorz.com/hodox/sandbox/) ·
//! [Source](https://github.com/Latias94/hodox) · [Host integration](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md)
//!
//! [`RawMesh2d::compile`], [`RawMesh3d::compile`], [`compile_tilemap_2d`] and
//! [`compile_hex_tilemap_2d`] all work with no default features and without
//! `spade`. Enable `2d` or `3d` to mount bundles, apply incremental tilemap
//! updates ([`compile_tilemap_2d_tile`], [`reconcile_tilemap_seams_2d`],
//! `apply_tilemap_tiles_2d`) and export or restore runtime worlds. The
//! compiler and codecs use `no_std` with `alloc`, so a host can cook procedural
//! levels and tilemaps at runtime without shipping an offline voxelizer.
//!
//! # Slice and round-trip a floor
//!
//! ```
//! use hodox_cook::{CookedBundle2d, RawMesh2d, TileGridSpec, hodox::identity::AgentProfile};
//!
//! let floor = RawMesh2d::new(
//!     vec![[0., 0.], [4., 0.], [4., 2.], [0., 2.]],
//!     vec![[0, 1, 2], [0, 2, 3]], AgentProfile::humanoid_default(),
//! );
//! let bundle = floor.compile(TileGridSpec::origin_zero(2.)).unwrap();
//! let bytes = bundle.encode().unwrap();
//! let loaded = CookedBundle2d::decode(&bytes).unwrap();
//! assert_eq!(loaded.tiles.len(), 2);
//! assert!(!loaded.seams.is_empty());
//! assert_eq!(loaded.digest().unwrap(), bundle.digest().unwrap());
//! ```
//!
//! The [`slicer`] preserves shared source edges and records the parent of a face
//! split by a tile cut. Coincident walls remain separate. Mount a complete bundle
//! or register each selected [`CookedSeam`] once alongside both of its endpoints.
//!
//! # Choose a frame
//!
//! | Protocol | Payload | Receiver |
//! | --- | --- | --- |
//! | HODXBN v1 | [`CookedBundle`] of profiles, tiles, seams and links | Verify the asset digest and mount the selected products. |
//! | HODXCP v2 | [`PortableCheckpoint`] with pending work and optional streaming candidate | Resolve each root’s product binding. |
//! | HODXDL v2 | [`SparseDelta`] between two checkpoints | Use [`apply_delta`] to retain the base or [`apply_delta_owned`] to reuse a disposable base; both verify base and target digests. |
//!
//! Compare divergent roots with [`diff::diff_checkpoints`]. Treat the wire budget
//! as a stream resource when processing a checkpoint followed by many deltas.
//!
//! # Wire layout
//!
//! After the 16-byte HODX header, a `u8` count precedes a sorted directory
//! of `(u8 tag, u64 byte_length)` entries. Bodies follow contiguously in
//! directory order. All integers and binary64 bits are little endian. Maps,
//! vectors and UTF-8 strings start with a `u64` count. Maps use strictly
//! increasing logical keys. Booleans and option discriminants use `0` or `1`.
//!
//! * HODXBN tags 1–5 hold dimension/grid/flags, profiles, tiles, seams and
//!   links. Flag bit zero selects the optional debug string table at tag 6.
//! * HODXCP tags 1–12 follow the field order of [`PortableCheckpoint`].
//!   The optional candidate stores the same ordered fields inline, with no
//!   section directory. Its absent candidate flag precedes its own area
//!   overrides at tag 12. Each root binds its own asset or empty grid.
//! * HODXDL tag 1 holds the base and target digests. Remaining tags are the
//!   checkpoint tags plus one, omitting sections without changes. Tag 12
//!   replaces the entire candidate. Tag 13 edits individual committed faces,
//!   including explicit tombstones for every removed override.
//!
//! The default decoders start a fresh [`BinaryBudget`]. For concatenated
//! streams pass each exact frame to `decode_with_budget` with the same
//! counter. The total covers frame bytes, decoded collections and topology
//! validation storage. Asset-owned references resolve against the named
//! bundle when loading a checkpoint.

#![forbid(unsafe_code)]
#![no_std]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![doc(
    html_logo_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark-512.png",
    html_favicon_url = "https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark.svg"
)]

extern crate alloc;

use alloc::vec::Vec;
use hodox::wire::{EnvelopeHeader, WireError, WireProtocol};

pub use hodox::wire::{BinaryBudget, BinaryLimits};
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub mod bridge;
#[cfg(any(feature = "2d", feature = "3d"))]
#[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
pub use bridge::*;
pub mod bundle;
pub mod checkpoint;
mod codec;
pub mod delta;
pub mod diff;
pub mod slicer;
pub mod tilemap;
pub use bundle::*;
pub use checkpoint::*;
pub use delta::*;
pub use slicer::*;
pub use tilemap::*;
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
    /// The runtime cannot supply the source witnesses required by a seam.
    MissingProvenance,
    /// A product falls outside the declared tile grid.
    GridMismatch,
    /// Multiple islands claim a single bundle border identity.
    BorderIdentityConflict,
    /// Delta belongs to a different base.
    BaseDigestMismatch,
    /// Reconstructed state does not match the declared target.
    TargetDigestMismatch,
    /// Checkpoint was captured against a different stripped bundle.
    BundleDigestMismatch,
    /// The bound logical state violates a runtime invariant.
    #[cfg(any(feature = "2d", feature = "3d"))]
    #[cfg_attr(docsrs, doc(cfg(any(feature = "2d", feature = "3d"))))]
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
