//! Canonical surface compilation and HODX wire formats.

#![forbid(unsafe_code)]
#![no_std]

extern crate alloc;

use alloc::vec::Vec;
use hodox::wire::{BinaryBudget, EnvelopeHeader, WireError, WireProtocol};

pub mod diff;
mod quantization;
pub use quantization::*;

/// Validation failure at the compiler boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CookError {
    /// A coordinate, grid or passage is invalid.
    InvalidGeometry,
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
