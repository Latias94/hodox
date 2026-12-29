//! HODX framing. A frame has six magic bytes, a little-endian u16 version,
//! a little-endian u64 payload length, then exactly that many payload bytes.
//!
//! Decode one exact frame with [`EnvelopeHeader::decode_frame`]. Share a
//! [`BinaryBudget`] across the stream, including nested collections. The
//! `hodox-cook` crate validates the typed payload for each [`WireProtocol`].

/// Distinct portable representations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireProtocol {
    /// Compiled surface assets.
    Bundle,
    /// Portable simulation checkpoint.
    Checkpoint,
    /// Sparse checkpoint changes.
    Delta,
}

impl WireProtocol {
    /// Supported payload version for this protocol.
    pub const fn version(self) -> u16 {
        match self {
            Self::Bundle => 1,
            Self::Checkpoint | Self::Delta => 2,
        }
    }

    /// Six-byte wire identifier.
    pub const fn magic(self) -> [u8; 6] {
        match self {
            Self::Bundle => *b"HODXBN",
            Self::Checkpoint => *b"HODXCP",
            Self::Delta => *b"HODXDL",
        }
    }
}

/// Per-frame and cumulative byte limits for untrusted streams.
#[derive(Debug, Clone, Copy)]
pub struct BinaryLimits {
    /// Maximum payload bytes in a single frame.
    pub max_payload_bytes: u64,
    /// Maximum combined bytes, including headers.
    pub max_total_bytes: u64,
}

impl Default for BinaryLimits {
    fn default() -> Self {
        Self {
            max_payload_bytes: 64 << 20,
            max_total_bytes: 256 << 20,
        }
    }
}

/// Reusable counter shared by all decoders in a stream.
#[derive(Debug, Default)]
pub struct BinaryBudget {
    limits: BinaryLimits,
    used: u64,
}

impl BinaryBudget {
    /// Begin a fresh stream with caller-selected limits.
    pub fn new(limits: BinaryLimits) -> Self {
        Self { limits, used: 0 }
    }

    /// Charge once, leaving the prior total intact on failure.
    pub fn charge(&mut self, bytes: u64) -> Result<(), WireError> {
        let next = self.used.checked_add(bytes).ok_or(WireError::Overflow)?;
        if next > self.limits.max_total_bytes {
            return Err(WireError::BudgetExhausted);
        }
        self.used = next;
        Ok(())
    }

    /// Bytes consumed by successful charges.
    pub fn used(&self) -> u64 {
        self.used
    }
}

/// Recoverable framing or resource failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireError {
    /// Missing header or payload bytes.
    Truncated,
    /// Unknown six-byte magic.
    InvalidMagic,
    /// Version unsupported by this reader.
    UnsupportedVersion,
    /// Frame cannot be represented on this platform.
    Overflow,
    /// Individual payload exceeds its limit.
    PayloadTooLarge,
    /// Cumulative stream budget exceeded.
    BudgetExhausted,
    /// Extra bytes after a complete frame.
    TrailingBytes,
}

/// Canonical header for one frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EnvelopeHeader {
    /// Payload schema.
    pub protocol: WireProtocol,
    /// Byte count excluding this header.
    pub payload_len: u64,
}

impl EnvelopeHeader {
    /// Fixed header size.
    pub const LEN: usize = 16;
    /// Encode the header without allocating.
    pub fn encode(self) -> [u8; Self::LEN] {
        let mut bytes = [0; Self::LEN];
        bytes[..6].copy_from_slice(&self.protocol.magic());
        bytes[6..8].copy_from_slice(&self.protocol.version().to_le_bytes());
        bytes[8..].copy_from_slice(&self.payload_len.to_le_bytes());
        bytes
    }

    /// Parse a fixed-size header prefix, checking its length arithmetic.
    pub fn decode(bytes: &[u8]) -> Result<Self, WireError> {
        let h = bytes.first_chunk::<16>().ok_or(WireError::Truncated)?;
        let protocol = match &h[..6] {
            b"HODXBN" => WireProtocol::Bundle,
            b"HODXCP" => WireProtocol::Checkpoint,
            b"HODXDL" => WireProtocol::Delta,
            _ => return Err(WireError::InvalidMagic),
        };
        if h[6..8] != protocol.version().to_le_bytes() {
            return Err(WireError::UnsupportedVersion);
        }
        let mut len = [0; 8];
        len.copy_from_slice(&h[8..]);
        let header = Self {
            protocol,
            payload_len: u64::from_le_bytes(len),
        };
        header.frame_len()?;
        Ok(header)
    }

    /// Checked allocation size for a complete frame.
    pub fn frame_len(self) -> Result<usize, WireError> {
        usize::try_from(self.payload_len)
            .ok()
            .and_then(|n| n.checked_add(Self::LEN))
            .filter(|&n| n <= isize::MAX as usize)
            .ok_or(WireError::Overflow)
    }

    /// Validate one complete frame and charge it before handing out a payload slice.
    pub fn decode_frame<'a>(
        bytes: &'a [u8],
        budget: &mut BinaryBudget,
    ) -> Result<(Self, &'a [u8]), WireError> {
        let header = Self::decode(bytes)?;
        if header.payload_len > budget.limits.max_payload_bytes {
            return Err(WireError::PayloadTooLarge);
        }
        match bytes.len().cmp(&header.frame_len()?) {
            core::cmp::Ordering::Less => return Err(WireError::Truncated),
            core::cmp::Ordering::Greater => return Err(WireError::TrailingBytes),
            core::cmp::Ordering::Equal => {}
        }
        budget.charge(bytes.len() as u64)?;
        Ok((header, &bytes[Self::LEN..]))
    }
}
