//! Offline structural and bit-level comparison of M0 frames.

use crate::CookedEnvelope;
use alloc::vec::Vec;
use hodox::wire::WireProtocol;

/// One differing field or payload byte. Missing data stays distinct from zero.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FieldDiff {
    /// Different payload schemas.
    Protocol(WireProtocol, WireProtocol),
    /// Different declared payload lengths.
    Length(u64, u64),
    /// Offset and original bytes for bit inspection.
    Payload(usize, Option<u8>, Option<u8>),
}

/// Header differences followed by payload differences in offset order.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct CheckpointDiff(pub Vec<FieldDiff>);
/// Report all differences without encoding temporary frames.
pub fn diff_envelopes(a: CookedEnvelope<'_>, b: CookedEnvelope<'_>) -> CheckpointDiff {
    let mut fields = Vec::new();
    if a.protocol != b.protocol {
        fields.push(FieldDiff::Protocol(a.protocol, b.protocol));
    }
    if a.payload.len() != b.payload.len() {
        fields.push(FieldDiff::Length(
            a.header().payload_len,
            b.header().payload_len,
        ));
    }
    for i in 0..a.payload.len().max(b.payload.len()) {
        let x = a.payload.get(i).copied();
        let y = b.payload.get(i).copied();
        if x != y {
            fields.push(FieldDiff::Payload(i, x, y));
        }
    }
    CheckpointDiff(fields)
}
