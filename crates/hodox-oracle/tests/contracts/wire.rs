use hodox::wire::*;
use hodox_cook::{
    CookError, CookedEnvelope,
    diff::{FieldDiff, diff_envelopes},
};

#[test]
fn canonical_frames_and_all_truncated_prefixes() {
    for (protocol, magic) in [
        (WireProtocol::Bundle, b"HODXBN"),
        (WireProtocol::Checkpoint, b"HODXCP"),
        (WireProtocol::Delta, b"HODXDL"),
    ] {
        let frame = CookedEnvelope {
            protocol,
            payload: &[0, 1, 255],
        };
        let bytes = frame.encode().unwrap();
        assert_eq!(&bytes[..6], magic);
        let version = if protocol == WireProtocol::Bundle {
            1
        } else {
            2
        };
        assert_eq!(&bytes[6..16], &[version, 0, 3, 0, 0, 0, 0, 0, 0, 0]);
        let mut budget = BinaryBudget::default();
        for n in 0..bytes.len() {
            assert_eq!(
                CookedEnvelope::decode(&bytes[..n], &mut budget),
                Err(CookError::Wire(WireError::Truncated))
            );
        }
        assert_eq!(budget.used(), 0);
        let decoded = CookedEnvelope::decode(&bytes, &mut budget).unwrap();
        assert_eq!(decoded, frame);
        assert_eq!(decoded.encode().unwrap(), bytes);
        assert_eq!(decoded.digest(), frame.digest());
        assert_eq!(budget.used(), bytes.len() as u64);
    }
}

#[test]
fn malformed_headers_are_recoverable() {
    let header = EnvelopeHeader {
        protocol: WireProtocol::Bundle,
        payload_len: 0,
    }
    .encode();
    for (i, error) in [
        (0, WireError::InvalidMagic),
        (6, WireError::UnsupportedVersion),
        (8, WireError::Truncated),
    ] {
        let mut bad = header;
        bad[i] ^= 1;
        assert_eq!(
            CookedEnvelope::decode(&bad, &mut BinaryBudget::default()),
            Err(CookError::Wire(error))
        );
    }
    let mut overflow = header;
    overflow[8..].fill(255);
    assert_eq!(EnvelopeHeader::decode(&overflow), Err(WireError::Overflow));
    let mut extra = header.to_vec();
    extra.push(0);
    assert_eq!(
        CookedEnvelope::decode(&extra, &mut BinaryBudget::default()),
        Err(CookError::Wire(WireError::TrailingBytes))
    );
    for i in 0..header.len() {
        for v in 0..=u8::MAX {
            let mut candidate = header;
            candidate[i] = v;
            if let Ok(frame) = CookedEnvelope::decode(&candidate, &mut BinaryBudget::default()) {
                assert_eq!(frame.encode().unwrap(), candidate);
            }
        }
    }
}

#[test]
fn budget_is_cumulative_checked_and_atomic() {
    let mut budget = BinaryBudget::new(BinaryLimits {
        max_total_bytes: 34,
        max_payload_bytes: 1,
    });
    let frame = CookedEnvelope {
        protocol: WireProtocol::Delta,
        payload: &[1],
    }
    .encode()
    .unwrap();
    for _ in 0..2 {
        CookedEnvelope::decode(&frame, &mut budget).unwrap();
    }
    assert_eq!(
        CookedEnvelope::decode(&frame, &mut budget),
        Err(CookError::Wire(WireError::BudgetExhausted))
    );
    assert_eq!(budget.charge(u64::MAX), Err(WireError::Overflow));
    let large = CookedEnvelope {
        protocol: WireProtocol::Delta,
        payload: &[1, 2],
    }
    .encode()
    .unwrap();
    assert_eq!(
        CookedEnvelope::decode(&large, &mut budget),
        Err(CookError::Wire(WireError::PayloadTooLarge))
    );
    assert_eq!(budget.used(), 34);
}

#[test]
fn diff_reports_missing_bytes_separately_from_zero() {
    let a = CookedEnvelope {
        protocol: WireProtocol::Checkpoint,
        payload: &[1, 2],
    };
    let b = CookedEnvelope {
        protocol: WireProtocol::Checkpoint,
        payload: &[1, 6, 0],
    };
    assert!(diff_envelopes(a, a).0.is_empty());
    assert_eq!(
        diff_envelopes(a, b).0,
        [
            FieldDiff::Length(2, 3),
            FieldDiff::Payload(1, Some(2), Some(6)),
            FieldDiff::Payload(2, None, Some(0))
        ]
    );
}
