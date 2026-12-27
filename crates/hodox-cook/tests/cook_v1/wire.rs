use super::*;

const TILE: TileAddress = (IslandId(0), TileCoord(0, 0));
const LINK: OffMeshLinkId = OffMeshLinkId(0);
pub(super) fn state() -> PortableCheckpoint {
    let mut cp = PortableCheckpoint::default();
    cp.meta.next_link_id = 3;
    cp.meta.next_obstacle_id = 2;
    cp.meta.origin = [1., 0., 3.];
    cp.meta.bundle_digest = [3; 32];
    cp.variants.insert(TILE, ActiveVariant::default());
    cp.links.insert(LINK, link());
    cp.policies.insert(LINK, OffMeshLinkPolicy::Open);
    cp.obstacles.insert(
        0,
        DynamicObstacle {
            island: IslandId(0),
            footprint: vec![[0., 0.], [1., 0.], [0., 1.]],
            heights: [0., 1.],
        },
    );
    cp.face_masks.insert(SurfaceKey::default(), 2);
    cp.seam_masks.insert(30, 4);
    cp.dirty_queue.insert(
        TILE,
        DirtyEntry {
            waiting_age: 2,
            coupled_group: 1,
            generation: 8,
        },
    );
    cp.staged.insert(
        TILE,
        StagedProgress {
            generation: 8,
            completed: 2,
            total: 4,
            result_digest: [4; 32],
        },
    );
    cp
}
pub(super) fn flipped() -> PortableCheckpoint {
    let mut b = state();
    b.meta.origin[0] = f64::from_bits(1f64.to_bits() ^ 1);
    b.variants.get_mut(&TILE).unwrap().epoch.0 ^= 1;
    b.links.get_mut(&LINK).unwrap().tag ^= 1;
    b.policies.insert(LINK, OffMeshLinkPolicy::DrainOnly);
    b.obstacles.get_mut(&0).unwrap().footprint[1][0] = b.meta.origin[0];
    *b.face_masks.get_mut(&SurfaceKey::default()).unwrap() ^= 1;
    *b.seam_masks.get_mut(&30).unwrap() ^= 1;
    b.dirty_queue.get_mut(&TILE).unwrap().waiting_age ^= 1;
    b.staged.get_mut(&TILE).unwrap().result_digest[3] ^= 1;
    b
}
#[test]
fn logical_diff_localizes_bits_and_absence_in_every_section() {
    let a = state();
    let b = flipped();
    let diff = diff_checkpoints(&a, &b);
    let paths = [
        ("META", "origin[0]"),
        ("VARIANTS", ".epoch"),
        ("LINKS", ".tag"),
        ("POLICIES", "[OffMeshLinkId(0)]"),
        ("OBSTACLES", ".footprint[1][0]"),
        ("FACE_MASKS", "SurfaceKey"),
        ("SEAM_MASKS", "[30]"),
        ("DIRTY_QUEUE", ".waiting_age"),
        ("STAGED", ".result_digest[3]"),
    ];
    assert_eq!(diff.0.len(), paths.len());
    for (d, (section, path)) in diff.0.iter().zip(paths) {
        assert_eq!(d.section, section);
        assert!(d.path.contains(path));
        assert_eq!(d.kind, DiffKind::Changed);
        let l = d.left_bits.as_ref().unwrap();
        let r = d.right_bits.as_ref().unwrap();
        assert_eq!(l.len(), r.len());
        assert_eq!(l[0] ^ r[0], 1);
        assert_eq!(l[1..], r[1..]);
    }
    let empty = PortableCheckpoint {
        meta: a.meta,
        ..Default::default()
    };
    for (left, right, kind) in [
        (&a, &empty, DiffKind::MissingRight),
        (&empty, &a, DiffKind::MissingLeft),
    ] {
        let missing = diff_checkpoints(left, right);
        assert_eq!(missing.0.len(), 8);
        for (d, (name, _)) in missing.0.iter().zip(&paths[1..]) {
            assert_eq!(d.section, *name);
            assert_eq!(d.kind, kind);
            assert_eq!(d.left_bits.is_none(), kind == DiffKind::MissingLeft);
            assert_ne!(d.left_bits.is_some(), d.right_bits.is_some())
        }
    }
}
#[test]
fn sparse_closure_removal_order_and_digest_guards() {
    let a = state();
    let mut b = flipped();
    let other = (IslandId(0), TileCoord(2, -1));
    b.meta.dimension = 3;
    b.meta.origin[1] = 1.;
    b.meta.topology = TopologyRevision(8);
    b.meta.admission = AdmissionRevision(9);
    b.meta.pose = PoseRevision(3);
    b.meta.connectivity_complete = false;
    b.variants.insert(
        other,
        ActiveVariant {
            variant: TileVariantId(19),
            epoch: TileEpoch(4),
        },
    );
    b.dirty_queue.insert(
        other,
        DirtyEntry {
            waiting_age: 12,
            ..Default::default()
        },
    );
    b.policies
        .insert(OffMeshLinkId(1), OffMeshLinkPolicy::Closed);
    assert_eq!(b.work_order(), [other, TILE]);
    let empty = PortableCheckpoint::default();
    for (base, target) in [(&a, &b), (&b, &a), (&a, &empty), (&empty, &a), (&a, &a)] {
        let raw = target.encode().unwrap();
        assert_eq!(&raw[..8], b"HODXCP\x01\0");
        assert_eq!(target.digest(), *blake3::hash(&raw).as_bytes());
        let decoded = PortableCheckpoint::decode(&raw).unwrap();
        assert_eq!(raw, decoded.encode().unwrap());
        assert_eq!(decoded.work_order(), target.work_order());
        let d = compute_delta(base, target);
        let bytes = d.encode().unwrap();
        assert_eq!(&bytes[..8], b"HODXDL\x01\0");
        let patch = SparseDelta::decode(&bytes).unwrap();
        assert_eq!(bytes, patch.encode().unwrap());
        let applied = apply_delta(base, &patch).unwrap();
        assert_eq!(raw, applied.encode().unwrap());
        assert!(diff_checkpoints(target, &applied).is_empty());
    }
    let mut d = compute_delta(&a, &b);
    assert_eq!(apply_delta(&b, &d), Err(CookError::BaseDigestMismatch));
    d.target_digest[5] ^= 1;
    assert_eq!(apply_delta(&a, &d), Err(CookError::TargetDigestMismatch));
    let mut d = compute_delta(&a, &a);
    assert_eq!(d.encode().unwrap().len(), 16 + 1 + 9 + 64);
    d.links.insert(LINK, Some(link()));
    assert_eq!(apply_delta(&a, &d), Err(CookError::NonCanonical));
}

// Directory offsets are computed independently of the decoder.
fn section(frame: &[u8], tag: u8) -> usize {
    let count = frame[16] as usize;
    let mut offset = 17 + 9 * count;
    for i in 0..count {
        let pos = 17 + 9 * i;
        if frame[pos] == tag {
            return offset;
        }
        offset += u64::from_le_bytes(frame[pos + 1..pos + 9].try_into().unwrap()) as usize;
    }
    panic!("missing tag")
}
#[test]
fn invalid_nested_lengths_floats_indices_and_keys_are_rejected() {
    let bytes = products(rect().compile(grid()).unwrap()).encode().unwrap();
    let tiles = section(&bytes, 3);
    let first_vertex_count = tiles + 8 + 24 + 4;
    for offset in [
        8,
        18,
        tiles,
        first_vertex_count,
        section(&bytes, 4) + 8 + 8 + 2 * (24 + 5) + 8 + 16 + 4 + 9,
    ] {
        let mut bad = bytes.clone();
        bad[offset..offset + 8].copy_from_slice(&u64::MAX.to_le_bytes());
        assert!(CookedBundle2d::decode(&bad).is_err());
    }
    for v in [-0., f64::INFINITY, f64::NAN] {
        let mut bad = bytes.clone();
        bad[first_vertex_count + 8..first_vertex_count + 16].copy_from_slice(&v.to_le_bytes());
        assert_eq!(CookedBundle2d::decode(&bad), Err(CookError::NonCanonical))
    }
    let mut bad = bytes.clone();
    bad[tiles + 32..tiles + 36].copy_from_slice(&1000u32.to_le_bytes());
    assert_eq!(
        CookedBundle2d::decode(&bad),
        Err(CookError::InvalidReference)
    );
    let mut bad = bytes.clone();
    let n = u64::from_le_bytes(
        bad[first_vertex_count..first_vertex_count + 8]
            .try_into()
            .unwrap(),
    ) as usize;
    let tri = first_vertex_count + 24 + n * 24;
    bad[tri..tri + 4].copy_from_slice(&u32::MAX.to_le_bytes());
    assert!(CookedBundle2d::decode(&bad).is_err());
    let mut cp = state();
    cp.policies
        .insert(OffMeshLinkId(1), OffMeshLinkPolicy::Closed);
    let mut bad = cp.encode().unwrap();
    let k = section(&bad, 4) + 8;
    bad[k + 9..k + 17].fill(0);
    assert_eq!(
        PortableCheckpoint::decode(&bad),
        Err(CookError::NonCanonical)
    );
    let mut bad = cp.encode().unwrap();
    let k = section(&bad, 4) + 8;
    bad[k..k + 8].copy_from_slice(&2u64.to_le_bytes());
    assert_eq!(
        PortableCheckpoint::decode(&bad),
        Err(CookError::NonCanonical)
    );
    let mut bad = cp.encode().unwrap();
    let k = section(&bad, 5) + 8 + 8 + 8;
    bad[k..k + 8].copy_from_slice(&u64::MAX.to_le_bytes());
    assert!(PortableCheckpoint::decode(&bad).is_err());
    let mut bad = compute_delta(&PortableCheckpoint::default(), &cp)
        .encode()
        .unwrap();
    let k = section(&bad, 5) + 8 + 8;
    bad[k] = 2;
    assert_eq!(SparseDelta::decode(&bad), Err(CookError::NonCanonical));
}
macro_rules! stress {
    ($ty:ty,$frame:expr) => {{
        let valid = $frame;
        for length in 0..valid.len() {
            assert!(<$ty>::decode(&valid[..length]).is_err());
        }
        let mut extra = valid.clone();
        extra.push(0);
        assert!(<$ty>::decode(&extra).is_err());
        let len = (extra.len() - 16) as u64;
        extra[8..16].copy_from_slice(&len.to_le_bytes());
        assert!(<$ty>::decode(&extra).is_err());
        let mut bad = valid.clone();
        bad[17] = 0xff;
        assert!(<$ty>::decode(&bad).is_err());
        let mut budget = BinaryBudget::default();
        <$ty>::decode_with_budget(&valid, &mut budget).unwrap();
        let used = budget.used();
        assert!(used > valid.len() as u64);
        let limits = BinaryLimits {
            max_payload_bytes: valid.len() as u64,
            max_total_bytes: used - 1,
        };
        assert_eq!(
            <$ty>::decode_with_limits(&valid, limits),
            Err(CookError::Wire(WireError::BudgetExhausted))
        );
        let mut budget = BinaryBudget::new(BinaryLimits {
            max_total_bytes: used * 2 - 1,
            ..limits
        });
        <$ty>::decode_with_budget(&valid, &mut budget).unwrap();
        assert_eq!(
            <$ty>::decode_with_budget(&valid, &mut budget),
            Err(CookError::Wire(WireError::BudgetExhausted))
        );
        assert_eq!(
            <$ty>::decode_with_limits(
                &valid,
                BinaryLimits {
                    max_payload_bytes: 0,
                    ..limits
                }
            ),
            Err(CookError::Wire(WireError::PayloadTooLarge))
        );
        let mut mutated = valid.clone();
        for i in 0..valid.len() {
            for bit in 0..8 {
                mutated[i] = valid[i] ^ (1 << bit);
                if let Ok(decoded) = <$ty>::decode(&mutated) {
                    assert_eq!(decoded.encode().unwrap(), mutated)
                }
            }
            mutated[i] = valid[i];
        }
    }};
}
#[test]
fn truncated_mutated_and_cumulatively_over_budget_frames() {
    let small = mesh(vec![[0., 0.], [2., 0.], [0., 1.]], vec![[0, 1, 2]]);
    stress!(
        CookedBundle2d,
        small.clone().compile(grid()).unwrap().encode().unwrap()
    );
    stress!(
        CookedBundle3d,
        ramp(small).compile(grid()).unwrap().encode().unwrap()
    );
    stress!(PortableCheckpoint, state().encode().unwrap());
    stress!(
        SparseDelta,
        compute_delta(&PortableCheckpoint::default(), &state())
            .encode()
            .unwrap()
    );
}
