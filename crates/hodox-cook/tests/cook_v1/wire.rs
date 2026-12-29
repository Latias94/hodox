use super::*;

const TILE: TileAddress = (IslandId(0), TileCoord(0, 0));
const PEER: TileAddress = (IslandId(0), TileCoord(1, 0));
const LINK: OffMeshLinkId = OffMeshLinkId(0);
pub(super) fn state() -> PortableCheckpoint {
    let mut cp = PortableCheckpoint::default();
    cp.meta.next_link_id = 3;
    cp.meta.next_group = 2;
    cp.meta.origin = [1., 0., 3.];
    cp.meta.binding = ProductBinding::Bundle { digest: [3; 32] };
    cp.islands.insert(
        IslandId(1),
        PortableIsland {
            incarnation: IslandIncarnation(1),
            translation: [1., 0., 0.],
            ..Default::default()
        },
    );
    cp.retired_islands.insert(IslandId(2), IslandIncarnation(3));
    let mut tile = PortableTileState::default();
    tile.variant_edge_clearance.insert(
        TileVariantId(0),
        BTreeMap::from([((0, 2), WallClearanceConvention::SolidBoundary)]),
    );
    cp.tiles.insert(TILE, tile);
    cp.tiles.insert(PEER, PortableTileState::default());
    cp.seams.insert(
        (IslandId(0), 30),
        SeamBinding {
            tile_a: TILE.1,
            edge_a: (0, 0),
            tile_b: PEER.1,
            edge_b: (0, 0),
            seam: CanonicalSeam {
                border: 30,
                interval: [0., 1.],
                sheet: SurfaceSheetId(0),
                provenance: SeamProvenance::ExplicitBorderContract(6),
                outgoing: SeamHeightProfile::new(vec![(0., 0.), (1., 0.)]).unwrap(),
                incoming: SeamHeightProfile::new(vec![(0., 0.), (1., 0.)]).unwrap(),
            },
        },
    );
    let desc = link();
    cp.links.insert(
        LINK,
        PortableLink {
            policy: OffMeshLinkPolicy::Open,
            binding: Some(PortableLinkBinding {
                desc: PortableLinkDesc {
                    start: PortableAnchor::World(desc.start),
                    end: PortableAnchor::World(desc.end),
                    bidirectional: desc.bidirectional,
                    cost_multiplier: desc.cost_multiplier,
                    area: desc.area,
                    tag: desc.tag,
                    traversal: desc.traversal,
                    max_snap_distance: desc.max_snap_distance,
                },
                state: LinkBindingState::Active,
                incident_faces: [vec![SurfaceKey::default()], vec![SurfaceKey::default()]],
                profiles: [Some(profile()); 2],
                local_points: [desc.start, desc.end],
                points: [desc.start, desc.end],
            }),
        },
    );
    let obstacle = PortableObstacle {
        island: IslandId(0),
        shape: PortableObstacleShape::Aabb {
            min: [0.; 3],
            max: [1., 0., 1.],
        },
        padding: 0.25,
        active: true,
    };
    cp.obstacles.insert(ObstacleId(0), obstacle.clone());
    cp.face_masks.insert(TILE, vec![2]);
    cp.seam_masks.insert(((IslandId(0), 30), 4));
    cp.dirty_queue.insert(
        TILE,
        PortableDirtyWork {
            group: CoupledGroupId(1),
            first_enqueued_tick: 2,
            deferral_count: 0,
            footprints: vec![obstacle.clone()],
            sheets: vec![SurfaceSheetId(0)],
            staged: Some(PortableReplacement::FullyBlocked),
        },
    );
    cp.dirty_queue.insert(
        PEER,
        PortableDirtyWork {
            group: CoupledGroupId(1),
            first_enqueued_tick: 1,
            deferral_count: 0,
            footprints: vec![obstacle],
            sheets: vec![SurfaceSheetId(0)],
            staged: None,
        },
    );
    cp.provisional = Some(alloc::boxed::Box::new(cp.clone()));
    cp
}
pub(super) fn flipped() -> PortableCheckpoint {
    let mut b = state();
    b.meta.origin[0] = f64::from_bits(1f64.to_bits() ^ 1);
    b.islands.get_mut(&IslandId(1)).unwrap().translation[0] = b.meta.origin[0];
    b.retired_islands.get_mut(&IslandId(2)).unwrap().0 ^= 1;
    let tile = b.tiles.get_mut(&TILE).unwrap();
    tile.epoch.0 ^= 1;
    tile.variant_edge_clearance
        .get_mut(&TileVariantId(0))
        .unwrap()
        .insert((0, 2), WallClearanceConvention::ErodedAgentCenter);
    b.seams.get_mut(&(IslandId(0), 30)).unwrap().seam.provenance =
        SeamProvenance::ExplicitBorderContract(7);
    b.links
        .get_mut(&LINK)
        .unwrap()
        .binding
        .as_mut()
        .unwrap()
        .desc
        .tag ^= 1;
    b.links.get_mut(&LINK).unwrap().policy = OffMeshLinkPolicy::DrainOnly;
    let PortableObstacleShape::Aabb { max, .. } =
        &mut b.obstacles.get_mut(&ObstacleId(0)).unwrap().shape
    else {
        unreachable!()
    };
    max[0] = b.meta.origin[0];
    b.face_masks.get_mut(&TILE).unwrap()[0] ^= 1;
    b.dirty_queue.get_mut(&TILE).unwrap().first_enqueued_tick ^= 1;
    let candidate = b.provisional.as_mut().unwrap();
    candidate.meta.origin = b.meta.origin;
    candidate.meta.topology.0 ^= 1;
    candidate.meta.pose.0 ^= 1;
    candidate
        .islands
        .get_mut(&IslandId(1))
        .unwrap()
        .pose_revision
        .0 ^= 1;
    candidate.meta.admission.0 ^= 1;
    b
}
#[test]
fn logical_diff_localizes_bits_and_absence_in_every_section() {
    let a = state();
    let b = flipped();
    let diff = diff_checkpoints(&a, &b);
    let paths = [
        ("META", "origin[0]"),
        ("ISLANDS", "[IslandId(1)].translation[0]"),
        ("RETIRED_ISLANDS", "[IslandId(2)].incarnation"),
        ("TILES", "[(IslandId(0), TileCoord(0, 0))].epoch"),
        (
            "TILES",
            "[(IslandId(0), TileCoord(0, 0))].variant_edge_clearance[TileVariantId(0)][(0, 2)]",
        ),
        ("SEAMS", "[(IslandId(0), 30)].provenance"),
        ("LINKS", "[OffMeshLinkId(0)].policy"),
        ("LINKS", "[OffMeshLinkId(0)].binding.desc.tag"),
        ("OBSTACLES", "[ObstacleId(0)].shape.max[0]"),
        ("FACE_MASKS", "[(IslandId(0), TileCoord(0, 0))][0]"),
        (
            "DIRTY_QUEUE",
            "[(IslandId(0), TileCoord(0, 0))].first_enqueued_tick",
        ),
        ("META", "provisional.origin[0]"),
        ("META", "provisional.topology"),
        ("META", "provisional.pose"),
        ("META", "provisional.admission"),
        ("ISLANDS", "provisional.[IslandId(1)].pose_revision"),
    ];
    assert_eq!(diff.0.len(), paths.len());
    for (d, (section, path)) in diff.0.iter().zip(paths) {
        assert_eq!(d.section, section);
        assert_eq!(d.path, path);
        assert_eq!(d.kind, DiffKind::Changed);
        let l = d.left_bits.as_ref().unwrap();
        let r = d.right_bits.as_ref().unwrap();
        // The provenance tag precedes the contract ID. Every other change
        // flips the low bit of the first byte of the reported field.
        let mut expected = l.clone();
        expected[usize::from(section == "SEAMS")] ^= 1;
        assert_eq!(&expected, r, "{section} {path}");
    }
    let empty = PortableCheckpoint {
        meta: a.meta,
        ..Default::default()
    };
    let missing_paths = [
        ("ISLANDS", "[IslandId(1)]"),
        ("RETIRED_ISLANDS", "[IslandId(2)]"),
        ("TILES", "[(IslandId(0), TileCoord(0, 0))]"),
        ("TILES", "[(IslandId(0), TileCoord(1, 0))]"),
        ("SEAMS", "[(IslandId(0), 30)]"),
        ("LINKS", "[OffMeshLinkId(0)]"),
        ("OBSTACLES", "[ObstacleId(0)]"),
        ("FACE_MASKS", "[(IslandId(0), TileCoord(0, 0))]"),
        ("SEAM_MASKS", "[((IslandId(0), 30), 4)]"),
        ("DIRTY_QUEUE", "[(IslandId(0), TileCoord(0, 0))]"),
        ("DIRTY_QUEUE", "[(IslandId(0), TileCoord(1, 0))]"),
        ("PROVISIONAL", "candidate"),
    ];
    for (left, right, kind) in [
        (&a, &empty, DiffKind::MissingRight),
        (&empty, &a, DiffKind::MissingLeft),
    ] {
        let missing = diff_checkpoints(left, right);
        assert_eq!(missing.0.len(), missing_paths.len());
        for (d, expected) in missing.0.iter().zip(missing_paths) {
            assert_eq!((d.section, d.path.as_str()), expected);
            assert_eq!(d.kind, kind);
            assert_eq!(d.left_bits.is_none(), kind == DiffKind::MissingLeft);
            assert_ne!(d.left_bits.is_some(), d.right_bits.is_some())
        }
    }
}

#[test]
fn logical_diff_distinguishes_anchor_frames_at_the_same_point() {
    let a = state();
    let mut b = a.clone();
    let binding = b.links.get_mut(&LINK).unwrap().binding.as_mut().unwrap();
    let PortableAnchor::World(point) = binding.desc.start else {
        unreachable!()
    };
    binding.desc.start = PortableAnchor::IslandLocal {
        island: binding.incident_faces[0][0].island,
        point,
    };
    let diff = diff_checkpoints(&a, &b);
    assert_eq!(diff.0.len(), 2);
    assert_eq!(diff.0[0].section, "LINKS");
    assert!(diff.0[0].path.ends_with(".desc.start.kind"));
    assert_eq!(diff.0[0].kind, DiffKind::Changed);
    assert!(diff.0[1].path.ends_with(".desc.start.island"));
    assert_eq!(diff.0[1].kind, DiffKind::MissingLeft);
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
    b.provisional = None;
    b.tiles.insert(
        other,
        PortableTileState {
            variant: TileVariantId(19),
            epoch: TileEpoch(4),
            ..Default::default()
        },
    );
    b.dirty_queue.insert(
        other,
        PortableDirtyWork {
            first_enqueued_tick: 0,
            ..b.dirty_queue[&PEER].clone()
        },
    );
    b.links.insert(
        OffMeshLinkId(1),
        PortableLink {
            policy: OffMeshLinkPolicy::Closed,
            binding: None,
        },
    );
    assert_eq!(b.work_order(), [other, PEER]);
    let empty = PortableCheckpoint::default();
    for (base, target) in [(&a, &b), (&b, &a), (&a, &empty), (&empty, &a), (&a, &a)] {
        let raw = target.encode().unwrap();
        assert_eq!(&raw[..8], b"HODXCP\x02\0");
        assert_eq!(target.digest(), *blake3::hash(&raw).as_bytes());
        let decoded = PortableCheckpoint::decode(&raw).unwrap();
        assert_eq!(raw, decoded.encode().unwrap());
        assert_eq!(decoded.work_order(), target.work_order());
        let d = compute_delta(base, target);
        let bytes = d.encode().unwrap();
        assert_eq!(&bytes[..8], b"HODXDL\x02\0");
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
    d.links.insert(LINK, Some(a.links[&LINK].clone()));
    assert_eq!(apply_delta(&a, &d), Err(CookError::NonCanonical));
}

#[test]
fn candidate_nesting_is_rejected_by_both_protocols() {
    let base = PortableCheckpoint::default();
    let mut root = state();
    let mut checkpoint = root.encode().unwrap();
    let mut delta = compute_delta(&base, &root).encode().unwrap();
    // The candidate flag precedes its empty area directory.
    let flag = section(&checkpoint, 12) - 9;
    checkpoint[flag] = 1;
    let flag = delta.len() - 9;
    delta[flag] = 1;
    assert_eq!(
        PortableCheckpoint::decode(&checkpoint),
        Err(CookError::NonCanonical)
    );
    assert_eq!(SparseDelta::decode(&delta), Err(CookError::NonCanonical));

    let nested = root.provisional.clone();
    root.provisional.as_mut().unwrap().provisional = nested;
    assert_eq!(root.encode(), Err(CookError::NonCanonical));
    assert_eq!(
        compute_delta(&base, &root).encode(),
        Err(CookError::NonCanonical)
    );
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
    let first_vertex_count = tiles + 8 + 18 + 4;
    for offset in [
        8,
        18,
        tiles,
        first_vertex_count,
        section(&bytes, 4) + 8 + 8 + 2 * (18 + 5) + 8 + 16 + 4 + 9,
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
    bad[tiles + 26..tiles + 30].copy_from_slice(&1000u32.to_le_bytes());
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
    // Three u64 counts precede the first triangle index (vertices, sources, triangles).
    let tri = first_vertex_count + 24 + n * 24;
    bad[tri..tri + 4].copy_from_slice(&u32::MAX.to_le_bytes());
    assert_eq!(
        CookedBundle2d::decode(&bad),
        Err(CookError::InvalidReference)
    );
    let mut cp = state();
    cp.provisional.as_mut().unwrap().meta.topology.0 += 1;
    cp.islands.insert(
        IslandId(3),
        PortableIsland {
            incarnation: IslandIncarnation(1),
            ..Default::default()
        },
    );
    cp.provisional
        .as_mut()
        .unwrap()
        .retired_islands
        .insert(IslandId(3), IslandIncarnation(1));
    let mut bad = cp.encode().unwrap();
    let k = section(&bad, 2) + 8;
    bad[k + 56..k + 64].fill(0);
    assert_eq!(
        PortableCheckpoint::decode(&bad),
        Err(CookError::NonCanonical)
    );
    let mut bad = cp.encode().unwrap();
    let k = section(&bad, 2) + 8;
    bad[k..k + 8].copy_from_slice(&2u64.to_le_bytes());
    assert_eq!(
        PortableCheckpoint::decode(&bad),
        Err(CookError::NonCanonical)
    );
    let mut bad = cp.encode().unwrap();
    let k = section(&bad, 10) + 8 + 16 + 8 + 8 + 8;
    bad[k..k + 8].copy_from_slice(&u64::MAX.to_le_bytes());
    assert!(PortableCheckpoint::decode(&bad).is_err());
    let mut bad = compute_delta(&PortableCheckpoint::default(), &cp)
        .encode()
        .unwrap();
    let k = section(&bad, 7) + 8 + 8;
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

#[path = "validation.rs"]
mod validation;
