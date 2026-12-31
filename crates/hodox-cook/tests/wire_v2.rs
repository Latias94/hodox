//! Dimension-independent HODX v2 interoperability and canonicality.
#![no_std]
extern crate alloc;
use alloc::{boxed::Box, format, vec, vec::Vec};
use hodox::{
    filter::NavAreaId,
    identity::*,
    wire::{EnvelopeHeader, WireError, WireProtocol},
};
use hodox_cook::{
    diff::{DiffKind, diff_checkpoints, diff_envelopes},
    *,
};

fn area(i: u8) -> NavAreaId {
    NavAreaId::new(i).unwrap()
}
fn populated(n: u32) -> PortableCheckpoint {
    let mut root = PortableCheckpoint::default();
    root.meta.binding = ProductBinding::Bundle { digest: [7; 32] };
    let key = TileProductKey::default();
    root.tiles
        .insert(key.tile_key(), PortableTileState::default());
    root.area_overrides
        .insert(key, (0..n).map(|face| (face, area(1))).collect());
    root
}
fn round_trip(base: &PortableCheckpoint, target: &PortableCheckpoint) -> SparseDelta {
    let raw = target.encode().unwrap();
    assert_eq!(target.digest(), *blake3::hash(&raw).as_bytes());
    let decoded = PortableCheckpoint::decode(&raw).unwrap();
    assert_eq!(decoded.encode().unwrap(), raw);
    assert_eq!(&decoded, target);
    let bytes = compute_delta(base, target).encode().unwrap();
    let delta = SparseDelta::decode(&bytes).unwrap();
    assert_eq!(delta.encode().unwrap(), bytes);
    assert_eq!(apply_delta(base, &delta).unwrap(), decoded);
    assert_eq!(apply_delta_owned(base.clone(), &delta).unwrap(), decoded);
    delta
}
#[test]
fn protocol_versions_are_not_interchangeable() {
    let root = populated(1);
    let mut cp = root.encode().unwrap();
    let mut dl = compute_delta(&root, &root).encode().unwrap();
    let bundle = RawMesh2d::new(
        vec![[0., 0.], [1., 0.], [0., 1.]],
        vec![[0, 1, 2]],
        AgentProfile::new(0.2, 1., -0., 1.).unwrap(),
    )
    .compile(TileGridSpec::origin_zero(1.))
    .unwrap();
    let mut bn = bundle.encode().unwrap();
    assert_eq!(CookedBundle2d::decode(&bn).unwrap(), bundle);
    assert_eq!(bundle.profiles[0].profile.max_climb().to_bits(), 0);
    for (bytes, p, version) in [
        (&bn, WireProtocol::Bundle, 1u16),
        (&cp, WireProtocol::Checkpoint, 2),
        (&dl, WireProtocol::Delta, 2),
    ] {
        assert_eq!(p.version(), version);
        assert_eq!(bytes[..6], p.magic());
        assert_eq!(bytes[6..8], version.to_le_bytes());
        let frame = CookedEnvelope::decode(bytes, &mut BinaryBudget::default()).unwrap();
        assert_eq!(frame.protocol, p);
        assert_eq!(frame.encode().unwrap(), *bytes);
        assert!(diff_envelopes(frame, frame).0.is_empty());
        assert_eq!(EnvelopeHeader::decode(bytes).unwrap(), frame.header());
    }
    bn[6] = 2;
    cp[6] = 1;
    dl[6] = 1;
    let error = CookError::Wire(WireError::UnsupportedVersion);
    assert_eq!(CookedBundle2d::decode(&bn), Err(error));
    assert_eq!(PortableCheckpoint::decode(&cp), Err(error));
    assert_eq!(SparseDelta::decode(&dl), Err(error));
}
#[test]
fn single_tile_indexes_are_authored_in_both_dimensions() {
    let key = TileProductKey {
        island: IslandId(3),
        coord: TileCoord(-1, 1),
        variant: TileVariantId(0),
    };
    let grid = TileGridSpec::origin_zero(2.);
    let v = [[-1., 3.], [0., 4.], [-2., 4.], [-2., 2.], [0., 2.]];
    let profile = AgentProfile::humanoid_default();
    fn check<const D: usize>(
        v: Vec<[f64; D]>,
        key: TileKey,
        grid: TileGridSpec,
        profile: AgentProfile,
    ) {
        let mut mesh =
            RawMesh::new(v, vec![[1, 2, 3], [4, 1, 3]], profile).with_areas(vec![area(3), area(2)]);
        let b = mesh
            .compile_single_tile(key.coord, grid, key.island, key.variant)
            .unwrap();
        assert_eq!(b.tiles.len(), 1);
        assert!(b.seams.is_empty());
        let t = &b.tiles[&key];
        assert_eq!(t.vertices, mesh.vertices);
        assert_eq!(t.triangles, mesh.triangles);
        assert_eq!(t.areas, mesh.areas);
        assert_eq!(t.logical_faces, [LogicalFaceId(0), LogicalFaceId(1)]);
        assert_eq!(t.vertex_sources, [0, 1, 2, 3, 4].map(|i| i | (i << 32)));
        assert_eq!(CookedBundle::decode(&b.encode().unwrap()).unwrap(), b);
        mesh.triangles[1].swap(1, 2);
        assert_eq!(
            mesh.compile_single_tile(key.coord, grid, key.island, key.variant),
            Err(CookError::NonCanonical)
        );
        mesh.triangles[1].swap(1, 2);
        mesh.vertices[0][0] = -2.1;
        assert_eq!(
            mesh.compile_single_tile(key.coord, grid, key.island, key.variant),
            Err(CookError::GridMismatch)
        );
    }
    check(v.to_vec(), key, grid, profile);
    check(v.map(|[x, z]| [x, 1., z]).to_vec(), key, grid, profile);
}
#[test]
fn face_deltas_have_constant_size_per_edit_and_explicit_tombstones() {
    let key = TileProductKey::default();
    for n in [1, 4096] {
        let base = populated(n);
        let mut target = base.clone();
        let face = n - 1;
        target.area_overrides.get_mut(&key).unwrap()[face as usize].1 = area(2);
        let delta = round_trip(&base, &target);
        assert_eq!(delta.area_overrides.len(), 1);
        assert_eq!(delta.area_overrides[&(key, face)], Some(area(2)));
        let bytes = delta.encode().unwrap();
        assert_eq!(bytes[26], 13);
        assert_eq!(bytes.len(), 16 + 1 + 18 + 64 + 8 + 18 + 4 + 1 + 1);
        let diff = diff_checkpoints(&base, &target);
        assert_eq!(diff.0.len(), 1);
        assert_eq!(
            diff.0[0].path,
            format!("area_overrides[{key:?}].face[{face}]")
        );
        let empty = PortableCheckpoint::default();
        let mut removed = round_trip(&base, &empty);
        assert_eq!(removed.area_overrides.len(), n as usize);
        assert!(removed.area_overrides.values().all(Option::is_none));
        removed.area_overrides.remove(&(key, face));
        assert!(apply_delta(&base, &removed).is_err());
        let mut redundant = compute_delta(&base, &base);
        redundant.area_overrides.insert((key, 0), Some(area(1)));
        assert_eq!(apply_delta(&base, &redundant), Err(CookError::NonCanonical));
    }
    let base = populated(3);
    let mut mixed = base.clone();
    mixed
        .area_overrides
        .insert(key, vec![(1, area(4)), (2, area(1)), (6, area(2))]);
    assert_eq!(round_trip(&base, &mixed).area_overrides.len(), 3);
    let mut replacement = base.clone();
    replacement.tiles.get_mut(&key.tile_key()).unwrap().epoch = TileEpoch(5);
    replacement.area_overrides.clear();
    let delta = round_trip(&base, &replacement);
    assert_eq!(delta.area_overrides.len(), 3);
    assert!(delta.area_overrides.values().all(Option::is_none));
}
#[test]
fn provisional_policy_has_its_own_area_directory_and_revision() {
    let key = TileProductKey::default();
    let base = populated(3);
    let mut after = base.clone();
    after.area_overrides.get_mut(&key).unwrap().remove(1);
    let mut target = base.clone();
    target.provisional = Some(Box::new(after));
    assert!(target.validate().is_err());
    target.provisional.as_mut().unwrap().meta.admission.0 += 1;
    let delta = round_trip(&base, &target);
    assert!(delta.area_overrides.is_empty());
    assert!(delta.provisional.is_some());
    let mut other = target.clone();
    other
        .provisional
        .as_mut()
        .unwrap()
        .area_overrides
        .get_mut(&key)
        .unwrap()
        .remove(0);
    let diff = diff_checkpoints(&target, &other);
    assert_eq!(
        diff.0[0].path,
        format!("provisional.area_overrides[{key:?}].face[0]")
    );
    assert_eq!(diff.0[0].kind, DiffKind::MissingRight);
    round_trip(&target, &other);
}
#[test]
fn reject_invalid_product_groups_and_empty_claims() {
    let key = TileProductKey::default();
    for entries in [
        vec![],
        vec![(0, area(1)), (0, area(2))],
        vec![(2, area(1)), (1, area(1))],
    ] {
        let mut bad = populated(1);
        bad.area_overrides.insert(key, entries);
        assert_eq!(bad.encode(), Err(CookError::NonCanonical));
    }
    let mut root = populated(1);
    root.area_overrides.insert(
        TileProductKey {
            variant: TileVariantId(3),
            ..key
        },
        vec![(0, area(1))],
    );
    assert_eq!(root.encode(), Err(CookError::InvalidReference));
    root.area_overrides.clear();
    root.meta.binding = ProductBinding::Empty {
        grid: TileGridSpec::origin_zero(1.),
    };
    assert_eq!(root.encode(), Err(CookError::InvalidReference));
    root.tiles.clear();
    root.meta.binding = ProductBinding::Empty {
        grid: TileGridSpec::origin_zero(0.),
    };
    assert!(root.encode().is_err());
}
#[test]
fn convex_winding_rotation_and_vertex_limits_are_checked_without_a_facade() {
    let ring = vec![[0., 0.], [0.5, 0.], [1., 0.], [1., 1.], [0., 1.]];
    let make = |footprint| {
        let mut root = PortableCheckpoint::default();
        root.obstacles.insert(
            ObstacleId(2),
            PortableObstacle {
                shape: PortableObstacleShape::Convex {
                    footprint,
                    height_span: [-1., 2.],
                },
                active: true,
                ..Default::default()
            },
        );
        root
    };
    let valid = make(ring.clone());
    round_trip(&PortableCheckpoint::default(), &valid);
    let mut rotated = ring.clone();
    rotated.rotate_left(1);
    let mut reversed = ring.clone();
    reversed[1..].reverse();
    let mut closed = ring;
    closed.push(closed[0]);
    for bad in [
        rotated,
        reversed,
        closed,
        vec![[0., 0.]; MAX_OBSTACLE_VERTICES + 1],
        vec![[0., 0.], [1., 0.], [0.5, 0.25], [1., 1.], [0., 1.]],
    ] {
        assert!(make(bad).encode().is_err());
    }
}

#[test]
fn diff_distinguishes_binding_shape_and_island_components() {
    let mut root = PortableCheckpoint::default();
    let island = IslandId(1);
    root.islands.insert(
        island,
        PortableIsland {
            incarnation: IslandIncarnation(1),
            ..Default::default()
        },
    );
    root.obstacles.insert(
        ObstacleId(1),
        PortableObstacle {
            shape: PortableObstacleShape::Obb {
                center: [0.; 3],
                half_extents: [1., 0., 1.],
                yaw_rad: 0.,
            },
            ..Default::default()
        },
    );
    root.obstacles.insert(
        ObstacleId(2),
        PortableObstacle {
            shape: PortableObstacleShape::Convex {
                footprint: vec![[0., 0.], [1., 0.], [0., 1.]],
                height_span: [0., 1.],
            },
            ..Default::default()
        },
    );
    let mut other = root.clone();
    other.meta.binding = ProductBinding::Empty {
        grid: TileGridSpec::origin_zero(8.),
    };
    let obb = other.obstacles.get_mut(&ObstacleId(1)).unwrap();
    obb.island = island;
    let PortableObstacleShape::Obb { yaw_rad, .. } = &mut obb.shape else {
        unreachable!()
    };
    *yaw_rad = 0.25;
    let PortableObstacleShape::Convex { footprint, .. } =
        &mut other.obstacles.get_mut(&ObstacleId(2)).unwrap().shape
    else {
        unreachable!()
    };
    footprint[2][1] = 2.;
    round_trip(&root, &other);
    let diff = diff_checkpoints(&root, &other);
    assert_eq!(
        diff.0.iter().map(|d| d.path.as_str()).collect::<Vec<_>>(),
        [
            "binding.grid.tile_size",
            "[ObstacleId(1)].island",
            "[ObstacleId(1)].shape.yaw_rad",
            "[ObstacleId(2)].shape.footprint[2][1]"
        ]
    );
}

#[test]
fn a_candidate_cannot_reallocate_a_retired_slot() {
    let mut root = PortableCheckpoint::default();
    root.meta.next_link_id = 3;
    let mut after = root.clone();
    after.meta.topology.0 += 1;
    after.meta.next_link_id += 1;
    after.links.insert(
        OffMeshLinkId(1),
        PortableLink {
            policy: hodox::filter::OffMeshLinkPolicy::Closed,
            binding: None,
        },
    );
    after.validate().unwrap();
    root.provisional = Some(Box::new(after));
    assert_eq!(root.encode(), Err(CookError::NonCanonical));
}

#[test]
fn canonical_frames_match_pre_streaming_bytes() {
    let base = populated(4096);
    let mut target = base.clone();
    target
        .area_overrides
        .get_mut(&TileProductKey::default())
        .unwrap()[100]
        .1 = area(2);
    let bundle = RawMesh2d::new(
        vec![[-1., 0.], [3., 0.], [-1., 4.]],
        vec![[0, 1, 2]],
        AgentProfile::humanoid_default(),
    )
    .compile(TileGridSpec::origin_zero(1.))
    .unwrap();
    let frames = [
        bundle.encode().unwrap(),
        target.encode().unwrap(),
        compute_delta(&base, &target).encode().unwrap(),
    ];
    assert_eq!(
        frames.map(|bytes| format!("{}", blake3::hash(&bytes))),
        [
            "ab209f0dee66d542a89df5e0fc7dced50f36fbb07b3d6e389353dda20cf3e040",
            "1bd3151655124078601aba5c9ba3a255b60b126e8ce1cc812baef9782c22cf9a",
            "697b33f932c27fcf4641b6ea5d44ba5ad8de922258fe33e1fd8e264a96a194c6"
        ]
    );
}

#[test]
fn owned_relabel_reuses_face_storage_and_checks_both_digests() {
    let key = TileProductKey::default();
    let base = populated(4096);
    let storage = base.area_overrides[&key].as_ptr();
    let mut target = base.clone();
    target.area_overrides.get_mut(&key).unwrap()[42].1 = area(3);
    let mut delta = compute_delta(&base, &target);
    delta.base_digest[0] ^= 1;
    assert_eq!(
        apply_delta_owned(base.clone(), &delta),
        Err(CookError::BaseDigestMismatch)
    );
    delta.base_digest[0] ^= 1;
    delta.target_digest[0] ^= 1;
    assert_eq!(
        apply_delta_owned(base.clone(), &delta),
        Err(CookError::TargetDigestMismatch)
    );
    delta.target_digest[0] ^= 1;
    let patched = apply_delta_owned(base, &delta).unwrap();
    assert_eq!(patched, target);
    assert_eq!(patched.area_overrides[&key].as_ptr(), storage);
}
