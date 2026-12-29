use super::*;

#[test]
fn isolated_seam_mask_clearance_and_staged_geometry_diffs() {
    let mut a = state();
    a.provisional = None;
    a.dirty_queue.get_mut(&TILE).unwrap().staged = Some(PortableReplacement::Inherited {
        origins: PortableFaceOrigins::Identity,
        tile: PortableNavTile {
            vertices: vec![[0.; 3], [1., 0., 0.], [0., 0., 1.]],
            triangles: vec![[0, 1, 2]],
            areas: vec![area(0)],
            area_costs: [1.; AREA_COUNT],
            logical_faces: vec![LogicalFaceId(0)],
            sheets: vec![SurfaceSheetId(0)],
            profile: profile(),
            wall_clearance: WallClearanceConvention::SolidBoundary,
            edge_clearance: BTreeMap::new(),
            epoch: TileEpoch(0),
        },
    });
    let check = |b: PortableCheckpoint, section, path, kind| {
        let diff = diff_checkpoints(&a, &b);
        assert_eq!(diff.0.len(), 1);
        let d = &diff.0[0];
        assert_eq!((d.section, d.path.as_str(), d.kind), (section, path, kind));
        let bytes = compute_delta(&a, &b).encode().unwrap();
        assert_eq!(
            apply_delta(&a, &SparseDelta::decode(&bytes).unwrap()).unwrap(),
            b
        );
    };
    let mut b = a.clone();
    b.seams.values_mut().next().unwrap().seam.interval[1] = 0.5;
    check(
        b,
        "SEAMS",
        "[(IslandId(0), 30)].interval[1]",
        DiffKind::Changed,
    );
    let mut b = a.clone();
    b.seam_masks.clear();
    check(
        b,
        "SEAM_MASKS",
        "[((IslandId(0), 30), 4)]",
        DiffKind::MissingRight,
    );
    let mut b = a.clone();
    b.tiles
        .get_mut(&TILE)
        .unwrap()
        .variant_edge_clearance
        .clear();
    check(
        b,
        "TILES",
        "[(IslandId(0), TileCoord(0, 0))].variant_edge_clearance[TileVariantId(0)][(0, 2)]",
        DiffKind::MissingRight,
    );
    let mut b = a.clone();
    let Some(PortableReplacement::Inherited { tile, .. }) =
        &mut b.dirty_queue.get_mut(&TILE).unwrap().staged
    else {
        unreachable!()
    };
    tile.vertices[1][0] = 2.;
    check(
        b,
        "DIRTY_QUEUE",
        "[(IslandId(0), TileCoord(0, 0))].staged.tile.vertices[1][0]",
        DiffKind::Changed,
    );
}

// Encode each root independently. The nested body follows the same field
// order without a directory, so this bypasses only cross-root validation.
fn reject_successor(prior: &PortableCheckpoint, change: impl FnOnce(&mut PortableCheckpoint)) {
    let mut root = prior.clone();
    let mut bytes = root.encode().unwrap();
    let start = section(&bytes, 11) + 1;
    let after = root.provisional.as_mut().unwrap();
    change(after);
    let encoded = after.encode().unwrap();
    let end = section(&bytes, 12);
    bytes[start..end].copy_from_slice(&encoded[section(&encoded, 1)..]);
    assert_eq!(root.validate(), Err(CookError::NonCanonical));
    assert_eq!(
        PortableCheckpoint::decode(&bytes),
        Err(CookError::NonCanonical)
    );
}

#[test]
fn candidate_revisions_and_allocators_are_monotonic() {
    let mut root = state();
    root.meta.topology.0 = 5;
    root.meta.admission.0 = 6;
    root.meta.pose.0 = 7;
    root.meta.next_group = 4;
    root.provisional.as_mut().unwrap().meta = root.meta;
    reject_successor(&root, |c| c.meta.topology.0 -= 1);
    reject_successor(&root, |c| c.meta.pose.0 -= 1);
    reject_successor(&root, |c| c.meta.admission.0 -= 1);
    reject_successor(&root, |c| c.meta.next_group -= 1);
    reject_successor(&root, |c| c.meta.next_link_id -= 1);
    reject_successor(&root, |c| c.meta.origin[0] += 1.);
    reject_successor(&root, |c| {
        c.islands.get_mut(&IslandId(1)).unwrap().yaw_rad = 0.5
    });
    reject_successor(&root, |c| c.tiles.get_mut(&TILE).unwrap().epoch.0 += 1);
    reject_successor(&root, |c| {
        c.links
            .get_mut(&LINK)
            .unwrap()
            .binding
            .as_mut()
            .unwrap()
            .desc
            .tag += 1
    });
    reject_successor(&root, |c| {
        c.links.get_mut(&LINK).unwrap().policy = OffMeshLinkPolicy::Closed
    });
    reject_successor(&root, |c| {
        c.meta.pose.0 += 1;
        c.meta.origin[0] += 1.;
    });
    reject_successor(&root, |c| c.meta.next_group += 1);
    reject_successor(&root, |c| {
        c.links
            .get_mut(&LINK)
            .unwrap()
            .binding
            .as_mut()
            .unwrap()
            .points[0][0] += 1.;
    });
    let after = root.provisional.as_mut().unwrap();
    after.links.get_mut(&LINK).unwrap().policy = OffMeshLinkPolicy::Closed;
    after.meta.admission.0 += 1;
    after.meta.next_group += 1;
    after.meta.next_link_id += 1;
    after.meta.topology.0 += 1;
    after.meta.pose.0 += 1;
    assert_eq!(
        PortableCheckpoint::decode(&root.encode().unwrap()).unwrap(),
        root
    );
}

#[test]
fn override_maps_are_canonical_and_charged_in_both_protocols() {
    let mut target = state();
    target.provisional = None;
    let mut base = target.clone();
    base.tiles
        .get_mut(&TILE)
        .unwrap()
        .variant_edge_clearance
        .clear();
    let empty = PortableCheckpoint::default();
    let storage = |cp: &PortableCheckpoint| {
        let mut budget = BinaryBudget::default();
        let bytes = cp.encode().unwrap();
        PortableCheckpoint::decode_with_budget(&bytes, &mut budget).unwrap();
        let full = budget.used() - bytes.len() as u64;
        let mut budget = BinaryBudget::default();
        let bytes = compute_delta(&empty, cp).encode().unwrap();
        SparseDelta::decode_with_budget(&bytes, &mut budget).unwrap();
        [full, budget.used() - bytes.len() as u64]
    };
    let minimum = 11
        * (size_of::<TileVariantId>()
            + size_of::<EdgeClearance>()
            + size_of::<(u32, u8)>()
            + size_of::<WallClearanceConvention>());
    for (with, without) in storage(&target).into_iter().zip(storage(&base)) {
        assert!(with - without >= minimum as u64);
    }
    for (id, map, error) in [
        (0, EdgeClearance::new(), CookError::NonCanonical),
        (
            0,
            BTreeMap::from([((0, 3), WallClearanceConvention::SolidBoundary)]),
            CookError::InvalidReference,
        ),
        (
            7,
            BTreeMap::from([((0, 1), WallClearanceConvention::SolidBoundary)]),
            CookError::InvalidReference,
        ),
    ] {
        let mut bad = base.clone();
        bad.tiles
            .get_mut(&TILE)
            .unwrap()
            .variant_edge_clearance
            .insert(TileVariantId(id), map);
        assert_eq!(bad.encode(), Err(error));
        assert_eq!(compute_delta(&base, &bad).encode(), Err(error));
    }
}

#[test]
fn invalid_override_keys_and_labels_fail_during_decode() {
    let mut root = state();
    root.provisional = None;
    root.tiles
        .get_mut(&TILE)
        .unwrap()
        .variant_edge_clearance
        .get_mut(&TileVariantId(0))
        .unwrap()
        .insert((1, 0), WallClearanceConvention::ErodedAgentCenter);
    let checkpoint = root.encode().unwrap();
    let delta = compute_delta(&PortableCheckpoint::default(), &root)
        .encode()
        .unwrap();
    // Skip the tile count and address, then the optional delta edit tag.
    // Each state begins with selection, epoch, absent owner, empty epochs,
    // and the override map count. The first product is the base.
    let tile = section(&checkpoint, 4) + 8 + 16;
    let edit = section(&delta, 5) + 8 + 16 + 1;
    let variant = 2 + 8 + 1 + 8 + 8;
    let edge = variant + 2 + 8;
    for (offset, value, error) in [
        (variant, 7, CookError::InvalidReference),
        (edge + 4, 3, CookError::InvalidReference),
        (edge + 5, 2, CookError::NonCanonical),
        // Change (1, 0) to (0, 0), out of order after (0, 2).
        (edge + 6, 0, CookError::NonCanonical),
    ] {
        let mut cp = checkpoint.clone();
        let mut dl = delta.clone();
        cp[tile + offset] = value;
        dl[edit + offset] = value;
        assert_eq!(PortableCheckpoint::decode(&cp), Err(error));
        assert_eq!(SparseDelta::decode(&dl), Err(error));
    }
}

#[test]
fn dual_roots_keep_independent_monotonic_group_counters() {
    let mut root = state();
    root.meta.next_group = 4;
    let prior = root.meta;
    root.provisional.as_mut().unwrap().meta.next_group = prior.next_group + 2;
    root.provisional.as_mut().unwrap().meta.topology.0 += 1;
    let decoded = PortableCheckpoint::decode(&root.encode().unwrap()).unwrap();
    assert_eq!(decoded, root);
    assert_eq!(decoded.meta, prior);
    let after = decoded.provisional.as_ref().unwrap();
    assert!(after.meta.topology > prior.topology);
    assert_eq!(after.meta.next_group, prior.next_group + 2);
    reject_successor(&root, |c| c.meta.next_group = prior.next_group - 1);
}

#[test]
fn retired_island_requires_a_strictly_newer_incarnation() {
    let mut root = state();
    let id = IslandId(2);
    let prior = root.retired_islands[&id];
    let candidate = root.provisional.as_mut().unwrap();
    candidate.meta.topology.0 += 1;
    candidate.retired_islands.remove(&id);
    candidate.islands.insert(
        id,
        PortableIsland {
            incarnation: IslandIncarnation(prior.0 + 1),
            ..Default::default()
        },
    );
    for incarnation in [prior, IslandIncarnation(prior.0 - 1)] {
        reject_successor(&root, |c| {
            c.islands.get_mut(&id).unwrap().incarnation = incarnation
        });
    }
}

#[test]
fn retired_island_history_cannot_disappear_or_regress() {
    let mut root = state();
    root.provisional.as_mut().unwrap().meta.topology.0 += 1;
    reject_successor(&root, |c| {
        c.retired_islands.get_mut(&IslandId(2)).unwrap().0 -= 1
    });
    root.provisional.as_mut().unwrap().retired_islands.clear();
    assert_eq!(root.encode(), Err(CookError::NonCanonical));
}

#[test]
fn surviving_island_pose_revision_cannot_regress_or_hide_motion() {
    let mut root = state();
    let id = IslandId(1);
    root.meta.pose.0 = 5;
    root.islands.get_mut(&id).unwrap().pose_revision.0 = 4;
    let candidate = root.provisional.as_mut().unwrap();
    candidate.meta.pose.0 = 6;
    candidate.meta.topology.0 += 1;
    candidate.islands.get_mut(&id).unwrap().pose_revision.0 = 4;
    reject_successor(&root, |c| {
        c.islands.get_mut(&id).unwrap().pose_revision.0 -= 1
    });
    reject_successor(&root, |c| {
        c.islands.get_mut(&id).unwrap().translation[0] += 1.
    });
}

#[test]
fn deferral_alone_reorders_work_and_round_trips_as_one_edit() {
    let mut base = state();
    base.provisional = None;
    let tile = base.dirty_queue.get_mut(&TILE).unwrap();
    tile.staged = None;
    tile.group = CoupledGroupId(0);
    assert_eq!(base.work_order(), [PEER, TILE]);
    let mut target = base.clone();
    target.dirty_queue.get_mut(&PEER).unwrap().deferral_count = u64::MAX;
    let decoded = PortableCheckpoint::decode(&target.encode().unwrap()).unwrap();
    assert_eq!(decoded.work_order(), [TILE, PEER]);
    let diff = diff_checkpoints(&base, &decoded);
    assert_eq!(diff.0.len(), 1);
    assert_eq!(diff.0[0].section, "DIRTY_QUEUE");
    assert_eq!(
        diff.0[0].path,
        "[(IslandId(0), TileCoord(1, 0))].deferral_count"
    );
    let patch = SparseDelta::decode(&compute_delta(&base, &decoded).encode().unwrap()).unwrap();
    assert_eq!(patch.dirty_queue.len(), 1);
    assert_eq!(apply_delta(&base, &patch).unwrap(), target);
}
