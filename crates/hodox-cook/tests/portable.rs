//! Independent root sources, concrete product validation and replay.
#![no_std]
#![cfg(any(feature = "2d", feature = "3d"))]
extern crate alloc;
use alloc::vec;
use hodox::{filter::NavAreaId, identity::*, wire::WireError};
use hodox_cook::*;
const CELL: TileCoord = TileCoord(0, 0);
const GRID: TileGridSpec = TileGridSpec::origin_zero(8.);
fn area(i: u8) -> NavAreaId {
    NavAreaId::new(i).unwrap()
}
fn profile() -> AgentProfile {
    AgentProfile::new(0.125, 1., 0., 1.).unwrap()
}
fn limited(total: u64) -> BinaryBudget {
    BinaryBudget::new(BinaryLimits {
        max_total_bytes: total,
        ..Default::default()
    })
}
#[cfg(feature = "3d")]
#[test]
fn spatial_runtime_keeps_elevation_and_checks_a_shared_stream_budget() {
    use hodox::{CarvePolygon2d, DynamicObstacle3d};
    let bundle = RawMesh3d::new(
        vec![[0., 1., 0.], [8., 1., 0.], [0., 2., 8.], [4., 3., 5.]],
        vec![[0, 1, 2]],
        profile(),
    )
    .with_areas(vec![area(3)])
    .compile_single_tile(CELL, GRID, IslandId(1), TileVariantId(0))
    .unwrap();
    let mut w = mount_bundle_3d(&bundle).unwrap();
    let mut tx = w.begin_transaction();
    let ring = CarvePolygon2d::new([DVec2::X, DVec2::Y, DVec2::ZERO]).unwrap();
    tx.upsert_obstacle(
        ObstacleId(9),
        DynamicObstacle3d::convex(ring, [1., 1.25]).on_island(IslandId(1)),
    );
    w.commit(tx).unwrap();
    let capture = capture_portable_3d(
        &w,
        RootProductSource::Runtime { grid: GRID },
        None,
        CaptureScope::Full,
    )
    .unwrap();
    assert_eq!(*capture.bundles[&bundle.digest().unwrap()], bundle);
    let bytes = capture.checkpoint.encode().unwrap();
    let mut budget = BinaryBudget::default();
    let cp = PortableCheckpoint::decode_with_budget(&bytes, &mut budget).unwrap();
    let used = budget.used();
    let copy = restore_portable_3d(&cp, &capture.bundles, &mut budget).unwrap();
    assert!(budget.used() > used);
    assert_eq!(copy.digest(), w.digest());
    let mut short = limited(budget.used() - 1);
    PortableCheckpoint::decode_with_budget(&bytes, &mut short).unwrap();
    assert_eq!(
        restore_portable_3d(&cp, &capture.bundles, &mut short).err(),
        Some(CookError::Wire(WireError::BudgetExhausted))
    );
}

#[cfg(feature = "2d")]
mod planar {
    use super::*;
    use alloc::{sync::Arc, vec::Vec};
    use hodox::{
        CarveBudget, CarvePolygon2d, DynamicObstacle2d, IslandPose2d, LinkAnchor, NavWorld2d,
        OffMeshLinkDesc2d,
        filter::{OffMeshKind, OffMeshLinkPolicy},
    };
    use hodox_cook::{
        RootProductSource::{Empty, Installed, Runtime},
        diff::diff_checkpoints,
    };
    const SHIP: IslandId = IslandId(3);
    fn mesh() -> RawMesh2d {
        RawMesh2d::new(
            vec![[0., 0.], [8., 0.], [8., 8.], [0., 8.]],
            vec![[0, 1, 2], [0, 2, 3]],
            profile(),
        )
    }
    fn asset(label: u8) -> CookedBundle2d {
        mesh()
            .with_areas(vec![area(label); 2])
            .compile_single_tile(CELL, GRID, IslandId(0), TileVariantId(0))
            .unwrap()
    }
    fn check(
        w: &NavWorld2d,
        src: RootProductSource<'_, 2>,
        next: Option<RootProductSource<'_, 2>>,
    ) -> PortableCapture<2> {
        let captured = capture_portable_2d(w, src, next, CaptureScope::Full).unwrap();
        let bytes = captured.checkpoint.encode().unwrap();
        let cp = PortableCheckpoint::decode(&bytes).unwrap();
        let mut budget = BinaryBudget::default();
        let mut restored = restore_portable_2d(&cp, &captured.bundles, &mut budget).unwrap();
        assert_eq!(w.digest(), restored.digest());
        assert_eq!(w.logical_state(), restored.logical_state());
        assert_eq!(
            capture_portable_2d(&restored, src, next, CaptureScope::Full).unwrap(),
            captured
        );
        let committed = capture_portable_2d(w, src, None, CaptureScope::Committed).unwrap();
        assert!(committed.checkpoint.provisional.is_none());
        if let Some(token) = restored.provisional_token() {
            let mut before = BinaryBudget::default();
            restore_portable_2d(&committed.checkpoint, &committed.bundles, &mut before).unwrap();
            assert!(budget.used() > before.used());
            restored.cancel_provisional(&token).unwrap();
            assert_eq!(
                capture_portable_2d(&restored, src, None, CaptureScope::Full).unwrap(),
                committed
            );
            assert!(capture_portable_2d(w, src, None, CaptureScope::Full).is_err());
            let delta = compute_delta(&committed.checkpoint, &cp);
            let patch = SparseDelta::decode(&delta.encode().unwrap()).unwrap();
            assert_eq!(apply_delta(&committed.checkpoint, &patch).unwrap(), cp);
        }
        for cap in [0, 1, budget.used() / 2, budget.used() - 1] {
            assert_eq!(
                restore_portable_2d(&cp, &captured.bundles, &mut limited(cap)).err(),
                Some(CookError::Wire(WireError::BudgetExhausted))
            );
        }
        captured
    }
    #[test]
    fn empty_to_bundle_swap_policy_then_empty_with_retained_state() {
        let mut w = NavWorld2d::new();
        let a = asset(0);
        let b = asset(1);
        let empty = Empty { grid: GRID };
        let mut tx = w.begin_transaction();
        tx.mount_island(SHIP, IslandPose2d::default());
        tx.mount_island(IslandId(6), IslandPose2d::default());
        let slot = tx.allocate_link_id().unwrap();
        tx.upsert_obstacle(
            ObstacleId(1),
            DynamicObstacle2d::aabb(DVec2::ZERO, DVec2::ONE).on_island(SHIP),
        );
        w.commit(tx).unwrap();
        let mut tx = w.begin_transaction();
        tx.unmount_island(IslandId(6));
        w.commit(tx).unwrap();
        assert!(w.shift_origin(DVec2::splat(12.)));
        let saved = check(&w, empty, None);
        assert!(saved.bundles.is_empty());
        assert!(saved.checkpoint.links[&slot].binding.is_none());
        assert_eq!(saved.checkpoint.retired_islands.len(), 1);
        assert!(restore_checkpoint_2d(&saved.checkpoint, &a).is_err());
        for (prior, next) in [(empty, &a), (Installed(&a), &b)] {
            let mut tx = w.begin_transaction();
            tx.mount_tile(
                CELL,
                next.tiles[&TileKey::default()]
                    .to_nav_tile(&next.profiles)
                    .unwrap(),
            );
            let token = w.publish_provisional(tx).unwrap();
            let mut capture = check(&w, prior, Some(Installed(next)));
            assert_ne!(
                capture.checkpoint.meta.binding,
                capture
                    .checkpoint
                    .provisional
                    .as_ref()
                    .unwrap()
                    .meta
                    .binding
            );
            assert_eq!(capture.bundles.len(), if next == &a { 1 } else { 2 });
            assert!(restore_checkpoint_2d(&capture.checkpoint, next).is_err());
            capture.bundles.remove(&next.digest().unwrap());
            assert_eq!(
                restore_portable_2d(
                    &capture.checkpoint,
                    &capture.bundles,
                    &mut BinaryBudget::default()
                )
                .err(),
                Some(CookError::BundleDigestMismatch)
            );
            w.finalize_provisional(&token).unwrap();
        }
        assert!(export_checkpoint_2d(&w, &a).is_err());
        assert!(capture_portable_2d(&w, empty, None, CaptureScope::Full).is_err());
        let mut tx = w.begin_transaction();
        tx.set_face_area(BaseFaceRef::default(), area(2));
        let token = w.publish_provisional(tx).unwrap();
        let policy = check(&w, Installed(&b), Some(Installed(&b)));
        assert_eq!(policy.bundles.len(), 1);
        let candidate = policy.checkpoint.provisional.as_ref().unwrap();
        assert_eq!(candidate.meta.topology, policy.checkpoint.meta.topology);
        assert!(candidate.meta.admission > policy.checkpoint.meta.admission);
        assert_eq!(
            candidate.area_overrides[&TileKey::default()],
            [(0, area(2))]
        );
        assert_eq!(export_checkpoint_2d(&w, &b).unwrap(), policy.checkpoint);
        w.finalize_provisional(&token).unwrap();
        let mut tx = w.begin_transaction();
        let id = tx
            .create_link(
                OffMeshLinkDesc2d::new(DVec2::ONE, DVec2::splat(50.)),
                OffMeshLinkPolicy::Open,
            )
            .unwrap();
        w.commit(tx).unwrap();
        let mut tx = w.begin_transaction();
        tx.unmount_tile(CELL);
        let token = w.publish_provisional(tx).unwrap();
        let removal = check(&w, Runtime { grid: GRID }, Some(empty));
        let gone = removal.checkpoint.provisional.as_ref().unwrap();
        assert_eq!(gone.meta.binding, ProductBinding::Empty { grid: GRID });
        assert!(gone.area_overrides.is_empty());
        assert_eq!(
            gone.links[&id].binding.as_ref().unwrap().state,
            LinkBindingState::Suspended
        );
        w.finalize_provisional(&token).unwrap();
        let end = check(&w, empty, None);
        assert_eq!(**gone, end.checkpoint);
    }
    #[test]
    fn inactive_product_is_still_checked_and_removed_explicitly() {
        let alt = TileKey {
            variant: TileVariantId(7),
            ..Default::default()
        };
        let b = mesh()
            .compile_single_tile(CELL, GRID, IslandId(0), alt.variant)
            .unwrap();
        let mut w = mount_bundle_2d(&b).unwrap();
        let mut tx = w.begin_transaction();
        tx.set_face_area(
            BaseFaceRef {
                product: alt,
                face: 1,
            },
            area(4),
        );
        w.commit(tx).unwrap();
        let c = check(&w, Installed(&b), None);
        assert_eq!(
            c.checkpoint.tiles[&alt.tile_key()].variant,
            TileVariantId(0)
        );
        for invalid in [(2, area(4)), (1, area(0))] {
            let mut bad = c.checkpoint.clone();
            bad.area_overrides.insert(alt, vec![invalid]);
            let d = compute_delta(&c.checkpoint, &bad);
            let bad = apply_delta(
                &c.checkpoint,
                &SparseDelta::decode(&d.encode().unwrap()).unwrap(),
            )
            .unwrap();
            assert!(restore_portable_2d(&bad, &c.bundles, &mut BinaryBudget::default()).is_err());
        }
        let mut tx = w.begin_transaction();
        tx.mount_tile(
            CELL,
            b.tiles[&TileKey::default()]
                .to_nav_tile(&b.profiles)
                .unwrap(),
        );
        w.commit(tx).unwrap();
        let target = export_checkpoint_2d(&w, &b).unwrap();
        let delta = compute_delta(&c.checkpoint, &target);
        assert_eq!(delta.area_overrides[&(alt, 1)], None);
        assert_eq!(
            apply_delta(
                &c.checkpoint,
                &SparseDelta::decode(&delta.encode().unwrap()).unwrap()
            )
            .unwrap(),
            target
        );
    }
    #[test]
    fn runtime_refuses_missing_cut_witnesses_grid_mismatch_and_duplicate_borders() {
        let b = mesh().compile(TileGridSpec::origin_zero(4.)).unwrap();
        let mut w = mount_bundle_2d(&b).unwrap();
        let capture = |w: &NavWorld2d, grid| {
            capture_portable_2d(w, Runtime { grid }, None, CaptureScope::Full)
        };
        assert_eq!(capture(&w, b.grid), Err(CookError::MissingProvenance));
        let mut state = w.logical_state();
        for seam in state.seams.values_mut() {
            seam.seam.provenance = hodox::seam::SeamProvenance::None;
        }
        let no_source = NavWorld2d::from_logical_state(state).unwrap();
        assert_eq!(
            capture(&no_source, b.grid),
            Err(CookError::MissingProvenance)
        );
        let mut tx = w.begin_transaction();
        tx.mount_island(SHIP, IslandPose2d::default());
        for (key, t) in &b.tiles {
            tx.mount_tile_on_island(SHIP, key.coord, t.to_nav_tile(&b.profiles).unwrap());
        }
        for s in b.seams.values() {
            tx.register_seam_on_island(SHIP, s.to_binding());
        }
        w.commit(tx).unwrap();
        assert_eq!(capture(&w, b.grid), Err(CookError::BorderIdentityConflict));
        let w = mount_bundle_2d(&asset(0)).unwrap();
        assert_eq!(capture(&w, b.grid), Err(CookError::GridMismatch));
        let mut saved = capture(&w, GRID).unwrap();
        let first = saved.bundles.values_mut().next().unwrap();
        *first = Arc::new(asset(3));
        assert_eq!(
            restore_portable_2d(
                &saved.checkpoint,
                &saved.bundles,
                &mut BinaryBudget::default()
            )
            .err(),
            Some(CookError::BundleDigestMismatch)
        );
    }
    #[test]
    fn link_fans_remain_sorted_bounded_and_recomputed() {
        let b = asset(0);
        let mut w = mount_bundle_2d(&b).unwrap();
        let mut tx = w.begin_transaction();
        let id = tx
            .create_link(
                OffMeshLinkDesc2d::new(
                    LinkAnchor::IslandLocal {
                        island: IslandId(0),
                        point: DVec2::splat(2.),
                    },
                    DVec2::splat(6.),
                )
                .traversal(OffMeshKind(17)),
                OffMeshLinkPolicy::Open,
            )
            .unwrap();
        w.commit(tx).unwrap();
        let c = check(&w, Runtime { grid: GRID }, None);
        let binding = c.checkpoint.links[&id].binding.as_ref().unwrap();
        assert_eq!(binding.state, LinkBindingState::Active);
        assert_eq!(binding.incident_faces.each_ref().map(Vec::len), [2, 2]);
        let mut bad = c.checkpoint.clone();
        bad.links
            .get_mut(&id)
            .unwrap()
            .binding
            .as_mut()
            .unwrap()
            .incident_faces[0]
            .pop();
        assert!(
            diff_checkpoints(&c.checkpoint, &bad).0[0]
                .path
                .ends_with(".incident_faces[0][1]")
        );
        assert!(restore_portable_2d(&bad, &c.bundles, &mut BinaryBudget::default()).is_err());
        for faces in [
            vec![SurfaceKey::default(); 2],
            (0..=MAX_ENDPOINT_INCIDENT_FACES as u64)
                .map(|i| SurfaceKey {
                    face: LogicalFaceId(i),
                    ..Default::default()
                })
                .collect(),
        ] {
            bad.links
                .get_mut(&id)
                .unwrap()
                .binding
                .as_mut()
                .unwrap()
                .incident_faces[0] = faces;
            assert!(bad.encode().is_err());
        }
    }
    #[test]
    fn moving_obstacles_and_parent_provenance_replay_across_private_work() {
        let mut w = mount_bundle_2d(&asset(0)).unwrap();
        let mut tx = w.begin_transaction();
        tx.mount_island(SHIP, IslandPose2d::new(DVec2::X * 20., 0.).unwrap());
        tx.mount_tile_on_island(SHIP, CELL, w.view().tile(CELL).unwrap().clone());
        let obb = DynamicObstacle2d::obb(
            DVec2::splat(4.),
            DVec2::new(1.5, 0.25),
            core::f64::consts::FRAC_PI_4,
        )
        .with_padding(0.125);
        tx.upsert_obstacle(ObstacleId(1), obb.clone());
        w.commit(tx).unwrap();
        let carve = |w: &mut NavWorld2d| {
            let report = w.step_tier1_carving(8, CarveBudget::default()).unwrap();
            assert!(report.deferred.is_empty());
            assert_eq!(report.publications.len(), 1);
        };
        carve(&mut w);
        let mut tx = w.begin_transaction_at(11);
        tx.upsert_obstacle(ObstacleId(1), obb.on_island(SHIP));
        w.commit(tx).unwrap();
        w.step_tier1_carving(1, CarveBudget::default()).unwrap();
        let staged = check(&w, Runtime { grid: GRID }, None);
        assert!(
            staged
                .checkpoint
                .dirty_queue
                .values()
                .any(|work| work.staged.as_ref().is_some_and(|r| r.origins().is_some()))
        );
        let mut forged = staged.checkpoint.clone();
        let staged_tile = forged
            .dirty_queue
            .values_mut()
            .find_map(|work| work.staged.as_mut())
            .unwrap();
        let (PortableReplacement::Surface { tile, origins, .. }
        | PortableReplacement::Inherited { tile, origins }) = staged_tile
        else {
            unreachable!()
        };
        // The same square with the opposite diagonal straddles both base
        // parents, even though each claimed parent index is in range.
        tile.triangles = vec![[0, 1, 3], [1, 2, 3]];
        *origins = PortableFaceOrigins::Parents(vec![0, 1]);
        forged.validate().unwrap();
        assert!(
            restore_portable_2d(&forged, &staged.bundles, &mut BinaryBudget::default()).is_err()
        );
        let mut copy = restore_portable_2d(
            &staged.checkpoint,
            &staged.bundles,
            &mut BinaryBudget::default(),
        )
        .unwrap();
        carve(&mut w);
        carve(&mut copy);
        assert_eq!(w.digest(), copy.digest());
        w.set_island_pose(SHIP, IslandPose2d::new(DVec2::Y * 10., 0.4).unwrap())
            .unwrap();
        let saved = check(&w, Runtime { grid: GRID }, None);
        let mut bad = saved.checkpoint.clone();
        let overlay = bad
            .tiles
            .get_mut(&(SHIP, CELL))
            .unwrap()
            .overlay
            .as_mut()
            .unwrap();
        let PortableReplacement::Surface {
            origins: PortableFaceOrigins::Parents(parents),
            ..
        } = overlay
        else {
            panic!("missing carve parents")
        };
        assert!(parents.contains(&0) && parents.contains(&1));
        parents[0] ^= 1;
        assert!(
            diff_checkpoints(&saved.checkpoint, &bad).0[0]
                .path
                .ends_with(".origins.parents[0]")
        );
        assert!(restore_portable_2d(&bad, &saved.bundles, &mut BinaryBudget::default()).is_err());
        let mut tx = w.begin_transaction_at(14);
        let ring =
            CarvePolygon2d::new([DVec2::new(1., 1.), DVec2::new(2., 1.), DVec2::new(1., 2.)])
                .unwrap();
        tx.upsert_obstacle(
            ObstacleId(2),
            DynamicObstacle2d::convex(ring, [0., 1.]).on_island(SHIP),
        );
        w.commit(tx).unwrap();
        check(&w, Runtime { grid: GRID }, None);
        carve(&mut w);
        check(&w, Runtime { grid: GRID }, None);
    }

    #[test]
    fn convex_restore_charges_exact_verification_before_reconstruction() {
        let bundle = asset(0);
        let mut world = mount_bundle_2d(&bundle).unwrap();
        let polygon = CarvePolygon2d::regular_ngon(DVec2::splat(4.), 1., 4096).unwrap();
        let mut tx = world.begin_transaction();
        tx.upsert_obstacle(ObstacleId(1), DynamicObstacle2d::convex(polygon, [0., 1.]));
        world.commit(tx).unwrap();
        let saved =
            capture_portable_2d(&world, Installed(&bundle), None, CaptureScope::Full).unwrap();
        assert_eq!(saved.checkpoint.dirty_queue.len(), 1);
        let bytes = saved.checkpoint.encode().unwrap();
        // Enough for both copies of the ring and hull scratch, but not the exact verifier.
        let mut budget = limited(1 << 20);
        let decoded = PortableCheckpoint::decode_with_budget(&bytes, &mut budget).unwrap();
        assert_eq!(
            restore_portable_2d(&decoded, &saved.bundles, &mut budget).err(),
            Some(CookError::Wire(WireError::BudgetExhausted))
        );
        let copy =
            restore_portable_2d(&decoded, &saved.bundles, &mut BinaryBudget::default()).unwrap();
        assert_eq!(copy.digest(), world.digest());
    }

    #[test]
    fn mutated_candidate_and_delta_share_a_bounded_stream() {
        let bundle = asset(0);
        let mut world = mount_bundle_2d(&bundle).unwrap();
        let mut tx = world.begin_transaction();
        tx.set_face_area(BaseFaceRef::default(), area(2));
        tx.create_link(
            OffMeshLinkDesc2d::new(DVec2::ONE, DVec2::splat(6.)),
            OffMeshLinkPolicy::Open,
        )
        .unwrap();
        world.publish_provisional(tx).unwrap();
        let capture = capture_portable_2d(
            &world,
            Installed(&bundle),
            Some(Installed(&bundle)),
            CaptureScope::Full,
        )
        .unwrap();
        let base = PortableCheckpoint::default();
        let mut cp = capture.checkpoint.encode().unwrap();
        let mut dl = compute_delta(&base, &capture.checkpoint).encode().unwrap();
        let mut budget = BinaryBudget::default();
        PortableCheckpoint::decode_with_budget(&cp, &mut budget).unwrap();
        SparseDelta::decode_with_budget(&dl, &mut budget).unwrap();
        restore_portable_2d(&capture.checkpoint, &capture.bundles, &mut budget).unwrap();
        let full = budget.used();
        for index in 0..cp.len() + dl.len() {
            let flip = |cp: &mut [u8], dl: &mut [u8]| {
                let byte = if index < cp.len() {
                    &mut cp[index]
                } else {
                    &mut dl[index - cp.len()]
                };
                *byte ^= 1 << (index % 8);
            };
            flip(&mut cp, &mut dl);
            let limit = match index % 4 {
                0 => full / 4,
                1 => full - 1,
                _ => full,
            };
            let mut budget = limited(limit);
            let decoded = PortableCheckpoint::decode_with_budget(&cp, &mut budget);
            let patch = SparseDelta::decode_with_budget(&dl, &mut budget);
            if let Ok(patch) = patch {
                assert_eq!(patch.encode().unwrap(), dl);
                if let Ok(applied) = apply_delta(&base, &patch) {
                    assert_eq!(applied.digest(), patch.target_digest);
                }
            }
            if let Ok(root) = decoded {
                assert_eq!(root.encode().unwrap(), cp);
                if let Ok(rebuilt) = restore_portable_2d(&root, &capture.bundles, &mut budget) {
                    assert_eq!(export_checkpoint_2d(&rebuilt, &bundle).unwrap(), root);
                }
            }
            assert!(budget.used() <= limit);
            flip(&mut cp, &mut dl);
        }
    }
}
