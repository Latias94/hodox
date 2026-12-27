use hodox::{filter::*, identity::*, *};
use verim::{DVec2, DVec3};

#[test]
fn p0_6_handles_belong_to_one_immutable_view() {
    let world = NavWorld2d::default();
    let view = world.view();
    assert_eq!(size_of::<PolyHandle>(), 8);
    let handle = view.bind(u32::MAX, 17);
    assert_eq!(view.clone().resolve(&handle), Some((u32::MAX, 17)));
    assert_eq!(world.view().resolve(&handle), None);
    assert_eq!(NavWorld3d::default().view().resolve(&handle), None);
}

#[test]
fn p0_6_surface_key_order_ignores_slots_and_insertion() {
    let key = |id| SurfaceKey {
        island: IslandId(7),
        incarnation: IslandIncarnation(2),
        tile: TileCoord(-1, 4),
        sheet: SurfaceSheetId(3),
        face: LogicalFaceId(id),
    };
    let view = NavWorld2d::default().view();
    for order in [[3, 1, 2], [2, 1, 3], [1, 2, 3]] {
        let mut entries: Vec<_> = order
            .into_iter()
            .enumerate()
            .map(|(slot, id)| (key(id), view.bind(slot as u32, 0)))
            .collect();
        entries.sort_by_key(|e| e.0);
        assert_eq!(
            entries.iter().map(|e| e.0).collect::<Vec<_>>(),
            [key(1), key(2), key(3)]
        );
    }
}

#[test]
fn p0_6_rollback_rotates_authority_and_restores_world_local_allocator() {
    let mut a = NavWorld3d::default();
    let mut b = NavWorld3d::default();
    assert_eq!(a.allocate_link_id(), Some(OffMeshLinkId(0)));
    let (snapshot, digest) = a.capture_with_digest();
    let token = a.issue_publication_token();
    let stale = a.begin_transaction();
    assert!(a.validate_publication_token(&token));
    assert!(!b.validate_publication_token(&token));
    let next = a.allocate_link_id();
    assert_ne!(a.capture_with_digest().1, digest);
    assert_eq!(b.allocate_link_id(), Some(OffMeshLinkId(0)));
    assert_eq!(b.capture_with_digest().1, digest);
    a.restore(&snapshot);
    assert!(!a.validate_publication_token(&token));
    assert_eq!(a.commit(stale), Err(TransactionError::Stale));
    let fresh = a.issue_publication_token();
    a.restore(&snapshot);
    assert!(!a.validate_publication_token(&fresh));
    assert_eq!(a.capture_with_digest().1, digest);
    assert_eq!(next, a.allocate_link_id());
    assert_eq!(next, b.allocate_link_id());
    assert_eq!(a.capture_with_digest().1, b.capture_with_digest().1);
}

#[test]
fn transaction_is_atomic_local_ordered_and_idempotent() {
    use OffMeshLinkPolicy::*;
    let mut w = NavWorld2d::default();
    let a = w.allocate_link_id().unwrap();
    let b = w.allocate_link_id().unwrap();
    let (root, digest) = w.capture_with_digest();
    let old = w.view();
    let mut cancel = w.begin_transaction();
    cancel.set_link_policy(a, Open);
    w.cancel(cancel);
    assert!(std::sync::Arc::ptr_eq(&root, &w.capture()));
    let mut bad = w.begin_transaction();
    bad.set_link_policy(a, Open);
    bad.set_link_policy(OffMeshLinkId(99), Closed);
    assert_eq!(w.commit(bad), Err(TransactionError::UnknownLink));
    assert_eq!(w.capture_with_digest().1, digest);
    let stale = w.begin_transaction();
    let mut tx = w.begin_transaction();
    tx.set_link_policy(b, Open);
    tx.set_link_policy(a, Open);
    tx.set_link_policy(b, DrainOnly);
    let (changes, delta) = w.commit(tx).unwrap();
    assert_eq!(changes.links, [a, b]);
    assert_eq!(changes.admission, AdmissionRevision(1));
    assert_eq!(delta.0, [(a, Open), (b, DrainOnly)]);
    assert_eq!(old.policy(a), Some(Closed));
    assert_eq!(w.view().policy(b), Some(DrainOnly));
    assert_eq!(w.commit(stale), Err(TransactionError::Stale));
    let published = w.capture_with_digest().1;
    assert_ne!(published, digest);
    let mut repeat = w.begin_transaction();
    repeat.set_link_policy(a, Open);
    assert!(w.commit(repeat).unwrap().1.0.is_empty());
    assert_eq!(w.capture_with_digest().1, published);
    w.restore(&root);
    assert_eq!(w.view().policy(b), Some(Closed));
}

#[test]
fn p0_8_area_and_admission_matrix() {
    use OffMeshLinkPolicy::*;
    for (policy, expected) in [
        (Open, [true, true]),
        (DrainOnly, [false, true]),
        (Closed, [false, false]),
    ] {
        assert_eq!([false, true].map(|active| policy.permits(active)), expected);
    }
    let mask = NavAreaMask(1 << 63);
    for i in 0..=u8::MAX {
        assert_eq!(
            NavAreaId::new(i).map(|id| mask.contains(id)),
            (i < 64).then_some(i == 63)
        );
    }
}

#[test]
fn p0_8_both_facades_preserve_sub_ulp_world_offsets() {
    let base = 16_777_216.0;
    let mut a = NavWorld2d::default();
    let mut b = NavWorld3d::default();
    let snapshot = b.capture();
    assert!(a.shift_origin(DVec2::new(base, 0.)));
    assert!(b.shift_origin(DVec3::new(0., 0., base)));
    for offset in [0.25, 0.75] {
        assert_eq!(a.to_local(DVec2::new(base + offset, 0.)).x, offset);
        assert_eq!(b.to_local(DVec3::new(0., 0., base + offset)).z, offset);
    }
    let before = b.capture_with_digest().1;
    assert!(!b.shift_origin(DVec3::new(f64::NAN, 0., 0.)));
    assert_eq!(before, b.capture_with_digest().1);
    b.restore(&snapshot);
    assert_eq!(b.to_local(DVec3::ZERO), DVec3::ZERO);
    let view: NavView2d = a.view();
    let _: NavQuery2d<'_> = view.query();
    let view: NavView3d = b.view();
    let _: NavQuery3d<'_> = view.query();
}

#[test]
fn verim_backend_parity() {
    use verim::simd::SimdMode::*;
    let _guard = verim::fp_guard::DeterministicFpGuard::enter();
    for mode in [Wide4, Auto] {
        assert_eq!(verim::parity_digest(Scalar4), verim::parity_digest(mode));
        assert_eq!(
            verim::parity_digest_f64(Scalar4),
            verim::parity_digest_f64(mode)
        );
    }
}

#[test]
fn equivalent_transactions_replay_identically_in_opposite_edit_orders() {
    use OffMeshLinkPolicy::*;
    let mut a = NavWorld2d::default();
    let mut b = NavWorld2d::default();
    for _ in 0..4 {
        assert_eq!(a.allocate_link_id(), b.allocate_link_id());
    }
    let edits = [(OffMeshLinkId(3), Open), (OffMeshLinkId(0), DrainOnly)];
    let mut forward = a.begin_transaction();
    let mut reverse = b.begin_transaction();
    for (id, policy) in edits {
        forward.set_link_policy(id, policy);
    }
    for (id, policy) in edits.into_iter().rev() {
        reverse.set_link_policy(id, policy);
    }
    let initial = a.capture();
    let committed = a.commit(forward).unwrap();
    assert_eq!(committed, b.commit(reverse).unwrap());
    let expected = b.capture_with_digest().1;
    assert_eq!(a.capture_with_digest().1, expected);
    a.restore(&initial);
    let mut replay = a.begin_transaction();
    for (id, policy) in edits {
        replay.set_link_policy(id, policy);
    }
    assert_eq!(a.commit(replay).unwrap(), committed);
    assert_eq!(a.capture_with_digest().1, expected);
}
