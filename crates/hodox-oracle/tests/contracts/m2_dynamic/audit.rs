use super::*;

#[test]
fn huge_triangle_tiny_overlap_masks_and_rejects_unchanged_overlay() {
    let mut w = NavWorld2d::default();
    let mut tx = w.begin_transaction();
    let s = 16_777_216.;
    tx.mount_tile(
        A,
        Arc::new(
            NavTile2d::new(
                [P::ZERO, P::new(s, 0.), P::splat(s)],
                [[0, 1, 2]],
                [area()],
                profile(),
                SOLID,
            )
            .unwrap(),
        ),
    );
    tx.upsert_obstacle(
        ID,
        DynamicObstacle2d::aabb(P::new(0.05, 0.2999999996), P::new(0.1, 0.4)),
    );
    w.commit(tx).unwrap();
    assert_eq!(w.view().masked_faces(A), [0]);
    assert_eq!(
        w.step_dirty_queue(1, 1, |d| Some(d.base.clone())),
        Err(TransactionError::InvalidOverlay)
    );
}
#[test]
fn subnormal_cofactors_preserve_slope() {
    let s = 2f64.powi(-550);
    assert_eq!(
        NavTile3d::new(
            [Q::ZERO, Q::new(s, 4. * s, 0.), Q::new(0., 0., s)],
            [[0, 1, 2]],
            [area()],
            profile(),
            SOLID
        ),
        Err(SurfaceError::ExceedsMaxSlope(0))
    );
}
#[test]
fn persistent_tree_detaches_only_one_path() {
    let mut map = PagedCowMap::default();
    for k in 0..2048 {
        map.insert(k, k);
    }
    let saved = map.clone();
    let allocations = allocation_counter::measure(|| *map.get_mut(&1024).unwrap() = 0);
    assert!(allocations.count_total <= 8, "{allocations:?}");
    assert_eq!(map.shared_leaf_count(&saved), saved.leaf_count() - 1);
    assert_eq!(saved[&1024], 1024);
    for k in 0..2048 {
        let key = k * 793 % 2048;
        assert_eq!(map.remove(&key), Some(if key == 1024 { 0 } else { key }));
    }
    assert!(map.is_empty());
}
#[test]
fn rotated_boundary_uses_only_transform_roundoff() {
    let mut w = NavWorld2d::default();
    let mut tx = w.begin_transaction();
    let pose = IslandPose2d::new(P::splat(16_777_216.), 0.2).unwrap();
    let id = IslandId(1);
    tx.mount_island(id, pose);
    tx.mount_tile_on_island(id, A, tile(A, 1., 0));
    w.commit(tx).unwrap();
    let v = w.view();
    let q = v.query();
    let local = P::new(1., 0.5);
    let edge = pose.local_to_world(local);
    let center = pose.local_to_world(P::splat(0.5));
    assert_eq!(
        q.nearest_surface_on_island(id, local, P::ZERO, filter())
            .unwrap()
            .point,
        local
    );
    assert!(q.nearest_surface(edge, P::ZERO, filter()).is_some());
    for (a, b) in [(edge, center), (center, edge)] {
        assert_eq!(path(&v, a, b), SearchOutcome::Complete);
        assert_eq!(
            q.nav_raycast(a, b, filter()).outcome,
            NavRaycastOutcome::Clear
        );
    }
    let outside = pose.local_to_world(local + P::X * 1e-4);
    assert!(q.nearest_surface(outside, P::ZERO, filter()).is_none());
    assert_eq!(path(&v, outside, center), SearchOutcome::Unknown);
    assert_eq!(
        q.nav_raycast(outside, center, filter()).outcome,
        NavRaycastOutcome::NoSurface
    );
}

const C: TileCoord = TileCoord(2, 0);
const D: TileCoord = TileCoord(3, 0);
fn rect(lo: P, hi: P, agent: AgentProfile) -> Arc<NavTile2d> {
    Arc::new(
        NavTile2d::new(
            [lo, P::new(hi.x, lo.y), hi, P::new(lo.x, hi.y)],
            TRIS,
            [area(); 2],
            agent,
            SOLID,
        )
        .unwrap(),
    )
}
fn point(x: f64, y: f64) -> DynamicObstacle2d {
    let p = P::new(x, y);
    DynamicObstacle2d::aabb(p, p)
}
fn route(w: &NavWorld2d) -> PathCorridor {
    let mut out = PathOutput2d::with_capacity(32);
    assert_eq!(
        w.view().query().find_path(
            P::new(0.8, 0.5),
            P::new(1.2, 0.5),
            filter(),
            WORK,
            &mut QueryScratch::with_capacity(64, 32),
            &mut out
        ),
        SearchOutcome::Complete
    );
    out.corridor
}
fn invalidated(
    w: &NavWorld2d,
    corridor: PathCorridor,
    NavPublication { changes, delta }: NavPublication,
) {
    assert!(
        delta
            .portals
            .iter()
            .any(|p| matches!(p,PortalChange::Removed(e) if e.id==PortalId::Seam(7,false)))
    );
    for key in [A, B] {
        assert!(changes.tile_keys.contains(&(IslandId(0), key)));
    }
    assert!(!corridor.validate(&changes, &w.view()));
    assert_eq!(
        w.view().query().pull_funnel(
            &corridor,
            WORK,
            &mut QueryScratch::with_capacity(64, 32),
            &mut Vec::with_capacity(32)
        ),
        SearchOutcome::Invalidated
    );
}
#[test]
fn transitive_group_merge_invalidates_both_untouched_border_endpoints() {
    let mut w = pair();
    let mut tx = w.begin_transaction();
    tx.mount_tile(C, rect(P::new(0., 0.7), P::new(0.4, 2.), profile()));
    tx.mount_tile(D, rect(P::new(1.6, 0.), P::new(2., 2.), profile()));
    tx.upsert_obstacle(ObstacleId(1), point(0.2, 0.8));
    tx.upsert_obstacle(ObstacleId(2), point(1.8, 0.2));
    w.commit(tx).unwrap();
    let corridor = route(&w);
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(
        ID,
        DynamicObstacle2d::aabb(P::new(0.2, 1.6), P::new(1.8, 1.6)),
    );
    let event = w.commit(tx).unwrap();
    assert_eq!(
        event.changes.static_tiles().collect::<Vec<_>>(),
        [A, B, C, D]
    );
    invalidated(&w, corridor, event);
}
#[test]
fn provisional_decisions_do_not_cross_candidates_or_branches() {
    let mut w = pair();
    let prior = w.capture();
    let mut tx = w.begin_transaction();
    tx.unmount_tile(A);
    let first = w.publish_provisional(tx).unwrap();
    let saved = w.capture();
    w.restore(&prior);
    let mut tx = w.begin_transaction();
    tx.unmount_tile(B);
    let second = w.publish_provisional(tx).unwrap();
    assert_eq!(
        w.finalize_provisional(&first),
        Err(TransactionError::StaleToken)
    );
    assert_eq!(
        w.cancel_provisional(&first),
        Err(TransactionError::StaleToken)
    );
    w.finalize_provisional(&second).unwrap();
    assert!(w.view().tile(B).is_none());
    w.restore(&saved);
    assert_eq!(
        w.cancel_provisional(&first),
        Err(TransactionError::StaleToken)
    );
    w.cancel_provisional(&w.provisional_token().unwrap())
        .unwrap();
    assert!(w.view().tile(A).is_some());
}
#[test]
fn safety_edit_merges_only_the_candidate_and_finalization_diffs_live_roots() {
    let mut w = pair();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ObstacleId(1), point(0.2, 0.8));
    w.commit(tx).unwrap();
    let mut tx = w.begin_transaction();
    tx.mount_tile(C, rect(P::ZERO, P::new(2., 1.), profile()));
    let token = w.publish_provisional(tx).unwrap();
    assert_eq!(
        w.provisional_view().unwrap().seam_intervals(7).unwrap(),
        [[0., 1.]]
    );
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ID, point(1.8, 0.2));
    w.commit(tx).unwrap();
    let corridor = route(&w);
    assert!(
        w.provisional_view()
            .unwrap()
            .seam_intervals(7)
            .unwrap()
            .is_empty()
    );
    let event = w.finalize_provisional(&token).unwrap();
    invalidated(&w, corridor, event);
}
#[test]
fn removal_coverage_survives_variant_switch_until_both_publish() {
    let mut w = pair();
    block(&mut w);
    w.step_dirty_queue(11, 2, strip).unwrap();
    let mut tx = w.begin_transaction();
    tx.remove_obstacle(ID);
    w.commit(tx).unwrap();
    w.step_dirty_queue(12, 0, strip).unwrap();
    let mut tx = w.begin_transaction();
    tx.set_tile_variant(A, TileVariantId(1));
    w.commit(tx).unwrap();
    assert_eq!(w.view().masked_faces(A), [0]);
    assert!(
        w.step_dirty_queue(13, 1, |d| Some(d.base.clone()))
            .unwrap()
            .is_empty()
    );
    assert_eq!(w.view().masked_faces(A), [0]);
    assert_eq!(
        w.step_dirty_queue(14, 1, |d| Some(d.base.clone()))
            .unwrap()
            .len(),
        1
    );
    assert!(w.view().masked_faces(A).is_empty());
    assert_eq!(w.view().tile(A).unwrap().epoch(), TileEpoch(2));
}

#[test]
fn upper_sheet_stays_open_during_ground_floor_carve() {
    let mut w = NavWorld3d::default();
    let mut tx = w.begin_transaction();
    for (coord, x) in [(A, 0.), (B, 1.)] {
        let points = [0., 4.]
            .into_iter()
            .flat_map(|y| [Q::ZERO, Q::X, Q::X + Q::Z, Q::Z].map(|p| p + Q::new(x, y, 0.)))
            .collect::<Vec<_>>();
        tx.mount_tile(
            coord,
            Arc::new(
                NavTile3d::new(
                    points,
                    [[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]],
                    [area(); 4],
                    profile(),
                    SOLID,
                )
                .unwrap(),
            ),
        );
    }
    tx.register_seam(seam());
    let mut upper = seam();
    upper.edge_a.0 += 2;
    upper.edge_b.0 += 2;
    upper.seam.sheet = SurfaceSheetId(1);
    upper.seam.border = 8;
    tx.register_seam(upper);
    tx.upsert_obstacle(
        ID,
        DynamicObstacle3d::aabb(Q::new(0.95, 0., 0.45), Q::new(1.05, 0.5, 0.55)),
    );
    w.commit(tx).unwrap();
    let v = w.view();
    assert!(v.seam_intervals(7).unwrap().is_empty());
    assert_eq!(v.seam_intervals(8).unwrap(), [[0., 1.]]);
    let (a, b) = (Q::new(0.25, 4., 0.5), Q::new(1.75, 4., 0.5));
    assert_eq!(
        v.query().find_path(
            a,
            b,
            filter(),
            WORK,
            &mut QueryScratch::with_capacity(64, 32),
            &mut PathOutput3d::with_capacity(32)
        ),
        SearchOutcome::Complete
    );
    assert_eq!(
        v.query().nav_raycast(a, b, filter()).outcome,
        NavRaycastOutcome::Clear
    );
}
mod replacements;

fn restore_logical(w: &NavWorld2d) -> NavWorld2d {
    let restored = NavWorld2d::from_logical_state(w.logical_state()).unwrap();
    assert_eq!(restored.digest(), w.digest());
    assert_eq!(restored.logical_state(), w.logical_state());
    assert!(!restored.validate_publication_token(&w.issue_publication_token()));
    restored
}
fn anchored(island: IslandId) -> OffMeshLinkDesc2d {
    OffMeshLinkDesc {
        start: LinkAnchor::World(START),
        end: LinkAnchor::IslandLocal { island, point: END },
        bidirectional: true,
        cost_multiplier: 2.,
        area: area(),
        tag: 11,
        traversal: OffMeshKind(1),
        max_snap_distance: 0.01,
    }
}
#[test]
fn logical_roundtrip_replays_staged_work_gate_and_dormant_links() {
    let mut w = pair();
    let link = w.allocate_link_id().unwrap();
    let mut tx = w.begin_transaction();
    let mut inactive = point(1., 1.);
    inactive.active = false;
    inactive.padding = 0.5;
    tx.upsert_obstacle(ObstacleId(42), inactive);
    tx.upsert_link(link, anchored(IslandId(0)), OffMeshLinkPolicy::Open);
    w.commit(tx).unwrap();
    block(&mut w);
    w.step_dirty_queue(10, 1, strip).unwrap();
    let mut malformed = w.logical_state();
    malformed.face_masks.clear();
    assert!(matches!(
        NavWorld2d::from_logical_state(malformed),
        Err(TransactionError::InvalidLogicalState)
    ));
    let mut tx = w.begin_transaction();
    tx.set_connectivity_complete(false);
    let token = w.publish_provisional(tx).unwrap();
    w.shift_origin(P::splat(135.));
    let mut restored = restore_logical(&w);
    assert_eq!(
        restored.cancel_provisional(&token),
        Err(TransactionError::StaleToken)
    );
    assert_eq!(
        w.finalize_provisional(&token),
        restored.finalize_provisional(&restored.provisional_token().unwrap())
    );
    assert_eq!(
        w.step_dirty_queue(11, 1, strip),
        restored.step_dirty_queue(11, 1, strip)
    );
    assert_eq!(restored.digest(), w.digest());
    crate::assert_no_crossings(&w.view(), link);
    let mut tx = w.begin_transaction_at(12);
    tx.remove_obstacle(ID);
    w.commit(tx).unwrap();
    let mut restored = restore_logical(&w);
    for world in [&mut w, &mut restored] {
        world
            .step_dirty_queue(13, 2, |d| Some(d.base.clone()))
            .unwrap();
        assert!(world.view().link(link).is_some());
    }
    assert_eq!(restored.digest(), w.digest());
}

#[test]
fn exact_ramp_plane_distinguishes_corner_contact_from_positive_area() {
    // y = 8 + x + z. The expanded box occupies [1, 1.25] on X and Z.
    // Its highest possible terrain point is (1.25, 10.5, 1.25).
    let agent = AgentProfile::new(0.125, 2., 0.5, 1.).unwrap();
    let tile = Arc::new(
        NavTile3d::new(
            [Q::new(0., 8., 0.), Q::new(4., 12., 0.), Q::new(0., 12., 4.)],
            [[0, 1, 2]],
            [area()],
            agent,
            SOLID,
        )
        .unwrap(),
    );
    for (bottom, masked, intrudes) in [
        (12.5f64.next_up(), false, false),
        (12.5, true, false),
        (12.5f64.next_down(), true, true),
    ] {
        let mut w = NavWorld3d::new();
        let mut tx = w.begin_transaction();
        tx.mount_tile(A, tile.clone());
        let p = Q::new(1.125, bottom, 1.125);
        tx.upsert_obstacle(ID, DynamicObstacle3d::aabb(p, p));
        w.commit(tx).unwrap();
        assert_eq!(!w.view().masked_faces(A).is_empty(), masked);
        if masked {
            let result = w.step_dirty_queue(2, 1, |d| Some(d.base.clone()));
            if intrudes {
                assert_eq!(result, Err(TransactionError::InvalidOverlay));
            } else {
                assert_eq!(result.unwrap().len(), 1);
            }
        }
    }
}

#[test]
fn large_snapshot_update_has_a_bounded_byte_cost() {
    // A flat directory can copy thousands of pointers in one allocation.
    // Check total bytes as well as the allocation count.
    let mut map = PagedCowMap::default();
    for i in 0..65_536 {
        map.insert(i, i);
    }
    let snapshot = map.clone();
    let allocations = allocation_counter::measure(|| assert_eq!(map.insert(1024, -1), Some(1024)));
    assert!(
        allocations.count_total <= 8 && allocations.bytes_total <= 4096,
        "{allocations:?}"
    );
    assert_eq!(map.shared_leaf_count(&snapshot), snapshot.leaf_count() - 1);
    assert!(map.range(1023..1026).map(|(_, v)| *v).eq([1023, -1, 1025]));
}

#[test]
fn incremental_hierarchy_matches_logical_rebuild() {
    let mut w = pair();
    let link = w.allocate_link_id().unwrap();
    let ship = IslandId(3);
    let mut tx = w.begin_transaction();
    // Keep each transition below the bulk threshold, with several seam pages.
    for x in 4..44 {
        let c = TileCoord(x, 0);
        tx.mount_tile(c, tile(c, 1., 0));
        if x > 4 {
            let mut b = seam();
            b.tile_a = TileCoord(x - 1, 0);
            b.tile_b = c;
            b.seam.border = x as u64 + 10;
            tx.register_seam(b);
        }
    }
    w.commit(tx).unwrap();
    let mut reference = restore_logical(&w);
    for step in 0..12 {
        let run = |w: &mut NavWorld2d| {
            let mut tx = w.begin_transaction();
            match step {
                0 => {
                    tx.mount_island(ship, IslandPose2d::new(-P::X * 2., 0.).unwrap());
                    tx.mount_tile_on_island(ship, B, tile(B, 1., 0));
                    tx.mount_tile(C, tile(C, 1., 0));
                }
                1 => {
                    tx.set_tile_variant(A, TileVariantId(1));
                    tx.register_seam(seam());
                }
                2 => tx.remove_seam(7),
                3 => tx.register_seam(seam()),
                4 => tx.upsert_obstacle(ID, obstacle(1.)),
                5 | 9 => {
                    let mut report = w
                        .step_tier1_carving_at(10, 2, CarveBudget::default())
                        .unwrap();
                    return report.publications.pop().unwrap();
                }
                6 => tx.unmount_tile(TileCoord(20, 0)),
                7 => tx.upsert_link(link, anchored(ship), OffMeshLinkPolicy::Open),
                // Mask both triangles of a single sheet, then restore it with a new ID.
                8 => tx.upsert_obstacle(ObstacleId(2), obstacle(2.5)),
                10 => tx.set_link_policy(link, OffMeshLinkPolicy::Closed),
                _ => tx.unmount_island(ship),
            }
            w.commit(tx).unwrap()
        };
        let prior = reference.view();
        let before = w.capture();
        let NavPublication { changes, delta } = run(&mut w);
        let NavPublication {
            changes: replayed,
            delta: portals,
        } = run(&mut reference);
        let diff = NavSnapshot::diff(&before, &w.capture());
        assert_eq!(diff.delta, delta, "step {step}");
        assert_eq!(changes, replayed);
        assert_eq!(delta, portals);
        reference = restore_logical(&reference);
        assert_eq!(w.digest(), reference.digest());
        assert_eq!(w.capture(), reference.capture());
        let current = reference.view();
        let a = prior.regional_graph().portals();
        let b = current.regional_graph().portals();
        let ids: std::collections::BTreeSet<_> = a.keys().chain(b.keys()).collect();
        let expected = ids
            .into_iter()
            .filter_map(|id| match (a.get(id), b.get(id)) {
                (Some(&x), Some(&y)) if x != y => Some(PortalChange::Updated(Box::new(x), y)),
                (Some(&x), None) => Some(PortalChange::Removed(x)),
                (None, Some(&y)) => Some(PortalChange::Added(y)),
                _ => None,
            });
        assert!(expected.eq(delta.portals), "step {step}");
    }
}

#[test]
fn retained_variant_switch_detaches_bounded_storage() {
    let mut w = pair();
    let mut tx = w.begin_transaction();
    tx.remove_seam(7);
    for x in 2..2048 {
        let c = TileCoord(x, 0);
        tx.mount_tile(c, tile(c, 1., 0));
    }
    w.commit(tx).unwrap();
    let (saved, digest) = w.capture_with_digest();
    let cost = allocation_counter::measure(|| {
        let mut tx = w.begin_transaction();
        tx.set_tile_variant(A, TileVariantId(1));
        let NavPublication { changes, delta } = w.commit(tx).unwrap();
        assert!(changes.static_tiles().eq([A]));
        assert!(delta.link_policies.is_empty() && delta.portals.is_empty());
    });
    assert!(
        cost.count_total <= 48 && cost.bytes_total <= 12_288,
        "{cost:?}"
    );
    assert_eq!(w.capture(), restore_logical(&w).capture());
    assert_ne!(w.digest(), digest);
    w.restore(&saved);
    assert_eq!(w.digest(), digest);
}
