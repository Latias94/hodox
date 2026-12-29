use super::*;
use crate::{
    CarveBudget, CarveError, CarveFailure, CarvePolygon2d, DeferredCarve, QueryBudget,
    d2::prelude::*, seam::*,
};
use OffMeshLinkPolicy::Open;
use alloc::{collections::BTreeSet, vec};

const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const STATIC: IslandId = IslandId(0);
const CENTER: DVec2 = DVec2::new(4., 4.);
fn profile() -> AgentProfile {
    AgentProfile::new(0.125, 1., -0., 1.).unwrap()
}
fn filter() -> NavQueryFilter {
    NavQueryFilter::all(profile())
}
fn other() -> NavAreaId {
    NavAreaId::new(1).unwrap()
}
fn base(face: u32) -> BaseFaceRef {
    BaseFaceRef {
        product: TileProductKey::default(),
        face,
    }
}
fn room(x: f64) -> NavTile2d {
    NavTile2d::from_triangles(
        [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y].map(|p| p * 8. + DVec2::X * x),
        [[0, 1, 2], [0, 2, 3]],
        profile(),
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap()
}
fn world() -> NavWorld2d {
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, room(0.));
    w.commit(tx).unwrap();
    w
}
fn obstacle(p: DVec2) -> DynamicObstacle2d {
    DynamicObstacle2d::aabb(p - DVec2::splat(0.25), p + DVec2::splat(0.25))
}
fn carve(w: &mut NavWorld2d) {
    let report = w
        .step_tier1_carving_at(50, 8, CarveBudget::default())
        .unwrap();
    assert_eq!(report.deferred, []);
    assert_eq!(report.publications.len(), 1);
    assert_eq!(w.view().dirty_tile_count(), 0);
}
fn restore(w: &NavWorld2d) -> NavWorld2d {
    let copy = NavWorld2d::from_logical_state(w.logical_state()).unwrap();
    assert_eq!(w.digest(), copy.digest());
    assert_eq!(w.capture(), copy.capture());
    copy
}
fn path(w: &NavWorld2d, from: DVec2, to: DVec2, f: NavQueryFilter) -> PathOutput2d {
    let mut out = PathOutput2d::with_capacity(32);
    assert_eq!(
        w.view().query().find_path(
            from,
            to,
            f,
            QueryBudget(2000),
            &mut QueryScratch::with_capacity(128, 32),
            &mut out
        ),
        SearchOutcome::Complete
    );
    out
}

#[test]
fn area_and_carve_commute_and_restore_preserves_parents() {
    let _guard = DeterministicFpGuard::enter();
    let build = |early: bool| {
        let mut w = world();
        for edit_area in [early, !early] {
            let mut tx = w.begin_transaction_at(31);
            if edit_area {
                tx.set_face_area(base(0), other());
            } else {
                tx.upsert_obstacle(ObstacleId(1), obstacle(CENTER));
            }
            w.commit(tx).unwrap();
            if !edit_area {
                carve(&mut w);
            }
        }
        w
    };
    let a = build(true);
    let b = build(false);
    assert_eq!(a.digest(), b.digest());
    assert_eq!(a.capture(), b.capture());
    let a = restore(&a);
    let v = a.view();
    let mut counts = [0; 2];
    let tile = v.tile(A).unwrap();
    for i in 0..tile.triangles().len() as u32 {
        let key = tile.key(A, i);
        let parent = v.base_face(key).unwrap();
        counts[parent.face as usize] += 1;
        assert_eq!(parent, base(parent.face));
        assert_eq!(
            v.effective_area(key),
            Some(if parent.face == 0 {
                other()
            } else {
                NavAreaId::DEFAULT
            })
        );
        assert_eq!(tile.areas()[i as usize], NavAreaId::DEFAULT);
    }
    assert!(counts.into_iter().all(|n| n > 1));
    let mut state = a.logical_state();
    let Some(TileReplacement::Surface { origins, .. }) =
        &mut state.tiles.get_mut(&(STATIC, A)).unwrap().overlay
    else {
        panic!()
    };
    *origins = ReplacementFaceOrigins::Parents(vec![1; tile.triangles().len()].into());
    assert!(NavWorld2d::from_logical_state(state).is_err());
}

#[test]
fn forged_parent_or_triangle_straddling_parents_is_rejected_at_staging() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ObstacleId(1), obstacle(DVec2::splat(7.)));
    w.commit(tx).unwrap();
    let group = w.next_dirty_tile().unwrap().group;
    let token = w.issue_publication_token();
    let before = w.digest();
    for (vertices, parent) in [
        ([DVec2::ZERO, DVec2::X, DVec2::Y], 0),
        ([DVec2::ZERO, DVec2::X, DVec2::ONE], 1),
        ([DVec2::ZERO, DVec2::X, DVec2::ONE], 9),
    ] {
        let tile = NavTile2d::from_triangles(
            vertices,
            [[0, 1, 2]],
            profile(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap();
        let replacement = TileReplacement::Inherited {
            tile: Arc::new(tile),
            origins: ReplacementFaceOrigins::Parents(Arc::from([parent])),
        };
        assert_eq!(
            w.stage_tile_replacement(&token, group, (STATIC, A), replacement),
            Err(TransactionError::InvalidOverlay)
        );
        assert_eq!(w.digest(), before);
    }
}

#[test]
fn policy_diff_keeps_seams_and_only_invalidates_remaining_visits() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let before = w.capture();
    let mut tx = w.begin_transaction();
    tx.mount_tile(B, room(8.));
    tx.register_seam(SeamBinding {
        tile_a: A,
        tile_b: B,
        edge_a: (0, 1),
        edge_b: (1, 2),
        seam: CanonicalSeam {
            border: 1,
            interval: [0., 1.],
            sheet: SurfaceSheetId(0),
            provenance: SeamProvenance::ExplicitBorderContract(1),
            outgoing: SeamHeightProfile::flat(0.).unwrap(),
            incoming: SeamHeightProfile::flat(0.).unwrap(),
        },
    });
    let change = w.commit(tx).unwrap();
    assert_eq!(change, NavSnapshot::diff(&before, &w.capture()));
    let start = DVec2::new(6., 2.);
    let end = DVec2::new(10., 3.);
    let mut route = path(&w, start, end, filter()).corridor;
    let before = w.capture();
    let mut tx = w.begin_transaction();
    tx.set_face_area(base(1), other());
    let change = w.commit(tx).unwrap();
    let v = w.view();
    assert_eq!(change, NavSnapshot::diff(&before, &w.capture()));
    assert!(route.validate(&change.changes, &v));
    assert_eq!(v.seam_intervals(1), Some(&[[0., 1.]][..]));
    assert_eq!(v.topology_revision(), before.topology);
    assert_eq!(v.admission_revision().0, before.admission.0 + 1);
    let before = w.capture();
    let mut tx = w.begin_transaction();
    tx.set_face_area(base(0), other());
    let published = w.commit(tx).unwrap();
    let v = w.view();
    assert_eq!(published, NavSnapshot::diff(&before, &w.capture()));
    assert_eq!(published.delta.portals.len(), 2);
    assert!(published.delta.portals.iter().all(|c|matches!(c,PortalChange::Updated(a,b) if a.dependency_stamp==b.dependency_stamp && a.policy_stamp!=b.policy_stamp)));
    assert!(!route.validate(&published.changes, &v));
    assert_eq!(route.revalidate(&v, filter()), CorridorStatus::CostChanged);
    let denied = NavQueryFilter::new(profile(), NavAreaMask::single(NavAreaId::DEFAULT));
    assert_eq!(route.revalidate(&v, denied), CorridorStatus::Blocked);
    assert!(
        v.query()
            .nearest_surface(start, DVec2::ZERO, denied)
            .is_none()
    );
    assert_eq!(
        v.query()
            .nearest_surface(start, DVec2::ZERO, filter())
            .unwrap()
            .area,
        other()
    );
    assert!(route.advance_to_visit(1));
    assert!(route.validate(&published.changes, &v));
    assert_eq!(route.revalidate(&v, denied), CorridorStatus::Valid);
    let mut tx = w.begin_transaction();
    tx.clear_tile_area_overrides(base(0).product);
    w.commit(tx).unwrap();
    assert!(w.logical_state().area_overrides.is_empty());
    restore(&w);
}

#[test]
fn variants_remain_independent_and_replacement_clears_policy() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    let mut package = TilePackage2d::from(room(0.));
    let variant = TileVariantId(1);
    package.variants.insert(variant, Arc::new(room(1.)));
    tx.mount_tile(A, package);
    let mut alt = base(1);
    alt.product.variant = variant;
    tx.set_face_area(base(0), other());
    tx.set_face_area(alt, other());
    w.commit(tx).unwrap();
    for id in [variant, TileVariantId(0)] {
        let mut tx = w.begin_transaction();
        tx.set_tile_variant(A, id);
        w.commit(tx).unwrap();
        let key = w.view().tile(A).unwrap().key(A, 0);
        assert_eq!(
            w.view().effective_area(key),
            Some(if id == variant {
                NavAreaId::DEFAULT
            } else {
                other()
            })
        );
        assert_eq!(restore(&w).logical_state().area_overrides.len(), 2);
    }
    for entries in [
        vec![],
        vec![(0, other()), (0, other())],
        vec![(3, other())],
        vec![(1, NavAreaId::DEFAULT)],
    ] {
        let mut invalid = w.logical_state();
        invalid.area_overrides.insert(alt.product, entries.into());
        assert!(NavWorld2d::from_logical_state(invalid).is_err());
    }
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, room(2.));
    w.commit(tx).unwrap();
    assert!(w.logical_state().area_overrides.is_empty());
}

fn linked() -> (NavWorld2d, OffMeshLinkId) {
    let mut w = world();
    let mut tx = w.begin_transaction();
    tx.mount_tile(B, room(12.));
    let id = tx
        .create_link(
            OffMeshLinkDesc2d::new(CENTER, CENTER + DVec2::X * 12.).max_snap_distance(1.),
            Open,
        )
        .unwrap();
    let change = w.commit(tx).unwrap();
    assert_eq!(change.delta.portals.len(), 8);
    (w, id)
}
#[test]
fn two_by_two_link_uses_the_admitted_pair_and_keeps_all_crossing_ids() {
    let _guard = DeterministicFpGuard::enter();
    let (mut w, id) = linked();
    let v = w.view();
    let keys = v
        .regional_graph()
        .portals()
        .keys()
        .copied()
        .collect::<BTreeSet<_>>();
    assert_eq!(keys.len(), 8);
    let binding = v.link(id).unwrap();
    for faces in &binding.incident_faces {
        assert_eq!(faces.len(), 2);
        assert!(faces[0] < faces[1]);
    }
    let mut tx = w.begin_transaction();
    tx.set_face_area(base(0), other());
    let mut remote = base(1);
    remote.product.coord = B;
    tx.set_face_area(remote, other());
    let change = w.commit(tx).unwrap();
    assert_eq!(change.delta.portals.len(), 8);
    assert_eq!(w.view().link(id), Some(binding));
    let f = NavQueryFilter::new(profile(), NavAreaMask::single(NavAreaId::DEFAULT));
    for reverse in [false, true] {
        let (mut from, mut to) = (DVec2::new(1., 5.), DVec2::new(18., 2.));
        if reverse {
            core::mem::swap(&mut from, &mut to);
        }
        let out = path(&w, from, to, f);
        let key = out
            .steps
            .iter()
            .find_map(|step| {
                if let NavPathStep::OffMeshLink { crossing, .. } = step {
                    Some(*crossing)
                } else {
                    None
                }
            })
            .unwrap();
        assert!(keys.contains(&PortalId::Link(key)));
        assert_eq!(out.corridor.link_crossings().next(), Some(key));
        assert_eq!(
            out.corridor
                .revalidate(&w.view(), f.with_off_mesh_kind(OffMeshKind(1))),
            CorridorStatus::Blocked
        );
        assert_eq!(key.reverse, reverse);
        assert_eq!(key.from.face.0, u64::from(!reverse));
        assert_eq!(key.to.face.0, u64::from(reverse));
        assert_eq!(out.corridor.revalidate(&w.view(), f), CorridorStatus::Valid);
    }
    restore(&w);
}
#[test]
fn carved_anchor_never_resnaps_across_hole_and_recovers() {
    let _guard = DeterministicFpGuard::enter();
    let (mut w, id) = linked();
    let before = w.view();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(ObstacleId(1), obstacle(CENTER));
    w.commit(tx).unwrap();
    assert!(w.view().regional_graph().portals().is_empty());
    carve(&mut w);
    assert!(w.view().regional_graph().portals().is_empty());
    assert_eq!(w.view().link(id), before.link(id));
    let mut w = restore(&w);
    let mut tx = w.begin_transaction();
    tx.remove_obstacle(ObstacleId(1));
    w.commit(tx).unwrap();
    carve(&mut w);
    assert_eq!(w.view().regional_graph(), before.regional_graph());
}

#[test]
fn transactional_allocation_cancels_restores_and_finalizes() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let initial = w.capture();
    let before = w.digest();
    let desc = OffMeshLinkDesc2d::new(DVec2::new(1., 2.), DVec2::new(5., 2.));
    let mut tx = w.begin_transaction();
    let id = tx.create_link(desc, Open).unwrap();
    let token = w.publish_provisional(tx).unwrap();
    assert_eq!(w.view().policy(id), None);
    assert_eq!(w.allocate_link_id(), None);
    assert_eq!(w.provisional_view().unwrap().policy(id), Some(Open));
    let pending = w.capture();
    let mut restored = restore(&w);
    w.cancel_provisional(&token).unwrap();
    assert_eq!(w.digest(), before);
    let mut tx = w.begin_transaction();
    assert_eq!(tx.allocate_link_id(), Ok(id));
    drop(tx);
    w.restore(&pending);
    assert_eq!(
        w.finalize_provisional(&token),
        Err(TransactionError::StaleToken)
    );
    for branch in [&mut w, &mut restored] {
        let token = branch.provisional_token().unwrap();
        let publication = branch.finalize_provisional(&token).unwrap();
        assert_eq!(publication, NavSnapshot::diff(&initial, &branch.capture()));
        assert_eq!(branch.view().policy(id), Some(Open));
        let mut tx = branch.begin_transaction();
        assert_eq!(tx.allocate_link_id().unwrap().0, id.0 + 1);
        branch.commit(tx).unwrap();
        restore(branch);
    }
    assert_eq!(w.digest(), restored.digest());
    w.restore(&initial);
    assert_eq!(w.digest(), before);
}

#[test]
fn overflow_fails_atomically_and_disconnected_coincident_faces_stay_separate() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let before = w.digest();
    let polygon = CarvePolygon2d::regular_ngon(CENTER, 3., 9).unwrap();
    let mut vertices = polygon.vertices().to_vec();
    vertices.push(CENTER);
    let fan = NavTile2d::from_triangles(
        vertices,
        (0..9).map(|i| [9, i, (i + 1) % 9]).collect::<Vec<_>>(),
        profile(),
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, fan);
    tx.create_link(OffMeshLinkDesc2d::new(CENTER, CENTER), Open)
        .unwrap();
    assert_eq!(w.commit(tx), Err(TransactionError::InvalidLink));
    assert_eq!(w.digest(), before);
    let mut tx = w.begin_transaction();
    tx.mount_tile(B, room(0.));
    let id = tx
        .create_link(OffMeshLinkDesc2d::new(CENTER, DVec2::splat(1.)), Open)
        .unwrap();
    w.commit(tx).unwrap();
    assert_eq!(id, OffMeshLinkId(0));
    let v = w.view();
    let binding = v.link(id).unwrap();
    assert!(
        binding
            .incident_faces
            .iter()
            .all(|faces| faces.len() == 2 && faces.iter().all(|key| key.tile == A))
    );
}

#[test]
fn deferred_reports_specific_group_tile_and_budget() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let mut tx = w.begin_transaction_at(11);
    tx.upsert_obstacle(ObstacleId(4), obstacle(CENTER));
    w.commit(tx).unwrap();
    let group = w.next_dirty_tile().unwrap().group;
    let before = w.digest();
    let report = w
        .step_tier1_carving_at(
            13,
            5,
            CarveBudget {
                max_output_faces: 0,
                ..Default::default()
            },
        )
        .unwrap();
    assert_eq!(report.tick, 13);
    assert_eq!(
        report.deferred,
        [DeferredCarve {
            group,
            tile: (STATIC, A),
            reason: CarveFailure::Construction(CarveError::BudgetExceeded)
        }]
    );
    assert_ne!(w.digest(), before);
    assert_eq!(
        w.logical_state().dirty_queue[&(STATIC, A)].deferral_count,
        1
    );
    restore(&w);
    assert_eq!(w.view().oldest_dirty_tick(), Some(11));
    assert!(!w.view().masked_faces(A).is_empty());
    carve(&mut w);
}

#[test]
fn moving_obb_masks_both_islands_and_replays_private_progress() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let ship = IslandId(1);
    let mut tx = w.begin_transaction();
    tx.mount_island(ship, IslandPose2d::new(DVec2::X * 20., 0.).unwrap());
    tx.mount_tile_on_island(ship, A, room(0.));
    let id = ObstacleId(7);
    let shape = DynamicObstacle2d::obb(CENTER, DVec2::new(1.5, 0.25), core::f64::consts::FRAC_PI_4)
        .with_padding(0.125);
    tx.upsert_obstacle(id, shape.clone());
    w.commit(tx).unwrap();
    assert_eq!(w.view().dirty_tile_count(), 1);
    carve(&mut w);
    let available = |w: &NavWorld2d, island, p| {
        w.view()
            .query()
            .nearest_surface_on_island(island, p, DVec2::ZERO, filter())
            .is_some()
    };
    assert!(!available(&w, STATIC, CENTER));
    assert!(available(&w, ship, CENTER));
    assert!(available(&w, STATIC, CENTER + DVec2::new(1., -1.)));
    assert!(!available(&w, STATIC, CENTER + DVec2::new(1., 1.)));
    let mut tx = w.begin_transaction_at(22);
    tx.upsert_obstacle(id, shape.on_island(ship));
    w.commit(tx).unwrap();
    assert_eq!(w.view().dirty_tile_count(), 2);
    assert_eq!(w.view().dirty_group_count(), 1);
    assert!(!available(&w, STATIC, CENTER));
    assert!(!available(&w, ship, CENTER));
    let report = w.step_tier1_carving(1, CarveBudget::default()).unwrap();
    assert!(report.publications.is_empty());
    assert!(report.deferred.is_empty());
    let staged = w.capture();
    let mut copy = restore(&w);
    for branch in [&mut w, &mut copy] {
        carve(branch);
        assert!(available(branch, STATIC, CENTER));
        assert!(!available(branch, ship, CENTER));
    }
    let digest = w.digest();
    w.restore(&staged);
    carve(&mut w);
    assert_eq!(w.digest(), digest);
    let old = w
        .view()
        .query()
        .nearest_surface_on_island(ship, DVec2::ONE, DVec2::ZERO, filter())
        .unwrap();
    w.set_island_pose(ship, IslandPose2d::new(DVec2::Y * 10., 0.4).unwrap())
        .unwrap();
    assert!(!available(&w, ship, CENTER));
    let mut tx = w.begin_transaction();
    tx.unmount_island(ship);
    tx.mount_island(ship, IslandPose2d::default());
    tx.mount_tile_on_island(ship, A, room(0.));
    w.commit(tx).unwrap();
    assert!(w.view().resolve_surface(old.key).is_none());
    assert!(available(&w, ship, CENTER));
    assert!(w.logical_state().obstacles.is_empty());
    restore(&w);
}

#[test]
fn convex_uses_expanded_edges_instead_of_bounding_box() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let mut tx = w.begin_transaction();
    let polygon =
        CarvePolygon2d::new([DVec2::new(2., 2.), DVec2::new(6., 2.), DVec2::new(2., 6.)]).unwrap();
    tx.upsert_obstacle(
        ObstacleId(3),
        DynamicObstacle2d::convex(polygon, [0., 1.]).with_padding(0.125),
    );
    w.commit(tx).unwrap();
    carve(&mut w);
    let w = restore(&w);
    let v = w.view();
    let query = v.query();
    assert!(
        query
            .nearest_surface(DVec2::splat(4.1), DVec2::ZERO, filter())
            .is_none()
    );
    assert!(
        query
            .nearest_surface(DVec2::splat(4.25), DVec2::ZERO, filter())
            .is_some()
    );
}

#[cfg(feature = "3d")]
#[test]
fn convex_prism_clips_only_the_intersecting_part_of_a_ramp() {
    use crate::d3::prelude::*;
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld3d::new();
    let mut tx = w.begin_transaction();
    let ramp = NavTile3d::from_triangles(
        [DVec3::ZERO, DVec3::new(8., 4., 0.), DVec3::Z * 8.],
        [[0, 1, 2]],
        profile(),
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap();
    let polygon = CarvePolygon2d::new([DVec2::ZERO, DVec2::X * 8., DVec2::Y * 8.]).unwrap();
    tx.mount_tile(A, ramp);
    tx.upsert_obstacle(ObstacleId(2), DynamicObstacle3d::convex(polygon, [2., 2.5]));
    w.commit(tx).unwrap();
    let report = w.step_tier1_carving(1, CarveBudget::default()).unwrap();
    assert!(report.deferred.is_empty(), "{report:?}");
    for (x, walkable) in [(1., true), (3., false), (6., true)] {
        assert_eq!(
            w.view()
                .query()
                .nearest_surface(DVec3::new(x, x / 2., 1.), DVec3::ZERO, filter())
                .is_some(),
            walkable
        );
    }
    assert_eq!(
        w.digest(),
        NavWorld3d::from_logical_state(w.logical_state())
            .unwrap()
            .digest()
    );
}

#[test]
fn rotated_boxes_at_varied_angles_and_scales() {
    let _guard = DeterministicFpGuard::enter();
    let mut failures = Vec::new();
    for center in [CENTER, DVec2::new(2., 5.), DVec2::new(6., 1.)] {
        for yaw in [0., 0.001, 0.2, 0.3, 0.5, 0.7, 1.0, 1.55, 1.8, 2.4] {
            let o = DynamicObstacle2d::obb(center, DVec2::new(0.5, 0.25), yaw);
            if let Err(error) = crate::carve_tile(&Arc::new(room(0.)), [o], CarveBudget::default())
            {
                failures.push((center, yaw, error));
            }
        }
    }
    assert!(failures.is_empty(), "{failures:?}");
}

#[test]
fn structural_binding_survives_empty_visible_bounds_and_streaming() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(
        ObstacleId(2),
        DynamicObstacle2d::aabb(DVec2::ZERO, DVec2::splat(8.)),
    );
    w.commit(tx).unwrap();
    carve(&mut w);
    assert!(w.view().tile(A).unwrap().triangles().is_empty());
    let mut tx = w.begin_transaction();
    let id = tx
        .create_link(
            OffMeshLinkDesc2d::new(CENTER, CENTER + DVec2::X * 12.),
            Open,
        )
        .unwrap();
    w.commit(tx).unwrap();
    assert_eq!(
        w.view().link_binding(id).unwrap().state,
        LinkBindingState::WaitingForDestination
    );
    let mut w = restore(&w);
    let mut tx = w.begin_transaction();
    tx.mount_tile(B, room(12.));
    w.commit(tx).unwrap();
    assert_eq!(
        w.view().link_binding(id).unwrap().state,
        LinkBindingState::Active
    );
    assert!(w.view().regional_graph().portals().is_empty());
    let mut invalid = w.logical_state();
    let binding = invalid
        .links
        .get_mut(&id)
        .unwrap()
        .binding
        .as_mut()
        .unwrap();
    Arc::make_mut(&mut binding.incident_faces[1]).reverse();
    assert!(NavWorld2d::from_logical_state(invalid).is_err());
    let mut tx = w.begin_transaction();
    tx.remove_obstacle(ObstacleId(2));
    w.commit(tx).unwrap();
    carve(&mut w);
    assert_eq!(w.view().regional_graph().portals().len(), 8);
    let mut tx = w.begin_transaction();
    tx.unmount_tile(A);
    w.commit(tx).unwrap();
    assert_eq!(
        w.view().link_binding(id).unwrap().state,
        LinkBindingState::Suspended
    );
    restore(&w);
}

#[test]
fn projection_cost_sample_and_walls_observe_the_same_policy() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = world();
    let mut tx = w.begin_transaction();
    tx.set_face_area(base(0), other());
    let token = w.publish_provisional(tx).unwrap();
    let mut w = restore(&w);
    assert_eq!(
        w.finalize_provisional(&token),
        Err(TransactionError::StaleToken)
    );
    let publication = w
        .finalize_provisional(&w.provisional_token().unwrap())
        .unwrap();
    assert!(publication.delta.is_empty());
    let v = w.view();
    let query = v.query();
    let start = DVec2::new(6., 1.);
    let goal = DVec2::new(7., 1.);
    let f = NavQueryFilter::new(profile(), NavAreaMask::single(other()))
        .with_area_cost(other(), 3.)
        .unwrap();
    let hit = query.nearest_surface(start, DVec2::ZERO, f).unwrap();
    assert_eq!(
        query.validate_location(hit.location(), f),
        Some((&hit).into())
    );
    assert_eq!(path(&w, start, goal, f).cost, 3.);
    assert_eq!(
        query.nav_raycast(start, DVec2::new(1., 6.), f).outcome,
        NavRaycastOutcome::Hit
    );
    let sample = query
        .sample_reachable(
            start,
            f,
            41,
            QueryBudget(32),
            &mut QueryScratch::with_capacity(8, 8),
        )
        .unwrap()
        .unwrap();
    assert_eq!((sample.area, sample.key), (other(), hit.key));
    let mut walls = [NavWallSegment2d::default(); 6];
    let n = query
        .collect_wall_segments(DVec2::ZERO, DVec2::splat(8.), f, &mut walls)
        .unwrap();
    assert_eq!(n, 3);
    assert!(walls[..n].iter().all(|wall| wall.key == hit.key));
    let before = w.capture();
    let mut tx = w.begin_transaction();
    tx.set_face_area(base(0), other());
    tx.clear_face_area(base(1));
    assert!(w.commit(tx).unwrap().changes.tile_keys.is_empty());
    assert!(Arc::ptr_eq(&before, &w.capture()));
}

mod regressions;
