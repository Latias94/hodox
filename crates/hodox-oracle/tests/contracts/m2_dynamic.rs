use hodox::{cow::PagedCowMap, filter::*, identity::*, seam::*, *};
use std::sync::Arc;
use verim::{DVec2 as P, DVec3 as Q};

const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const ID: ObstacleId = ObstacleId(9);
const START: P = P::new(0.25, 0.75);
const END: P = P::new(1.75, 0.25);
const WORK: QueryBudget = QueryBudget(1000);
const TRIS: [[u32; 3]; 2] = [[0, 1, 2], [0, 2, 3]];
const SOLID: WallClearanceConvention = WallClearanceConvention::SolidBoundary;
fn profile() -> AgentProfile {
    AgentProfile::new(0.1, 1.8, 0.5, 1.).unwrap()
}
fn filter() -> NavQueryFilter {
    NavQueryFilter::new(profile(), NavAreaMask::ALL)
}
fn area() -> NavAreaId {
    NavAreaId::new(0).unwrap()
}
fn tile(c: TileCoord, height: f64, epoch: u64) -> Arc<NavTile2d> {
    let x = f64::from(c.0);
    let vertices = [
        P::new(x, 0.),
        P::new(x + 1., 0.),
        P::new(x + 1., height),
        P::new(x, height),
    ];
    Arc::new(
        NavTile2d::new(vertices, TRIS, [area(); 2], profile(), SOLID)
            .unwrap()
            .with_epoch(TileEpoch(epoch)),
    )
}
fn seam() -> SeamBinding {
    let flat = SeamHeightProfile::new(vec![(0., 0.), (1., 0.)]).unwrap();
    SeamBinding {
        tile_a: A,
        tile_b: B,
        edge_a: (0, 1),
        edge_b: (1, 2),
        seam: CanonicalSeam {
            border: 7,
            sheet: SurfaceSheetId(0),
            interval: [0., 1.],
            provenance: SeamProvenance::SharedSourceEdge(4),
            outgoing: flat.clone(),
            incoming: flat,
        },
    }
}
fn pair() -> NavWorld2d {
    let mut w = NavWorld2d::default();
    let mut tx = w.begin_transaction();
    let mut p = TilePackage2d::new(tile(A, 1., 1));
    p.variants.insert(TileVariantId(1), tile(A, 1., 2));
    tx.mount_tile(A, p);
    tx.mount_tile(B, tile(B, 1., 1));
    tx.register_seam(seam());
    w.commit(tx).unwrap();
    w
}
fn obstacle(x: f64) -> DynamicObstacle2d {
    DynamicObstacle2d::aabb(P::new(x - 0.05, 0.45), P::new(x + 0.05, 0.55))
}
fn block(w: &mut NavWorld2d) -> NavPublication {
    let mut tx = w.begin_transaction_at(10);
    tx.upsert_obstacle(ID, obstacle(1.));
    w.commit(tx).unwrap()
}
// Cut a unit square along one axis, retaining the original diagonal. Face 0
// keeps the right seam, face 1 the left seam. Each child has one parent.
fn band(x: f64, vertical: bool, [lo, hi]: [f64; 2], agent: AgentProfile) -> (NavTile2d, [u32; 3]) {
    let lower = lo == 0.;
    assert!(lower || hi == 1.);
    let cut = if lower { hi } else { lo };
    let mut mid = x + cut;
    // Round inward on the translated diagonal, preserving both seam ends.
    if lower && mid - x > cut {
        mid = mid.next_down()
    }
    if !lower && mid - x < cut {
        mid = mid.next_up()
    }
    let (l, r, b, t) = if vertical {
        (x + lo, x + hi, 0., 1.)
    } else {
        (x, x + 1., lo, hi)
    };
    let vertices = [
        P::new(l, b),
        P::new(r, b),
        P::new(r, t),
        P::new(l, t),
        P::new(mid, mid - x),
    ];
    let (triangles, parent) = match (vertical, lower) {
        (false, true) => ([[0, 1, 2], [0, 4, 3], [0, 2, 4]], 0),
        (false, false) => ([[4, 1, 2], [0, 2, 3], [0, 4, 2]], 1),
        (true, true) => ([[0, 1, 4], [0, 2, 3], [0, 4, 2]], 1),
        (true, false) => ([[0, 1, 2], [4, 2, 3], [0, 2, 4]], 0),
    };
    (
        NavTile2d::new(vertices, triangles, [area(); 3], agent, SOLID)
            .unwrap()
            .with_epoch(TileEpoch(10)),
        [0, 1, parent],
    )
}
fn inherited(x: f64, vertical: bool, span: [f64; 2]) -> BuildStepResult<P> {
    let (tile, parents) = band(x, vertical, span, profile());
    BuildStepResult::Ready(TileReplacement::Inherited {
        tile: Arc::new(tile),
        origins: ReplacementFaceOrigins::Parents(parents.into()),
    })
}
fn strip(input: DirtyTile<'_, P>) -> BuildStepResult<P> {
    assert_eq!(input.base.vertices()[2].y, 1.);
    // A cropped source edge needs an explicit fragment on each peer.
    let interval = [0., 0.3];
    let (tile, parents) = band(input.key.1.0.into(), false, interval, profile());
    BuildStepResult::Ready(TileReplacement::Surface {
        tile: Arc::new(tile),
        origins: ReplacementFaceOrigins::Parents(parents.into()),
        seams: vec![ReplacementSeam {
            border: 7,
            interval,
            edge: if input.key.1 == A { (0, 1) } else { (1, 2) },
        }],
    })
}
fn path(v: &NavView2d, a: P, b: P) -> SearchOutcome {
    v.query().find_path(
        a,
        b,
        filter(),
        WORK,
        &mut QueryScratch::with_capacity(64, 32),
        &mut PathOutput2d::with_capacity(32),
    )
}

#[test]
fn paged_directory_shares_untouched_leaves_and_retains_order() {
    let mut map = PagedCowMap::default();
    for i in (0..96).rev() {
        map.insert(i, i);
    }
    let saved = map.clone();
    *map.get_mut(&17).unwrap() = -1;
    assert_eq!(map.shared_leaf_count(&saved), saved.leaf_count() - 1);
    for i in 10..70 {
        map.remove(&i);
    }
    assert_eq!(
        map.range(8..=71).map(|(_, v)| *v).collect::<Vec<_>>(),
        [8, 9, 70, 71]
    );
    assert!(saved.values().copied().eq(0..96));
    let mut w = NavWorld2d::default();
    let mut tx = w.begin_transaction();
    for i in 0..96 {
        let c = TileCoord(i, 0);
        tx.mount_tile(c, tile(c, 1., 1));
    }
    w.commit(tx).unwrap();
    let (saved, digest) = w.capture_with_digest();
    let view = w.view();
    let pages = saved.tiles().leaf_count();
    assert!(pages >= 3);
    assert!(w.shift_origin(P::splat(128.)));
    assert_eq!(saved.tiles().shared_leaf_count(w.capture().tiles()), pages);
    assert!(core::ptr::eq(
        view.regional_graph(),
        w.view().regional_graph()
    ));
    let mut tx = w.begin_transaction();
    let c = TileCoord(37, 0);
    tx.mount_tile(c, tile(c, 1., 2));
    w.commit(tx).unwrap();
    assert_eq!(
        saved.tiles().shared_leaf_count(w.capture().tiles()),
        pages - 1
    );
    assert_eq!(view.tile(c).unwrap().epoch(), TileEpoch(1));
    assert_eq!(w.view().tile(c).unwrap().epoch(), TileEpoch(2));
    w.restore(&saved);
    assert_eq!(w.capture_with_digest().1, digest);
    drop(saved);
    assert_eq!(view.tile(c).unwrap().epoch(), TileEpoch(1));
}

#[test]
fn variant_invalidates_overlay_and_repeated_selection_is_a_strict_noop() {
    let mut w = pair();
    block(&mut w);
    w.step_dirty_queue(11, 2, strip).unwrap();
    assert!(w.view().has_overlay(A));
    let mut tx = w.begin_transaction_at(12);
    tx.set_tile_variant(A, TileVariantId(1));
    let NavPublication { changes, delta } = w.commit(tx).unwrap();
    assert_eq!(changes.static_tiles().collect::<Vec<_>>(), [A, B]);
    assert_eq!(delta.portals.len(), 2);
    let view = w.view();
    assert!(view.seams().is_empty());
    assert_eq!(view.tile(A).unwrap().epoch(), TileEpoch(2));
    assert!(!view.has_overlay(A));
    assert_eq!(view.masked_faces(A), [0]);
    let root = w.capture();
    let mut tx = w.begin_transaction();
    tx.set_tile_variant(A, TileVariantId(1));
    let NavPublication {
        changes: again,
        delta,
    } = w.commit(tx).unwrap();
    assert_eq!(again.topology, changes.topology);
    assert!(again.tile_keys.is_empty() && delta.portals.is_empty());
    assert!(Arc::ptr_eq(&root, &w.capture()));
    let mut tx = w.begin_transaction();
    tx.set_tile_variant(A, TileVariantId(99));
    assert_eq!(w.commit(tx), Err(TransactionError::InvalidVariant));
    assert!(Arc::ptr_eq(&root, &w.capture()));
}

fn assert_blocked(view: &NavView2d) {
    assert_eq!(view.masked_faces(A), [0]);
    assert_eq!(view.masked_faces(B), [1]);
    assert!(view.seam_intervals(7).unwrap().is_empty());
    assert!(view.regional_graph().portals().is_empty());
    let q = view.query();
    for x in [0.9, 1.1] {
        assert!(
            q.nearest_surface(P::new(x, 0.5), P::ZERO, filter())
                .is_none()
        );
    }
    assert_eq!(path(view, START, END), SearchOutcome::Unreachable);
    let ray = q.nav_raycast(START, END, filter());
    assert_eq!(ray.outcome, NavRaycastOutcome::Hit);
    assert_eq!(ray.t, 0.25);
    let mut walls = [NavWallSegment2d::default(); 12];
    let n = q
        .collect_wall_segments(P::ZERO, P::splat(2.), filter(), &mut walls)
        .unwrap();
    assert_eq!(n, 6);
    assert!(walls[..n].iter().any(|w| w.ends == [P::ZERO, P::ONE]));
    let mut scratch = QueryScratch::with_capacity(64, 32);
    for seed in 0..12 {
        let sample = q
            .sample_reachable(START, filter(), seed, WORK, &mut scratch)
            .unwrap()
            .unwrap();
        assert_eq!((sample.key.tile, sample.key.face), (A, LogicalFaceId(1)));
    }
}
#[test]
fn k_one_publishes_both_strip_products_and_seam_only_after_second_unit() {
    let mut w = pair();
    let prior = w.view();
    let NavPublication { changes, delta } = block(&mut w);
    assert_eq!(changes.static_tiles().collect::<Vec<_>>(), [A, B]);
    assert_eq!(delta.portals.len(), 2);
    assert_eq!(path(&prior, START, END), SearchOutcome::Complete);
    assert_blocked(&w.view());
    let digest = w.capture_with_digest().1;
    assert!(w.step_dirty_queue(10, 0, strip).unwrap().is_empty());
    assert_eq!(w.capture_with_digest().1, digest);
    assert!(w.step_dirty_queue(10, 1, strip).unwrap().is_empty());
    assert_ne!(w.capture_with_digest().1, digest);
    let mid = w.view();
    assert_blocked(&mid);
    assert_eq!(mid.tile(A).unwrap().epoch(), TileEpoch(1));
    let result = w.step_dirty_queue(11, 1, strip).unwrap();
    assert_eq!(result.len(), 1);
    assert_eq!(result[0].changes.static_tiles().collect::<Vec<_>>(), [A, B]);
    assert_eq!(result[0].delta.portals.len(), 2);
    for c in [A, B] {
        assert_eq!(w.view().tile(c).unwrap().epoch(), TileEpoch(10));
        assert!(w.view().masked_faces(c).is_empty());
    }
    assert_eq!(
        path(&w.view(), P::new(0.1, 0.2), P::new(1.9, 0.2)),
        SearchOutcome::Complete
    );
    assert_blocked(&mid);
    let mut tx = w.begin_transaction_at(12);
    tx.remove_obstacle(ID);
    w.commit(tx).unwrap();
    w.step_dirty_queue(12, 2, |d| Some(d.base.clone())).unwrap();
    assert_eq!(w.view().tiles(), prior.tiles());
    assert_eq!(path(&w.view(), START, END), SearchOutcome::Complete);
}

#[test]
fn repeated_edits_preserve_unserved_age_without_starving_neighbors() {
    let mut w = pair();
    let mut tx = w.begin_transaction_at(1);
    for (id, x) in [(1, 0.5), (2, 1.5)] {
        tx.upsert_obstacle(ObstacleId(id), obstacle(x));
    }
    w.commit(tx).unwrap();
    let mut order = Vec::new();
    for tick in 2..=6 {
        let mut tx = w.begin_transaction_at(tick);
        tx.upsert_obstacle(
            ObstacleId(1),
            obstacle(if tick % 2 == 0 { 0.55 } else { 0.5 }),
        );
        w.commit(tx).unwrap();
        w.step_dirty_queue(tick, 1, |d| {
            order.push((d.key.1, d.first_enqueued_tick));
            // Each independent carve keeps its original shared edge intact.
            if d.key.1 == A {
                inherited(0., true, [0.8, 1.])
            } else {
                inherited(1., true, [0., 0.2])
            }
        })
        .unwrap();
    }
    assert_eq!(order, [(A, 1), (B, 1), (A, 3), (A, 5), (A, 6)]);
    assert!(w.view().has_overlay(B));
}

#[test]
fn mid_stage_replay_restores_progress_and_rejects_discarded_authority() {
    let mut w = pair();
    block(&mut w);
    w.step_dirty_queue(10, 1, strip).unwrap();
    let (root, digest) = w.capture_with_digest();
    let token = w.issue_publication_token();
    let group = w.next_dirty_tile().unwrap().group;
    let replay = |w: &mut NavWorld2d| {
        let mut log = Vec::new();
        for tick in 11..=14 {
            if tick == 12 {
                let mut tx = w.begin_transaction_at(tick);
                tx.remove_obstacle(ID);
                w.commit(tx).unwrap();
            }
            let events = w
                .step_dirty_queue(tick, 1, |input| {
                    if input.obstacles.is_empty() {
                        BuildStepResult::Ready(input.base.clone().into())
                    } else {
                        strip(input)
                    }
                })
                .unwrap();
            log.push((events, w.capture_with_digest().1));
        }
        log
    };
    let expected = replay(&mut w);
    assert_eq!(expected[0].0[0].tick, 11);
    assert_eq!(expected[2].0[0].tick, 13);
    w.restore(&root);
    assert_eq!(w.next_dirty_tile().unwrap().key.1, B);
    assert_eq!(
        w.stage_tile_replacement(&token, group, (IslandId(0), B), tile(B, 0.3, 10)),
        Err(TransactionError::Stale)
    );
    assert_eq!(w.capture_with_digest().1, digest);
    assert_eq!(replay(&mut w), expected);
}

#[test]
fn streaming_cancel_restores_prior_root_and_keeps_independent_safety_commits() {
    let mut w = pair();
    let id = w.allocate_link_id().unwrap();
    let mut tx = w.begin_transaction();
    tx.upsert_link(
        id,
        OffMeshLinkDesc2d {
            start: P::new(0.9, 0.5).into(),
            end: P::new(1.1, 0.5).into(),
            bidirectional: true,
            area: area(),
            cost_multiplier: 1.,
            tag: 0,
            traversal: OffMeshKind(0),
            max_snap_distance: 0.01,
        },
        OffMeshLinkPolicy::Open,
    );
    w.commit(tx).unwrap();
    let (prior, digest) = w.capture_with_digest();
    let owner = TileOwner {
        region: 1,
        instance: 3,
        generation: 2,
    };
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, TilePackage2d::new(tile(A, 1., 2)).with_owner(owner));
    tx.remove_link(id);
    w.publish_provisional(tx).unwrap();
    assert_eq!(w.view().tile(A).unwrap().epoch(), TileEpoch(1));
    assert_eq!(w.provisional_view().unwrap().tile_owner(A), Some(owner));
    let (gate, provisional_digest) = w.capture_with_digest();
    assert_ne!(digest, provisional_digest);
    w.cancel_provisional(&w.provisional_token().unwrap())
        .unwrap();
    assert!(Arc::ptr_eq(&prior, &w.capture()));
    assert!(w.view().link(id).is_some());
    assert_eq!(w.view().seams().len(), 1);
    w.restore(&gate);
    assert_eq!(w.capture_with_digest().1, provisional_digest);
    block(&mut w);
    w.cancel_provisional(&w.provisional_token().unwrap())
        .unwrap();
    assert_blocked(&w.view());
    assert!(w.view().link(id).is_some());
    assert_eq!(w.next_dirty_tile().unwrap().first_enqueued_tick, 10);
    w.step_dirty_queue(11, 2, strip).unwrap();
    crate::assert_no_crossings(&w.view(), id);
    let mut tx = w.begin_transaction_at(12);
    tx.remove_obstacle(ID);
    w.commit(tx).unwrap();
    assert!(w.view().seam_intervals(7).unwrap().is_empty());
    w.step_dirty_queue(12, 2, |d| Some(d.base.clone())).unwrap();
    assert!(w.view().link(id).is_some());
    w.restore(&gate);
    let NavPublication { delta, .. } = w
        .finalize_provisional(&w.provisional_token().unwrap())
        .unwrap();
    assert_eq!(delta.portals.len(), 4);
    assert_eq!(w.view().tile_owner(A), Some(owner));
    assert!(w.view().link(id).is_none());
    let mut tx = w.begin_transaction();
    tx.retire_tile(
        A,
        TileOwner {
            generation: 1,
            ..owner
        },
    );
    assert!(w.commit(tx).unwrap().changes.tile_keys.is_empty());
    assert_eq!(w.view().tile_owner(A), Some(owner));
}

#[test]
fn ramp_intersection_uses_only_elevations_inside_the_expanded_footprint() {
    let mut w = NavWorld3d::default();
    let mut tx = w.begin_transaction();
    for (c, y, slope) in [(A, 0., 0.), (B, 4., 0.), (TileCoord(2, 0), 0., 1.)] {
        let vertices = [
            Q::new(0., y, 0.),
            Q::new(5., y + 5. * slope, 0.),
            Q::new(0., y, 5.),
        ];
        tx.mount_tile(
            c,
            Arc::new(NavTile3d::new(vertices, [[0, 1, 2]], [area()], profile(), SOLID).unwrap()),
        );
    }
    tx.upsert_obstacle(
        ID,
        DynamicObstacle3d::aabb(Q::new(0.2, 4., 0.2), Q::new(0.4, 5., 0.4)),
    );
    w.commit(tx).unwrap();
    let ramp = TileCoord(2, 0);
    assert!(w.view().masked_faces(A).is_empty());
    assert_eq!(w.view().masked_faces(B), [0]);
    assert!(w.view().masked_faces(ramp).is_empty());
    let low = Q::new(0.25, 0., 0.25);
    assert!(
        w.view()
            .query()
            .nearest_surface(low, Q::ZERO, filter())
            .is_some()
    );
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(
        ID,
        DynamicObstacle3d::aabb(Q::new(4., 4., 0.2), Q::new(4.2, 5., 0.4)),
    );
    w.commit(tx).unwrap();
    assert_eq!(w.view().masked_faces(ramp), [0]);
    assert!(w.view().masked_faces(A).is_empty());
    let mut tx = w.begin_transaction();
    tx.upsert_obstacle(
        ObstacleId(10),
        DynamicObstacle3d::aabb(Q::new(0.2, 1.5, 0.2), Q::new(0.4, 2., 0.4)),
    );
    w.commit(tx).unwrap();
    assert_eq!(w.view().masked_faces(A), [0]);
    assert!(
        w.view()
            .query()
            .nearest_surface(low, Q::ZERO, filter())
            .is_none()
    );
}

#[test]
fn masked_hot_queries_allocate_nothing() {
    let mut w = pair();
    block(&mut w);
    let view = w.view();
    let q = view.query();
    let mut scratch = QueryScratch::with_capacity(64, 32);
    let mut out = PathOutput2d::with_capacity(32);
    let mut walls = [NavWallSegment2d::default(); 12];
    let counts = allocation_counter::measure(|| {
        assert!(q.nearest_surface(START, P::ONE, filter()).is_some());
        assert_eq!(
            q.find_path(START, END, filter(), WORK, &mut scratch, &mut out),
            SearchOutcome::Unreachable
        );
        assert_eq!(
            q.find_path(
                START,
                P::new(0.4, 0.8),
                filter(),
                WORK,
                &mut scratch,
                &mut out
            ),
            SearchOutcome::Complete
        );
        assert_eq!(
            q.nav_raycast(START, END, filter()).outcome,
            NavRaycastOutcome::Hit
        );
        assert_eq!(
            q.collect_wall_segments(P::ZERO, P::splat(2.), filter(), &mut walls),
            Ok(6)
        );
    });
    assert_eq!(counts.count_total, 0);
}

#[test]
fn mismatched_replacement_edges_and_uncarved_inputs_fail_closed() {
    let mut w = pair();
    block(&mut w);
    assert_eq!(
        w.step_dirty_queue(10, 1, |d| Some(d.base.clone())),
        Err(TransactionError::InvalidOverlay)
    );
    w.step_dirty_queue(10, 1, strip).unwrap();
    let root = w.capture();
    assert_eq!(
        w.step_dirty_queue(11, 1, |_| inherited(1., false, [0., 0.2])),
        Err(TransactionError::Surface(SurfaceError::InvalidSeam))
    );
    assert!(Arc::ptr_eq(&root, &w.capture()));
    assert_blocked(&w.view());
    assert_eq!(w.step_dirty_queue(12, 1, strip).unwrap().len(), 1);
}

#[test]
fn superseding_edit_rejects_old_group_even_with_current_authority() {
    let mut w = pair();
    block(&mut w);
    let group = w.next_dirty_tile().unwrap().group;
    w.step_dirty_queue(10, 1, strip).unwrap();
    let mut tx = w.begin_transaction_at(11);
    tx.upsert_obstacle(ID, obstacle(1.01));
    w.commit(tx).unwrap();
    assert_eq!(
        w.stage_tile_replacement(
            &w.issue_publication_token(),
            group,
            (IslandId(0), B),
            tile(B, 0.3, 10)
        ),
        Err(TransactionError::Stale)
    );
    assert_eq!(w.next_dirty_tile().unwrap().key.1, B);
    assert!(w.step_dirty_queue(11, 1, strip).unwrap().is_empty());
    assert_blocked(&w.view());
    let mut tx = w.begin_transaction_at(12);
    tx.set_tile_variant(A, TileVariantId(1));
    tx.register_seam(seam());
    w.commit(tx).unwrap();
    assert_eq!(w.next_dirty_tile().unwrap().base.epoch(), TileEpoch(2));
    assert!(w.step_dirty_queue(12, 1, strip).unwrap().is_empty());
    assert_blocked(&w.view());
    assert_eq!(
        w.step_dirty_queue(13, 1, strip).unwrap()[0]
            .changes
            .static_tiles()
            .collect::<Vec<_>>(),
        [A, B]
    );
}

#[test]
fn cropped_border_keeps_parent_permissions_and_gate_keeps_metadata() {
    let mut w = pair();
    let id = w.allocate_link_id().unwrap();
    let mut tx = w.begin_transaction();
    let mut binding = seam();
    binding.seam.interval = [0.6, 1.];
    tx.remove_seam(7);
    tx.register_seam(binding);
    w.publish_provisional(tx).unwrap();
    assert_eq!(w.allocate_link_id(), None);
    assert!(w.shift_origin(P::X));
    let snapshot = w.capture();
    w.cancel_provisional(&w.provisional_token().unwrap())
        .unwrap();
    assert_eq!(w.view().policy(id), Some(OffMeshLinkPolicy::Closed));
    assert_eq!(w.to_local(P::X), P::ZERO);
    w.restore(&snapshot);
    w.finalize_provisional(&w.provisional_token().unwrap())
        .unwrap();
    assert_eq!(w.view().policy(id), Some(OffMeshLinkPolicy::Closed));
    assert_eq!(w.to_local(P::X), P::ZERO);
    block(&mut w);
    w.step_dirty_queue(11, 2, strip).unwrap();
    assert!(w.view().seam_intervals(7).unwrap().is_empty());
    assert!(w.view().regional_graph().portals().is_empty());
}
mod audit;
