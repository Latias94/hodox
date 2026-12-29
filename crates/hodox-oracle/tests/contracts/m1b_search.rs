use WallClearanceConvention::SolidBoundary;
use hodox::{NavPathStep::*, SearchOutcome::*, filter::*, identity::*, seam::*, *};
use std::sync::Arc;
use verim::{DVec2 as P, DVec3 as Q};
mod differential;
mod geometry;

const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const C: TileCoord = TileCoord(4, 0);
const WORK: QueryBudget = QueryBudget(10000);
const TRIS: [[u32; 3]; 2] = [[0, 1, 2], [0, 2, 3]];
const START: P = P::new(0.25, 0.75);
const GOAL: P = P::new(1.75, 0.25);
fn profile() -> AgentProfile {
    AgentProfile::new(0.1, 1.8, 0.5, 1.).unwrap()
}
fn filter() -> NavQueryFilter {
    NavQueryFilter::new(profile(), NavAreaMask::ALL)
}
fn area(i: u8) -> NavAreaId {
    NavAreaId::new(i).unwrap()
}
fn region_at(coord: TileCoord) -> RegionKey {
    (IslandId(0), coord, SurfaceSheetId(0))
}
fn scratch() -> QueryScratch {
    QueryScratch::with_capacity(128, 64)
}
fn square(x: f64) -> [P; 4] {
    [
        P::new(x, 0.),
        P::new(x + 1., 0.),
        P::new(x + 1., 1.),
        P::new(x, 1.),
    ]
}
fn tile(x: f64, epoch: u64) -> Arc<NavTile2d> {
    Arc::new(
        NavTile2d::new(square(x), TRIS, [area(0); 2], profile(), SolidBoundary)
            .unwrap()
            .with_epoch(TileEpoch(epoch)),
    )
}
fn seam(y: f64) -> SeamBinding {
    let flat = |v| SeamHeightProfile::new(vec![(0., v), (1., v)]).unwrap();
    SeamBinding {
        tile_a: A,
        tile_b: B,
        edge_a: (0, 1),
        edge_b: (1, 2),
        seam: CanonicalSeam {
            border: 5,
            sheet: SurfaceSheetId(0),
            interval: [0., 1.],
            provenance: SeamProvenance::SharedSourceEdge(9),
            outgoing: flat(0.),
            incoming: flat(y),
        },
    }
}
fn link<V>(start: V, end: V, rate: f64) -> OffMeshLinkDesc<V> {
    OffMeshLinkDesc {
        start: start.into(),
        end: end.into(),
        bidirectional: false,
        cost_multiplier: rate,
        area: area(2),
        tag: 17,
        traversal: OffMeshKind(8),
        max_snap_distance: 0.01,
    }
}
fn pair(connected: bool) -> (NavWorld2d, NavChangeSet, PortalDelta) {
    let mut world = NavWorld2d::default();
    let mut tx = world.begin_transaction();
    tx.mount_tile(B, tile(1., 2));
    tx.mount_tile(A, tile(0., 1));
    if connected {
        tx.register_seam(seam(0.));
    }
    let NavPublication { changes, delta } = world.commit(tx).unwrap();
    (world, changes, delta)
}

#[test]
fn outcome_evidence_survives_streaming_and_capacity_pressure() {
    let (mut world, _, _) = pair(false);
    let view = world.view();
    let q = view.query();
    let mut s = scratch();
    let mut out = PathOutput2d::with_capacity(32);
    let zero = QueryBudget(0);
    assert_eq!(
        q.find_path(
            START,
            GOAL,
            filter(),
            zero,
            &mut QueryScratch::default(),
            &mut out
        ),
        Unreachable
    );
    assert_eq!(
        q.find_regional_path(
            region_at(A),
            region_at(B),
            filter(),
            zero,
            &mut s,
            &mut Vec::new()
        ),
        Unreachable
    );
    assert_eq!(
        q.find_path(START, GOAL, filter(), zero.with_partial(), &mut s, &mut out),
        BudgetExhausted
    );
    assert_eq!(
        q.find_path(START, GOAL, filter(), WORK.with_partial(), &mut s, &mut out),
        Partial
    );
    assert_eq!(out.steps.last(), Some(&Surface(P::new(1., 0.25))));
    assert_eq!(
        q.find_path(START, -P::ONE, filter(), WORK, &mut s, &mut out),
        Unknown
    );
    assert!(out.steps.is_empty());
    let mut tx = world.begin_transaction();
    tx.set_connectivity_complete(false);
    world.commit(tx).unwrap();
    assert_eq!(
        world
            .view()
            .query()
            .find_path(START, GOAL, filter(), WORK, &mut s, &mut out),
        Unknown
    );
    let mut tx = world.begin_transaction();
    tx.set_connectivity_complete(true);
    tx.register_seam(seam(0.));
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    assert_eq!(
        q.find_path(START, GOAL, filter(), QueryBudget(1), &mut s, &mut out),
        BudgetExhausted
    );
    assert_eq!(
        q.find_path(
            START,
            GOAL,
            filter(),
            WORK,
            &mut QueryScratch::with_capacity(128, 1),
            &mut out
        ),
        ScratchTooSmall
    );
    assert_eq!(
        q.find_path(START, GOAL, filter(), WORK, &mut s, &mut out),
        Complete
    );
    assert_eq!(out.steps, [Surface(START), Surface(GOAL)]);
    assert_eq!(
        q.pull_funnel(&out.corridor, zero, &mut s, &mut out.steps),
        BudgetExhausted
    );
}

#[test]
fn published_portal_delta_and_corridor_track_only_remaining_dependencies() {
    let (mut world, _, delta) = pair(true);
    assert_eq!(delta.portals.len(), 2);
    for change in delta.portals {
        let PortalChange::Added(p) = change else {
            panic!()
        };
        assert_eq!(world.view().regional_graph().portals()[&p.id], p);
    }
    let mut s = scratch();
    let mut path = PathOutput2d::with_capacity(32);
    assert_eq!(
        world
            .view()
            .query()
            .find_path(START, GOAL, filter(), WORK, &mut s, &mut path),
        Complete
    );
    let mut suffix = path.corridor.clone();
    let reached = suffix.surfaces().find(|k| k.tile == B).unwrap();
    assert!(suffix.advance(reached));
    assert!(
        suffix
            .tile_keys()
            .all(|v| v == ((IslandId(0), B), TileEpoch(2)))
    );
    let mut tx = world.begin_transaction();
    tx.mount_tile(C, tile(4., 0));
    let NavPublication { changes, delta } = world.commit(tx).unwrap();
    assert!(delta.portals.is_empty());
    assert!(path.corridor.validate(&changes, &world.view()));
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, tile(0., 7));
    tx.register_seam(seam(0.));
    let NavPublication { changes, delta } = world.commit(tx).unwrap();
    assert_eq!(delta.portals.len(), 2);
    assert!(
        delta
            .portals
            .iter()
            .all(|d| matches!(d, PortalChange::Updated(..)))
    );
    assert!(!path.corridor.validate(&changes, &world.view()));
    assert!(suffix.validate(&changes, &world.view()));
    let mut tx = world.begin_transaction();
    tx.remove_seam(5);
    let NavPublication { changes, delta } = world.commit(tx).unwrap();
    let removed = delta.portals;
    assert_eq!(removed.len(), 2);
    for (change, reverse) in removed.iter().zip([false, true]) {
        let PortalChange::Removed(portal) = change else {
            panic!("{change:?}")
        };
        assert_eq!(portal.id, PortalId::Seam(5, reverse));
    }
    assert!(suffix.validate(&changes, &world.view()));
    let mut tx = world.begin_transaction();
    tx.mount_tile(B, tile(1., 3));
    let changes = world.commit(tx).unwrap().changes;
    let view = world.view();
    assert!(!suffix.validate(&changes, &view));
    assert_eq!(
        view.query()
            .pull_funnel(&suffix, WORK, &mut s, &mut path.steps),
        Invalidated
    );
}

#[test]
fn directed_links_affect_admission_components_and_diagnostics() {
    let (mut world, _, _) = pair(false);
    let id = world.allocate_link_id().unwrap();
    let mut tx = world.begin_transaction();
    tx.upsert_link(id, link(START, GOAL, 0.5), OffMeshLinkPolicy::Open);
    let delta = world.commit(tx).unwrap().delta;
    assert!(matches!(delta.portals.as_slice(), [PortalChange::Added(_)]));
    let view = world.view();
    let q = view.query();
    let mut s = scratch();
    let mut out = PathOutput2d::with_capacity(32);
    assert_eq!(
        q.find_path(START, GOAL, filter(), WORK, &mut s, &mut out),
        Complete
    );
    assert_eq!(
        out.corridor.links().collect::<Vec<_>>(),
        [(id, OffMeshLinkPolicy::Open)]
    );
    assert_eq!(
        q.find_first_unreachable_face(START, filter(), &mut s),
        Ok(None)
    );
    assert_eq!(
        q.find_first_unreachable_face(GOAL, filter(), &mut s)
            .unwrap()
            .unwrap()
            .tile,
        A
    );
    let mut consumed = out.corridor.clone();
    let landed = consumed.surfaces().last().unwrap();
    assert!(consumed.advance(landed));
    assert_eq!(consumed.links().count(), 0);
    let mut reverse = Vec::with_capacity(2);
    assert_eq!(
        q.find_regional_path(
            region_at(B),
            region_at(A),
            filter(),
            QueryBudget(0),
            &mut s,
            &mut reverse
        ),
        BudgetExhausted
    );
    assert_eq!(
        q.find_regional_path(
            region_at(B),
            region_at(A),
            filter(),
            WORK,
            &mut s,
            &mut reverse
        ),
        Unreachable
    );
    let mut tx = world.begin_transaction();
    tx.set_link_policy(id, OffMeshLinkPolicy::Closed);
    let NavPublication { changes, delta } = world.commit(tx).unwrap();
    assert!(matches!(
        delta.portals.as_slice(),
        [PortalChange::Removed(_)]
    ));
    let v = world.view();
    let counts = allocation_counter::measure(|| {
        assert!(!out.corridor.validate(&changes, &v));
        assert!(consumed.validate(&changes, &v));
    });
    assert_eq!(counts.count_total, 0);
    assert_eq!(
        v.query()
            .find_path(START, GOAL, filter(), QueryBudget(0), &mut s, &mut out),
        Unreachable
    );
}

#[test]
fn sampling_and_diagnostics_use_reachable_faces_and_logical_order() {
    let (world, _, _) = pair(false);
    let view = world.view();
    let q = view.query();
    let mut s = scratch();
    let a = q
        .sample_reachable(START, filter(), 123, WORK, &mut s)
        .unwrap()
        .unwrap();
    let b = q
        .sample_reachable(START, filter(), 123, WORK, &mut s)
        .unwrap()
        .unwrap();
    assert_eq!(
        a.point.to_array().map(f64::to_bits),
        b.point.to_array().map(f64::to_bits)
    );
    assert_eq!(a.key.tile, A);
    assert_eq!(a, b);
    assert_eq!(
        q.sample_reachable(START, filter(), 123, QueryBudget(1), &mut s),
        Err(BudgetExhausted)
    );
    let missing = q
        .find_first_unreachable_face(START, filter(), &mut s)
        .unwrap()
        .unwrap();
    assert_eq!((missing.tile, missing.face), (B, LogicalFaceId(0)));
}

#[test]
fn provisioned_queries_and_exhaustion_do_not_allocate() {
    let (world, changes, _) = pair(true);
    let view = world.view();
    let q = view.query();
    let mut full = scratch();
    let mut empty = QueryScratch::default();
    let mut out = PathOutput2d::with_capacity(64);
    let mut tiny = PathOutput2d::with_capacity(1);
    let mut regions = Vec::with_capacity(2);
    let mut short = Vec::with_capacity(1);
    let mut steps = Vec::with_capacity(64);
    let a = region_at(A);
    let b = region_at(B);
    let counts = allocation_counter::measure(|| {
        for (s, expected) in [(&mut full, Complete), (&mut empty, ScratchTooSmall)] {
            assert_eq!(
                q.find_regional_path(a, b, filter(), WORK, s, &mut regions),
                expected
            );
            let sample = q.sample_reachable(START, filter(), 17, WORK, s);
            let first = q.find_first_unreachable_face(START, filter(), s);
            if expected == Complete {
                assert_eq!(regions, [a, b]);
                assert!(sample.unwrap().is_some());
                assert_eq!(first, Ok(None));
                assert_eq!(
                    q.find_path(START, GOAL, filter(), WORK, s, &mut out),
                    Complete
                );
                assert!(out.corridor.validate(&changes, &view));
            } else {
                assert_eq!(sample, Err(expected));
                assert_eq!(first, Err(expected));
                assert_eq!(
                    q.find_path(START, GOAL, filter(), WORK, s, &mut tiny),
                    expected
                );
            }
            assert_eq!(q.pull_funnel(&out.corridor, WORK, s, &mut steps), expected);
        }
        assert_eq!(
            q.find_regional_path(a, b, filter(), WORK, &mut full, &mut short),
            ScratchTooSmall
        );
        assert_eq!(
            q.find_path(START, GOAL, filter(), WORK, &mut full, &mut tiny),
            ScratchTooSmall
        );
        assert_eq!(
            q.pull_funnel(&out.corridor, WORK, &mut full, &mut Vec::new()),
            ScratchTooSmall
        );
    });
    assert_eq!(counts.count_total, 0);
}

#[test]
fn spatial_success_and_capacity_errors_use_only_caller_storage() {
    let mut w = NavWorld3d::default();
    let mut tx = w.begin_transaction();
    for (coord, h) in [(A, 0.), (B, 0.25)] {
        let v = square(coord.0.into()).map(|p| Q::new(p.x, h, p.y));
        tx.mount_tile(
            coord,
            Arc::new(NavTile3d::new(v, TRIS, [area(0); 2], profile(), SolidBoundary).unwrap()),
        );
    }
    tx.register_seam(seam(0.25));
    let changes = w.commit(tx).unwrap().changes;
    let v = w.view();
    let q = v.query();
    let mut s = scratch();
    let mut out = PathOutput3d::with_capacity(16);
    let mut short = QueryScratch::with_capacity(1, 1);
    let mut small = PathOutput3d::with_capacity(1);
    let a = Q::new(0.25, 0., 0.75);
    let b = Q::new(1.75, 0.25, 0.25);
    let mut regions = Vec::with_capacity(2);
    let counts = allocation_counter::measure(|| {
        assert_eq!(
            q.find_path(a, b, filter(), WORK, &mut s, &mut out),
            Complete
        );
        assert_eq!(
            q.find_regional_path(
                region_at(A),
                region_at(B),
                filter(),
                WORK,
                &mut s,
                &mut regions
            ),
            Complete
        );
        assert!(out.corridor.validate(&changes, &v));
        assert_eq!(
            q.pull_funnel(&out.corridor, WORK, &mut s, &mut out.steps),
            Complete
        );
        assert_eq!(q.find_first_unreachable_face(a, filter(), &mut s), Ok(None));
        assert!(
            q.sample_reachable(a, filter(), 5, WORK, &mut s)
                .unwrap()
                .is_some()
        );
        assert_eq!(
            q.find_path(a, b, filter(), WORK, &mut short, &mut small),
            ScratchTooSmall
        );
        assert_eq!(
            q.find_regional_path(
                region_at(A),
                region_at(B),
                filter(),
                WORK,
                &mut short,
                &mut regions
            ),
            ScratchTooSmall
        );
        assert_eq!(
            q.pull_funnel(&out.corridor, WORK, &mut short, &mut out.steps),
            ScratchTooSmall
        );
        assert_eq!(
            q.find_first_unreachable_face(a, filter(), &mut short),
            Err(ScratchTooSmall)
        );
        assert_eq!(
            q.sample_reachable(a, filter(), 5, WORK, &mut short),
            Err(ScratchTooSmall)
        );
    });
    assert_eq!(counts.count_total, 0);
}
