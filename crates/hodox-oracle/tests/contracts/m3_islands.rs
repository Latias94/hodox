use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};
use hodox::{
    LinkAnchor::*, SearchOutcome::*, filter::OffMeshLinkPolicy::*, filter::*, identity::*, seam::*,
    *,
};
use std::sync::Arc;
use verim::{DVec2 as P, DVec3 as Q};

const PIER: IslandId = IslandId(0);
const SHIP: IslandId = IslandId(1);
const A: TileCoord = TileCoord(0, 0);
const B: TileCoord = TileCoord(1, 0);
const BASE: Q = Q::new(16_777_216., 0., 16_777_216.);
const BOARD: Q = Q::new(0.25, 0., 0.625);
const CABIN: Q = Q::new(1.75, 0., 0.25);
const WORK: QueryBudget = QueryBudget(500);
const TRIS: [[u32; 3]; 2] = [[0, 1, 2], [0, 2, 3]];
fn area() -> NavAreaId {
    NavAreaId::new(0).unwrap()
}
fn profile() -> AgentProfile {
    AgentProfile::new(0.1, 1.8, 0.5, 1.).unwrap()
}
fn filter() -> NavQueryFilter {
    NavQueryFilter::new(profile(), NavAreaMask::ALL)
}
fn tile(offset: Q) -> Arc<NavTile3d> {
    let vertices = [Q::ZERO, Q::X, Q::X + Q::Z, Q::Z].map(|p| p + offset);
    Arc::new(
        NavTile3d::new(
            vertices,
            TRIS,
            [area(); 2],
            profile(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap(),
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
            border: 3,
            sheet: SurfaceSheetId(0),
            interval: [0., 1.],
            provenance: SeamProvenance::SharedSourceEdge(3),
            outgoing: flat.clone(),
            incoming: flat,
        },
    }
}
fn pose(x: f64, yaw: f64) -> IslandPose3d {
    IslandPose3d::new(BASE + Q::X * x, yaw).unwrap()
}
fn mount(tx: &mut NavTransaction<Q>, p: IslandPose3d) {
    tx.mount_island(SHIP, p);
    tx.mount_tile_on_island(SHIP, A, tile(Q::ZERO));
    tx.mount_tile_on_island(SHIP, B, tile(Q::X));
    tx.register_seam_on_island(SHIP, seam());
}
fn gangway() -> OffMeshLinkDesc<LinkAnchor3d> {
    OffMeshLinkDesc {
        start: IslandLocal {
            island: PIER,
            point: BASE + CABIN,
        },
        end: IslandLocal {
            island: SHIP,
            point: BOARD,
        },
        bidirectional: true,
        area: area(),
        tag: 4,
        traversal: NavTraversalKind::OffMesh(7),
        max_snap_distance: 0.05,
        cost_multiplier: 1.,
    }
}
fn dock(policy: OffMeshLinkPolicy) -> (NavWorld3d, OffMeshLinkId) {
    let mut w = NavWorld3d::default();
    let id = w.allocate_link_id().unwrap();
    let mut tx = w.begin_transaction();
    tx.upsert_anchored_link(id, gangway(), policy);
    tx.mount_tile(A, tile(BASE));
    tx.mount_tile(B, tile(BASE + Q::X));
    tx.register_seam(seam());
    mount(&mut tx, pose(3., FRAC_PI_4));
    w.commit(tx).unwrap();
    (w, id)
}
fn plan(v: &NavView3d, a: Q, b: Q) -> PathOutput3d {
    let mut out = PathOutput3d::with_capacity(32);
    assert_eq!(
        v.query().find_path(
            a,
            b,
            filter(),
            WORK,
            &mut QueryScratch::with_capacity(128, 32),
            &mut out
        ),
        Complete
    );
    out
}
fn ship(v: &NavView3d) -> IslandPose3d {
    v.island(SHIP).unwrap().pose
}
fn close(a: Q, b: Q) {
    assert!((a - b).length() < 1e-8, "{a:?} != {b:?}");
}

#[test]
fn scenario_three_docking_boarding_and_rebase() {
    let (mut w, id) = dock(Closed);
    let old = w.view();
    let p = ship(&old);
    assert_eq!(old.seams().len(), 2);
    assert_eq!(old.regional_graph().regions().count(), 4);
    let route = plan(&old, p.local_to_world(BOARD), p.local_to_world(CABIN));
    assert!(route.corridor.surfaces().all(|s| s.island == SHIP));
    let p = pose(4., FRAC_PI_2);
    let (motion, delta) = w.set_island_pose(SHIP, p).unwrap();
    let view = w.view();
    assert_eq!(motion.moved, [SHIP]);
    assert_eq!(motion.pose, PoseRevision(1));
    assert_eq!(motion.topology, old.topology_revision());
    assert!(motion.tile_keys.is_empty() && delta.1.is_empty());
    assert!(core::ptr::eq(view.regional_graph(), old.regional_graph()));
    assert_eq!(
        old.tiles().leaf_count(),
        old.tiles().shared_leaf_count(view.tiles())
    );
    assert_eq!(
        old.seams().leaf_count(),
        old.seams().shared_leaf_count(view.seams())
    );
    assert!(route.corridor.validate(&motion, &view));
    assert_eq!(p.local_dir_to_world(Q::X), -Q::Z);
    assert_eq!(p.world_dir_to_local(Q::X), Q::Z);
    let destination = BASE + Q::new(4.25, 0., -1.75);
    let mut scratch = QueryScratch::with_capacity(128, 32);
    let mut waypoints = Vec::with_capacity(32);
    assert_eq!(
        view.query()
            .pull_funnel(&route.corridor, WORK, &mut scratch, &mut waypoints),
        Complete
    );
    // The original rotated world input was rounded once at the large offset.
    let retained = ship(&old).world_to_local(ship(&old).local_to_world(CABIN));
    assert_eq!(
        waypoints.last(),
        Some(&NavPathStep::Surface(p.local_to_world(retained)))
    );
    close(p.local_to_world(retained), destination);
    let mut tx = w.begin_transaction();
    tx.set_link_policy(id, Open);
    let (_, delta) = w.commit(tx).unwrap();
    assert_eq!(delta.1.len(), 2);
    let v = w.view();
    let cross = plan(&v, BASE + BOARD, destination);
    let l = v.link(id).unwrap();
    assert!(cross.steps.contains(&NavPathStep::OffMeshLink {
        id,
        start: BASE + CABIN,
        end: p.local_to_world(BOARD),
        traversal: l.desc.traversal,
        tag: 4
    }));
    assert_eq!(
        v.find_link_by_endpoints(l.faces[1], l.faces[0], true, 4, area()),
        Some(id)
    );
    assert_eq!(plan(&v, l.points[0], l.points[1]).cost, l.distance());
    let (small, _) = w.set_island_pose(SHIP, pose(4.01, FRAC_PI_2)).unwrap();
    assert!(cross.corridor.validate(&small, &w.view()));
    assert!(core::ptr::eq(v.regional_graph(), w.view().regional_graph()));
    let (away, _) = w.set_island_pose(SHIP, pose(6., FRAC_PI_2)).unwrap();
    assert!(!cross.corridor.validate(&away, &w.view()));
    assert!(w.view().link(id).unwrap().distance() > l.distance());
    let mut boarded = cross.corridor;
    assert!(boarded.complete_next_link(id));
    assert!(boarded.validate(&away, &w.view()));
    let pending = plan(
        &w.view(),
        BASE + BOARD,
        ship(&w.view()).local_to_world(CABIN),
    );
    let mut tx = w.begin_transaction();
    tx.set_link_policy(id, DrainOnly);
    let (drain, _) = w.commit(tx).unwrap();
    assert!(!pending.corridor.validate(&drain, &w.view()));
    assert!(boarded.validate(&drain, &w.view()));
    assert!(w.shift_origin(BASE));
    let v = w.view();
    assert_eq!(v.pose_revision(), PoseRevision(4));
    assert_eq!(v.topology_revision(), old.topology_revision());
    assert_eq!(w.to_local(BASE + Q::X * 0.25).x, 0.25);
    assert_eq!(w.to_local(BASE + Q::X * 0.75).x, 0.75);
    let end = ship(&v).local_to_world(CABIN);
    assert_eq!(
        v.query().find_path(
            BASE + BOARD,
            end,
            filter(),
            QueryBudget(0),
            &mut scratch,
            &mut PathOutput3d::default()
        ),
        Unreachable
    );
    assert_eq!(
        v.query()
            .pull_funnel(&boarded, WORK, &mut scratch, &mut waypoints),
        Complete
    );
    assert_eq!(waypoints.last(), Some(&NavPathStep::Surface(end)));
}

#[test]
fn island_reuse_never_rebinds_old_keys_corridors_handles_or_anchored_links() {
    let (mut w, id) = dock(Open);
    let old = w.view();
    let p = ship(&old);
    let a = p.local_to_world(BOARD);
    let projection = old.query().nearest_surface(a, Q::ZERO, filter()).unwrap();
    let out = plan(&old, a, p.local_to_world(CABIN));
    let mut tx = w.begin_transaction();
    tx.unmount_island(SHIP);
    w.commit(tx).unwrap();
    let empty = w.view();
    assert!(empty.island(SHIP).is_none() && empty.policy(id).is_none());
    assert_eq!(empty.tiles().len(), 2);
    assert_eq!(empty.seams().len(), 1);
    let mut tx = w.begin_transaction();
    mount(&mut tx, p);
    let (changes, _) = w.commit(tx).unwrap();
    let v = w.view();
    let now = v.query().nearest_surface(a, Q::ZERO, filter()).unwrap();
    assert_eq!(now.key.incarnation.0, projection.key.incarnation.0 + 1);
    assert!(!out.corridor.validate(&changes, &v));
    assert_eq!(v.resolve(&projection.poly), None);
    assert!(old.resolve(&projection.poly).is_some());
}

#[test]
fn final_state_anchor_swap_can_be_cancelled_or_published_atomically() {
    let (mut w, first) = dock(Open);
    let second = w.allocate_link_id().unwrap();
    let mut reverse = gangway();
    core::mem::swap(&mut reverse.start, &mut reverse.end);
    let mut tx = w.begin_transaction();
    tx.upsert_anchored_link(second, reverse, Open);
    w.commit(tx).unwrap();
    let root = w.capture();
    let swap = |w: &NavWorld3d| {
        let mut tx = w.begin_transaction();
        tx.set_link_anchors(first, reverse.start, reverse.end);
        tx.set_link_anchors(second, reverse.end, reverse.start);
        tx.set_island_pose(SHIP, pose(7., FRAC_PI_2));
        tx
    };
    w.publish_provisional(swap(&w)).unwrap();
    assert_eq!(
        w.provisional_view().unwrap().link(first).unwrap().faces[0].island,
        SHIP
    );
    w.cancel_provisional().unwrap();
    assert!(Arc::ptr_eq(&root, &w.capture()));
    let mut bad = swap(&w);
    bad.set_link_anchors(second, World(Q::ZERO), reverse.start);
    assert_eq!(w.commit(bad), Err(TransactionError::InvalidLink));
    assert!(Arc::ptr_eq(&root, &w.capture()));
    let before = w.view();
    let (changes, delta) = w.commit(swap(&w)).unwrap();
    assert_eq!(changes.links, [first, second]);
    assert_eq!(delta.1.len(), 4);
    let v = w.view();
    for (a, b) in [(first, second), (second, first)] {
        assert_eq!(v.link(a).unwrap().faces, before.link(b).unwrap().faces);
    }
    assert_eq!(
        v.link(first).unwrap().points[0],
        ship(&v).local_to_world(BOARD)
    );
}

#[test]
fn rollback_replays_every_pose_admission_and_world_waypoint_bit() {
    let (mut w, id) = dock(Closed);
    let (snapshot, digest) = w.capture_with_digest();
    let replay = |w: &mut NavWorld3d| {
        let mut trace = Vec::new();
        for p in [pose(4., FRAC_PI_2), pose(8., -FRAC_PI_4), pose(9., 0.2)] {
            let mut tx = w.begin_transaction();
            tx.set_link_policy(id, Open);
            tx.set_island_pose(SHIP, p);
            let changes = w.commit(tx).unwrap();
            let out = plan(&w.view(), BASE + BOARD, p.local_to_world(CABIN));
            let bits = out
                .steps
                .iter()
                .flat_map(|step| match *step {
                    NavPathStep::Surface(point) => [point, point],
                    NavPathStep::OffMeshLink { start, end, .. } => [start, end],
                })
                .map(|p| p.to_array().map(f64::to_bits))
                .collect::<Vec<_>>();
            trace.push((w.capture_with_digest().1, changes, bits, out.cost.to_bits()));
        }
        trace
    };
    let first = replay(&mut w);
    w.restore(&snapshot);
    assert_eq!(w.capture_with_digest().1, digest);
    assert_eq!(replay(&mut w), first);
}

#[test]
fn multi_island_queries_are_allocation_free_in_both_frames() {
    let (mut w, _) = dock(Open);
    let (changes, _) = w.set_island_pose(SHIP, pose(4., FRAC_PI_4)).unwrap();
    let view = w.view();
    let p = ship(&view);
    let q = view.query();
    let mut scratch = QueryScratch::with_capacity(128, 32);
    let mut out = PathOutput3d::with_capacity(32);
    let mut steps = Vec::with_capacity(32);
    let mut local = [NavWallSegment3d::default(); 12];
    let mut world = local;
    let a = p.local_to_world(BOARD);
    let end = p.local_to_world(CABIN);
    let counts = allocation_counter::measure(|| {
        let hit = q.nearest_surface(a, Q::splat(0.1), filter()).unwrap();
        assert_eq!(hit.key.island, SHIP);
        close(hit.point, a);
        assert_eq!(
            q.find_path(BASE + BOARD, end, filter(), WORK, &mut scratch, &mut out),
            Complete
        );
        assert!(out.corridor.validate(&changes, &view));
        assert_eq!(
            q.pull_funnel(&out.corridor, WORK, &mut scratch, &mut steps),
            Complete
        );
        assert_eq!(steps, out.steps);
        assert_eq!(
            q.nav_raycast(a, end, filter()).outcome,
            NavRaycastOutcome::Clear
        );
        let target = Q::new(3., 0., 0.625);
        let r = q.nav_raycast(a, p.local_to_world(target), filter());
        let l = q.nav_raycast_on_island(SHIP, BOARD, target, filter());
        assert_eq!(r.outcome, NavRaycastOutcome::Hit);
        assert_eq!(r.last, l.last);
        close(r.position, p.local_to_world(l.position));
        close(r.normal, p.local_dir_to_world(l.normal));
        assert_eq!(
            q.collect_wall_segments_on_island(SHIP, -Q::ONE, Q::splat(3.), filter(), &mut local),
            Ok(6)
        );
        assert_eq!(
            q.collect_wall_segments(
                p.translation - Q::splat(1.9),
                p.translation + Q::splat(3.),
                filter(),
                &mut world
            ),
            Ok(6)
        );
        for (l, r) in local[..6].iter().zip(&world) {
            assert_eq!(l.wall_id, r.wall_id);
            close(r.ends[0], p.local_to_world(l.ends[0]));
            close(r.normal, p.local_dir_to_world(l.normal));
        }
    });
    assert_eq!(counts.count_total, 0);
}

#[test]
fn planar_world_anchor_detaches_and_rebinds_without_topology_churn() {
    let mut w = NavWorld2d::default();
    let id = w.allocate_link_id().unwrap();
    let pose = IslandPose2d::new(P::new(4., -0.), FRAC_PI_2).unwrap();
    assert_eq!(pose.translation.y.to_bits(), 0);
    assert_eq!(pose.local_dir_to_world(P::X), P::Y);
    assert_eq!(pose.world_to_local(P::new(3.75, 0.75)), P::new(0.75, 0.25));
    let mut tx = w.begin_transaction();
    let t = Arc::new(
        NavTile2d::new(
            [P::ZERO, P::X, P::ONE, P::Y],
            TRIS,
            [area(); 2],
            profile(),
            WallClearanceConvention::SolidBoundary,
        )
        .unwrap(),
    );
    tx.mount_tile(A, t.clone());
    tx.mount_tile_on_island(SHIP, A, t);
    tx.mount_island(SHIP, pose);
    tx.upsert_link(
        id,
        OffMeshLinkDesc2d {
            start: P::splat(0.5),
            end: P::new(3.75, 0.75),
            bidirectional: false,
            area: area(),
            tag: 2,
            traversal: NavTraversalKind::OffMesh(2),
            max_snap_distance: 0.01,
            cost_multiplier: 1.,
        },
        Open,
    );
    w.commit(tx).unwrap();
    let initial = w.view();
    let (m, d) = w
        .set_island_pose(SHIP, IslandPose2d::new(P::new(20., 0.), TAU).unwrap())
        .unwrap();
    assert_eq!(m.topology, initial.topology_revision());
    assert!(
        w.view()
            .regional_graph()
            .shares_surface_hierarchy(initial.regional_graph())
    );
    assert!(matches!(d.1.as_slice(), [PortalChange::Removed(_)]));
    assert!(w.view().link(id).is_none());
    let (_, d) = w.set_island_pose(SHIP, pose).unwrap();
    assert!(matches!(d.1.as_slice(), [PortalChange::Added(_)]));
    assert_eq!(w.view().link(id), initial.link(id));
    let saved = w.capture();
    assert_eq!(
        w.set_island_pose(
            SHIP,
            IslandPose2d {
                translation: P::ZERO,
                yaw_rad: f64::NAN
            }
        ),
        Err(TransactionError::InvalidPose)
    );
    w.set_island_pose(SHIP, pose).unwrap();
    assert!(Arc::ptr_eq(&saved, &w.capture()));
}

#[test]
fn two_ships_swap_world_berths_in_one_tick() {
    let (mut w, id) = dock(Open);
    let other = IslandId(2);
    let left = pose(4., FRAC_PI_2);
    let right = pose(7., -FRAC_PI_2);
    let a = left.local_to_world(BOARD);
    let b = right.local_to_world(BOARD);
    let mut tx = w.begin_transaction();
    tx.set_link_anchors(id, World(a), World(b));
    tx.mount_tile_on_island(other, A, tile(Q::ZERO));
    tx.set_island_pose(SHIP, left);
    tx.mount_island(other, right);
    w.commit(tx).unwrap();
    let old = w.view();
    let route = plan(&old, a, b);
    assert_eq!(old.link(id).unwrap().faces.map(|k| k.island), [SHIP, other]);
    let mut tx = w.begin_transaction();
    tx.set_island_pose(other, left);
    tx.set_island_pose(SHIP, right);
    let (changes, delta) = w.commit(tx).unwrap();
    assert_eq!(changes.moved, [SHIP, other]);
    assert_eq!(changes.pose.0, old.pose_revision().0 + 1);
    assert_eq!(changes.topology, old.topology_revision());
    assert_eq!(delta.1.len(), 2);
    let view = w.view();
    assert!(
        view.regional_graph()
            .shares_surface_hierarchy(old.regional_graph())
    );
    assert_eq!(
        view.link(id).unwrap().faces.map(|k| k.island),
        [other, SHIP]
    );
    assert_eq!(view.link(id).unwrap().points, [a, b]);
    assert!(!route.corridor.validate(&changes, &view));
    assert_eq!(plan(&view, a, b).cost, route.cost);
}

#[test]
fn provisional_motion_and_independent_rebase_advance_distinct_pose_ticks() {
    let (mut w, _) = dock(Open);
    let mut tx = w.begin_transaction();
    tx.set_island_pose(SHIP, pose(10., 0.));
    w.publish_provisional(tx).unwrap();
    assert!(w.shift_origin(BASE));
    let saved = w.capture();
    w.cancel_provisional().unwrap();
    assert_eq!(w.view().pose_revision(), PoseRevision(1));
    assert_eq!(ship(&w.view()), pose(3., FRAC_PI_4));
    w.restore(&saved);
    let (changes, _) = w.finalize_provisional().unwrap();
    assert_eq!(changes.pose, PoseRevision(2));
    assert_eq!(w.view().pose_revision(), changes.pose);
    assert_eq!(ship(&w.view()), pose(10., 0.));
    assert_eq!(*w.view().origin(), BASE);
}

#[test]
fn ship_local_link_and_corridor_follow_the_same_rigid_motion() {
    let (mut w, id) = dock(Open);
    let mut tx = w.begin_transaction();
    tx.remove_seam_on_island(SHIP, 3);
    tx.set_link_anchors(
        id,
        IslandLocal {
            island: SHIP,
            point: BOARD,
        },
        IslandLocal {
            island: SHIP,
            point: CABIN,
        },
    );
    w.commit(tx).unwrap();
    let before = w.view();
    let [a, b] = before.link(id).unwrap().points;
    let route = plan(&before, a, b);
    assert_eq!(route.corridor.links().count(), 1);
    let p = pose(100., -FRAC_PI_2);
    let (changes, delta) = w.set_island_pose(SHIP, p).unwrap();
    let v = w.view();
    assert!(delta.1.is_empty());
    assert!(route.corridor.validate(&changes, &v));
    let [a, b] = v.link(id).unwrap().points;
    assert_eq!([a, b], [BOARD, CABIN].map(|x| p.local_to_world(x)));
    let mut steps = Vec::with_capacity(16);
    let mut scratch = QueryScratch::with_capacity(64, 16);
    assert_eq!(
        v.query()
            .pull_funnel(&route.corridor, WORK, &mut scratch, &mut steps),
        Complete
    );
    assert!(
        steps
            .iter()
            .any(|s| matches!(s,NavPathStep::OffMeshLink{start,end,..} if (*start,*end)==(a,b)))
    );
}
