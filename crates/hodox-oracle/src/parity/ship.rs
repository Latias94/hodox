use super::*;
use OffMeshLinkPolicy::{Closed, DrainOnly, Open};
use core::f64::consts::FRAC_PI_4;
use std::sync::Arc;

const PIER: IslandId = IslandId(0);
const SHIP: IslandId = IslandId(1);
const BASE: Q = Q::new(16_777_216., 0., 16_777_216.);
const BOARD: Q = Q::new(0.25, 0., 0.625);
const CABIN: Q = Q::new(1.75, 0., 0.25);

fn tile(offset: Q) -> Arc<NavTile3d> {
    let vertices = [Q::ZERO, Q::X, Q::X + Q::Z, Q::Z].map(|p| p + offset);
    Arc::new(NavTile::new(vertices, TRIANGLES, [area(); 2], profile(), SOLID).unwrap())
}

fn pose(x: f64, yaw: f64) -> IslandPose3d {
    IslandPose3d::new(BASE + Q::X * x, yaw).unwrap()
}

fn tick(trace: &mut Trace<'_>, world: &NavWorld3d, delta: &PortalDelta) {
    trace.hash.field(&world.digest());
    trace.delta(delta);
}

fn pull(trace: &mut Trace<'_>, view: &NavView3d, corridor: &PathCorridor, target: Q) {
    let mut scratch = QueryScratch::with_capacity(128, 32);
    let mut steps = Vec::with_capacity(32);
    let status = trace.hot(|| {
        view.query()
            .pull_funnel(corridor, WORK, &mut scratch, &mut steps)
    });
    assert_eq!(status, SearchOutcome::Complete);
    let Some(NavPathStep::Surface(last)) = steps.last() else {
        panic!("missing destination")
    };
    // The initial world-to-local conversion rounds once at the large offset.
    assert!((*last - target).length() < 1e-8);
    trace.steps(&steps);
}

pub(super) fn run(trace: &mut Trace<'_>) {
    incident_bridge(trace);
    moving_cut(trace);
    let mut world = NavWorld3d::new();
    let id = world.allocate_link_id().unwrap();
    let approach = pose(5., 0.2);
    let mut tx = world.begin_transaction_at(1);
    tx.mount_tile(A, tile(BASE));
    tx.mount_tile(B, tile(BASE + Q::X));
    tx.register_seam(seam());
    tx.mount_island(SHIP, approach);
    tx.mount_tile_on_island(SHIP, A, tile(Q::ZERO));
    tx.mount_tile_on_island(SHIP, B, tile(Q::X));
    tx.register_seam_on_island(SHIP, seam());
    tx.upsert_link(
        id,
        OffMeshLinkDesc {
            start: LinkAnchor::IslandLocal {
                island: PIER,
                point: BASE + CABIN,
            },
            end: LinkAnchor::IslandLocal {
                island: SHIP,
                point: BOARD,
            },
            bidirectional: true,
            area: area(),
            tag: 4,
            traversal: OffMeshKind(7),
            max_snap_distance: 0.05,
            cost_multiplier: 1.,
        },
        Closed,
    );
    let delta = world.commit(tx).unwrap().delta;
    tick(trace, &world, &delta);
    let deck = trace.path(
        &world.view(),
        approach.local_to_world(BOARD),
        approach.local_to_world(CABIN),
    );
    assert!(deck.corridor.surfaces().all(|k| k.island == SHIP));

    let docked = pose(3., FRAC_PI_4);
    let mut tx = world.begin_transaction_at(2);
    tx.set_island_pose(SHIP, docked);
    tx.set_link_policy(id, Open);
    let NavPublication { changes, delta } = world.commit(tx).unwrap();
    assert_eq!(delta.link_policies, [(id, Open)]);
    assert!(matches!(
        delta.portals.as_slice(),
        [PortalChange::Added(_), PortalChange::Added(_)]
    ));
    tick(trace, &world, &delta);
    let view = world.view();
    assert!(trace.hot(|| deck.corridor.validate(&changes, &view)));
    pull(trace, &view, &deck.corridor, docked.local_to_world(CABIN));
    let route = trace.path(&view, BASE + BOARD, docked.local_to_world(CABIN));
    assert!(route.steps.contains(&NavPathStep::OffMeshLink {
        id,
        crossing: route.corridor.link_crossings().next().unwrap(),
        start: BASE + CABIN,
        end: docked.local_to_world(BOARD),
        traversal: OffMeshKind(7),
        tag: 4,
    }));
    let mut boarded = route.corridor.clone();
    assert!(boarded.complete_next_link(id));

    let mut tx = world.begin_transaction_at(3);
    tx.set_link_policy(id, DrainOnly);
    let NavPublication {
        changes: drain,
        delta,
    } = world.commit(tx).unwrap();
    assert_eq!(delta.link_policies, [(id, DrainOnly)]);
    assert!(matches!(
        delta.portals.as_slice(),
        [PortalChange::Removed(_), PortalChange::Removed(_)]
    ));
    tick(trace, &world, &delta);
    let view = world.view();
    trace.hot(|| {
        assert!(!route.corridor.validate(&drain, &view));
        assert!(boarded.validate(&drain, &view));
    });

    assert!(world.shift_origin(BASE));
    trace.hash.field(&world.digest());
    assert_eq!(world.to_local(BASE + CABIN), CABIN);
    pull(trace, &world.view(), &boarded, docked.local_to_world(CABIN));

    let away = pose(8., 0.2);
    let NavPublication {
        changes: motion,
        delta,
    } = world.set_island_pose(SHIP, away).unwrap();
    tick(trace, &world, &delta);
    let view = world.view();
    assert_eq!(motion.moved, [SHIP]);
    assert!(trace.hot(|| boarded.validate(&motion, &view)));
    pull(trace, &view, &boarded, away.local_to_world(CABIN));
}

fn incident_bridge(trace: &mut Trace<'_>) {
    let mut world = NavWorld3d::new();
    let mut tx = world.begin_transaction();
    let anchor = Q::new(0.25, 0., 0.25);
    let other = anchor + Q::X * 2.;
    tx.mount_tile(A, tile(Q::ZERO));
    tx.mount_tile(B, tile(Q::X * 2.));
    let id = tx
        .create_link(
            OffMeshLinkDesc::new(anchor, other).traversal(OffMeshKind(42)),
            Open,
        )
        .unwrap();
    let publication = world.commit(tx).unwrap();
    trace.delta(&publication.delta);
    let view = world.view();
    let graph = view.regional_graph().portals();
    assert_eq!(graph.len(), 8);
    let [left, right] = &view.link(id).unwrap().incident_faces;
    assert_eq!((left.len(), right.len()), (2, 2));
    for &a in left.iter() {
        for &b in right.iter() {
            for (from, to, reverse) in [(a, b, false), (b, a, true)] {
                let crossing = LinkCrossingKey {
                    link: id,
                    from,
                    to,
                    reverse,
                };
                assert!(graph.contains_key(&PortalId::Link(crossing)));
                let center = |key| {
                    let [p, q, r] = view.surface_points(key).unwrap();
                    (p + q + r) / 3.
                };
                let path = trace.path(&view, center(from), center(to));
                assert!(path.corridor.link_crossings().eq([crossing]));
            }
        }
    }
}

fn moving_cut(trace: &mut Trace<'_>) {
    let mut world = NavWorld3d::new();
    let center = Q::new(0.5, 0., 0.5);
    let mut tx = world.begin_transaction_at(1);
    tx.mount_island(SHIP, IslandPose3d::default());
    tx.mount_tile_on_island(SHIP, A, tile(Q::ZERO));
    tx.upsert_obstacle(
        ObstacleId(3),
        DynamicObstacle::obb(center, Q::new(0.125, 0.5, 0.0625), 0.375).on_island(SHIP),
    );
    let change = world.commit(tx).unwrap();
    assert_eq!(change.changes.tile_keys, [(SHIP, A)]);
    tick(trace, &world, &change.delta);
    let pose = pose(6., FRAC_PI_4);
    let moved = world.set_island_pose(SHIP, pose).unwrap();
    tick(trace, &world, &moved.delta);
    let report = world
        .step_tier1_carving_at(2, 1, CarveBudget::default())
        .unwrap();
    assert!(report.deferred.is_empty(), "{report:?}");
    assert_eq!(report.publications.len(), 1);
    tick(trace, &world, &report.publications[0].delta);
    let view = world.view();
    let query = view.query();
    assert!(
        trace
            .hot(|| query.nearest_surface(pose.local_to_world(center), Q::ZERO, filter()))
            .is_none()
    );
    let hit = trace
        .hot(|| {
            query.nearest_surface(
                pose.local_to_world(Q::new(0.0625, 0., 0.125)),
                Q::ZERO,
                filter(),
            )
        })
        .unwrap();
    assert_eq!(hit.key.island, SHIP);
    trace.surface(hit.key);
    trace.point(hit.point);
}
