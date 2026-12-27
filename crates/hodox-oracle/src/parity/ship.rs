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
    tx.upsert_anchored_link(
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
            traversal: NavTraversalKind::OffMesh(7),
            max_snap_distance: 0.05,
            cost_multiplier: 1.,
        },
        Closed,
    );
    let (_, delta) = world.commit(tx).unwrap();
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
    let (changes, delta) = world.commit(tx).unwrap();
    assert_eq!(delta.0, [(id, Open)]);
    assert!(matches!(
        delta.1.as_slice(),
        [PortalChange::Added(_), PortalChange::Added(_)]
    ));
    tick(trace, &world, &delta);
    let view = world.view();
    assert!(trace.hot(|| deck.corridor.validate(&changes, &view)));
    pull(trace, &view, &deck.corridor, docked.local_to_world(CABIN));
    let route = trace.path(&view, BASE + BOARD, docked.local_to_world(CABIN));
    assert!(route.steps.contains(&NavPathStep::OffMeshLink {
        id,
        start: BASE + CABIN,
        end: docked.local_to_world(BOARD),
        traversal: NavTraversalKind::OffMesh(7),
        tag: 4,
    }));
    let mut boarded = route.corridor.clone();
    assert!(boarded.complete_next_link(id));

    let mut tx = world.begin_transaction_at(3);
    tx.set_link_policy(id, DrainOnly);
    let (drain, delta) = world.commit(tx).unwrap();
    assert_eq!(delta.0, [(id, DrainOnly)]);
    assert!(matches!(
        delta.1.as_slice(),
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
    let (motion, delta) = world.set_island_pose(SHIP, away).unwrap();
    tick(trace, &world, &delta);
    let view = world.view();
    assert_eq!(motion.moved, [SHIP]);
    assert!(trace.hot(|| boarded.validate(&motion, &view)));
    pull(trace, &view, &boarded, away.local_to_world(CABIN));
}
