//! Board a rotating deck, drain the gangplank and retain a deck-local route.
#![forbid(unsafe_code)]

use OffMeshLinkPolicy::{Closed, DrainOnly, Open};
use core::f64::consts::FRAC_PI_2;
use hodox::{OffMeshLinkDesc, d3::prelude::*};

const SHIP: IslandId = IslandId(1);
const PORT: DVec3 = DVec3::new(16_777_216., 0., 16_777_216.);
const TILE: TileCoord = TileCoord(0, 0);
const PROFILE: AgentProfile = AgentProfile::humanoid_default();

fn deck(origin: DVec3) -> NavTile3d {
    NavTile3d::from_triangles(
        [DVec3::ZERO, DVec3::X, DVec3::X + DVec3::Z, DVec3::Z].map(|v| origin + v * 4.),
        [[0, 1, 2], [0, 2, 3]],
        PROFILE,
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap()
}

fn main() {
    let _guard = DeterministicFpGuard::enter();
    let mut world = NavWorld3d::new();
    let gangplank = world.allocate_link_id().unwrap();
    let pier = PORT + DVec3::new(3.5, 0., 1.);
    let landing = DVec3::new(0.5, 0., 1.);
    let cabin = DVec3::new(3., 0., 1.);
    let berth = IslandPose3d::new(PORT + DVec3::X * 5., 0.).unwrap();
    let mut tx = world.begin_transaction_at(0);
    tx.mount_tile(TILE, deck(PORT).into());
    tx.mount_island(SHIP, berth);
    tx.mount_tile_on_island(SHIP, TILE, deck(DVec3::ZERO));
    let anchor = LinkAnchor3d::IslandLocal {
        island: SHIP,
        point: landing,
    };
    let link = OffMeshLinkDesc::new(LinkAnchor3d::World(pier), anchor).tag(42);
    tx.upsert_anchored_link(gangplank, link, Open);
    world.commit(tx).unwrap();

    let budget = QueryBudget(1024);
    let mut scratch = QueryScratch::with_capacity(64, 16);
    let mut route = PathOutput3d::with_capacity(16);
    assert_eq!(
        world.view().query().find_path(
            pier,
            berth.local_to_world(cabin),
            NavQueryFilter::all(PROFILE),
            budget,
            &mut scratch,
            &mut route
        ),
        SearchOutcome::Complete
    );
    assert_eq!(route.corridor.next_link(), Some((gangplank, Open)));
    // The host admits this passenger before stopping new boarders.
    assert!(world.view().policy(gangplank).unwrap().permits(false));
    let mut tx = world.begin_transaction_at(1);
    tx.set_link_policy(gangplank, DrainOnly);
    let (draining, _) = world.commit(tx).unwrap();
    let policy = world.view().policy(gangplank).unwrap();
    assert!(!policy.permits(false) && policy.permits(true));
    assert!(!route.corridor.validate(&draining, &world.view()));
    // Finish the host-owned crossing. Only the landed suffix remains.
    assert!(route.corridor.complete_next_link(gangplank));
    assert!(route.corridor.validate(&draining, &world.view()));
    let mut tx = world.begin_transaction_at(2);
    tx.set_link_policy(gangplank, Closed);
    let (closed, _) = world.commit(tx).unwrap();
    assert!(route.corridor.validate(&closed, &world.view()));

    let sailing = IslandPose3d::new(berth.translation, FRAC_PI_2).unwrap();
    let (motion, _) = world.set_island_pose(SHIP, sailing).unwrap();
    assert_eq!(motion.topology, closed.topology);
    assert_ne!(motion.pose, closed.pose);
    assert!(world.shift_origin(PORT));
    let view = world.view();
    assert!(route.corridor.validate(&motion, &view));
    assert_eq!(
        view.query()
            .pull_funnel(&route.corridor, budget, &mut scratch, &mut route.steps),
        SearchOutcome::Complete
    );
    let destination = sailing.local_to_world(cabin);
    assert_eq!(route.steps.last(), Some(&NavPathStep::Surface(destination)));
    assert_eq!(world.to_local(destination), DVec3::new(6., 0., -3.));
    println!(
        "Gangplank closed, cabin relative to port {:?}",
        world.to_local(destination)
    );
}
