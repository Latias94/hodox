//! Keep readers on the old region until physics and navigation are both ready.
#![forbid(unsafe_code)]

use hodox::{ProvisionalToken, TransactionError, d2::prelude::*};

const ROOM: TileCoord = TileCoord(0, 0);

fn room(width: f64) -> NavTile2d {
    NavTile2d::from_triangles(
        [
            DVec2::ZERO,
            DVec2::new(width, 0.),
            DVec2::new(width, 4.),
            DVec2::new(0., 4.),
        ],
        [[0, 1, 2], [0, 2, 3]],
        AgentProfile::humanoid_default(),
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap()
}

fn main() {
    let _guard = DeterministicFpGuard::enter();
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(ROOM, room(4.).into());
    world.commit(tx).unwrap();

    let mut swap = world.begin_transaction_at(1);
    swap.mount_tile(ROOM, room(8.).into());
    let ready: ProvisionalToken = world.publish_provisional(swap).unwrap();
    // A safety event arrives while the host is staging the new collider.
    // Serialize it through the same writer. Both roots must see the hazard.
    let mut safety = world.begin_transaction_at(2);
    safety.upsert_obstacle(
        ObstacleId(1),
        DynamicObstacle2d::new(DVec2::splat(1.), DVec2::splat(2.)),
    );
    world.commit(safety).unwrap();
    let check = |view: hodox::NavView2d, width| {
        assert_eq!(view.tile(ROOM).unwrap().bounds().1.x, width);
        assert!(!view.masked_faces(ROOM).is_empty());
    };
    check(world.view(), 4.);
    check(world.provisional_view().unwrap(), 8.);
    let waiting = world.capture();
    world.finalize_provisional(&ready).unwrap();
    check(world.view(), 8.);

    // A late completion from this discarded timeline must fail, even with
    // identical geometry. On the restored branch physics cancels the swap.
    world.restore(&waiting);
    assert_eq!(
        world.finalize_provisional(&ready),
        Err(TransactionError::StaleToken)
    );
    let current = world.provisional_token().unwrap();
    world.cancel_provisional(&current).unwrap();
    check(world.view(), 4.);
    assert!(world.provisional_view().is_none());
    println!("Stale activation rejected. Prior room retained its safety mask.");
}
