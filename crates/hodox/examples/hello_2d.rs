//! Walk across the diagonal of an XY room and retire the first face.
#![forbid(unsafe_code)]

use hodox::d2::prelude::*;

fn main() {
    let _guard = DeterministicFpGuard::enter();
    let profile = AgentProfile::humanoid_default();
    let tile = NavTile2d::from_triangles(
        [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y].map(|v| v * 4.),
        [[0, 1, 2], [0, 2, 3]],
        profile,
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap();
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(TileCoord(0, 0), tile.into());
    world.commit(tx).unwrap();

    let view = world.view();
    let query = view.query();
    let filter = NavQueryFilter::all(profile);
    let budget = QueryBudget(512);
    let mut scratch = QueryScratch::with_capacity(32, 8);
    let mut route = PathOutput2d::with_capacity(8);
    let start = DVec2::new(1., 3.);
    let goal = DVec2::new(3., 1.);
    assert_eq!(
        query.find_path(start, goal, filter, budget, &mut scratch, &mut route),
        SearchOutcome::Complete
    );
    assert_eq!(route.corridor.len(), 2);
    println!("Initial corners {:?}", route.steps);

    // Advance using the actual motion result. The remaining funnel starts
    // at the stored entry to that face, which here is the diagonal midpoint.
    let walk = query.nav_raycast(start, DVec2::new(2.25, 1.75), filter);
    assert_eq!(walk.outcome, NavRaycastOutcome::Clear);
    assert!(route.corridor.advance(walk.last.unwrap()));
    assert_eq!(route.corridor.len(), 1);
    assert_eq!(
        query.pull_funnel(&route.corridor, budget, &mut scratch, &mut route.steps),
        SearchOutcome::Complete
    );
    assert_eq!(route.steps.last(), Some(&NavPathStep::Surface(goal)));
    println!("At {:?}, remaining run {:?}", walk.position, route.steps);
}
