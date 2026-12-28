//! Climb a ramp, turn on the landing and return over the starting floor.
#![forbid(unsafe_code)]

use hodox::d3::prelude::*;

fn gallery(profile: AgentProfile) -> NavTile3d {
    // Each quad lists its corners in XZ order. The ramp shares indexed
    // edges with both landings. The bridge shares no edge with the lobby.
    let vertices = [
        [0., 0., 0.],
        [4., 0., 0.],
        [10., 3., 0.],
        [12., 3., 0.],
        [0., 0., 2.],
        [4., 0., 2.],
        [10., 3., 2.],
        [12., 3., 2.],
        [0., 3., 2.],
        [4., 3., 2.],
        [0., 3., 4.],
        [4., 3., 4.],
        [10., 3., 4.],
        [12., 3., 4.],
        [0., 3., 0.],
        [4., 3., 0.],
    ]
    .map(DVec3::from_array);
    let quads = [
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6], // lobby, ramp, landing
        [6, 7, 13, 12],
        [9, 6, 12, 11],
        [8, 9, 11, 10], // upper return
        [14, 15, 9, 8], // bridge above the lobby
    ];
    let faces = quads
        .into_iter()
        .flat_map(|[a, b, c, d]| [[a, b, c], [a, c, d]])
        .collect::<Vec<_>>();
    NavTile3d::from_triangles(
        vertices,
        faces,
        profile,
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap()
}

fn main() {
    let _guard = DeterministicFpGuard::enter();
    let profile = AgentProfile::humanoid_default();
    let mut world = NavWorld3d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(TileCoord(0, 0), gallery(profile).into());
    world.commit(tx).unwrap();
    let view = world.view();
    let query = view.query();
    let filter = NavQueryFilter::all(profile);
    let [low, high] = [0.1, 3.1].map(|y| {
        query
            .nearest_surface(DVec3::new(1., y, 1.), DVec3::new(0., 0.25, 0.), filter)
            .unwrap()
    });
    assert_eq!((low.point.y, high.point.y), (0., 3.));
    assert_ne!(low.key, high.key);

    let budget = QueryBudget(4096);
    let mut scratch = QueryScratch::with_capacity(128, 64);
    let mut route = PathOutput3d::with_capacity(64);
    assert_eq!(
        query.find_path(
            low.point,
            high.point,
            filter,
            budget,
            &mut scratch,
            &mut route
        ),
        SearchOutcome::Complete
    );
    // A retained corridor can regenerate the same lifted corners without another A*.
    let mut lifted = Vec::with_capacity(64);
    assert_eq!(
        query.pull_funnel(&route.corridor, budget, &mut scratch, &mut lifted),
        SearchOutcome::Complete
    );
    assert_eq!(lifted, route.steps);
    assert!(
        lifted
            .iter()
            .any(|s| matches!(s, NavPathStep::Surface(p) if p.x >= 10. && p.y == 3.))
    );
    println!(
        "{} faces from lobby to bridge, via {lifted:?}",
        route.corridor.len()
    );
}
