use super::*;
use hodox_oracle::dijkstra_ref::{
    ReferenceEdge,
    ReferenceState::{self, *},
    solve_dijkstra, solve_dijkstra_to_any,
};
use std::collections::BTreeMap;
type Graph = BTreeMap<ReferenceState, Vec<ReferenceEdge>>;
fn add(g: &mut Graph, from: ReferenceState, to: ReferenceState, cost: f64) {
    g.entry(from).or_default().push(ReferenceEdge { to, cost });
}
fn reference(g: &Graph) -> f64 {
    solve_dijkstra(g, Start).unwrap().cost
}
fn exit(link: u64, from: u64, to: u64) -> ReferenceState {
    Link {
        link,
        reverse: false,
        from,
        to,
    }
}
fn close(a: f64, b: f64) {
    assert!((a - b).abs() <= 8. * f64::EPSILON * b.max(1.), "{a} vs {b}");
}
fn triangle(x: f64, width: f64) -> Arc<NavTile2d> {
    Arc::new(
        NavTile2d::new(
            [
                P::new(x - 0.5, -1.),
                P::new(x + width + 0.5, -1.),
                P::new(x + width * 0.5, 100.),
            ],
            [[0, 1, 2]],
            [area(0)],
            profile(),
            SolidBoundary,
        )
        .unwrap(),
    )
}
fn linked(tiles: Vec<Arc<NavTile2d>>, edges: &[(P, P, f64)], goal: P) -> PathOutput2d {
    let mut w = NavWorld2d::default();
    let ids: Vec<_> = edges
        .iter()
        .map(|_| w.allocate_link_id().unwrap())
        .collect();
    let mut tx = w.begin_transaction();
    for (i, t) in tiles.into_iter().enumerate() {
        tx.mount_tile(TileCoord(i as i32, 0), t);
    }
    for (id, &(a, b, c)) in ids.into_iter().zip(edges) {
        tx.upsert_link(id, link(a, b, c), OffMeshLinkPolicy::Open);
    }
    w.commit(tx).unwrap();
    let mut out = PathOutput2d::with_capacity(32);
    assert_eq!(
        w.view()
            .query()
            .find_path(P::ZERO, goal, filter(), WORK, &mut scratch(), &mut out),
        Complete
    );
    out
}
#[test]
fn dual_arrival_charges_the_real_final_segment() {
    let a = P::ZERO;
    let b = P::new(10., 0.);
    let c = P::new(26.5, 0.);
    let out = linked(
        vec![triangle(0., 0.), triangle(10., 16.5)],
        &[(a, b, 0.05), (a, c, 0.1)],
        c,
    );
    let mut g = Graph::new();
    add(&mut g, Start, exit(0, 0, 1), 10. * 0.05);
    add(&mut g, exit(0, 0, 1), Goal, 16.5);
    add(&mut g, Start, exit(1, 0, 1), 26.5 * 0.1);
    add(&mut g, exit(1, 0, 1), Goal, 0.);
    close(out.cost, reference(&g));
    close(out.cost, 2.65);
    assert!(matches!(
        out.steps[1],
        OffMeshLink {
            id: OffMeshLinkId(1),
            tag: 17,
            traversal: OffMeshKind(8),
            ..
        }
    ));
}
#[test]
fn discounted_detour_beats_direct_goal_and_uses_both_links() {
    let a = P::ZERO;
    let b = P::new(0., 25.);
    let c = P::new(10., 0.);
    let detour = Arc::new(
        NavTile2d::new(
            [b - P::ONE, b + P::X, b + P::Y],
            [[0, 1, 2]],
            [area(0)],
            profile(),
            SolidBoundary,
        )
        .unwrap(),
    );
    let origin = Arc::new(
        NavTile2d::new(
            [-P::ONE, P::X, P::Y],
            [[0, 1, 2]],
            [area(0)],
            profile(),
            SolidBoundary,
        )
        .unwrap(),
    );
    let out = linked(
        vec![origin, triangle(10., 0.), detour],
        &[(a, c, 0.4), (a, b, 0.02), (b, c, 0.02)],
        c,
    );
    let mut g = Graph::new();
    add(&mut g, Start, exit(0, 0, 1), 4.);
    add(&mut g, exit(0, 0, 1), Goal, 0.);
    add(&mut g, Start, exit(1, 0, 2), 25. * 0.02);
    add(
        &mut g,
        exit(1, 0, 2),
        exit(2, 2, 1),
        hodox::math::sqrt_f64(725.) * 0.02,
    );
    add(&mut g, exit(2, 2, 1), Goal, 0.);
    close(out.cost, reference(&g));
    assert_eq!(
        out.corridor.links().map(|v| v.0.0).collect::<Vec<_>>(),
        [1, 2]
    );
}

// Independent four-face fixture. Entries carry explicit arrival coordinates,
// including the vertical step. No runtime neighbor or cost API is consulted.
fn fixture(height: f64, walk_rate: f64, link_rate: f64, reverse: bool) -> Graph {
    let p = |x, y, z| Q::new(x, y, z);
    let left = p(0.5, 0., 0.5);
    let right = p(1.5, height, 0.5);
    let a = p(1., 0., 0.5);
    let b = p(1., height, 0.5);
    let from = p(0.25, 0., 0.75);
    let to = p(1.75, height, 0.25);
    let portal = |surface, direction| Portal {
        surface,
        direction,
        interval: 0,
    };
    let rates = [walk_rate, 2., 3., walk_rate];
    let edges = [
        (1, 0, left, left, portal(0, 0)),
        (0, 1, left, left, portal(1, 1)),
        (0, 3, a, b, portal(3, 0)),
        (3, 0, b, a, portal(0, 1)),
        (3, 2, right, right, portal(2, 0)),
        (2, 3, right, right, portal(3, 1)),
        (1, 2, from, to, exit(0, 1, 2)),
        (
            2,
            1,
            to,
            from,
            Link {
                link: 0,
                reverse: true,
                from: 2,
                to: 1,
            },
        ),
    ];
    let (start, end, first, last) = if reverse {
        (to, from, 2, 1)
    } else {
        (from, to, 1, 2)
    };
    let mut g = Graph::new();
    for (state, face, point) in edges
        .iter()
        .map(|&(_, f, _, p, k)| (k, f, p))
        .chain([(Start, first, start)])
    {
        for &(src, _, entry, landing, k) in &edges {
            if src != face {
                continue;
            }
            let rate = if matches!(k, Link { .. }) {
                link_rate
            } else {
                rates[face]
            };
            add(
                &mut g,
                state,
                k,
                (entry - point).length() * rates[face] + (landing - entry).length() * rate,
            );
        }
        if face == last {
            add(&mut g, state, Goal, (end - point).length() * rates[face]);
        }
    }
    g
}
fn compare<V: SurfacePoint>(mut world: NavWorld<V>, height: f64) {
    let id = world.allocate_link_id().unwrap();
    let mut tx = world.begin_transaction();
    for (coord, h, areas) in [(A, 0., [area(1), area(0)]), (B, height, [area(0), area(1)])] {
        let mut cooked = [1.; AREA_COUNT];
        cooked[0] = if coord == A { 2. } else { 3. };
        let v = square(coord.0.into()).map(|p| V::from_xyz(Q::new(p.x, h, p.y)));
        tx.mount_tile(
            coord,
            Arc::new(
                NavTile::new_with_costs(v, TRIS, areas, cooked, profile(), SolidBoundary).unwrap(),
            ),
        );
    }
    let start = V::from_xyz(Q::new(0.25, 0., 0.75));
    let goal = V::from_xyz(Q::new(1.75, height, 0.25));
    tx.register_seam(seam(height));
    let mut d = link(start, goal, 0.5);
    d.bidirectional = true;
    tx.upsert_link(id, d, OffMeshLinkPolicy::Open);
    world.commit(tx).unwrap();
    let v = world.view();
    let q = v.query();
    let mut s = scratch();
    let mut out = PathOutput::with_capacity(32);
    for reverse in [false, true] {
        let (a, b) = if reverse {
            (goal, start)
        } else {
            (start, goal)
        };
        for walk in [0.125, 1., 4.] {
            for rate in [0.05, 1., 2., 20.] {
                let f = filter()
                    .with_area_cost(area(1), walk)
                    .unwrap()
                    .with_area_cost(area(2), 2. * rate)
                    .unwrap();
                assert_eq!(q.find_path(a, b, f, WORK, &mut s, &mut out), Complete);
                close(out.cost, reference(&fixture(height, walk, rate, reverse)));
            }
        }
    }
    let same = V::from_xyz(Q::new(0.25, 0., 0.625));
    assert_eq!(
        q.find_path(start, same, filter(), WORK, &mut s, &mut out),
        Complete
    );
    close(out.cost, 0.25);
}
#[test]
fn two_tiles_in_both_dimensions_match_exhaustive_dijkstra() {
    compare(NavWorld2d::default(), 0.);
    compare(NavWorld3d::default(), 0.25);
}

#[test]
fn identical_cost_link_ties_use_logical_id_and_replay_after_rollback() {
    let (mut w, _, _) = pair(false);
    let a = w.allocate_link_id().unwrap();
    let b = w.allocate_link_id().unwrap();
    let base = w.capture();
    let mut s = scratch();
    let mut out = PathOutput2d::with_capacity(16);
    let mut previous = None;
    for order in [[a, b], [b, a]] {
        w.restore(&base);
        let mut tx = w.begin_transaction();
        for id in order {
            tx.upsert_link(id, link(START, GOAL, 0.125), OffMeshLinkPolicy::Open);
        }
        let delta = w.commit(tx).unwrap().delta;
        let v = w.view();
        let q = v.query();
        let counts = allocation_counter::measure(|| {
            assert_eq!(
                q.find_path(START, GOAL, filter(), WORK, &mut s, &mut out),
                Complete
            );
            assert_eq!(out.corridor.links().next().unwrap().0, a);
        });
        assert_eq!(counts.count_total, 0);
        let current = (w.capture_with_digest().1, delta, out.clone());
        if let Some(ref old) = previous {
            assert_eq!(old, &current);
        }
        previous = Some(current);
        let masked = NavQueryFilter::new(profile(), NavAreaMask(1));
        assert_eq!(
            q.find_path(START, GOAL, masked, WORK, &mut s, &mut out),
            Unreachable
        );
        let mut tx = w.begin_transaction();
        tx.set_link_policy(a, OffMeshLinkPolicy::DrainOnly);
        tx.set_link_policy(b, OffMeshLinkPolicy::Closed);
        w.commit(tx).unwrap();
        assert_eq!(
            w.view()
                .query()
                .find_path(START, GOAL, filter(), QueryBudget(0), &mut s, &mut out),
            Unreachable
        );
    }
}

#[test]
fn same_face_goal_competes_with_a_discounted_link_and_requires_settlement() {
    let end = P::new(10., 0.);
    let mut world = NavWorld2d::default();
    let id = world.allocate_link_id().unwrap();
    let mut tx = world.begin_transaction();
    tx.mount_tile(A, triangle(0., 10.));
    tx.upsert_link(id, link(P::ZERO, end, 0.2), OffMeshLinkPolicy::Open);
    world.commit(tx).unwrap();
    let view = world.view();
    let q = view.query();
    let mut s = scratch();
    let mut out = PathOutput2d::with_capacity(16);
    assert_eq!(
        q.find_path(P::ZERO, end, filter(), QueryBudget(1), &mut s, &mut out),
        BudgetExhausted
    );
    assert_eq!(
        q.find_path(P::ZERO, end, filter(), WORK, &mut s, &mut out),
        Complete
    );
    let mut g = Graph::new();
    add(&mut g, Start, Goal, 10.);
    add(&mut g, Start, exit(0, 0, 0), 2.);
    add(&mut g, exit(0, 0, 0), Goal, 0.);
    close(out.cost, reference(&g));
    assert_eq!(out.corridor.links().count(), 1);
    assert_eq!(out.corridor.tile_keys().count(), 1);
    assert_eq!(out.corridor.surfaces().len(), 2);
    assert_eq!(
        out.corridor.surfaces().next(),
        out.corridor.surfaces().last()
    );
    assert!(!out.corridor.complete_next_link(OffMeshLinkId(99)));
    assert!(!out.corridor.advance_to_visit(2));
    let mut visits = out.corridor.clone();
    assert!(visits.advance_to_visit(1));
    assert!(out.corridor.complete_next_link(id));
    assert_eq!(visits, out.corridor);
    assert!(!out.corridor.complete_next_link(id));
    assert_eq!(out.corridor.links().count(), 0);
    let mut tx = world.begin_transaction();
    tx.set_link_policy(id, OffMeshLinkPolicy::Closed);
    let changes = world.commit(tx).unwrap().changes;
    let view = world.view();
    assert!(out.corridor.validate(&changes, &view));
    assert_eq!(
        view.query()
            .pull_funnel(&out.corridor, WORK, &mut s, &mut out.steps),
        Complete
    );
    assert_eq!(out.steps, [Surface(end)]);
}

#[test]
fn split_portal_arrivals_match_dijkstra_in_both_directions() {
    let (mut w, _, _) = pair(false);
    let mut binding = seam(0.);
    binding.seam.incoming = SeamHeightProfile::new(vec![(0., 0.), (0.5, 1.), (1., 0.)]).unwrap();
    let mut tx = w.begin_transaction();
    tx.register_seam(binding);
    w.commit(tx).unwrap();
    let view = w.view();
    let mut out = PathOutput2d::with_capacity(16);
    for (y, z, winning) in [(0.25, 0.9, 1), (0.1, 0.75, 0)] {
        let (a, b) = (P::new(0.95, y), P::new(1.05, z));
        for (start, end, direction) in [(a, b, 0), (b, a, 1)] {
            let mut g = Graph::new();
            for (interval, t) in [(0, 0.125), (1, 0.875)] {
                let state = Portal {
                    surface: 1,
                    direction,
                    interval,
                };
                let midpoint = P::new(1., t);
                add(&mut g, Start, state, (start - midpoint).length());
                add(&mut g, state, Goal, (end - midpoint).length());
            }
            let expected = solve_dijkstra(&g, Start).unwrap();
            assert!(matches!(expected.states[1],Portal{interval,..} if interval == winning));
            assert_eq!(
                view.query()
                    .find_path(start, end, filter(), WORK, &mut scratch(), &mut out),
                Complete
            );
            assert_eq!(out.cost.to_bits(), expected.cost.to_bits());
            let bend = if winning == 1 { 0.75 } else { 0.25 };
            assert_eq!(
                out.steps,
                [Surface(start), Surface(P::new(1., bend)), Surface(end)]
            );
        }
    }
}

#[test]
fn one_ulp_discounted_chain_cannot_win_by_losing_roundoff() {
    let prefix = 3.142857142857143;
    let direct = 3.1828571428571424;
    let mut w = NavWorld2d::default();
    let ids: Vec<_> = (0..6).map(|_| w.allocate_link_id().unwrap()).collect();
    let mut tx = w.begin_transaction();
    let xs = [-1., 0., 0.1, 0.2, 0.3, 0.4];
    for (i, x) in xs.into_iter().enumerate() {
        let p = P::new(x, 0.);
        let tile = NavTile2d::new(
            [p, p + P::X * 0.01, p + P::Y * 0.01],
            [[0, 1, 2]],
            [area(0)],
            profile(),
            SolidBoundary,
        )
        .unwrap();
        tx.mount_tile(TileCoord(i as i32, 0), Arc::new(tile));
    }
    let start = -P::X;
    let goal = P::new(0.4, 0.);
    tx.upsert_link(
        ids[0],
        link(start, goal, direct / 1.4),
        OffMeshLinkPolicy::Open,
    );
    let mut g = Graph::new();
    add(&mut g, Start, exit(0, 0, 5), direct);
    add(&mut g, exit(0, 0, 5), Goal, 0.);
    let mut prev = Start;
    for (pair, id) in xs.windows(2).zip(&ids[1..]) {
        let rate = if prev == Start { prefix } else { 0.1 };
        tx.upsert_link(
            *id,
            link(P::new(pair[0], 0.), P::new(pair[1], 0.), rate),
            OffMeshLinkPolicy::Open,
        );
        add(
            &mut g,
            prev,
            exit(id.0, id.0 - 1, id.0),
            (pair[1] - pair[0]) * rate,
        );
        prev = exit(id.0, id.0 - 1, id.0);
    }
    add(&mut g, prev, Goal, 0.);
    let expected = solve_dijkstra(&g, Start).unwrap();
    // Sequential binary64 rounding used to put the longer chain one ULP below direct.
    let naive = xs[1..]
        .windows(2)
        .fold(prefix, |cost, p| cost + (p[1] - p[0]) * 0.1);
    assert_eq!(naive.to_bits() + 1, direct.to_bits());
    assert_eq!(expected.states, [Start, exit(0, 0, 5), Goal]);
    assert_eq!(expected.cost, direct);
    assert!(prefix + 0.4 * 0.1 > direct);
    w.commit(tx).unwrap();
    let mut out = PathOutput2d::with_capacity(32);
    assert_eq!(
        w.view()
            .query()
            .find_path(start, goal, filter(), WORK, &mut scratch(), &mut out),
        Complete
    );
    assert_eq!(out.cost.to_bits(), expected.cost.to_bits());
    let actual: Vec<_> = out
        .corridor
        .link_crossings()
        .map(|key| exit(key.link.0, key.from.tile.0 as u64, key.to.tile.0 as u64))
        .collect();
    assert_eq!(actual, expected.states[1..expected.states.len() - 1]);
}

#[test]
fn multi_goal_retains_unit_edges_after_two_to_the_53() {
    let _guard = verim::fp_guard::DeterministicFpGuard::enter();
    const G: f64 = (1u64 << 53) as f64;
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    let mut graph = Graph::new();
    let mut previous = Start;
    for i in 0..=5 {
        tx.mount_tile(TileCoord(i, 0), triangle(f64::from(i), 0.));
        if i > 0 {
            let point = P::X * f64::from(i);
            let cost = if i == 1 { G } else { 1. };
            let id = tx
                .create_link(link(point - P::X, point, cost), OffMeshLinkPolicy::Open)
                .unwrap();
            let next = exit(id.0, (i - 1) as u64, i as u64);
            add(&mut graph, previous, next, cost);
            previous = next;
        }
    }
    let target = -P::X * 4.;
    tx.mount_tile(TileCoord(6, 0), triangle(-4., 0.));
    let direct = tx
        .create_link(
            link(P::ZERO, target, (G + 2.) / 4.),
            OffMeshLinkPolicy::Open,
        )
        .unwrap();
    world.commit(tx).unwrap();
    let shortcut = exit(direct.0, 0, 6);
    add(&mut graph, Start, shortcut, G + 2.);
    let view = world.view();
    let q = view.query();
    let mut out = PathOutput2d::with_capacity(32);
    // The second pair has equal rounded costs. Only the residual separates G + 1 from G.
    for (points, arrivals, expected) in [
        ([P::X * 5., target], [previous, shortcut], G + 2.),
        ([P::X * 2., P::X], [exit(1, 1, 2), exit(0, 0, 1)], G),
    ] {
        let mut request = graph.clone();
        for (index, arrival) in arrivals.into_iter().enumerate() {
            add(&mut request, arrival, GoalAt(index), 0.);
        }
        let (winner, route) = solve_dijkstra_to_any(request, Start, 2).unwrap();
        assert_eq!((winner, route.cost), (1, expected));
        let goals = points.map(|p| q.nearest_surface(p, P::ZERO, filter()).unwrap().location());
        let result = q.find_path_to_any(P::ZERO, &goals, filter(), WORK, &mut scratch(), &mut out);
        assert_eq!(
            (result.outcome, result.selected_goal, out.cost),
            (Complete, Some(winner), route.cost)
        );
        let crossing = out.corridor.link_crossings().next().unwrap();
        assert_eq!(
            exit(
                crossing.link.0,
                crossing.from.tile.0 as u64,
                crossing.to.tile.0 as u64
            ),
            arrivals[winner]
        );
    }
}

#[test]
fn two_by_two_incident_link_prices_each_departure_and_keeps_the_viable_landing() {
    let _guard = verim::fp_guard::DeterministicFpGuard::enter();
    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    let mut graph = Graph::new();
    let entry = P::new(1., 0.5);
    let landing = P::new(4.5, 0.5);
    let link_id = tx
        .create_link(link(entry, landing, 1.), OffMeshLinkPolicy::Open)
        .unwrap();
    // The departure spans a seam. The two products price the same link area differently.
    for (coord, rate) in [(A, 3.), (B, 1.)] {
        let mut costs = [1.; AREA_COUNT];
        costs[2] = rate;
        tx.mount_tile(
            coord,
            NavTile2d::new_with_costs(
                square(coord.0.into()),
                TRIS,
                [area(0); 2],
                costs,
                profile(),
                SolidBoundary,
            )
            .unwrap(),
        );
        for to in 2..=3 {
            let crossing = exit(link_id.0, coord.0 as u64, to);
            add(&mut graph, Start, crossing, 0.25 + 3.5 * rate);
            // Only the second landing is admitted by the query's area mask.
            if to == 3 {
                add(&mut graph, crossing, Goal, 0.25);
            }
        }
    }
    tx.register_seam(seam(0.));
    tx.mount_tile(
        C,
        NavTile2d::new(
            square(4.),
            TRIS,
            [area(1), area(0)],
            profile(),
            SolidBoundary,
        )
        .unwrap(),
    );
    world.commit(tx).unwrap();
    let view = world.view();
    let binding = view.link(link_id).unwrap();
    assert_eq!(
        binding.incident_faces.each_ref().map(|faces| faces.len()),
        [2, 2]
    );
    let route = solve_dijkstra(&graph, Start).unwrap();
    assert_eq!(route.states, [Start, exit(link_id.0, 1, 3), Goal]);
    assert_eq!(route.cost, 4.);
    let mut out = PathOutput2d::with_capacity(32);
    let policy = NavQueryFilter::new(profile(), NavAreaMask(0b101));
    assert_eq!(
        view.query().find_path(
            entry - P::X * 0.25,
            landing - P::X * 0.25,
            policy,
            WORK,
            &mut scratch(),
            &mut out
        ),
        Complete
    );
    assert_eq!(out.cost, route.cost);
    assert!(out.corridor.link_crossings().eq([LinkCrossingKey {
        link: link_id,
        reverse: false,
        from: binding.incident_faces[0][1],
        to: binding.incident_faces[1][1],
    }]));
}
