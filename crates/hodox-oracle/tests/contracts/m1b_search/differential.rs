use super::*;
use hodox_oracle::dijkstra_ref::{
    ReferenceEdge,
    ReferenceState::{self, *},
    solve_dijkstra,
};
use std::collections::BTreeMap;
type Graph = BTreeMap<ReferenceState, Vec<ReferenceEdge>>;
fn add(g: &mut Graph, from: ReferenceState, to: ReferenceState, cost: f64) {
    g.entry(from).or_default().push(ReferenceEdge { to, cost });
}
fn reference(g: &Graph) -> f64 {
    solve_dijkstra(g, Start).unwrap().cost
}
fn exit(link: u64) -> ReferenceState {
    Link { link, direction: 0 }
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
    add(&mut g, Start, exit(0), 10. * 0.05);
    add(&mut g, exit(0), Goal, 16.5);
    add(&mut g, Start, exit(1), 26.5 * 0.1);
    add(&mut g, exit(1), Goal, 0.);
    close(out.cost, reference(&g));
    close(out.cost, 2.65);
    assert!(matches!(
        out.steps[1],
        OffMeshLink {
            id: OffMeshLinkId(1),
            tag: 17,
            traversal: NavTraversalKind::OffMesh(8),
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
    add(&mut g, Start, exit(0), 4.);
    add(&mut g, exit(0), Goal, 0.);
    add(&mut g, Start, exit(1), 25. * 0.02);
    add(&mut g, exit(1), exit(2), hodox::math::sqrt_f64(725.) * 0.02);
    add(&mut g, exit(2), Goal, 0.);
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
        (1, 2, from, to, exit(0)),
        (
            2,
            1,
            to,
            from,
            Link {
                link: 0,
                direction: 1,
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
        let (_, delta) = w.commit(tx).unwrap();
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
    add(&mut g, Start, exit(0), 2.);
    add(&mut g, exit(0), Goal, 0.);
    close(out.cost, reference(&g));
    assert_eq!(out.corridor.links().count(), 1);
    assert_eq!(out.corridor.tiles().count(), 1);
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
    let changes = world.commit(tx).unwrap().0;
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
fn one_ulp_discounted_chain_beats_direct_link_exactly() {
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
    add(&mut g, Start, exit(0), direct);
    add(&mut g, exit(0), Goal, 0.);
    let mut prev = Start;
    for (pair, id) in xs.windows(2).zip(&ids[1..]) {
        let rate = if prev == Start { prefix } else { 0.1 };
        tx.upsert_link(
            *id,
            link(P::new(pair[0], 0.), P::new(pair[1], 0.), rate),
            OffMeshLinkPolicy::Open,
        );
        add(&mut g, prev, exit(id.0), (pair[1] - pair[0]) * rate);
        prev = exit(id.0);
    }
    add(&mut g, prev, Goal, 0.);
    let expected = solve_dijkstra(&g, Start).unwrap();
    assert_eq!(expected.cost.to_bits() + 1, direct.to_bits());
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
    let actual: Vec<_> = out.corridor.links().map(|(id, _)| exit(id.0)).collect();
    assert_eq!(actual, expected.states[1..expected.states.len() - 1]);
}
