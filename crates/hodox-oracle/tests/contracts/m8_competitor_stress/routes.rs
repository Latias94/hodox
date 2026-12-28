use super::*;
use NavPathStep::Surface;
use SearchOutcome::*;
use hodox_oracle::dijkstra_ref::{ReferenceEdge, ReferenceState::*, solve_dijkstra};
use std::collections::BTreeMap;

// Enumerate directed arrivals from shared source indices without inspecting
// the runtime corridor, frontier, portal orientation or selected parents.
fn cost(
    vertices: &[DVec3],
    faces: &[[u32; 3]],
    start: (usize, DVec3),
    goal: (usize, DVec3),
) -> f64 {
    let mut arrivals = vec![(Start, start.0, start.1)];
    let mut edges = vec![(goal.0, Goal, goal.1)];
    for (i, a) in faces.iter().enumerate() {
        for (j, b) in faces.iter().enumerate() {
            let common: Vec<_> = a
                .iter()
                .filter(|v| b.contains(v))
                .map(|&v| vertices[v as usize])
                .collect();
            if let [p, q] = common[..] {
                let state = Portal {
                    surface: j as u64,
                    direction: u8::from(i < j),
                    interval: i as u64,
                };
                let mid = (p + q) * 0.5;
                arrivals.push((state, j, mid));
                edges.push((i, state, mid));
            }
        }
    }
    let mut graph = BTreeMap::new();
    for (key, face, p) in arrivals {
        graph.insert(
            key,
            edges
                .iter()
                .filter(|e| e.0 == face)
                .map(|&(_, to, q)| ReferenceEdge {
                    to,
                    cost: (p - q).length(),
                })
                .collect(),
        );
    }
    solve_dijkstra(&graph, Start).unwrap().cost
}

// Both arms meet the east landing at x=4. On the switchback the westbound
// arm shifts four units south while climbing directly over the lower floor.
fn hairpin(stacked: bool) -> (Vec<DVec3>, Vec<[u32; 3]>) {
    let (rise, shift) = if stacked { (1., 4.) } else { (0., 0.) };
    let points = [
        [0., 0., 0.],
        [4., 0., 0.],
        [4., 0., 2.],
        [0., 0., 2.],
        [6., 0., 0.],
        [6., 0., 2.],
        [6., rise, 4.],
        [4., rise, 4.],
        [6., rise, 6.],
        [4., rise, 6.],
        [0., 3. * rise, 4. - shift],
        [0., 3. * rise, 6. - shift],
    ]
    .map(DVec3::from_array);
    let faces = [
        [0, 1, 2, 3],
        [1, 4, 5, 2],
        [2, 5, 6, 7],
        [7, 6, 8, 9],
        [10, 7, 9, 11],
    ]
    .into_iter()
    .flat_map(|quad| QUAD.map(|t| t.map(|i| quad[i as usize])))
    .collect();
    (points.to_vec(), faces)
}
fn world(vertices: &[DVec3], faces: &[[u32; 3]]) -> NavWorld3d {
    let mut w = NavWorld3d::new();
    let mut tx = w.begin_transaction();
    tx.mount_tile(A, tile(vertices, faces));
    w.commit(tx).unwrap();
    w
}

#[test]
fn recast_735_221_222_stacked_hairpin_preserves_both_creases() {
    let _guard = DeterministicFpGuard::enter();
    let (points, faces) = hairpin(true);
    let v = world(&points, &faces).view();
    let a = DVec3::new(0.5, 0., 1.);
    let b = DVec3::new(0.5, 2.75, 1.);
    for (from, to, lo, hi) in [(a, b, 2, 7), (b, a, 7, 2)] {
        let (status, out) = path(&v, from, to);
        assert_eq!(status, Complete);
        assert_eq!(
            out.steps,
            [
                Surface(from),
                Surface(points[lo]),
                Surface(points[hi]),
                Surface(to)
            ]
        );
        let mut steps = Vec::with_capacity(32);
        assert_eq!(
            v.query().pull_funnel(
                &out.corridor,
                WORK,
                &mut QueryScratch::with_capacity(64, 32),
                &mut steps
            ),
            Complete
        );
        assert_eq!(steps, out.steps);
    }
}

#[test]
fn recast_515_collinear_portals_have_no_extra_corners() {
    let _guard = DeterministicFpGuard::enter();
    let mut w = NavWorld2d::new();
    let mut tx = w.begin_transaction();
    for x in 0..6 {
        tx.mount_tile(TileCoord(x, 0), tile(square(x.into()), QUAD));
        if x > 0 {
            let mut border = seam(0., [0.25, 0.75]);
            border.tile_a = TileCoord(x - 1, 0);
            border.tile_b = TileCoord(x, 0);
            border.seam.border = x as u64;
            tx.register_seam(border);
        }
    }
    w.commit(tx).unwrap();
    for y in [0.25, 0.5, 0.75] {
        let [a, b] = [0.125, 5.875].map(|x| DVec2::new(x, y));
        for (start, end) in [(a, b), (b, a)] {
            let (status, out) = path(&w.view(), start, end);
            assert_eq!(status, Complete);
            assert_eq!(out.corridor.tiles().count(), 6);
            assert_eq!(out.steps, [Surface(start), Surface(end)]);
        }
    }
}

#[test]
fn recast_417_754_u_trap_partial_matches_closest_reachable_prefix() {
    let _guard = DeterministicFpGuard::enter();
    for upper in [false, true] {
        let (mut points, mut faces) = hairpin(false);
        let start = DVec3::new(0.5, 0., 1.);
        let (goal, face, end) = if upper {
            (DVec3::new(0.5, 3., 5.), 9, DVec3::new(0.5, 0., 5.))
        } else {
            (DVec3::new(0.5, 0., 3.5), 8, DVec3::new(0.5, 0., 4.))
        };
        let expected = cost(&points, &faces, (1, start), (face, end));
        let base = points.len() as u32;
        points.extend(square(0.).map(|p| goal + DVec3::new(p.x - 0.5, 0., p.y - 0.5) * 0.5));
        faces.extend(QUAD.map(|t| t.map(|i| i + base)));
        let view = world(&points, &faces).view();
        let q = view.query();
        let mut out = PathOutput3d::with_capacity(64);
        let mut scratch = QueryScratch::with_capacity(128, 64);
        for _ in 0..2 {
            assert_eq!(
                q.find_path(
                    start,
                    goal,
                    FILTER,
                    WORK.with_partial(),
                    &mut scratch,
                    &mut out
                ),
                Partial
            );
            assert_eq!(out.cost, expected);
            assert_eq!(
                out.steps,
                [
                    Surface(start),
                    Surface(points[2]),
                    Surface(points[7]),
                    Surface(end)
                ]
            );
            for (request, want) in [
                (WORK.into(), Unreachable),
                (QueryBudget(2).with_partial(), BudgetExhausted),
            ] {
                assert_eq!(
                    q.find_path(start, goal, FILTER, request, &mut scratch, &mut out),
                    want
                );
                assert!(out.steps.is_empty() && out.corridor.is_empty() && out.cost == 0.);
            }
        }
    }
}

#[test]
fn recast_106_terminal_cost_matches_dijkstra() {
    let _guard = DeterministicFpGuard::enter();
    let (points, faces) = hairpin(false);
    let view = world(&points, &faces).view();
    let start = DVec3::new(0.5, 0., 1.);
    for (face, end) in [
        (1, DVec3::new(1., 0., 1.5)),
        (9, DVec3::new(0.5, 0., 5.)),
        (9, DVec3::new(1., 0., 5.75)),
    ] {
        let (status, out) = path(&view, start, end);
        assert_eq!(status, Complete);
        assert_eq!(out.cost, cost(&points, &faces, (1, start), (face, end)));
    }
}

#[test]
fn recast_635_637_tight_buffers_leave_no_prefix() {
    let _guard = DeterministicFpGuard::enter();
    let (points, faces) = hairpin(true);
    let view = world(&points, &faces).view();
    let q = view.query();
    let (a, b) = (DVec3::new(0.5, 0., 1.), DVec3::new(0.5, 2.75, 1.));
    let (status, full) = path(&view, a, b);
    assert_eq!(status, Complete);
    let n = full.corridor.len();
    for (states, route, output) in [
        (0, n, n),
        (2, n, n),
        (128, n - 1, n),
        (128, n, n - 1),
        (128, n, 0),
    ] {
        let mut out = PathOutput3d::with_capacity(output);
        let mut scratch = QueryScratch::with_capacity(states, route);
        assert_eq!(
            q.find_path(a, b, FILTER, WORK, &mut scratch, &mut out),
            ScratchTooSmall
        );
        assert!(out.steps.is_empty() && out.corridor.is_empty() && out.cost == 0.);
    }
    // Let reconstruction succeed and run out only during the final lift.
    let mut out = PathOutput3d::with_capacity(n);
    out.steps = Vec::with_capacity(full.steps.len() - 1);
    let mut scratch = QueryScratch::with_capacity(128, n);
    assert_eq!(
        q.find_path(a, b, FILTER, WORK, &mut scratch, &mut out),
        ScratchTooSmall
    );
    assert!(out.steps.is_empty() && out.corridor.is_empty() && out.cost == 0.);
    for (route, output) in [(n - 1, 32), (n, full.steps.len() - 1), (n, 0)] {
        let mut scratch = QueryScratch::with_capacity(128, route);
        let mut steps = Vec::with_capacity(output);
        assert_eq!(
            q.pull_funnel(&full.corridor, WORK, &mut scratch, &mut steps),
            ScratchTooSmall
        );
        assert!(steps.is_empty());
    }
}
