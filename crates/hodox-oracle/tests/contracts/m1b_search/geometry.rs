use super::*;
fn spatial(v: Vec<Q>, faces: Vec<[u32; 3]>) -> NavWorld3d {
    let mut w = NavWorld3d::default();
    let mut tx = w.begin_transaction();
    let areas = vec![area(0); faces.len()];
    tx.mount_tile(
        A,
        Arc::new(NavTile3d::new(v, faces, areas, profile(), SolidBoundary).unwrap()),
    );
    w.commit(tx).unwrap();
    w
}
#[test]
fn coincident_bridge_and_ground_are_disconnected() {
    let vertices = [0., 3.]
        .into_iter()
        .flat_map(|h| square(0.).map(|p| Q::new(p.x, h, p.y)))
        .collect();
    let w = spatial(vertices, vec![TRIS[0], TRIS[1], [4, 5, 6], [4, 6, 7]]);
    let view = w.view();
    let q = view.query();
    let mut s = scratch();
    let mut out = PathOutput3d::with_capacity(8);
    let p = Q::new(0.25, 0., 0.75);
    assert_eq!(
        q.find_path(p, p + Q::Y * 3., filter(), QueryBudget(0), &mut s, &mut out),
        Unreachable
    );
    assert_eq!(
        q.find_first_unreachable_face(p, filter(), &mut s)
            .unwrap()
            .unwrap()
            .sheet,
        SurfaceSheetId(1)
    );
}
#[test]
fn diagonal_crease_is_lifted_at_the_intersection_in_both_directions() {
    let w = spatial(
        vec![
            Q::ZERO,
            Q::new(2., 2., 0.),
            Q::new(0., 0., 2.),
            Q::new(2., 0., 2.),
        ],
        vec![[0, 1, 2], [2, 1, 3]],
    );
    let view = w.view();
    let q = view.query();
    let mut s = scratch();
    let mut out = PathOutput3d::with_capacity(8);
    let a = Q::ZERO;
    let b = Q::new(2., 1., 1.);
    let counts = allocation_counter::measure(|| {
        for (from, to) in [(a, b), (b, a)] {
            assert_eq!(
                q.find_path(from, to, filter(), WORK, &mut s, &mut out),
                Complete
            );
            assert_eq!(out.steps.len(), 3);
            let Surface(crease) = out.steps[1] else {
                panic!()
            };
            assert!((crease - Q::new(4., 4., 2.) / 3.).length() < 1e-14);
            assert_eq!(
                q.pull_funnel(&out.corridor, WORK, &mut s, &mut out.steps),
                Complete
            );
        }
    });
    assert_eq!(counts.count_total, 0);
}
#[test]
fn step_preserves_both_heights_at_the_pulled_crossing() {
    let mut w = NavWorld3d::default();
    let mut tx = w.begin_transaction();
    for (coord, h) in [(A, 0.), (B, 0.25)] {
        let v = square(coord.0.into()).map(|p| Q::new(p.x, h, p.y));
        tx.mount_tile(
            coord,
            Arc::new(NavTile3d::new(v, TRIS, [area(0); 2], profile(), SolidBoundary).unwrap()),
        );
    }
    tx.register_seam(seam(0.25));
    w.commit(tx).unwrap();
    let mut s = scratch();
    let mut out = PathOutput3d::with_capacity(8);
    let a = Q::new(0.25, 0., 0.375);
    let b = Q::new(1.75, 0.25, 0.375);
    for (from, to) in [(a, b), (b, a)] {
        assert_eq!(
            w.view()
                .query()
                .find_path(from, to, filter(), WORK, &mut s, &mut out),
            Complete
        );
        assert_eq!(
            out.steps,
            [
                Surface(from),
                Surface(Q::new(1., from.y, 0.375)),
                Surface(Q::new(1., to.y, 0.375)),
                Surface(to)
            ]
        );
    }
}
fn strip(n: u32) -> Vec<[u32; 3]> {
    (0..n)
        .flat_map(|k| {
            let i = 2 * k;
            [[i, i + 2, i + 3], [i, i + 3, i + 1]]
        })
        .collect()
}
#[test]
fn spiral_ramp_reaches_the_same_horizontal_point_one_turn_higher() {
    let mut vertices = Vec::new();
    for i in 0..=5 {
        let (x, z) = [(1., -1.), (1., 1.), (-1., 1.), (-1., -1.)][i % 4];
        for r in [2., 1.] {
            vertices.push(Q::new(x * r, i as f64 * 0.5, z * r));
        }
    }
    let low = (vertices[0] + vertices[3]) * 0.5;
    let high = low + Q::Y * 2.;
    let world = spatial(vertices, strip(5));
    let view = world.view();
    let q = view.query();
    let mut s = scratch();
    let mut path = PathOutput3d::with_capacity(64);
    for (start, goal) in [(low, high), (high, low)] {
        assert_eq!(
            q.find_path(start, goal, filter(), WORK, &mut s, &mut path),
            Complete
        );
        assert!(path.corridor.surfaces().len() >= 8);
        assert_eq!(path.steps.first(), Some(&Surface(start)));
        assert_eq!(path.steps.last(), Some(&Surface(goal)));
        assert!(path.steps.len() >= 5);
        for step in &path.steps {
            let Surface(p) = step else { panic!() };
            assert!(p.x.abs().max(p.z.abs()) >= 1.);
        }
    }
}
#[test]
fn long_zigzag_funnel_is_linear_and_does_not_skip_a_gate() {
    let n = 256;
    let bottom = |i: u32| {
        if i % 4 == 1 {
            2.
        } else if i % 4 == 3 {
            -2.
        } else {
            0.
        }
    };
    let vertices: Vec<_> = (0..=n)
        .flat_map(|i| {
            [
                P::new(i.into(), bottom(i)),
                P::new(i.into(), bottom(i) + 1.),
            ]
        })
        .collect();
    let mut w = NavWorld2d::default();
    let mut tx = w.begin_transaction();
    let triangles = strip(n);
    tx.mount_tile(
        A,
        Arc::new(
            NavTile2d::new(
                vertices,
                triangles,
                vec![area(0); 2 * n as usize],
                profile(),
                SolidBoundary,
            )
            .unwrap(),
        ),
    );
    w.commit(tx).unwrap();
    let view = w.view();
    let q = view.query();
    let mut s = QueryScratch::with_capacity(2048, 512);
    let mut path = PathOutput2d::with_capacity(512);
    let a = P::new(0., 0.5);
    let b = P::new(n.into(), 0.5);
    for (from, to) in [(a, b), (b, a)] {
        assert_eq!(
            q.find_path(from, to, filter(), WORK, &mut s, &mut path),
            Complete
        );
        let count = path.corridor.surfaces().len();
        assert_eq!(count, 512);
        let counts = allocation_counter::measure(|| {
            assert_eq!(
                q.pull_funnel(
                    &path.corridor,
                    QueryBudget(6 * count as u32),
                    &mut s,
                    &mut path.steps
                ),
                Complete
            );
        });
        assert_eq!(counts.count_total, 0);
        let mut expected = vec![Surface(a)];
        for i in (1..n).step_by(2) {
            expected.push(Surface(P::new(i.into(), if i % 4 == 1 { 2. } else { -1. })));
        }
        expected.push(Surface(b));
        if from == b {
            expected.reverse();
        }
        assert_eq!(path.steps.len(), expected.len());
        assert_eq!(path.steps, expected);
    }
}

// Exhaustive visibility graph for x-monotone strips. An optimal path can only
// bend at boundary vertices. Each straight segment must pass every intervening gate.
fn visibility_distance(gates: &[[P; 2]]) -> f64 {
    let mut costs = vec![[f64::INFINITY; 2]; gates.len()];
    costs[0] = [0.; 2];
    for (j, gate) in gates.iter().enumerate().skip(1) {
        for (k, &end) in gate.iter().enumerate() {
            for i in 0..j {
                for (l, &start) in gates[i].iter().enumerate() {
                    let visible = gates[i + 1..j].iter().all(|&[lo, hi]| {
                        let dx = end.x - start.x;
                        let y = start.y * dx + (end.y - start.y) * (lo.x - start.x);
                        lo.y * dx <= y && y <= hi.y * dx
                    });
                    if visible {
                        costs[j][k] = costs[j][k].min(costs[i][l] + (end - start).length());
                    }
                }
            }
        }
    }
    costs.last().unwrap()[0]
}
#[test]
fn varied_portal_widths_match_an_independent_visibility_graph() {
    let mut seed = 17u32;
    let mut roll = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        seed >> 24
    };
    let mut s = scratch();
    let mut out = PathOutput2d::with_capacity(64);
    for case in 0..192 {
        let mut gates: Vec<_> = (0..=12)
            .map(|x| {
                let y = f64::from(roll() % 11);
                let h = f64::from(1 + roll() % 6);
                [P::new(x.into(), y), P::new(x.into(), y + h)]
            })
            .collect();
        let mut w = NavWorld2d::default();
        let mut tx = w.begin_transaction();
        let t = NavTile2d::new(
            gates.as_flattened(),
            strip(12),
            [area(0); 24],
            profile(),
            SolidBoundary,
        )
        .unwrap();
        tx.mount_tile(A, Arc::new(t));
        w.commit(tx).unwrap();
        let view = w.view();
        let q = view.query();
        let start = if case < 64 {
            (gates[0][0] + gates[0][1]) * 0.5
        } else {
            gates[0][case % 2]
        };
        let end = if case < 64 {
            (gates[12][0] + gates[12][1]) * 0.5
        } else {
            gates[12][case / 2 % 2]
        };
        gates[0] = [start; 2];
        gates[12] = [end; 2];
        let expected = visibility_distance(&gates);
        for (a, b) in [(start, end), (end, start)] {
            assert_eq!(
                q.find_path(a, b, filter(), WORK, &mut s, &mut out),
                Complete,
                "case {case}"
            );
            let length: f64 = out
                .steps
                .windows(2)
                .map(|steps| match steps {
                    [Surface(p), Surface(q)] => (*q - *p).length(),
                    _ => panic!(),
                })
                .sum();
            assert!(
                (length - expected).abs() < 1e-12,
                "case {case}: {length} vs {expected} {gates:?} {:?}",
                out.steps
            );
        }
    }
}

#[test]
fn narrow_seam_forces_an_endpoint_and_replacement_invalidates_the_crossing() {
    let (mut w, _, _) = pair(false);
    let mut tx = w.begin_transaction();
    let mut b = seam(0.);
    b.seam.interval = [0.25, 0.125];
    tx.register_seam(b.clone());
    w.commit(tx).unwrap();
    let mut s = scratch();
    let mut out = PathOutput2d::with_capacity(16);
    let p = P::new(0.25, 0.75);
    let q = P::new(1.75, 0.75);
    for (start, end) in [(p, q), (q, p)] {
        assert_eq!(
            w.view()
                .query()
                .find_path(start, end, filter(), WORK, &mut s, &mut out),
            Complete
        );
        assert_eq!(
            out.steps,
            [Surface(start), Surface(P::new(1., 0.25)), Surface(end)]
        );
    }
    let mut tx = w.begin_transaction();
    tx.remove_seam(5);
    b.seam.interval = [0.375, 0.625];
    tx.register_seam(b);
    let NavPublication { changes, delta } = w.commit(tx).unwrap();
    assert_eq!(delta.portals.len(), 2);
    assert!(
        delta
            .portals
            .iter()
            .all(|p| matches!(p, PortalChange::Updated(..)))
    );
    assert!(!out.corridor.validate(&changes, &w.view()));
}

#[test]
fn deterministic_samples_follow_projected_area_and_filter() {
    let mut w = NavWorld2d::default();
    let mut tx = w.begin_transaction();
    let v = [P::ZERO, P::new(3., 0.), P::ONE, P::Y];
    let t = NavTile2d::new(v, TRIS, [area(0), area(1)], profile(), SolidBoundary).unwrap();
    tx.mount_tile(A, Arc::new(t));
    w.commit(tx).unwrap();
    let view = w.view();
    let q = view.query();
    let mut s = scratch();
    let mut n = 0;
    for seed in 0..1024 {
        let sample = q
            .sample_reachable(START, filter(), seed, WORK, &mut s)
            .unwrap()
            .unwrap();
        n += usize::from(sample.area == area(0));
    }
    assert!(
        (700..830).contains(&n),
        "larger triangle selected {n} times"
    );
    let only = NavQueryFilter::new(profile(), NavAreaMask(2));
    for seed in 0..16 {
        assert_eq!(
            q.sample_reachable(START, only, seed, WORK, &mut s)
                .unwrap()
                .unwrap()
                .area,
            area(1)
        );
    }
}

#[test]
fn exact_thin_face_winding_and_crease_survive_a_collapsed_edge_difference() {
    use hodox_oracle::exact::{BigRational, orient2d_exact, segment_intersection_exact};
    let tiny = BigRational::from_f64(1e-20).unwrap();
    let a = [1.into(), 1.into()];
    let b = [0.into(), 0.into()];
    let c = [tiny.clone(), 0.into()];
    let area = orient2d_exact(&a, &b, &c);
    assert_eq!(area, tiny);
    let w = spatial(
        vec![
            Q::new(1., 0., 1.),
            Q::ZERO,
            Q::new(1e-20, 0., 0.),
            Q::new(0., 1., 1.),
            Q::X,
        ],
        vec![[0, 1, 2], [1, 0, 3], [0, 2, 4]],
    );
    let view = w.view();
    let tile = view.tile(A).unwrap();
    assert_eq!(
        tile.triangles()[0],
        if area.sign() > 0 {
            [0, 1, 2]
        } else {
            [0, 2, 1]
        }
    );
    assert_eq!(
        BigRational::from_f64(tile.triangle_areas()[0] * 2.).unwrap(),
        area
    );
    let q = |n: i128| BigRational::new(n.into(), 4.into()).unwrap();
    let hit = segment_intersection_exact(&a, &b, &[q(1), q(3)], &[q(3), q(1)]).unwrap();
    let start = Q::new(0.25, 0.5, 0.75);
    let end = Q::new(0.75, 0., 0.25);
    for (from, to) in [(start, end), (end, start)] {
        let mut path = PathOutput3d::with_capacity(12);
        assert_eq!(
            view.query()
                .find_path(from, to, filter(), WORK, &mut scratch(), &mut path),
            Complete
        );
        let Surface(p) = path.steps[1] else { panic!() };
        assert_eq!(p.y, 0.);
        assert_eq!([p.x, p.z].map(|v| BigRational::from_f64(v).unwrap()), hit);
        assert_eq!(path.steps.len(), 3);
    }
}

#[test]
fn tiny_offset_inside_a_step_survives_both_funnel_directions() {
    let mut world = NavWorld3d::default();
    let mut tx = world.begin_transaction();
    for (coord, height) in [(A, 0.), (B, 0.25)] {
        let points = square(coord.0.into()).map(|p| Q::new(p.x, height, p.y));
        let t = NavTile3d::new(points, TRIS, [area(0); 2], profile(), SolidBoundary).unwrap();
        tx.mount_tile(coord, Arc::new(t));
    }
    let mut b = seam(0.25);
    b.seam.interval = [2e-20, 0.5];
    tx.register_seam(b);
    world.commit(tx).unwrap();
    let view = world.view();
    let z = 3e-20;
    let (a, b) = (Q::new(0.5, 0., z), Q::new(1.5, 0.25, z));
    for (from, to) in [(a, b), (b, a)] {
        let mut path = PathOutput3d::with_capacity(16);
        assert_eq!(
            view.query()
                .find_path(from, to, filter(), WORK, &mut scratch(), &mut path),
            Complete
        );
        assert_eq!(
            path.steps,
            [
                Surface(from),
                Surface(Q::new(1., from.y, z)),
                Surface(Q::new(1., to.y, z)),
                Surface(to)
            ]
        );
    }
}
