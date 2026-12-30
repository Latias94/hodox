use super::*;
#[test]
fn square_symmetry_metrics_and_expansive_walls() {
    let mut seed = 12;
    let mut s = GridScratch::with_capacity(256);
    for layout in 0..16 {
        let mut g = square(GridTopology::Square4, 9);
        let mut observers = Vec::new();
        for y in 0..9 {
            for x in 0..9 {
                let p = c(x, y);
                if x == 0 || x == 8 || y == 0 || y == 8 || layout > 0 && rng(&mut seed) % 5 == 0 {
                    g.set_rect_opaque(p, p, true).unwrap()
                }
                observers.push(p)
            }
        }
        for metric in [
            RadiusMetric::Chebyshev,
            RadiusMetric::Manhattan,
            RadiusMetric::EuclideanSquared,
        ] {
            let visible: Vec<_> = observers
                .iter()
                .map(|&p| compute_fov_square(&g, p, 6, metric, &mut s).unwrap())
                .collect();
            for (i, &p) in observers.iter().enumerate() {
                assert!(
                    visible[i]
                        .windows(2)
                        .all(|w| (w[0].y, w[0].x) < (w[1].y, w[1].x))
                );
                for (j, &q) in observers.iter().enumerate() {
                    assert_eq!(
                        visible[i].contains(&q),
                        visible[j].contains(&p),
                        "{p:?} {q:?} layout {layout}"
                    )
                }
            }
            if layout == 0 {
                let f = compute_fov_square(&g, c(4, 4), 4, metric, &mut s).unwrap();
                assert_eq!(
                    f.len(),
                    match metric {
                        RadiusMetric::Chebyshev => 81,
                        RadiusMetric::Manhattan => 41,
                        RadiusMetric::EuclideanSquared => 49,
                    }
                );
            }
        }
    }
}

#[test]
fn square_rays_include_first_blocker_and_separate_movement() {
    let mut g = square(STRICT, 6);
    let mut ray = Vec::with_capacity(20);
    g.set_rect_opaque(c(1, 0), c(1, 0), true).unwrap();
    g.set_rect_blocked(c(1, 1), c(1, 1), true).unwrap();
    assert_eq!(
        raycast_square_into(&g, ZERO, c(4, 4), SquareLosMode::Supercover, &mut ray).unwrap(),
        Some(c(1, 0))
    );
    assert_eq!(ray, [ZERO, c(1, 0)]);
    assert!(has_line_of_sight_square(
        &g,
        ZERO,
        c(4, 4),
        SquareLosMode::Bresenham
    ));
    for mode in [SquareLosMode::Supercover, SquareLosMode::Bresenham] {
        for x in 0..6 {
            for y in 0..6 {
                assert_eq!(
                    has_line_of_sight_square(&g, ZERO, c(x, y), mode),
                    has_line_of_sight_square(&g, c(x, y), ZERO, mode)
                );
            }
        }
    }
    assert_eq!(
        raycast_square_into(
            &g,
            ZERO,
            c(i32::MAX, i32::MAX),
            SquareLosMode::Bresenham,
            &mut ray
        )
        .unwrap(),
        Some(c(6, 6))
    );
}

fn transform(mut p: GridCell, k: i32) -> GridCell {
    if k >= 6 {
        p = c(p.y, p.x)
    }
    for _ in 0..k % 6 {
        p = c(-p.y, p.x + p.y)
    }
    p
}

fn disk(n: i32) -> Vec<GridCell> {
    (-n..=n)
        .flat_map(|x| (-n..=n).map(move |y| c(x, y)))
        .filter(|p| p.hex_distance(ZERO) <= n as u64)
        .collect()
}

fn hex_grid() -> ChunkedGrid {
    let mut g = ChunkedGrid::new(GridTopology::Hex, 4).unwrap();
    for x in -2..2 {
        for y in -2..2 {
            g.ensure_chunk(ChunkCoord::new(x, y)).unwrap()
        }
    }
    g
}

#[test]
fn hex_single_blockers_through_radius_six() {
    let mut g = hex_grid();
    let mut s = GridScratch::with_capacity(512);
    let mut cases = 0;
    for radius in 1..=6 {
        let cells = disk(radius);
        for &blocker in &cells {
            g.set_rect_opaque(blocker, blocker, true).unwrap();
            for policy in [HexEdgePolicy::BlockOnTouch, HexEdgePolicy::PassOnTouch] {
                let visible = compute_fov_hex(&g, ZERO, radius as u32, policy, &mut s).unwrap();
                for &p in &cells {
                    let forward = has_line_of_sight_hex(&g, ZERO, p, policy);
                    assert_eq!(
                        forward,
                        has_line_of_sight_hex(&g, p, ZERO, policy),
                        "{p:?} {blocker:?}"
                    );
                    assert_eq!(forward, visible.contains(&p));
                    cases += 1;
                }
            }
            g.set_rect_opaque(blocker, blocker, false).unwrap();
        }
    }
    assert!(cases >= 28056);
}

#[test]
fn hex_rays_dihedral_invariance_and_exact_contacts() {
    let mut g = hex_grid();
    let mut ray = Vec::with_capacity(32);
    let mut rotated = Vec::with_capacity(32);
    for policy in [HexEdgePolicy::BlockOnTouch, HexEdgePolicy::PassOnTouch] {
        for p in disk(7) {
            raycast_hex_into(&g, ZERO, p, policy, &mut ray).unwrap();
            for k in 0..12 {
                raycast_hex_into(&g, ZERO, transform(p, k), policy, &mut rotated).unwrap();
                assert_eq!(ray.len(), rotated.len());
                for &q in &ray {
                    assert!(
                        rotated.contains(&transform(q, k)),
                        "{p:?}, k={k}, {ray:?}, {rotated:?}"
                    )
                }
            }
        }
        g.set_rect_opaque(c(2, 1), c(2, 1), true).unwrap();
        assert_eq!(
            raycast_hex_into(&g, ZERO, c(6, 1), policy, &mut ray).unwrap(),
            Some(c(2, 1))
        );
        g.set_rect_opaque(c(2, 1), c(2, 1), false).unwrap();
    }
    g.set_rect_opaque(c(1, 0), c(1, 0), true).unwrap();
    assert!(!has_line_of_sight_hex(
        &g,
        ZERO,
        c(1, 1),
        HexEdgePolicy::BlockOnTouch
    ));
    assert!(has_line_of_sight_hex(
        &g,
        ZERO,
        c(1, 1),
        HexEdgePolicy::PassOnTouch
    ));
}

#[test]
fn hex_rays_match_independent_separating_axes() {
    let g = hex_grid();
    let mut ray = Vec::with_capacity(32);
    for goal in disk(7) {
        if goal == ZERO {
            continue;
        }
        // Segment versus hex via the separating axis theorem. Test the
        // three edge normals and the normal to the entire sight line.
        let (u, v) = (goal.x, goal.y);
        let normals = |x: i32, y: i32| [2 * x + y, x + 2 * y, x - y];
        let projections = normals(u, v);
        let extent = projections.iter().map(|i| i.abs()).max().unwrap();
        for policy in [HexEdgePolicy::BlockOnTouch, HexEdgePolicy::PassOnTouch] {
            raycast_hex_into(&g, ZERO, goal, policy, &mut ray).unwrap();
            let le = |a, b| {
                if policy == HexEdgePolicy::BlockOnTouch {
                    a <= b
                } else {
                    a < b
                }
            };
            for p in disk(7) {
                let overlap = normals(p.x, p.y)
                    .into_iter()
                    .zip(projections)
                    .all(|(a, b)| le(a - 1, b.max(0)) && le(b.min(0), a + 1))
                    && le(3 * (p.x * v - p.y * u).abs(), extent);
                assert_eq!(ray.contains(&p), overlap, "{goal:?} {policy:?} {p:?}");
            }
            let along = |p: GridCell| p.x * (2 * u + v) + p.y * (2 * v + u);
            assert!(
                ray.windows(2).all(|w| along(w[0]) <= along(w[1])),
                "{goal:?} {ray:?}"
            );
        }
    }
}
