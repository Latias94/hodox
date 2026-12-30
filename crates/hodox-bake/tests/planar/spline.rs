use super::*;

#[test]
fn sampled_curve_simplifies_canonically_in_either_winding() {
    let mut points: Vec<_> = (0..=64)
        .map(|i| {
            let t = i as f64 / 64.;
            [1. + 8. * t, 1. + 8. * t * (1. - t)]
        })
        .collect();
    points.extend([[9., 8.], [1., 8.], [1., 1.]]);
    let ring = contour_from_closed_polyline(&points, 0.05).unwrap();
    assert!((5..20).contains(&ring.len()));
    points.pop();
    points.rotate_left(13);
    points.reverse();
    assert_eq!(contour_from_closed_polyline(&points, 0.05).unwrap(), ring);
    checked_bundle(&RawSurface2d::from_contour(ring), grid(4.));
}

#[test]
fn crossed_figure_eight_and_fold_union_preserves_both_holes() {
    let points = [
        [1., 1.],
        [9., 9.],
        [1., 9.],
        [9., 1.],
        [1., 1.],
        [1., 1.],
        [-3., 1.],
        [-1., 1.],
    ];
    let domains = domains_from_stroked_polyline(&points, 0.25, 16).unwrap();
    assert_eq!(domains.len(), 10); // Four spans and six distinct caps.
    let source = RawSurface2d::from_domains(domains);
    let mesh = bake_surface_2d(&source).unwrap();
    // The split embeds rounded intersections. Sample the interiors instead
    // of testing an infinitesimal offset from a rounded boundary vertex.
    oracle::verify(&mesh, |t| {
        let p = core::array::from_fn(|i| (t[0][i] + t[1][i] + t[2][i]) / 3.);
        source
            .domains
            .iter()
            .any(|d| {
                d.outer
                    .iter()
                    .zip(d.outer.iter().cycle().skip(1))
                    .all(|(&a, &b)| orient_2d([a, b, p]) >= 0.)
            })
            .then_some(source.default_area)
    });
    let mut edges = std::collections::BTreeSet::new();
    for t in &mesh.triangles {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            edges.insert((a.min(b), a.max(b)));
        }
    }
    // Connected figure eight with two holes has Euler characteristic -1.
    assert_eq!(mesh.vertices.len() + mesh.triangles.len() + 1, edges.len());
    let bundle = bake_surface_2d_to_bundle(&source, grid(4.)).unwrap();
    assert_eq!(bundle, mesh.compile(grid(4.)).unwrap());
    let world = mount_bundle_2d(&bundle).unwrap();
    let view = world.view();
    let query = view.query();
    for (x, y, open) in [
        (5., 3., false),
        (5., 7., false),
        (5., 5., true),
        (5., 9., true),
        (-2., 1., true),
    ] {
        assert_eq!(
            query
                .nearest_surface(P::new(x, y), P::splat(0.01), filter(source.profile))
                .is_some(),
            open
        );
    }
    assert_eq!(
        query.find_path(
            P::new(-2., 1.),
            P::new(5., 9.),
            filter(source.profile),
            WORK,
            &mut QueryScratch::with_capacity(4096, 2048),
            &mut PathOutput2d::with_capacity(1024)
        ),
        SearchOutcome::Complete
    );
}

#[test]
fn degenerate_samples_and_settings_fail_before_arrangement() {
    let crossed = [[0., 0.], [2., 2.], [2., 0.], [0., 2.]];
    assert_eq!(
        contour_from_closed_polyline(&crossed, 10.),
        Err(BakeError::InvalidConstraint)
    );
    for bad in [f64::NAN, f64::INFINITY, -1.] {
        assert!(contour_from_closed_polyline(&crossed, bad).is_err());
        assert!(domains_from_stroked_polyline(&crossed, bad, 8).is_err());
    }
    for bad in [vec![], vec![[0.; 2]; 3], vec![[0., 0.], [f64::NAN, 0.]]] {
        assert!(contour_from_closed_polyline(&bad, 0.).is_err());
        assert!(domains_from_stroked_polyline(&bad, 1., 8).is_err());
    }
    assert!(domains_from_stroked_polyline(&crossed, 1., 2).is_err());
    assert_eq!(
        domains_from_stroked_polyline(&crossed, 1., usize::MAX),
        Err(BakeError::BudgetExceeded)
    );
}

#[test]
fn strokes_support_round_joins_at_common_sampling_rates() {
    for sides in [6, 8, 12, 16, 24] {
        for points in [
            [[0., 0.], [4., 4.], [0., 4.], [4., 0.], [0., 0.]],
            [[0., 0.], [3., 0.], [3., 0.25], [0., 0.25], [0., 2.]],
        ] {
            let domains = domains_from_stroked_polyline(&points, 0.25, sides).unwrap();
            let surface = RawSurface2d::from_domains(domains);
            let bundle = bake_surface_2d_to_bundle(&surface, grid(2.))
                .unwrap_or_else(|e| panic!("{sides} {points:?} {e:?}"));
            mount_bundle_2d(&bundle).unwrap();
        }
    }
}

#[test]
fn folded_diagonal_bakes_as_one_straight_span() {
    let path = [[0., 0.], [4., 4.], [8., 8.], [0., 0.]];
    let domains = domains_from_stroked_polyline(&path, 0.3, 16).unwrap();
    assert_eq!(domains.len(), 4);
    let mesh = bake_surface_2d(&RawSurface2d::from_domains(domains)).unwrap();
    assert!(!mesh.triangles.is_empty());
    let repeated = [[0., 0.], [8., 8.], [0., 0.], [4., 4.], [8., 8.]];
    let pieces = domains_from_stroked_polyline(&repeated, 0.3, 16).unwrap();
    assert_eq!(
        bake_surface_2d(&RawSurface2d::from_domains(pieces)).unwrap(),
        mesh
    );
}

#[test]
fn simplification_preserves_true_sub_ulp_deviation() {
    let points = [
        [0., 0.],
        [1., 0.30000000000000004],
        [10., 3.],
        [10., 10.],
        [0., 10.],
    ];
    let ring = contour_from_closed_polyline(&points, 1e-18).unwrap();
    assert!(ring.contains(&points[1]));
    assert_eq!(ring.len(), points.len());
    assert_eq!(
        contour_from_closed_polyline(&points, 1e-15).unwrap().len(),
        4
    );
}
