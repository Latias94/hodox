use super::*;
use hodox_cook::{RawMesh2d, mount_bundle_2d};

fn measure(mesh: &RawMesh2d, id: u8) -> f64 {
    mesh.triangles
        .iter()
        .zip(&mesh.areas)
        .filter(|&(_, &a)| a == area(id))
        .map(|(&t, _)| orient_2d(t.map(|v| mesh.vertices[v as usize])) * 0.5)
        .sum()
}

fn route(bundle: &CookedBundle2d, from: [f64; 2], to: [f64; 2]) -> SearchOutcome {
    let world = mount_bundle_2d(bundle).unwrap();
    world.view().query().find_path(
        P::from_array(from),
        P::from_array(to),
        filter(bundle.profiles[0].profile),
        WORK,
        &mut QueryScratch::with_capacity(4096, 2048),
        &mut PathOutput2d::with_capacity(1024),
    )
}

#[test]
fn nested_domains_restore_islands_at_arbitrary_depth() {
    let ring = |d: f64| rect(d, d, 20. - 2. * d, 20. - 2. * d);
    let mut input = RawSurface2d::from_domains(vec![
        WalkableDomain2d::new(ring(0.)).with_holes(vec![ring(1.)]),
        WalkableDomain2d::new(ring(2.)).with_holes(vec![ring(3.)]),
        WalkableDomain2d::new(ring(4.)).with_holes(vec![ring(5.)]),
        WalkableDomain2d::new(ring(6.)),
    ]);
    assert_eq!(input.profile, AgentProfile::humanoid_default());
    let mesh = checked_surface(&input);
    assert_eq!(measure(&mesh, 0), 244.);
    input.domains.reverse();
    assert_eq!(mesh, checked_surface(&input));
    let bundle = checked_bundle(&input, grid(5.));
    for x in [0.5, 2.5, 4.5] {
        assert_eq!(
            route(&bundle, [x, 10.], [x + 2., 10.]),
            SearchOutcome::Unreachable
        );
    }
    assert_eq!(
        route(&bundle, [7., 10.], [13., 10.]),
        SearchOutcome::Complete
    );
}

#[test]
fn local_holes_and_global_obstacles_each_form_unions() {
    let diamond = |x: f64| vec![[x, 2.], [x + 3., 5.], [x, 8.], [x - 3., 5.]];
    for (cuts, excluded) in [
        (
            vec![
                rect(1., 1., 4., 4.),
                rect(3., 3., 4., 4.),
                rect(7., 3., 1., 4.),
            ],
            32.,
        ),
        (vec![diamond(4.), diamond(6.), diamond(4.)], 28.),
    ] {
        let mut local = RawSurface2d::from_contour(rect(0., 0., 10., 10.));
        local.domains[0].holes = cuts.clone();
        assert_eq!(measure(&checked_surface(&local), 0), 100. - excluded);
        // An overlapping domain fills all local holes, including their overlap.
        local
            .domains
            .push(WalkableDomain2d::new(rect(1., 1., 8., 8.)));
        assert_eq!(measure(&checked_surface(&local), 0), 100.);
        local.obstacles = cuts;
        let mesh = checked_surface(&local);
        assert_eq!(measure(&mesh, 0), 100. - excluded);
        local.domains[0].holes.clear();
        local.obstacles.reverse();
        assert_eq!(mesh, checked_surface(&local));
        checked_bundle(&local, grid(10.));
    }
}

#[test]
fn region_priority_then_later_ordinal_clips_to_walkable_faces() {
    let region = |contour, id, priority| AreaRegion2d {
        contour,
        area: area(id),
        priority,
    };
    let mut input = RawSurface2d::from_contour(rect(0., 0., 8., 6.));
    input.obstacles.push(rect(3., 2., 2., 2.));
    input.regions = vec![
        region(rect(1., 1., 6., 4.), 3, 5),
        region(rect(-2., -1., 7., 8.), 1, -2),
        region(rect(2., -1., 8., 8.), 2, -2),
        region(rect(10., 10., 1., 1.), 4, i32::MAX),
    ];
    let mesh = checked_surface(&input);
    assert_eq!(
        [1, 2, 3, 4].map(|id| measure(&mesh, id)),
        [8., 16., 20., 0.]
    );
    input.regions.swap(1, 2);
    let swapped = checked_surface(&input);
    assert_eq!(
        [1, 2, 3, 4].map(|id| measure(&swapped, id)),
        [14., 10., 20., 0.]
    );
    assert_eq!(mesh.triangles, swapped.triangles);
    assert_eq!(mesh.vertices, swapped.vertices);
    checked_bundle(&input, grid(2.));
}

#[test]
fn collinear_partial_edges_connect_across_windings_and_closing_vertices() {
    let mut input = RawSurface2d::from_domains(vec![
        WalkableDomain2d::new(vec![[-0., 0.], [4., 0.], [4., 2.], [4., 4.], [0., 4.]]),
        WalkableDomain2d::new(rect(4., 1., 2., 2.)),
        WalkableDomain2d::new(rect(5., 1., 2., 2.)),
    ]);
    let expected = checked_surface(&input);
    assert_eq!(measure(&expected, 0), 22.);
    for d in &mut input.domains {
        d.outer.reverse();
        d.outer.rotate_left(1);
        d.outer.push(d.outer[0]);
    }
    input.domains.reverse();
    assert_eq!(checked_surface(&input), expected);
    let bundle = checked_bundle(&input, grid(2.));
    assert_eq!(route(&bundle, [1., 2.], [6.5, 2.]), SearchOutcome::Complete);
    let ring = &mut input.domains[0].outer;
    ring.push(ring[0]);
    assert_eq!(bake_surface_2d(&input), Err(BakeError::InvalidSurface));
}

#[test]
fn corner_contacts_have_separate_fans_and_no_route_even_within_one_tile() {
    let diagonal = RawSurface2d::from_domains(vec![
        WalkableDomain2d::new(rect(0., 0., 3., 3.)),
        WalkableDomain2d::new(rect(3., 3., 3., 3.)),
    ]);
    let mut pinched = RawSurface2d::from_contour(rect(0., 0., 6., 6.));
    pinched.domains[0]
        .holes
        .push(vec![[0., 0.], [4., 2.], [6., 6.], [2., 4.]]);
    let mut touching_holes = RawSurface2d::from_contour(rect(0., 0., 6., 6.));
    touching_holes.domains[0].holes = vec![rect(0., 0., 3., 3.), rect(3., 3., 3., 3.)];
    for (input, contact, start, end) in [
        (diagonal, [3., 3.], [1., 1.], [5., 5.]),
        (pinched, [0., 0.], [1., 5.], [5., 1.]),
        (touching_holes, [3., 3.], [1., 5.], [5., 1.]),
    ] {
        let mesh = checked_surface(&input);
        assert_eq!(mesh.vertices.iter().filter(|&&p| p == contact).count(), 2);
        for size in [6., 3.] {
            let bundle = checked_bundle(&input, grid(size));
            assert_eq!(route(&bundle, start, end), SearchOutcome::Unreachable);
        }
    }
}

#[test]
fn distinct_exact_crossings_cannot_round_to_the_same_vertex() {
    let mut input = RawSurface2d::from_contour(rect(1., 0., 3., 3.));
    // The sloping edge hits x=1 at y=1+epsilon/3, just above the first cut.
    input.obstacles.push(rect(0., 0., 2., 1.));
    input
        .obstacles
        .push(vec![[0., 1.], [3., 1. + f64::EPSILON], [3., 2.]]);
    assert_eq!(bake_surface_2d(&input), Err(BakeError::PrecisionLoss));
}

#[test]
fn fully_subtracted_domains_are_empty() {
    let mut input = RawSurface2d::from_contour(rect(0., 0., 2., 2.));
    input.obstacles = vec![rect(-1., 0., 2., 2.), rect(1., 0., 2., 2.)];
    assert_eq!(bake_surface_2d(&input), Err(BakeError::EmptySurface));
    assert_eq!(
        bake_surface_2d(&RawSurface2d::default()),
        Err(BakeError::EmptySurface)
    );
}

#[test]
fn rectangular_cells_mount_with_area_labels_and_orthogonal_connectivity() {
    let cells = [
        Some(area(1)),
        Some(area(2)),
        None,
        None,
        None,
        Some(area(3)),
    ];
    let mut map = Tilemap2d::from_area_grid_rect(3, 2, [1.5, 0.75], cells, None);
    assert_eq!(map.profile, AgentProfile::humanoid_default());
    assert_eq!(
        Tilemap2d::from_area_grid(3, 2, 1., cells, None).cell_size,
        [1.; 2]
    );
    let mesh = checked_grid(&map).unwrap();
    assert_eq!([1, 2, 3].map(|id| measure(&mesh, id)), [1.125; 3]);
    assert_eq!(
        mesh.vertices.iter().filter(|&&p| p == [3., 0.75]).count(),
        2
    );
    let bundle = bake_tilemap_2d_to_bundle(&map, grid(1.5)).unwrap();
    assert_eq!(
        route(&bundle, [0.75, 0.375], [2.25, 0.375]),
        SearchOutcome::Complete
    );
    assert_eq!(
        route(&bundle, [0.75, 0.375], [3.75, 1.125]),
        SearchOutcome::Unreachable
    );
    let mask = cells.map(|a| a.is_some());
    let boolean = Tilemap2d::from_bool_grid_rect(3, 2, map.cell_size, &mask, None);
    assert_eq!(checked_grid(&boolean).unwrap().vertices, mesh.vertices);
    assert_eq!(mesh.compile(grid(1.5)).unwrap(), bundle);
    for axis in 0..2 {
        for invalid in [0., -1., f64::INFINITY, f64::NAN] {
            map.cell_size = [1.5, 0.75];
            map.cell_size[axis] = invalid;
            assert_eq!(checked_grid(&map), Err(BakeError::InvalidSurface));
        }
        map.cell_size = [3.; 2];
        map.origin = [0.; 2];
        map.origin[axis] = 2f64.powi(53);
        assert_eq!(checked_grid(&map), Err(BakeError::InvalidSettings));
        map.origin = [0.; 2];
    }
}

#[test]
fn rational_crossings_match_the_once_rounded_boundary() {
    let mut input = RawSurface2d::from_contour(rect(1., 0., 1., 3.));
    input.regions.push(AreaRegion2d {
        contour: vec![[0., 1.], [3., 2.], [3., 4.], [0., 4.]],
        area: area(7),
        priority: 0,
    });
    // Symbolic probes at rounded corners must use the embedded boundary.
    // Supply both intersections analytically so the oracle needs no splitter.
    let mut embedded = input.clone();
    embedded.regions[0]
        .contour
        .splice(1..1, [[1., 4. / 3.], [2., 5. / 3.]]);
    let expected = checked_surface(&embedded);
    assert_eq!(measure(&expected, 7), 1.5);
    assert_eq!(bake_surface_2d(&input).unwrap(), expected);
}
