//! Constrained triangulation regressions for spade #96, #111 and #134.
use super::*;

#[test]
fn boolean_cells_preserve_row_order_and_use_solid_walls() {
    let profile = RawSurface2d::default().profile;
    let map = Tilemap2d::from_bool_grid(2, 2, 0.5, &[true, false, true, true], profile);
    assert_eq!(map.origin, [0.; 2]);
    assert_eq!(
        map.cells,
        [Some(area(0)), None, Some(area(0)), Some(area(0))]
    );
    let mesh = checked_grid(&map).unwrap();
    assert_eq!(mesh.profile, profile);
    assert_eq!(mesh.areas, [area(0); 6]);
    assert_eq!(mesh.area_costs, [1.; AREA_COUNT]);
    assert_eq!(mesh.wall_clearance, WallClearanceConvention::SolidBoundary);
    let short = Tilemap2d::from_bool_grid(2, 2, 0.5, &[true], profile);
    assert_eq!(checked_grid(&short), Err(BakeError::InvalidSurface));
}

fn square() -> RawSurface2d {
    RawSurface2d::from_contour(rect(0., 0., 8., 8.))
}

#[test]
fn invalid_rings_are_rejected_before_constraint_insertion() {
    for coordinate in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut input = square();
        input.domains[0].outer[2][0] = coordinate;
        assert_eq!(bake_surface_2d(&input), Err(BakeError::InvalidSurface));
    }
    let mut duplicate = square();
    let ring = &mut duplicate.domains[0].outer;
    ring.insert(2, ring[1]);
    assert_eq!(bake_surface_2d(&duplicate), Err(BakeError::InvalidSurface));
    let mut flat = square();
    flat.domains[0].outer = [0., 1., 2.].map(|x| [x, 1.]).to_vec();
    assert_eq!(bake_surface_2d(&flat), Err(BakeError::InvalidConstraint));

    for hole in [
        vec![[0., 0.], [4., 0.], [2., 0.], [3., 4.]],
        vec![[0., 0.], [4., 4.], [0., 4.], [4., 0.]],
        vec![[0., 0.], [4., 0.], [4., 4.], [2., 0.], [0., 4.]],
    ] {
        let mut input = square();
        input.domains[0].holes.push(hole);
        assert_eq!(bake_surface_2d(&input), Err(BakeError::InvalidConstraint));
    }
}

#[test]
fn holes_can_meet_the_outer_ring_at_a_point_or_along_an_edge() {
    for hole in [rect(0., 2., 2., 2.), vec![[0., 3.], [2., 2.], [2., 4.]]] {
        let mut input = square();
        input.domains[0].holes.push(hole);
        checked_bundle(&input, grid(8.));
    }
}

#[track_caller]
fn check_room(input: RawSurface2d, area: f64, start: P, end: P, blocked: &[[f64; 4]]) {
    let bundle = checked_bundle(&input, grid(8.));
    let world = mount_bundle_2d(&bundle).unwrap();
    let view = world.view();
    let total = view
        .tiles()
        .values()
        .flat_map(|t| t.triangle_areas())
        .sum::<f64>();
    assert_eq!(total, area);
    let q = view.query();
    let f = filter(input.profile);
    for &[x, y, x1, y1] in blocked {
        let center = P::new(x.midpoint(x1), y.midpoint(y1));
        assert!(q.nearest_surface(center, P::ZERO, f).is_none());
    }
    let mut out = PathOutput2d::with_capacity(256);
    let mut scratch = QueryScratch::with_capacity(512, 256);
    assert_eq!(
        q.find_path(start, end, f, WORK, &mut scratch, &mut out),
        SearchOutcome::Complete
    );
    let mut prev = start;
    for step in out.steps {
        let NavPathStep::Surface(p) = step else {
            panic!("unexpected link")
        };
        for &bounds in blocked {
            assert_avoids([prev.x, prev.y], [p.x, p.y], bounds);
        }
        prev = p;
    }
    assert_eq!(prev, end);
}

#[test]
fn near_collinear_edge_and_almost_touching_hole_keep_exact_area() {
    // Dyadic coordinates make the missing triangle and the narrow gap measurable.
    let gap = 1. / (1_u64 << 40) as f64;
    let mut bent = square();
    bent.domains[0].outer.insert(1, [4., gap]);
    check_room(bent, 64. - 4. * gap, P::new(1., 1.), P::new(7., 7.), &[]);

    let mut narrow = square();
    narrow.domains[0].holes.push(rect(gap, 3., 2. - gap, 2.));
    check_room(
        narrow,
        60. + 2. * gap,
        P::new(1., 1.),
        P::new(1., 7.),
        &[[gap, 3., 2., 5.]],
    );
}

#[test]
fn concave_and_multi_hole_rooms_keep_their_exclusions() {
    let mut elbow = square();
    elbow.domains[0].outer = [(0., 0.), (8., 0.), (8., 2.), (2., 2.), (2., 8.), (0., 8.)]
        .map(|(x, y)| [x, y])
        .to_vec();
    check_room(
        elbow,
        28.,
        P::new(7., 1.),
        P::new(1., 7.),
        &[[2., 2., 8., 8.]],
    );
    let mut room = square();
    room.domains[0].holes = vec![rect(2., 1., 1., 5.), rect(5., 2., 1., 5.)];
    check_room(
        room,
        54.,
        P::new(1., 4.),
        P::new(7., 4.),
        &[[2., 1., 3., 6.], [5., 2., 6., 7.]],
    );
}

#[test]
fn monotone_but_distorted_cell_widths_are_invalid() {
    let mut map = Tilemap2d::from_bool_grid(2, 1, 3., &[true; 2], AgentProfile::humanoid_default());
    map.origin[0] = 2f64.powi(53);
    assert_eq!(checked_grid(&map), Err(BakeError::InvalidSettings));
}

#[test]
fn cocircular_square_keeps_its_diagonal_across_zero() {
    let bake = |offset: f64, order: [usize; 3], rotation: usize, swap: bool| {
        let mut square = rect(offset, offset, 4., 4.);
        square.rotate_left(rotation);
        if swap {
            square.reverse();
        }
        let points = [[5., 0.], [6., 0.], [5., 1.]];
        let mut triangle = order
            .map(|i| [offset + points[i][0], offset + points[i][1]])
            .to_vec();
        if swap {
            core::mem::swap(&mut square, &mut triangle);
        }
        let mut mesh = checked_surface(&RawSurface2d::from_domains(vec![
            WalkableDomain2d::new(square),
            WalkableDomain2d::new(triangle),
        ]));
        for value in mesh.vertices.iter_mut().flatten() {
            *value -= offset;
        }
        mesh
    };
    let expected = bake(0., PERMUTATIONS[0], 0, false);
    assert_eq!(expected.triangles.len(), 3);
    for offset in [0., -6.] {
        for order in PERMUTATIONS {
            for rotation in 0..4 {
                for swap in [false, true] {
                    assert_eq!(bake(offset, order, rotation, swap), expected);
                }
            }
        }
    }
}
