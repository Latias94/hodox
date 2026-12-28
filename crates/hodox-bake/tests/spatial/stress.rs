use super::*;

fn square(min: f32, max: f32, y: f32) -> [[f32; 3]; 4] {
    [[min, y, min], [max, y, min], [max, y, max], [min, y, max]]
}

fn quad([a, b, c, d]: [[f32; 3]; 4]) -> [[[f32; 3]; 3]; 2] {
    [[a, b, c], [a, c, d]]
}

fn pillar_room(continuous_floor: bool) -> RawSurface3d {
    let floor = square(0., 12., 0.);
    let bottom = square(4.5, 7.5, 0.);
    let top = square(4.5, 7.5, 3.);
    let mut triangles = quad(top).to_vec();
    if continuous_floor {
        triangles.extend(quad(floor));
        triangles.extend(quad(bottom));
    }
    for i in 0..4 {
        let j = (i + 1) % 4;
        triangles.extend(quad([bottom[i], bottom[j], top[j], top[i]]));
        if !continuous_floor {
            triangles.extend(quad([floor[i], floor[j], bottom[j], bottom[i]]));
        }
    }
    RawSurface3d {
        triangles,
        areas: None,
    }
}

#[test]
fn rerecast_64_pillar_excludes_the_ground_and_diverts_the_funnel() {
    let mut s = settings();
    // Rasterizing a two-sided shell alone leaves the floor under the cap.
    // Give the box a solid interior, including in tiles cut through its center.
    s.builder.area_volumes.push(rerecast::ConvexVolume {
        vertices: square(4.5, 7.5, 0.).map(|[x, _, z]| [x, z].into()).to_vec(),
        min_y: 0.,
        max_y: 3.,
        area: rerecast::AreaType::NOT_WALKABLE,
    });
    check_pillar(&pillar_room(true), &s, grid(6.));
}

#[test]
fn rerecast_64_exposed_faces_form_a_hole_inside_one_tile() {
    // The geometry of the solid union has no buried floor or bottom cap.
    // Keep the entire hole inside the center tile, with no blocking volumes.
    check_pillar(
        &pillar_room(false),
        &settings(),
        TileGridSpec::new([2.; 2], 8.),
    );
}

fn check_pillar(room: &RawSurface3d, s: &Bake3dSettings, grid: TileGridSpec) {
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        let bundle = bake(room, s, grid).unwrap();
        let world = mount!(NavWorld3d, bundle);
        let view = world.view();
        let query = view.query();
        let at = |p| query.nearest_surface(p, P::ZERO, filter(s.profile));
        let start = P::new(1.5, 0., 6.);
        let end = P::new(10.5, 0., 6.);
        assert!(at(start).is_some() && at(end).is_some());
        assert!(at(P::new(6., 0., 1.5)).is_some());
        assert!(at(P::new(6., 0., 10.5)).is_some());
        assert!(at(P::new(6., 0., 6.)).is_none());
        let out = route(&world, s.profile, start, end);
        assert!(out.corridor.tiles().count() > 1);
        let mut prev = start;
        for step in out.steps {
            let NavPathStep::Surface(p) = step else {
                panic!("unexpected link")
            };
            assert_eq!(p.y, 0.);
            assert_avoids([prev.x, prev.z], [p.x, p.z], [4.5, 4.5, 7.5, 7.5]);
            prev = p;
        }
        assert_eq!(prev, end);
    }
}

#[test]
fn rerecast_29_empty_degenerate_and_nonfinite_soups() {
    let s = settings();
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        for triangles in [
            vec![],
            vec![[[0.; 3]; 3]],
            vec![[[0.; 3], [1., 0., 1.], [2., 0., 2.]]],
            quad([[0.; 3], [0., 3., 0.], [0., 3., 6.], [0., 0., 6.]]).to_vec(),
        ] {
            let input = RawSurface3d {
                triangles,
                areas: None,
            };
            assert_eq!(
                bake(&input, &s, grid(6.)).unwrap_err(),
                BakeError::EmptySurface
            );
        }
        for v in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let mut input = pillar_room(true);
            input.triangles[0][1][2] = v;
            assert_eq!(
                bake(&input, &s, grid(6.)).unwrap_err(),
                BakeError::InvalidSurface
            );
        }
    }
}

#[test]
fn rerecast_29_subcell_triangle() {
    let s = settings();
    let tiny = RawSurface3d {
        triangles: vec![[[0.; 3], [1e-15, 0., 0.], [0., 0., 1e-15]]],
        areas: None,
    };
    assert_eq!(
        bake_trimesh_3d_to_bundle(&tiny, &s, grid(6.)).unwrap_err(),
        BakeError::InvalidSettings
    );
    assert_eq!(
        bake_tiled_3d_to_bundle(&tiny, &s, grid(6.)).unwrap_err(),
        BakeError::EmptySurface
    );
}

#[test]
fn rerecast_29_large_coordinates_require_local_rasterization() {
    let s = settings();
    // The f32 soup rounds 2^24 + 1 down. The grid and query retain the odd offset.
    let offset = 16_777_217_f64;
    let grid = TileGridSpec::new([offset; 2], 6.);
    let input = RawSurface3d {
        triangles: quad(square(offset as f32, (offset + 12.) as f32, 0.)).to_vec(),
        areas: None,
    };
    assert_eq!(
        bake_trimesh_3d_to_bundle(&input, &s, grid).unwrap_err(),
        BakeError::InvalidSettings
    );
    let bundle = bake_tiled_3d_to_bundle(&input, &s, grid).unwrap();
    let world = mount!(NavWorld3d, bundle);
    let out = route(
        &world,
        s.profile,
        P::new(offset, 0., offset),
        P::new(offset + 9., 0., offset + 9.),
    );
    assert!(out.corridor.tiles().count() > 1);
}
