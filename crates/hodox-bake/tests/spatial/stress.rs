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
    s.area_volumes.push(AreaVolume3d {
        vertices: square(4.5, 7.5, 0.)
            .map(|[x, _, z]| [f64::from(x), f64::from(z)])
            .to_vec(),
        min_y: 0.,
        max_y: 3.,
        modifier: AreaModifier3d::Block,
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
        let world = mount_bundle_3d(&bundle).unwrap();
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
        assert!(out.corridor.tile_keys().count() > 1);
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
    let world = mount_bundle_3d(&bundle).unwrap();
    let out = route(
        &world,
        s.profile,
        P::new(offset, 0., offset),
        P::new(offset + 9., 0., offset + 9.),
    );
    assert!(out.corridor.tile_keys().count() > 1);
}

fn strip(x: f32, end: f32, y: f32) -> [[[f32; 3]; 3]; 2] {
    quad([[x, y, 0.], [end, y, 0.], [end, y, 12.], [x, y, 12.]])
}

fn wall(height: f32) -> [[[f32; 3]; 3]; 2] {
    quad([
        [6., 0., 0.],
        [6., height, 0.],
        [6., height, 12.],
        [6., 0., 12.],
    ])
}

#[test]
fn recast_232_triangle_permutation_produces_identical_bundle() {
    // The wall bridges the two tagged spans. Its top is within one climb
    // of the curb but more than one climb above the high-priority floor.
    let triangles: Vec<_> = strip(0., 12., 0.)
        .into_iter()
        .chain(strip(5., 7., 0.375))
        .chain(wall(0.6875))
        .collect();
    let s = settings();
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        let bytes = |order: [usize; 6]| {
            let soup = RawSurface3d {
                triangles: order.map(|i| triangles[i]).to_vec(),
                areas: Some(order.map(|i| area(7 - (i / 2) as u8)).to_vec()),
            };
            bake(&soup, &s, grid(6.)).unwrap().encode().unwrap()
        };
        let expected = bytes([0, 1, 2, 3, 4, 5]);
        assert_eq!(&expected[..8], b"HODXBN\x01\0");
        assert!(bytes([5, 4, 3, 2, 1, 0]) == expected);
        assert!(bytes([4, 0, 3, 1, 5, 2]) == expected);
    }
}

fn check_crossing(world: &NavWorld3d, s: &Bake3dSettings, open: bool) {
    let view = world.view();
    let query = view.query();
    let [a, b] = [2., 10.].map(|x| P::new(x, 0., 6.));
    for p in [a, b] {
        assert!(
            query
                .nearest_surface(p, P::ZERO, filter(s.profile))
                .is_some()
        );
    }
    if open {
        route(world, s.profile, a, b);
        route(world, s.profile, b, a);
    } else {
        assert!(
            query
                .nearest_surface(P::new(6., 0., 6.), P::ZERO, filter(s.profile))
                .is_none()
        );
        assert_eq!(
            query.find_path(
                a,
                b,
                filter(s.profile),
                WORK,
                &mut QueryScratch::with_capacity(2048, 512),
                &mut PathOutput3d::with_capacity(512)
            ),
            SearchOutcome::Unreachable
        );
    }
}

#[test]
fn recast_626_780_low_ceiling_overhang_blocks_low_clearance_and_keeps_headroom() {
    let s = settings();
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        for (y, open) in [(1.25, false), (2.25, true)] {
            let soup = RawSurface3d {
                triangles: strip(0., 12., 0.)
                    .into_iter()
                    .chain(strip(4., 8., y))
                    .collect(),
                areas: None,
            };
            let world = mount_bundle_3d(&bake(&soup, &s, grid(6.)).unwrap()).unwrap();
            check_crossing(&world, &s, open);
        }
    }
}

#[test]
fn recast_650_zero_detail_sample_dist_and_degenerate_art_triangles() {
    let mut s = settings();
    s.detail_sample_dist = 0.;
    let clean = RawSurface3d {
        triangles: strip(0., 12., 0.).to_vec(),
        areas: Some(vec![area(7); 2]),
    };
    let mut soup = clean.clone();
    soup.triangles
        .insert(0, [[0.; 3], [0., 10000., 0.], [0., 10000., 0.]]);
    soup.triangles
        .insert(2, [[0.; 3], [6., 3., 6.], [12., 6., 12.]]);
    soup.areas = Some(vec![area(1), area(7), area(2), area(7)]);
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        let bundle = bake(&soup, &s, grid(6.)).unwrap();
        assert_eq!(
            bundle.encode().unwrap(),
            bake(&clean, &s, grid(6.)).unwrap().encode().unwrap()
        );
        check_crossing(&mount_bundle_3d(&bundle).unwrap(), &s, true);
    }
}

#[test]
fn recast_594_rerecast_67_vertical_height_overflow_rejected() {
    let s = settings();
    let soup = RawSurface3d {
        triangles: strip(0., 12., 0.)
            .into_iter()
            .chain(wall(65001. / 16.))
            .collect(),
        areas: None,
    };
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        assert_eq!(
            bake(&soup, &s, grid(6.)).unwrap_err(),
            BakeError::InvalidSettings
        );
    }
}

#[test]
fn rerecast_77_tiled_flush_borders_micro_gap_and_thin_wall() {
    let s = settings();
    assert_eq!(s.wall_clearance, WallClearanceConvention::ErodedAgentCenter);
    for gap in [0., 0.01] {
        let mut soup = RawSurface3d::default();
        for x in [0., 6.] {
            for z in [0., 6.] {
                soup.triangles.extend(quad(
                    square(gap, 6. - gap, 0.).map(|[u, y, v]| [x + u, y, z + v]),
                ));
            }
        }
        for blocked in [false, true] {
            if blocked {
                soup.triangles.extend(wall(3.));
            }
            let world =
                mount_bundle_3d(&bake_tiled_3d_to_bundle(&soup, &s, grid(6.)).unwrap()).unwrap();
            check_crossing(&world, &s, !blocked);
            for x in [2., 10.] {
                let [a, b] = [2., 10.].map(|z| P::new(x, 0., z));
                for (from, to) in [(a, b), (b, a)] {
                    route(&world, s.profile, from, to);
                }
            }
        }
    }
}

#[path = "incremental.rs"]
mod incremental;
