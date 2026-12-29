use super::*;
use AreaModifier3d::{Area, Block};

fn floor(x: f32, x1: f32, z: f32, z1: f32, y: f32) -> [[[f32; 3]; 3]; 2] {
    let [a, b, c, d] = [[x, y, z], [x1, y, z], [x1, y, z1], [x, y, z1]];
    [[a, b, c], [a, c, d]]
}

fn room() -> RawSurface3d {
    RawSurface3d {
        triangles: floor(0., 12., 0., 8., 0.).to_vec(),
        areas: None,
    }
}

fn volume(x: f64, x1: f64, z: f64, z1: f64, modifier: AreaModifier3d) -> AreaVolume3d {
    AreaVolume3d {
        vertices: vec![[x, z], [x1, z], [x1, z1], [x, z1]],
        min_y: -1.,
        max_y: 1.,
        modifier,
    }
}

fn path(world: &NavWorld3d, p: AgentProfile, a: P, b: P) -> SearchOutcome {
    world.view().query().find_path(
        a,
        b,
        filter(p),
        WORK,
        &mut QueryScratch::with_capacity(4096, 2048),
        &mut PathOutput3d::with_capacity(1024),
    )
}

#[test]
fn blocking_volumes_close_channels_up_to_one_diameter() {
    let mut s = settings();
    s.max_simplification_error = 0.;
    let diameter = 2. * s.profile.radius();
    for (width, expected) in [
        (diameter - 0.125, SearchOutcome::Unreachable),
        (diameter, SearchOutcome::Unreachable),
        (diameter + 0.5, SearchOutcome::Complete),
    ] {
        s.area_volumes = vec![
            volume(5., 7., 0., 3.75, Block),
            volume(5., 7., 3.75 + width, 8., Block),
            volume(0., 12., 0., 8., Area(area(1))),
            volume(0., 12., 0., 8., Area(area(3))),
        ];
        for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
            let b = bake(&room(), &s, grid(6.)).unwrap();
            assert!(
                b.tiles
                    .values()
                    .flat_map(|t| &t.areas)
                    .all(|&a| a == area(3))
            );
            let w = mount_bundle_3d(&b).unwrap();
            assert_eq!(
                path(&w, s.profile, P::new(2., 0., 4.), P::new(10., 0., 4.)),
                expected,
                "width {width}"
            );
        }
    }
}

#[test]
fn tiny_positive_slope_limit_accepts_horizontal_floor() {
    let mut s = settings();
    s.profile = AgentProfile::new(0.25, 1.75, 0.5, 1e-5).unwrap();
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        let b = bake(&room(), &s, grid(6.)).unwrap();
        let w = mount_bundle_3d(&b).unwrap();
        route(&w, s.profile, P::new(2., 0., 4.), P::new(10., 0., 4.));
    }
}

#[test]
fn volume_and_mesh_share_the_odd_tile_origin() {
    let input = RawSurface3d {
        triangles: floor(16_777_216., 16_777_228., 0., 8., 0.).to_vec(),
        areas: None,
    };
    let g = TileGridSpec {
        origin: [16_777_217., 0.],
        tile_size: 8.,
    };
    let mut s = settings();
    s.area_volumes = vec![volume(16_777_220., 16_777_222., 0., 8., Block)];
    let b = bake_tiled_3d_to_bundle(&input, &s, g).unwrap();
    let w = mount_bundle_3d(&b).unwrap();
    let view = w.view();
    let surface = |x| {
        view.query()
            .nearest_surface(P::new(x, 0., 4.), P::new(0., 0.1, 0.), filter(s.profile))
    };
    for x in [16_777_220., 16_777_220.5, 16_777_221.5, 16_777_222.] {
        assert!(surface(x).is_none(), "x={x}");
    }
    for x in [16_777_219.5, 16_777_222.5] {
        assert!(surface(x).is_some());
        route(&w, s.profile, P::new(x, 0., 1.), P::new(x, 0., 7.));
    }
    assert_eq!(
        path(
            &w,
            s.profile,
            P::new(16_777_219., 0., 4.),
            P::new(16_777_224., 0., 4.)
        ),
        SearchOutcome::Unreachable
    );
}

#[test]
fn reciprocal_height_knots_survive_simplified_tile_edges() {
    let mut s = settings();
    s.detail_sample_dist = 0.;
    // A step occupies only the middle of the higher-coordinate tile's
    // boundary. Rotate the fixture to exercise reversed owner winding.
    for rotate in [false, true] {
        let mut input = room();
        input.triangles.extend(floor(6., 10., 2., 3., 0.25));
        if rotate {
            for p in input.triangles.iter_mut().flatten() {
                p.swap(0, 2);
            }
        }
        let b = bake_tiled_3d_to_bundle(&input, &s, grid(6.)).unwrap();
        let bytes = b.encode().unwrap();
        let decoded = CookedBundle3d::decode(&bytes).unwrap();
        assert_eq!(decoded, b);
        assert_eq!(decoded.encode().unwrap(), bytes);
        let seam = decoded
            .seams
            .values()
            .find(|s| {
                let out = &s.seam.outgoing;
                let inc = &s.seam.incoming;
                out.height(0.) == inc.height(0.)
                    && out.height(1.) == inc.height(1.)
                    && inc.height(0.) == inc.height(1.)
                    && inc
                        .knots()
                        .iter()
                        .any(|&(t, y)| y - out.height(t).unwrap() > 0.125)
            })
            .expect("an interior step on the incoming side");
        let tile = &decoded.tiles[&seam.tile_a];
        let t = tile.triangles[seam.edge_a.0 as usize];
        let k = if rotate { 0 } else { 2 };
        let [lo, hi] =
            [0, 1].map(|i| tile.vertices[t[(seam.edge_a.1 as usize + i) % 3] as usize][k]);
        let mid = (2.5 - lo) / (hi - lo);
        assert_eq!(seam.seam.incoming.height(mid), Some(0.25));
        assert_eq!(seam.seam.outgoing.height(mid), Some(0.));
    }
}

#[test]
fn v19_overlapping_tags_include_zero_and_never_reopen_blocks() {
    let mut s = settings();
    s.area_volumes = vec![
        volume(0., 12., 0., 8., Area(area(1))),
        volume(4., 12., 0., 8., Area(area(63))),
        volume(9., 10., 0., 8., Block),
        volume(8., 12., 0., 8., Area(area(0))),
    ];
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        let world = mount_bundle_3d(&bake(&room(), &s, grid(6.)).unwrap()).unwrap();
        for (x, expected) in [(2., Some(1)), (7., Some(63)), (9.5, None), (11., Some(0))] {
            let hit =
                world
                    .view()
                    .query()
                    .nearest_surface(P::new(x, 0., 4.), P::ZERO, filter(s.profile));
            assert_eq!(hit.map(|p| p.area), expected.map(area));
        }
    }
}

#[test]
fn fractional_volume_edges_survive_large_world_translation() {
    let base = 16_777_216.;
    let mut s = settings();
    s.area_volumes
        .push(volume(base + 4.25, base + 4.75, 0., 8., Area(area(63))));
    let input = RawSurface3d {
        triangles: floor(base as f32, (base + 12.) as f32, 0., 8., 0.).to_vec(),
        areas: None,
    };
    let b = bake_tiled_3d_to_bundle(&input, &s, TileGridSpec::new([base + 1., 0.], 6.)).unwrap();
    let world = mount_bundle_3d(&b).unwrap();
    for (x, expected) in [(4., 0), (4.5, 63), (5., 0)] {
        let p = P::new(base + x, 0., 3.);
        assert_eq!(
            world
                .view()
                .query()
                .nearest_surface(p, P::ZERO, filter(s.profile))
                .unwrap()
                .area,
            area(expected)
        );
    }
}
