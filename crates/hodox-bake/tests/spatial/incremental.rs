//! ADR-0011 job ordering, voxel frames and full-cook parity.
use super::*;
use hodox_cook::hodox::spatial::Aabb;

struct Obstacle(Aabb<3>);
impl VoxelObstacle3d for Obstacle {
    fn bounds(&self) -> Aabb<3> {
        self.0
    }
    fn intersects_box(&self, bounds: Aabb<3>) -> bool {
        self.0.overlaps(bounds.min, bounds.max)
    }
}

fn platform(y: f32) -> RawSurface3d {
    RawSurface3d {
        triangles: quad(square(0., 6., y)).to_vec(),
        areas: None,
    }
}

#[test]
fn v16_ramp_with_different_vertical_frames_preserves_both_height_channels() {
    let mut ramp = RawSurface3d {
        triangles: quad([[0., 0., 0.], [12., 3., 0.], [12., 3., 6.], [0., 0., 6.]]).to_vec(),
        areas: None,
    };
    let s = settings();
    let bake = |r: &RawSurface3d| bake_tiled_3d_to_bundle(r, &s, grid(6.)).unwrap();
    let baseline = bake(&ramp);
    // Only the lower-coordinate tile sees this platform, even with padding.
    ramp.triangles.extend(quad(square(1., 4., -100.)));
    let b = bake(&ramp);
    assert!(!b.seams.is_empty());
    let profiles = |bundle: &CookedBundle3d| {
        bundle
            .seams
            .values()
            .map(|v| {
                (
                    v.seam.outgoing.knots().to_vec(),
                    v.seam.incoming.knots().to_vec(),
                )
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(profiles(&b), profiles(&baseline));
    assert!(b.seams.values().any(|s| {
        s.seam
            .outgoing
            .knots()
            .iter()
            .any(|&(t, y)| y == 1.4375 && s.seam.incoming.height(t) == Some(1.5))
    }));
    let world = mount!(NavWorld3d, b);
    let [a, b] = [P::new(2., 0.5, 3.), P::new(10., 2.5, 3.)];
    route(&world, s.profile, a, b);
    route(&world, s.profile, b, a);
}

#[test]
fn v17_same_local_spans_on_distinct_world_floors_do_not_weld() {
    // Remove opposite stories independently. Each job sees a continuous floor
    // through its padding, but the two products have no common sheet.
    let source = RawSurface3d {
        triangles: strip(0., 12., 0.)
            .into_iter()
            .chain(strip(0., 12., 4.))
            .chain(quad(square(1., 4., -4.)))
            .collect(),
        areas: None,
    };
    let baker = TiledBaker3d::from_soup(&source, settings(), grid(6.)).unwrap();
    let mut build = TiledBuild3d::new(&baker);
    for (x, y) in [(0, 4.), (1, 0.)] {
        let obstacle = Obstacle(Aabb {
            min: [0., y, 0.],
            max: [12., y + 1., 12.],
        });
        let result = baker.bake_tile(TileCoord(x, 0), 1, &[&obstacle]).unwrap();
        assert!(result.product.is_some());
        build.replace(result).unwrap();
    }
    let b = build.compile().unwrap().unwrap();
    assert_eq!(b.tiles.len(), 2);
    assert!(b.seams.is_empty());
}

#[test]
fn v18_empty_results_advance_revision_and_cannot_displace_newer_jobs() {
    let source = platform(0.);
    let baker = TiledBaker3d::from_soup(&source, settings(), grid(6.)).unwrap();
    let coord = TileCoord(0, 0);
    let mut build = baker.bake_all().unwrap();
    let old = baker.bake_tile(coord, 1, &[]).unwrap();
    let obstacle = Obstacle(Aabb {
        min: [0., 0., 0.],
        max: [6., 2., 6.],
    });
    let empty = baker.bake_tile(coord, 2, &[&obstacle]).unwrap();
    assert_eq!(
        (
            empty.coord,
            empty.request_revision,
            empty.source_fingerprint
        ),
        (coord, 2, baker.fingerprint())
    );
    assert!(empty.product.is_none());
    build.replace(empty.clone()).unwrap();
    assert_eq!(build.compile().unwrap(), None);
    assert_eq!(build.replace(old), Err(BakeError::StaleRevision));
    build
        .replace(baker.bake_tile(coord, 3, &[]).unwrap())
        .unwrap();
    assert_eq!(build.replace(empty), Err(BakeError::StaleRevision));
    let other = TiledBaker3d::from_soup(&source, settings(), grid(7.)).unwrap();
    assert_eq!(
        build.replace(other.bake_tile(coord, 4, &[&obstacle]).unwrap()),
        Err(BakeError::SourceMismatch)
    );
    assert_eq!(
        build.compile().unwrap(),
        baker.bake_all().unwrap().compile().unwrap()
    );
}

#[test]
fn v19_zero_climb_preserves_horizontal_floors_and_respects_ceiling_winding() {
    let mut s = settings();
    s.profile = AgentProfile::new(0.25, 1.75, 0., 1.).unwrap();
    let mut source = platform(3.);
    source.triangles.extend(
        platform(0.)
            .triangles
            .into_iter()
            .map(|[a, b, c]| [a, c, b]),
    );
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        for mode in [FaceSidedness::UpwardOnly, FaceSidedness::DoubleSided] {
            s.face_sidedness = mode;
            let b = bake(&source, &s, grid(3.)).unwrap();
            let world = mount!(NavWorld3d, b);
            let start = P::new(1., 0., 1.);
            route(&world, s.profile, start, P::new(5., 0., 1.));
            let ceiling = world.view().query().nearest_surface(
                P::new(1., 3., 1.),
                P::ZERO,
                filter(s.profile),
            );
            assert_eq!(ceiling.is_some(), mode == FaceSidedness::DoubleSided);
        }
    }
}

#[test]
fn v19_thin_obstacle_uses_whole_clearance_columns_before_erosion() {
    let s = settings();
    let source = RawSurface3d {
        triangles: strip(0., 12., 0.).to_vec(),
        areas: None,
    };
    let baker = TiledBaker3d::from_soup(&source, s.clone(), grid(6.)).unwrap();
    for (y, open) in [(-0.05, false), (0., false), (1.7, false), (1.8, true)] {
        let obstacle = Obstacle(Aabb {
            min: [5.99, y, 0.],
            max: [6.01, y + 0.01, 12.],
        });
        let b = baker
            .bake_all_with_obstacles(&[&obstacle])
            .unwrap()
            .compile()
            .unwrap()
            .unwrap();
        let world = mount!(NavWorld3d, b);
        check_crossing(&world, &s, open);
        if !open {
            assert!(
                world
                    .view()
                    .query()
                    .nearest_surface(P::new(5.8, 0., 3.), P::ZERO, filter(s.profile))
                    .is_none()
            );
        }
    }
}

#[test]
fn v19_distant_elevation_does_not_consume_local_height_range() {
    let mut source = platform(0.);
    source.triangles.extend(quad(square(12., 18., -5000.)));
    let b = bake_tiled_3d_to_bundle(&source, &settings(), grid(6.)).unwrap();
    assert_eq!(b.tiles.len(), 2);
    assert!(
        b.tiles
            .values()
            .any(|t| t.vertices.iter().all(|p| p[1] == -5000.))
    );
    source.triangles.extend(platform(-5000.).triangles);
    let baker = TiledBaker3d::from_soup(&source, settings(), grid(6.)).unwrap();
    assert_eq!(
        baker.bake_tile(TileCoord(0, 0), 0, &[]).unwrap_err(),
        BakeError::InvalidSettings
    );
    assert!(
        baker
            .bake_tile(TileCoord(2, 2), 0, &[])
            .unwrap()
            .product
            .is_some()
    );
}

#[test]
fn dirty_replacements_match_full_wire_bytes_after_each_change() {
    let baker = TiledBaker3d::from_soup(&scene(), settings(), grid(6.)).unwrap();
    let mut build = baker.bake_all().unwrap();
    let mut dirty = Vec::new();
    for (revision, x) in [Some(5.99), Some(12.1), Some(18.), None]
        .into_iter()
        .enumerate()
    {
        let wall = x.map(|x| {
            Obstacle(Aabb {
                min: [x, -1., 1.],
                max: [x + 0.02, 5., 9.],
            })
        });
        let obstacles: Vec<&dyn VoxelObstacle3d> =
            wall.iter().map(|o| o as &dyn VoxelObstacle3d).collect();
        let changed = wall
            .as_ref()
            .map(|o| baker.affected_tiles(o.bounds()).unwrap())
            .unwrap_or_default();
        dirty.extend(&changed);
        dirty.sort_unstable();
        dirty.dedup();
        dirty.rotate_left(revision);
        for &coord in dirty.iter().rev() {
            build
                .replace(
                    baker
                        .bake_tile(coord, revision as u64 + 1, &obstacles)
                        .unwrap(),
                )
                .unwrap();
        }
        dirty = changed;
        let bytes = |b: &TiledBuild3d| b.compile().unwrap().unwrap().encode().unwrap();
        let expected = bytes(&baker.bake_all_with_obstacles(&obstacles).unwrap());
        assert!(bytes(&build) == expected, "revision {revision}");
    }
}

#[test]
fn indexed_and_soup_fingerprints_are_canonical_and_settings_sensitive() {
    let indexed = IndexedSurface3d {
        vertices: square(0., 6., 0.).to_vec(),
        triangles: vec![[0, 3, 2], [2, 1, 0]],
        areas: Some(vec![area(0); 2]),
    };
    let baker = TiledBaker3d::new(indexed.clone(), settings(), grid(6.)).unwrap();
    let soup = platform(0.);
    let from_soup = TiledBaker3d::from_soup(&soup, settings(), grid(6.)).unwrap();
    let key = baker.fingerprint();
    assert_eq!(key, from_soup.fingerprint());
    assert_eq!(
        baker.bake_all().unwrap().compile().unwrap(),
        from_soup.bake_all().unwrap().compile().unwrap()
    );
    let mut changed = indexed.clone();
    changed.areas = Some(vec![area(0), area(1)]);
    assert_ne!(
        key,
        TiledBaker3d::new(changed, settings(), grid(6.))
            .unwrap()
            .fingerprint()
    );
    let mut s = settings();
    let digest = |s: &Bake3dSettings| {
        TiledBaker3d::new(indexed.clone(), s.clone(), grid(6.))
            .unwrap()
            .fingerprint()
    };
    s.area_costs[63] = 2.;
    let reweighted = digest(&s);
    assert_ne!(key, reweighted);
    s.cell_size = 0.1251;
    let resampled = digest(&s);
    assert_ne!(resampled, reweighted);
    s.area_volumes.push(AreaVolume3d {
        vertices: vec![[0., 0.], [1., 0.], [1., 1.]],
        min_y: 0.,
        max_y: 1.,
        modifier: AreaModifier3d::Block,
    });
    let blocked = digest(&s);
    assert_ne!(blocked, resampled);
    s.area_volumes[0].modifier = AreaModifier3d::Area(area(0));
    assert_ne!(blocked, digest(&s));
}

#[test]
fn exact_dirty_border_includes_touching_tiles_and_solid_walls_skip_erosion() {
    let g = TileGridSpec::new([-3., -3.], 6.);
    let mut s = settings();
    assert_eq!(
        Bake3dSettings::default().profile,
        AgentProfile::humanoid_default()
    );
    for (clearance, pad) in [
        (WallClearanceConvention::SolidBoundary, 0.375),
        (WallClearanceConvention::ErodedAgentCenter, 0.625),
    ] {
        s.wall_clearance = clearance;
        let baker = TiledBaker3d::from_soup(&platform(0.), s.clone(), g).unwrap();
        assert_eq!(baker.grid(), g);
        assert_eq!(baker.cell_size(), 0.125);
        assert_eq!(baker.cell_height(), 0.0625);
        assert_eq!(baker.required_border(), pad);
        let x = 3. - pad;
        let point = |x| Aabb {
            min: [x, 0., 0.],
            max: [x, 0., 0.],
        };
        assert_eq!(
            baker.affected_tiles(point(x)).unwrap(),
            [TileCoord(0, 0), TileCoord(1, 0)]
        );
        assert_eq!(
            baker.affected_tiles(point(x.next_down())).unwrap(),
            [TileCoord(0, 0)]
        );
        assert_eq!(
            baker.affected_tiles(Aabb::empty()),
            Err(BakeError::InvalidSurface)
        );
    }
}

#[test]
fn invalid_indices_compact_limits_and_vertical_overflow_fail_cleanly() {
    let source = IndexedSurface3d {
        vertices: vec![[0.; 3]],
        triangles: vec![[0, 1, 2]],
        areas: None,
    };
    assert_eq!(
        TiledBaker3d::new(source, settings(), grid(6.)).unwrap_err(),
        BakeError::InvalidSurface
    );
    let mut s = settings();
    for (height, climb) in [(16., 0.), (1.75, 16.)] {
        s.profile = AgentProfile::new(0.25, height, climb, 1.).unwrap();
        assert_eq!(
            TiledBaker3d::from_soup(&platform(0.), s.clone(), grid(6.)).unwrap_err(),
            BakeError::InvalidSettings
        );
    }
    for invalid in [0., -1., f32::INFINITY, f32::NAN] {
        for (cell_size, cell_height) in [(invalid, 0.125), (0.125, invalid)] {
            let s = Bake3dSettings {
                cell_size,
                cell_height,
                ..settings()
            };
            assert_eq!(
                TiledBaker3d::from_soup(&platform(0.), s, grid(6.)).unwrap_err(),
                BakeError::InvalidSettings
            );
        }
    }
    let b = TiledBaker3d::from_soup(&platform(f32::MAX), settings(), grid(6.)).unwrap();
    assert_eq!(
        b.bake_tile(TileCoord(0, 0), 0, &[]).unwrap_err(),
        BakeError::InvalidSettings
    );
}
