use super::*;

fn floor(x: f32, y: f32, z: f32, size: f32) -> [[[f32; 3]; 3]; 2] {
    let [a, b, c, d] = [
        [x, y, z],
        [x + size, y, z],
        [x + size, y, z + size],
        [x, y, z + size],
    ];
    [[a, b, c], [a, c, d]]
}

#[test]
fn exact_projected_faces_contribute_to_bounds_before_voxelization() {
    let s = settings();
    let eps = 2f32.powi(-60);
    // A sub-voxel face cannot produce a detail polygon by itself. Its
    // inclusion is observable through the standalone 32767-cell limit.
    for thin in [
        [[0., 0., 1.], [1., 0., 0.], [1., 0., eps]],
        [[0., 1., 0.], [1., 0., 0.], [1., eps, 0.]],
        [[0., 1., 0.], [0., 0., 1.], [0., eps, 1.]],
    ] {
        for order in PERMUTATIONS {
            let mut triangles = floor(8192., 0., 0., 6.).to_vec();
            triangles.push(order.map(|i| thin[i]));
            assert_eq!(
                bake_trimesh_3d(
                    &RawSurface3d {
                        triangles,
                        areas: None
                    },
                    &s
                ),
                Err(BakeError::InvalidSettings)
            );
        }
    }
    let mut soup = RawSurface3d {
        triangles: floor(0., 0., 0., 6.).to_vec(),
        areas: None,
    };
    let clean = bake_trimesh_3d(&soup, &s).unwrap();
    soup.triangles
        .push([2f32.powi(-53), 1., -1.].map(|t| [t, 3072. * t, 0.]));
    assert_eq!(bake_trimesh_3d(&soup, &s).unwrap(), clean);
}

#[test]
fn coincident_tags_and_overlapping_spans_are_translation_invariant() {
    // The raised floor touches the lower span one cell above it. With a
    // sub-cell climb, inserting the raised span first changes the winning tag.
    let mut s = settings();
    s.profile = AgentProfile::new(0.25, 1.75, 0.03125, 1.).unwrap();
    let [a, b] = floor(0., 0., 0., 4.);
    let [c, d] = floor(2., 0.0625, 0., 4.);
    let faces = [(a, 1), (b, 1), (a, 7), (b, 7), (c, 6), (d, 6), (a, 7)];
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        let run = |shift: f32, order: [usize; 3], reverse: bool| {
            let mut records = faces;
            if reverse {
                records.reverse();
            }
            let soup = RawSurface3d {
                triangles: records
                    .map(|(tri, _)| {
                        order.map(|i| {
                            let [x, y, z] = tri[i];
                            [x + shift, y, z + shift]
                        })
                    })
                    .to_vec(),
                areas: Some(records.map(|(_, id)| area(id)).to_vec()),
            };
            let mut out = bake(&soup, &s, TileGridSpec::new([f64::from(shift); 2], 6.)).unwrap();
            for point in out.tiles.values_mut().flat_map(|tile| &mut tile.vertices) {
                point[0] -= f64::from(shift);
                point[2] -= f64::from(shift);
            }
            out.tiles
        };
        let expected = run(0., PERMUTATIONS[0], false);
        assert!(expected.values().any(|t| t.areas.contains(&area(7))));
        assert!(expected.values().any(|t| t.areas.contains(&area(6))));
        assert!(expected.values().all(|t| !t.areas.contains(&area(1))));
        for shift in [0., -6.] {
            for order in PERMUTATIONS {
                for reverse in [false, true] {
                    assert_eq!(run(shift, order, reverse), expected);
                }
            }
        }
    }
}

#[test]
fn high_floor_volumes_detail_and_both_seam_channels_share_one_datum() {
    let y = 2f32.powi(24);
    let mut s = settings();
    s.area_volumes.push(AreaVolume3d {
        vertices: [[0., 0.], [12., 0.], [12., 12.], [0., 12.]].to_vec(),
        min_y: y.into(),
        max_y: f64::from(y) + 2.,
        modifier: AreaModifier3d::Area(area(4)),
    });
    let soup = RawSurface3d {
        triangles: floor(0., y, 0., 12.).to_vec(),
        areas: None,
    };
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        let bundle = bake(&soup, &s, grid(6.)).unwrap();
        for tile in bundle.tiles.values() {
            assert!(tile.vertices.iter().all(|p| p[1] == f64::from(y)));
            assert!(tile.areas.iter().all(|&a| a == area(4)));
        }
        assert!(!bundle.seams.is_empty());
        for seam in bundle.seams.values() {
            for profile in [&seam.seam.outgoing, &seam.seam.incoming] {
                assert!(profile.knots().iter().all(|&(_, h)| h == f64::from(y)));
            }
        }
    }
}

#[test]
fn overflowing_detail_diagonal_is_rejected() {
    let scale = 2f64.powi(67);
    let mut s = settings();
    s.profile = AgentProfile::new(0.25 * scale, 1.75 * scale, 0.5 * scale, 1.).unwrap();
    let soup = RawSurface3d {
        triangles: floor(0., 0., 0., 6. * scale as f32).to_vec(),
        areas: None,
    };
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        assert_eq!(
            bake(&soup, &s, grid(6. * scale)),
            Err(BakeError::InvalidSettings)
        );
    }
}

#[test]
fn sparse_islands_skip_a_trillion_empty_tiles() {
    let mut triangles = floor(0., 0., 0., 6.).to_vec();
    triangles.extend(floor(6_000_000., 0., 6_000_000., 6.));
    let b = bake_tiled_3d_to_bundle(
        &RawSurface3d {
            triangles,
            areas: None,
        },
        &settings(),
        grid(6.),
    )
    .unwrap();
    assert_eq!(b.tiles.len(), 2);
    assert!(b.seams.is_empty());
}

#[test]
fn a_cliff_cannot_be_flattened_by_world_translation() {
    let mut terrain = Heightfield3d {
        cols: 1,
        rows: 1,
        cell_size: 0.5,
        origin: [0.; 3],
        heights: vec![0., 1., 0., 1.],
        areas: None,
        profile: settings().profile,
        wall_clearance: WallClearanceConvention::SolidBoundary,
        area_costs: [1.; AREA_COUNT],
    };
    assert_eq!(bake_heightfield_3d(&terrain), Err(BakeError::EmptySurface));
    terrain.origin[1] = 2f64.powi(53);
    assert_eq!(
        bake_heightfield_3d(&terrain),
        Err(BakeError::InvalidSettings)
    );
    terrain.heights.fill(2.);
    assert_eq!(bake_heightfield_3d(&terrain).unwrap().triangles.len(), 2);
}

#[test]
fn gentle_upward_ramp_uses_the_same_slope_test_for_both_winding_policies() {
    let mut s = settings();
    s.profile = AgentProfile::new(0.25, 1.75, 0.5, 1e-4).unwrap();
    let rise = (6.0 * 1e-5_f64.tan()) as f32;
    let [a, b, c, d] = [[0., 0., 0.], [6., rise, 0.], [6., rise, 6.], [0., 0., 6.]];
    let ramp = RawSurface3d {
        triangles: vec![[a, c, b], [a, d, c]],
        areas: None,
    };
    for bake in [bake_trimesh_3d_to_bundle, bake_tiled_3d_to_bundle] {
        s.face_sidedness = FaceSidedness::DoubleSided;
        let expected = bake(&ramp, &s, grid(6.)).unwrap();
        s.face_sidedness = FaceSidedness::UpwardOnly;
        assert_eq!(bake(&ramp, &s, grid(6.)).unwrap(), expected);
    }
}

fn check_touching_ceiling(ceiling_first: bool) {
    let mut s = settings();
    s.profile = AgentProfile::new(0.25, 1.75, 0., 1.).unwrap();
    s.face_sidedness = FaceSidedness::UpwardOnly;
    let lower = floor(0., 0., 0., 6.).map(|[a, b, c]| [a, c, b]);
    let mut soup = RawSurface3d {
        triangles: lower.to_vec(),
        areas: None,
    };
    let bake = |source: &RawSurface3d| {
        TiledBaker3d::from_soup(source, s.clone(), grid(6.))
            .unwrap()
            .bake_all()
            .unwrap()
            .compile()
            .unwrap()
    };
    assert!(bake(&soup).is_some());
    // Move the first X coordinate as well as reversing input order so the
    // canonical raster order exercises both insertions of [0,1] and [1,2].
    if ceiling_first {
        soup.triangles = floor(-1., s.cell_height, -1., 8.)
            .into_iter()
            .chain(lower)
            .collect();
    } else {
        soup.triangles.extend(floor(0., s.cell_height, 0., 6.));
    }
    assert!(bake(&soup).is_none());
}

#[test]
fn touching_downward_ceiling_stays_blocked_when_inserted_first() {
    check_touching_ceiling(true);
}

#[test]
fn touching_downward_ceiling_stays_blocked_when_inserted_last() {
    check_touching_ceiling(false);
}
