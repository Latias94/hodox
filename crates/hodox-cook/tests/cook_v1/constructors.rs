use super::*;

#[test]
fn mesh_defaults_and_overrides_reach_cooked_tiles() {
    const GRID: TileGridSpec = TileGridSpec::origin_zero(1.);
    const SHIFTED: TileGridSpec = TileGridSpec::new([-1., -2.], 1.);
    assert_eq!(GRID, grid());
    assert_eq!(SHIFTED.origin, [-1., -2.]);

    let source = rect();
    let flat = RawMesh2d::new(source.vertices, source.triangles, profile());
    assert_eq!(flat.areas, [area(0); 2]);
    assert_eq!(flat.area_costs, [1.; AREA_COUNT]);
    assert_eq!(flat.wall_clearance, WallClearanceConvention::SolidBoundary);
    let slope = ramp(flat);
    let clearance = WallClearanceConvention::ErodedAgentCenter;
    let bundle = RawMesh3d::new(slope.vertices, slope.triangles, profile())
        .with_areas(vec![area(3), area(63)])
        .with_area_cost(area(63), 4.)
        .with_area_cost(area(3), 2.)
        .with_wall_clearance(clearance)
        .compile(SHIFTED)
        .unwrap();
    assert_eq!(bundle.profiles[0].profile, profile());
    assert_eq!(bundle.profiles[0].wall_clearance, clearance);
    assert_eq!(bundle.tiles.len(), 6);
    for tile in bundle.tiles.values() {
        for (face, &id) in tile.logical_faces.iter().zip(&tile.areas) {
            let (expected, cost) = [(area(3), 2.), (area(63), 4.)][face.0 as u32 as usize];
            assert_eq!(id, expected);
            assert_eq!(tile.area_costs[id.index()], cost);
        }
    }
}

#[test]
fn compile_validates_builder_inputs() {
    for mesh in [
        rect().with_areas(vec![area(1)]),
        rect().with_area_cost(area(0), f64::NAN),
    ] {
        assert_eq!(mesh.compile(grid()), Err(CookError::InvalidGeometry));
    }
}
