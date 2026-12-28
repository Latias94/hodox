//! Cross the offline/runtime boundary with only HODXBN v1 bytes.
#![forbid(unsafe_code)]

use hodox_bake::{
    AgentProfile, Bake3dSettings, RawSurface3d, TileGridSpec, Tilemap2d, bake_tilemap_2d_to_bundle,
    bake_trimesh_3d_to_bundle,
};
use hodox_cook::{
    CookedBundle2d, CookedBundle3d, DVec2, DVec3,
    hodox::{NavWorld, PathOutput, SurfacePoint, prelude::*},
    mount_bundle_2d, mount_bundle_3d,
};

fn bake_grid() -> Vec<u8> {
    let cells = [true, false, true, true, true, true];
    let map = Tilemap2d::from_bool_grid(3, 2, 2., &cells, AgentProfile::humanoid_default());
    bake_tilemap_2d_to_bundle(&map, TileGridSpec::origin_zero(2.))
        .unwrap()
        .encode()
        .unwrap()
}

fn bake_ramp() -> Vec<u8> {
    // The voxelizer receives small, local XYZ coordinates. Rise 3 over run 12.
    let [a, b, c, d] = [[0., 0., 0.], [12., 3., 0.], [12., 3., 8.], [0., 0., 8.]];
    let input = RawSurface3d {
        triangles: vec![[a, c, b], [a, d, c]],
        areas: None,
    };
    bake_trimesh_3d_to_bundle(
        &input,
        &Bake3dSettings::default(),
        TileGridSpec::origin_zero(6.),
    )
    .unwrap()
    .encode()
    .unwrap()
}

fn route<V: SurfacePoint>(world: NavWorld<V>, profile: AgentProfile, start: V, goal: V) {
    let mut scratch = QueryScratch::with_capacity(4096, 1024);
    let mut out = PathOutput::with_capacity(1024);
    let view = world.view();
    let query = view.query();
    let filter = NavQueryFilter::all(profile);
    // Snap the probes to the actual sampled heights before searching.
    let extents = V::from_xyz(DVec3::Y * 0.5);
    let [a, b] = [start, goal].map(|p| query.nearest_surface(p, extents, filter).unwrap().point);
    assert_eq!(
        query.find_path(a, b, filter, QueryBudget(100_000), &mut scratch, &mut out),
        SearchOutcome::Complete
    );
    assert!(out.corridor.tiles().count() > 1);
    println!("{a:?} to {b:?} crosses {} faces", out.corridor.len());
}

fn main() {
    let _guard = DeterministicFpGuard::enter();
    let grid = CookedBundle2d::decode(&bake_grid()).unwrap();
    let ramp = CookedBundle3d::decode(&bake_ramp()).unwrap();
    route(
        mount_bundle_2d(&grid).unwrap(),
        grid.profiles[0].profile,
        DVec2::ONE,
        DVec2::new(5., 1.),
    );
    route(
        mount_bundle_3d(&ramp).unwrap(),
        ramp.profiles[0].profile,
        DVec3::new(2., 0.5, 4.),
        DVec3::new(10., 2.5, 4.),
    );
}
