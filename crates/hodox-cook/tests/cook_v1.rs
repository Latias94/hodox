//! M6a compiler and wire-contract regressions.
#![forbid(unsafe_code)]
#![no_std]
extern crate alloc;
use alloc::{collections::BTreeMap, vec, vec::Vec};
use hodox::{filter::*, identity::*, seam::*, wire::WireError};
use hodox_cook::{diff::*, *};

fn profile() -> AgentProfile {
    AgentProfile::new(0.1, 1.8, 0.4, 1.).unwrap()
}
fn grid() -> TileGridSpec {
    TileGridSpec {
        origin: [-0., 0.],
        tile_size: 1.,
    }
}
fn area(n: u8) -> NavAreaId {
    NavAreaId::new(n).unwrap()
}
fn mesh(vertices: Vec<[f64; 2]>, triangles: Vec<[u32; 3]>) -> RawMesh2d {
    RawMesh2d {
        vertices,
        areas: (0..triangles.len()).map(|i| area(i as u8)).collect(),
        triangles,
        area_costs: [1.; AREA_COUNT],
        profile: profile(),
        wall_clearance: WallClearanceConvention::SolidBoundary,
    }
}
fn ramp(m: RawMesh2d) -> RawMesh3d {
    RawMesh3d {
        vertices: m
            .vertices
            .into_iter()
            .map(|[x, z]| [x, 0.25 * x, z])
            .collect(),
        areas: m.areas,
        triangles: m.triangles,
        area_costs: m.area_costs,
        profile: m.profile,
        wall_clearance: m.wall_clearance,
    }
}
fn rect() -> RawMesh2d {
    mesh(
        vec![[-0., 0.], [3., 0.], [3., 2.], [0., 2.]],
        vec![[0, 2, 1], [0, 2, 3]],
    )
}
fn total<const D: usize>(asset: &CookedBundle<D>) -> f64 {
    let mut sum = 0.;
    for tile in asset.tiles.values() {
        for (i, t) in tile.triangles.iter().enumerate() {
            let [a, b, c] = t.map(|v| tile.vertices[v as usize]);
            let det = (b[0] - a[0]) * (c[D - 1] - a[D - 1]) - (b[D - 1] - a[D - 1]) * (c[0] - a[0]);
            assert!(det > 0.);
            sum += det * 0.5;
            assert_eq!(
                tile.areas[i].index(),
                tile.logical_faces[i].0 as u32 as usize
            );
        }
    }
    sum
}
fn check_seams<const D: usize>(asset: &CookedBundle<D>) {
    for s in asset.seams.values() {
        let edge = |key, e: (u32, u8)| {
            let tile = &asset.tiles[&key];
            let f = e.0 as usize;
            let tri = tile.triangles[f];
            assert_eq!(tile.sheets[f], s.seam.sheet);
            [0, 1].map(|i| tile.vertices[tri[(e.1 as usize + i) % 3] as usize].map(f64::to_bits))
        };
        let a = edge(s.tile_a, s.edge_a);
        let mut b = edge(s.tile_b, s.edge_b);
        b.reverse();
        assert_eq!(a, b);
        assert_eq!(s.seam.outgoing, s.seam.incoming);
        for (i, p) in a.iter().enumerate() {
            let h = if D == 2 { 0 } else { p[1] };
            assert_eq!(s.seam.outgoing.height(i as f64).unwrap().to_bits(), h)
        }
    }
}
#[test]
fn multi_tile_area_and_bit_identical_cut_profiles() {
    let a = slice_2d(rect(), grid()).unwrap();
    let b = slice_3d(ramp(rect()), grid()).unwrap();
    assert_eq!(a.tiles.len(), 6);
    assert_eq!(a.seams.len(), 10);
    assert_eq!(b.seams.len(), 10);
    assert_eq!(total(&a), 6.);
    assert_eq!(total(&b), 6.);
    assert!(
        a.tiles
            .values()
            .flat_map(|t| t.vertices.iter().flatten())
            .all(|v| v.to_bits() != (-0f64).to_bits())
    );
    assert!(a.seams.values().all(|s| matches!(
        s.seam.provenance,
        SeamProvenance::ContinuousSourceFace(0 | 1)
    )));
    check_seams(&a);
    check_seams(&b);
    let thin = mesh(vec![[0., 0.], [2., 0.], [0., 1e-20]], vec![[2, 1, 0]]);
    let a = thin.clone().compile(grid()).unwrap();
    let b = ramp(thin).compile(grid()).unwrap();
    assert_eq!(total(&a), 1e-20);
    assert_eq!(total(&b), 1e-20);
    assert_eq!(a.seams.len(), 1);
    check_seams(&a);
    check_seams(&b);
}
#[test]
fn indexed_border_is_shared_but_touching_walls_remain_walls() {
    let verts = vec![[1., 0.], [1., 2.], [0., 0.], [2., 0.]];
    let shared = mesh(verts.clone(), vec![[0, 1, 2], [0, 3, 1]]);
    let a = shared.clone().compile(grid()).unwrap();
    let b = ramp(shared).compile(grid()).unwrap();
    for seams in [&a.seams, &b.seams] {
        assert_eq!(
            seams
                .values()
                .filter(|s| s.seam.provenance == SeamProvenance::SharedSourceEdge(1))
                .count(),
            2
        );
    }
    check_seams(&a);
    check_seams(&b);
    let mut verts = verts;
    verts.extend([[1., 0.], [1., 2.]]);
    let walls = mesh(verts, vec![[0, 1, 2], [4, 3, 5]]);
    let g = TileGridSpec {
        origin: [-1., 0.],
        tile_size: 2.,
    };
    assert!(walls.clone().compile(g).unwrap().seams.is_empty());
    assert!(ramp(walls).compile(g).unwrap().seams.is_empty());
}
#[test]
fn stacked_components_keep_sheet_names_when_local_order_changes() {
    let mut m = ramp(rect());
    m.vertices
        .splice(0..0, [[0., 4., 0.], [0.5, 4., 0.], [0., 4., 0.5]]);
    m.triangles = vec![[0, 1, 2], [3, 4, 5], [3, 5, 6]];
    m.areas.push(area(2));
    let b = m.compile(grid()).unwrap();
    check_seams(&b);
    assert!(b.seams.values().all(|s| s.seam.sheet == SurfaceSheetId(1)));
    assert!(
        b.tiles[&TileKey::default()]
            .sheets
            .contains(&SurfaceSheetId(0))
    );
}
#[test]
fn reject_invalid_input_and_preserve_large_offsets() {
    for x in [f64::NAN, f64::INFINITY, 0., -1.] {
        let mut m = rect();
        m.area_costs[63] = x;
        assert!(m.compile(grid()).is_err());
        assert!(
            rect()
                .compile(TileGridSpec {
                    tile_size: x,
                    ..grid()
                })
                .is_err()
        );
    }
    let mut m = rect();
    m.vertices[1][0] = f64::NAN;
    assert!(m.compile(grid()).is_err());
    let mut m = rect();
    m.triangles[0][1] = 20;
    assert!(m.compile(grid()).is_err());
    let mut m = rect();
    m.triangles[0][1] = 0;
    assert!(m.compile(grid()).is_err());
    let mut m = rect();
    m.triangles.push([0, 2, 3]);
    m.areas.push(area(0));
    assert!(matches!(
        m.compile(grid()),
        Err(CookError::NonManifoldEdge(_))
    ));
    let mut m = ramp(rect());
    m.vertices[1][1] = 50.;
    assert!(matches!(
        m.compile(grid()),
        Err(CookError::ExceedsMaxSlope(_))
    ));
    let offset = 16_777_216.;
    let mut m = rect();
    for v in &mut m.vertices {
        v[0] += offset;
        v[1] -= offset;
    }
    let b = m.compile(grid()).unwrap();
    assert_eq!(total(&b), 6.);
    check_seams(&b);
}
fn link() -> AuthoredLink {
    AuthoredLink {
        start: [0.1, 0., 0.2],
        end: [2., 0., 1.],
        bidirectional: true,
        cost_multiplier: 0.75,
        area: area(12),
        tag: 93,
        traversal: OffMeshKind(7),
        max_snap_distance: 2.,
    }
}
fn products<const D: usize>(mut b: CookedBundle<D>) -> CookedBundle<D> {
    for (mut k, t) in b.tiles.clone() {
        k.variant = TileVariantId(7);
        b.tiles.insert(k, t);
    }
    for (id, mut s) in b.seams.clone() {
        s.tile_a.variant = TileVariantId(7);
        s.tile_b.variant = TileVariantId(7);
        s.seam.border = id + 100;
        b.seams.insert(id + 100, s);
    }
    b.links.insert(OffMeshLinkId(4), link());
    b.debug_symbols = Some(BTreeMap::from([(4, "boarding β".into())]));
    b
}
fn roundtrip<const D: usize>(mut b: CookedBundle<D>) {
    let raw = b.encode().unwrap();
    assert_eq!(&raw[..8], b"HODXBN\x01\0");
    let d = CookedBundle::<D>::decode(&raw).unwrap();
    assert_eq!(d, b);
    assert_eq!(raw, d.encode().unwrap());
    let digest = b.digest().unwrap();
    b.debug_symbols = None;
    assert_eq!(digest, b.digest().unwrap());
    assert_ne!(raw, b.encode().unwrap());
    assert_eq!(CookedBundle::<D>::decode(&b.encode().unwrap()).unwrap(), b);
}
#[test]
fn canonical_bundles_and_reference_checks() {
    roundtrip(products(rect().compile(grid()).unwrap()));
    roundtrip(products(ramp(rect()).compile(grid()).unwrap()));
    let mut b = rect().compile(grid()).unwrap();
    let s = b.seams.get_mut(&0).unwrap();
    s.seam.provenance = SeamProvenance::SharedSourceEdge(42);
    assert_eq!(b.encode(), Err(CookError::InvalidSeam));
    let mut b = rect().compile(grid()).unwrap();
    b.tiles.get_mut(&TileKey::default()).unwrap().profile_index = 1;
    assert_eq!(b.encode(), Err(CookError::InvalidReference));
    let mut b = products(rect().compile(grid()).unwrap());
    b.profiles.push(ProfileProduct {
        profile: AgentProfile::new(0.5, 2., 1., 1.).unwrap(),
        wall_clearance: WallClearanceConvention::ErodedAgentCenter,
    });
    let alternative = TileKey {
        variant: TileVariantId(7),
        ..TileKey::default()
    };
    b.tiles.get_mut(&alternative).unwrap().profile_index = 1;
    assert_eq!(b.encode(), Err(CookError::InvalidReference));
}

#[path = "cook_v1/constructors.rs"]
mod constructors;
#[path = "cook_v1/tilemap.rs"]
mod tilemap_tests;
#[path = "cook_v1/wire.rs"]
mod wire;
use wire::{flipped, state};

#[cfg(any(feature = "2d", feature = "3d"))]
macro_rules! route {
    ($mesh:expr,$asset:ty,$world:ty,$output:ty,$a:expr,$b:expr) => {{
        use hodox::{QueryBudget, QueryScratch, SearchOutcome};
        let bytes = $mesh.compile(grid()).unwrap().encode().unwrap();
        let b = <$asset>::decode(&bytes).unwrap();
        let mut world = <$world>::default();
        let mut tx = world.begin_transaction();
        for (k, t) in &b.tiles {
            tx.mount_tile(
                k.coord,
                alloc::sync::Arc::new(t.to_nav_tile(&b.profiles).unwrap()),
            );
        }
        for s in b.seams.values() {
            tx.register_seam(s.to_binding())
        }
        world.commit(tx).unwrap();
        let view = world.view();
        let mut output = <$output>::with_capacity(128);
        let result = view.query().find_path(
            $a,
            $b,
            NavQueryFilter::new(profile(), NavAreaMask::ALL),
            QueryBudget(100000),
            &mut QueryScratch::with_capacity(512, 256),
            &mut output,
        );
        assert_eq!(result, SearchOutcome::Complete);
    }};
}
#[cfg(feature = "2d")]
#[test]
fn path_across_compiled_xy_seams() {
    route!(
        rect(),
        CookedBundle2d,
        hodox::NavWorld2d,
        hodox::PathOutput2d,
        verim::DVec2::new(0.25, 0.5),
        verim::DVec2::new(2.75, 1.5)
    );
}
#[cfg(feature = "3d")]
#[test]
fn path_across_compiled_ramp_seams() {
    route!(
        ramp(rect()),
        CookedBundle3d,
        hodox::NavWorld3d,
        hodox::PathOutput3d,
        verim::DVec3::new(0.25, 0.0625, 0.5),
        verim::DVec3::new(2.75, 0.6875, 1.5)
    );
}

#[test]
fn exact_diagonal_corners_do_not_spawn_sliver_tiles() {
    // 25 * (7 / 25) rounds above 7, even though the edge passes through (0,0).
    let m = mesh(vec![[-7., -7.], [18., 18.], [18., 17.]], vec![[0, 1, 2]]);
    let b = m.compile(grid()).unwrap();
    assert_eq!(b.tiles.len(), 49);
    assert_eq!(b.seams.len(), 48);
    check_seams(&b);
}

#[test]
fn directed_interior_knots_survive_cooking_and_can_block_a_span() {
    let mut asset = rect().compile(grid()).unwrap();
    let s = &mut asset.seams.get_mut(&0).unwrap().seam;
    s.interval = [0.875, 0.125];
    s.incoming = SeamHeightProfile::new(vec![(0., 0.), (0.5, 1.), (1., 0.)]).unwrap();
    let bytes = asset.encode().unwrap();
    let decoded = CookedBundle2d::decode(&bytes).unwrap();
    assert_eq!(bytes, decoded.encode().unwrap());
    assert_eq!(
        decoded.seams[&0]
            .seam
            .admissible_intervals(profile(), false),
        [[0.125, 0.2], [0.8, 0.875]]
    );
}

#[test]
fn integer_triangle_sweep_matches_independent_shoelace_area() {
    let mut seed = 0x4d36_u32;
    let mut coordinate = || {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        i64::from((seed >> 16) % 17) - 8
    };
    for _ in 0..256 {
        let v: [[i64; 2]; 3] = core::array::from_fn(|_| [coordinate(), coordinate()]);
        let twice: i64 = (0..3)
            .map(|i| {
                let [x, y] = v[i];
                let [u, w] = v[(i + 1) % 3];
                x * w - y * u
            })
            .sum();
        let raw = mesh(v.map(|p| p.map(|x| x as f64)).to_vec(), vec![[0, 1, 2]]);
        let asset = raw.compile(grid());
        if twice == 0 {
            assert!(asset.is_err());
            continue;
        }
        let b = asset.unwrap_or_else(|e| panic!("{v:?} failed with {e:?}"));
        check_seams(&b);
        assert!(
            (total(&b) - twice.unsigned_abs() as f64 * 0.5).abs() < 1e-12,
            "{v:?}"
        );
        // Every nonempty cell of a convex triangle must be reachable.
        let mut seen = alloc::collections::BTreeSet::from([*b.tiles.first_key_value().unwrap().0]);
        loop {
            let n = seen.len();
            for s in b.seams.values() {
                if seen.contains(&s.tile_a) || seen.contains(&s.tile_b) {
                    seen.extend([s.tile_a, s.tile_b]);
                }
            }
            if seen.len() == n {
                break;
            }
        }
        assert_eq!(seen.len(), b.tiles.len(), "{v:?}");
    }
}

#[test]
fn bundle_v1_and_checkpoint_delta_v2_wire_fingerprints() {
    let planar = products(rect().compile(grid()).unwrap()).encode().unwrap();
    let spatial = products(ramp(rect()).compile(grid()).unwrap())
        .encode()
        .unwrap();
    let cp = state().encode().unwrap();
    let delta = compute_delta(&state(), &flipped()).encode().unwrap();
    let hashes = [planar, spatial, cp, delta].map(|v| blake3::hash(&v).to_hex());
    assert_eq!(
        hashes.map(|h| alloc::format!("{h}")),
        [
            "fea0f15d9adab8d749062c11f0ee9311d6c77e86bfe99b8ef6cbea3090571ce2",
            "0bfab01922ccd062f76f6589a2e55a4e228c8b66fd837e8959a8a434f7bb1acf",
            "c20a9a608dd98632532a2b3ec481c7121184e63cb322b311ee37bcedbcd23241",
            "6fdc8d73ff0c621645c5f3ea29bb0997514d6eb9a2cfc1d5b55f198d3476aa41",
        ]
    );
}

#[test]
fn one_ulp_cut_must_preserve_both_tiles_or_fail() {
    let y = f64::from_bits((1023 - 14) << 52);
    let d = f64::from_bits((1023 - 66) << 52);
    let grid = TileGridSpec {
        origin: [-1., 0.],
        tile_size: 2.,
    };
    let slice = |base| {
        mesh(
            vec![[0., base], [2., base], [0., base + d]],
            vec![[0, 1, 2]],
        )
        .compile(grid)
    };
    assert_eq!(y + d / 2., y);
    assert_eq!(slice(y), Err(CookError::InvalidGeometry));
    // Rounding the midpoint up instead of down would inflate the area.
    assert_eq!(slice(y + d), Err(CookError::InvalidGeometry));
    // One ULP lower, the midpoint is representable in the lower binade.
    let b = slice(y - d).unwrap();
    assert_eq!(b.tiles.len(), 2);
    assert_eq!(b.seams.len(), 1);
    assert_eq!(total(&b), d);
    for tile in b.tiles.values() {
        assert!(tile.vertices.contains(&[1., y - d / 2.]));
        assert!(tile.vertices.contains(&[1., y - d]));
    }
    check_seams(&b);
}

#[test]
fn rounded_grid_corner_cannot_hide_a_second_sweep_cut() {
    let y = f64::from_bits((1023 - 14) << 52);
    let d = f64::from_bits((1023 - 66) << 52);
    // At x=1 the bottom edge is strictly below the grid corner, even
    // though its rounded height lands exactly on the horizontal plane.
    assert_eq!(y - d / 4., y);
    let raw = mesh(vec![[0., y - d / 2.], [2., y], [0., 1.]], vec![[0, 1, 2]]);
    let grid = TileGridSpec {
        origin: [-1., y],
        tile_size: 2.,
    };
    assert_eq!(raw.compile(grid), Err(CookError::InvalidGeometry));
}

#[test]
fn underflow_cannot_flatten_a_steep_normal() {
    let s = f64::from_bits((1023 - 550) << 52);
    let points = [[0.; 3], [s, 4. * s, 0.], [0., 0., s]];
    assert!(!walkable_3d(points, profile()));
    let mut m = ramp(mesh(vec![[0.; 2], [s, 0.], [0., s]], vec![[0, 1, 2]]));
    assert!(walkable_3d(
        m.vertices.clone().try_into().unwrap(),
        profile()
    ));
    m.vertices = points.to_vec();
    assert_eq!(m.compile(grid()), Err(CookError::ExceedsMaxSlope(0)));
}

#[test]
fn budget_covers_map_nodes_and_transient_seam_set() {
    // Independent layout of alloc's 11-slot leaf, including parent and
    // two u16 fields. A root split adds two leaves and 12 child pointers.
    fn leaf<K, V>() -> usize {
        size_of::<(usize, u16, u16, [K; 11], [V; 11])>()
    }
    let b = mesh(vec![[0., 0.], [2., 0.], [0., 1.]], vec![[0, 1, 2]])
        .compile(grid())
        .unwrap();
    let bytes = b.encode().unwrap();
    let mut budget = BinaryBudget::default();
    CookedBundle2d::decode_with_budget(&bytes, &mut budget).unwrap();
    let minimum = bytes.len()
        + leaf::<TileKey, CookedTile2d>()
        + leaf::<u64, CookedSeam>()
        + leaf::<(TileKey, (u32, u8)), ()>();
    assert!(budget.used() >= minimum as u64);
    let used = |cp: &PortableCheckpoint| {
        let bytes = cp.encode().unwrap();
        let mut budget = BinaryBudget::default();
        PortableCheckpoint::decode_with_budget(&bytes, &mut budget).unwrap();
        budget.used() - bytes.len() as u64
    };
    let mut cp = state();
    cp.provisional = None;
    cp.seam_masks.clear();
    let baseline = used(&cp);
    cp.seam_masks
        .extend((0..12).map(|part| ((IslandId(0), 30), part)));
    let minimum = 3 * leaf::<(PortableSeamKey, u32), ()>() + 12 * size_of::<usize>();
    assert!(used(&cp) - baseline >= minimum as u64);
}

#[test]
fn mixed_exponent_normals_keep_the_slope_when_cofactors_underflow() {
    let pow = |e: i32| f64::from_bits(((1023 + e) as u64) << 52);
    let agent = AgentProfile::new(0.1, 1.8, 0.4, 0.5).unwrap();
    // Both raw cofactors underflow at -450. Common scaling leaves two
    // subnormal cofactors at +273 and loses the smaller one at +300.
    for exponent in [-450, 273, 300] {
        let points = [[0.; 3], [pow(exponent), 0., 0.], [0., pow(-800), pow(-750)]];
        assert!(walkable_3d(points, agent));
        let strict = AgentProfile::new(0.1, 1.8, 0.4, pow(-51)).unwrap();
        assert!(!walkable_3d(points, strict));
        let raw = RawMesh3d {
            vertices: points.to_vec(),
            triangles: vec![[0, 1, 2]],
            areas: vec![area(0)],
            area_costs: [1.; AREA_COUNT],
            profile: agent,
            wall_clearance: WallClearanceConvention::SolidBoundary,
        };
        let grid = TileGridSpec {
            tile_size: pow(exponent.max(0)),
            ..grid()
        };
        let asset = raw.compile(grid).unwrap();
        assert_eq!(
            CookedBundle3d::decode(&asset.encode().unwrap()).unwrap(),
            asset
        );
    }
}

#[test]
fn preservation_uses_exact_projected_orientation() {
    let thin = [[0., 1.], [1., 0.], [1., f64::from_bits((1023 - 60) << 52)]];
    assert_eq!(
        validate_quantization_2d(thin, &[], QuantizationPolicy::Preserve),
        Ok(thin)
    );
    let t = f64::EPSILON / 2.;
    let line = [t, 1., -1.].map(|x| [x, x * 3072.]);
    assert_eq!(
        validate_quantization_2d(line, &[], QuantizationPolicy::Preserve),
        Err(CookError::InvalidGeometry)
    );
}

#[test]
fn astronomical_strip_spans_fail_before_allocating_cuts() {
    for [w, h] in [[1e9, 1.], [1., 1e9]] {
        let needle = mesh(vec![[0., 0.], [w, 0.], [0., h]], vec![[0, 1, 2]]);
        assert_eq!(
            needle.compile(grid()).unwrap_err(),
            CookError::InvalidGeometry
        );
    }
    let floor = mesh(
        vec![[0., 0.], [64., 0.], [64., 32.], [0., 32.]],
        vec![[0, 1, 2], [0, 2, 3]],
    );
    assert_eq!(floor.compile(grid()).unwrap().tiles.len(), 2048);
}

#[cfg(feature = "2d")]
#[test]
fn direct_tile_conversion_normalizes_but_mount_requires_canonical_winding() {
    let mut bundle = mesh(vec![[0., 0.], [1., 0.], [0., 1.]], vec![[0, 1, 2]])
        .compile(grid())
        .unwrap();
    let tile = bundle.tiles.values_mut().next().unwrap();
    let original = tile.to_nav_tile(&bundle.profiles).unwrap();
    tile.triangles[0].swap(1, 2);
    let normalized = tile.to_nav_tile(&bundle.profiles).unwrap();
    assert_eq!(normalized, original);
    assert!(mount_bundle_2d(&bundle).is_err());
}
