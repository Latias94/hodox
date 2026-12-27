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
        traversal: NavTraversalKind::OffMesh(7),
        max_snap_distance: 2.,
    }
}
fn products<const D: usize>(mut b: CookedBundle<D>) -> CookedBundle<D> {
    b.profiles.push(ProfileProduct {
        profile: AgentProfile::new(0.5, 2., 1., 1.).unwrap(),
        wall_clearance: WallClearanceConvention::ErodedAgentCenter,
    });
    for (mut k, mut t) in b.tiles.clone() {
        k.variant = TileVariantId(7);
        t.profile_index = 1;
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
}

const TILE: TileAddress = (IslandId(0), TileCoord(0, 0));
const LINK: OffMeshLinkId = OffMeshLinkId(0);
fn state() -> PortableCheckpoint {
    let mut cp = PortableCheckpoint::default();
    cp.meta.next_link_id = 3;
    cp.meta.next_obstacle_id = 2;
    cp.meta.origin = [1., 0., 3.];
    cp.meta.bundle_digest = [3; 32];
    cp.variants.insert(TILE, ActiveVariant::default());
    cp.links.insert(LINK, link());
    cp.policies.insert(LINK, OffMeshLinkPolicy::Open);
    cp.obstacles.insert(
        0,
        DynamicObstacle {
            island: IslandId(0),
            footprint: vec![[0., 0.], [1., 0.], [0., 1.]],
            heights: [0., 1.],
        },
    );
    cp.face_masks.insert(SurfaceKey::default(), 2);
    cp.seam_masks.insert(30, 4);
    cp.dirty_queue.insert(
        TILE,
        DirtyEntry {
            waiting_age: 2,
            coupled_group: 1,
            generation: 8,
        },
    );
    cp.staged.insert(
        TILE,
        StagedProgress {
            generation: 8,
            completed: 2,
            total: 4,
            result_digest: [4; 32],
        },
    );
    cp
}
fn flipped() -> PortableCheckpoint {
    let mut b = state();
    b.meta.origin[0] = f64::from_bits(1f64.to_bits() ^ 1);
    b.variants.get_mut(&TILE).unwrap().epoch.0 ^= 1;
    b.links.get_mut(&LINK).unwrap().tag ^= 1;
    b.policies.insert(LINK, OffMeshLinkPolicy::DrainOnly);
    b.obstacles.get_mut(&0).unwrap().footprint[1][0] = b.meta.origin[0];
    *b.face_masks.get_mut(&SurfaceKey::default()).unwrap() ^= 1;
    *b.seam_masks.get_mut(&30).unwrap() ^= 1;
    b.dirty_queue.get_mut(&TILE).unwrap().waiting_age ^= 1;
    b.staged.get_mut(&TILE).unwrap().result_digest[3] ^= 1;
    b
}
#[test]
fn logical_diff_localizes_bits_and_absence_in_every_section() {
    let a = state();
    let b = flipped();
    let diff = diff_checkpoints(&a, &b);
    let paths = [
        ("META", "origin[0]"),
        ("VARIANTS", ".epoch"),
        ("LINKS", ".tag"),
        ("POLICIES", "[OffMeshLinkId(0)]"),
        ("OBSTACLES", ".footprint[1][0]"),
        ("FACE_MASKS", "SurfaceKey"),
        ("SEAM_MASKS", "[30]"),
        ("DIRTY_QUEUE", ".waiting_age"),
        ("STAGED", ".result_digest[3]"),
    ];
    assert_eq!(diff.0.len(), paths.len());
    for (d, (section, path)) in diff.0.iter().zip(paths) {
        assert_eq!(d.section, section);
        assert!(d.path.contains(path));
        assert_eq!(d.kind, DiffKind::Changed);
        let l = d.left_bits.as_ref().unwrap();
        let r = d.right_bits.as_ref().unwrap();
        assert_eq!(l.len(), r.len());
        assert_eq!(l[0] ^ r[0], 1);
        assert_eq!(l[1..], r[1..]);
    }
    let empty = PortableCheckpoint {
        meta: a.meta,
        ..Default::default()
    };
    for (left, right, kind) in [
        (&a, &empty, DiffKind::MissingRight),
        (&empty, &a, DiffKind::MissingLeft),
    ] {
        let missing = diff_checkpoints(left, right);
        assert_eq!(missing.0.len(), 8);
        for (d, (name, _)) in missing.0.iter().zip(&paths[1..]) {
            assert_eq!(d.section, *name);
            assert_eq!(d.kind, kind);
            assert_eq!(d.left_bits.is_none(), kind == DiffKind::MissingLeft);
            assert_ne!(d.left_bits.is_some(), d.right_bits.is_some())
        }
    }
}
#[test]
fn sparse_closure_removal_order_and_digest_guards() {
    let a = state();
    let mut b = flipped();
    let other = (IslandId(0), TileCoord(2, -1));
    b.meta.dimension = 3;
    b.meta.origin[1] = 1.;
    b.meta.topology = TopologyRevision(8);
    b.meta.admission = AdmissionRevision(9);
    b.meta.pose = PoseRevision(3);
    b.meta.connectivity_complete = false;
    b.variants.insert(
        other,
        ActiveVariant {
            variant: TileVariantId(19),
            epoch: TileEpoch(4),
        },
    );
    b.dirty_queue.insert(
        other,
        DirtyEntry {
            waiting_age: 12,
            ..Default::default()
        },
    );
    b.policies
        .insert(OffMeshLinkId(1), OffMeshLinkPolicy::Closed);
    assert_eq!(b.work_order(), [other, TILE]);
    let empty = PortableCheckpoint::default();
    for (base, target) in [(&a, &b), (&b, &a), (&a, &empty), (&empty, &a), (&a, &a)] {
        let raw = target.encode().unwrap();
        assert_eq!(&raw[..8], b"HODXCP\x01\0");
        assert_eq!(target.digest(), *blake3::hash(&raw).as_bytes());
        let decoded = PortableCheckpoint::decode(&raw).unwrap();
        assert_eq!(raw, decoded.encode().unwrap());
        assert_eq!(decoded.work_order(), target.work_order());
        let d = compute_delta(base, target);
        let bytes = d.encode().unwrap();
        assert_eq!(&bytes[..8], b"HODXDL\x01\0");
        let patch = SparseDelta::decode(&bytes).unwrap();
        assert_eq!(bytes, patch.encode().unwrap());
        let applied = apply_delta(base, &patch).unwrap();
        assert_eq!(raw, applied.encode().unwrap());
        assert!(diff_checkpoints(target, &applied).is_empty());
    }
    let mut d = compute_delta(&a, &b);
    assert_eq!(apply_delta(&b, &d), Err(CookError::BaseDigestMismatch));
    d.target_digest[5] ^= 1;
    assert_eq!(apply_delta(&a, &d), Err(CookError::TargetDigestMismatch));
    let mut d = compute_delta(&a, &a);
    assert_eq!(d.encode().unwrap().len(), 16 + 1 + 9 + 64);
    d.links.insert(LINK, Some(link()));
    assert_eq!(apply_delta(&a, &d), Err(CookError::NonCanonical));
}

// Directory offsets are computed independently of the decoder.
fn section(frame: &[u8], tag: u8) -> usize {
    let count = frame[16] as usize;
    let mut offset = 17 + 9 * count;
    for i in 0..count {
        let pos = 17 + 9 * i;
        if frame[pos] == tag {
            return offset;
        }
        offset += u64::from_le_bytes(frame[pos + 1..pos + 9].try_into().unwrap()) as usize;
    }
    panic!("missing tag")
}
#[test]
fn invalid_nested_lengths_floats_indices_and_keys_are_rejected() {
    let bytes = products(rect().compile(grid()).unwrap()).encode().unwrap();
    let tiles = section(&bytes, 3);
    let first_vertex_count = tiles + 8 + 24 + 4;
    for offset in [
        8,
        18,
        tiles,
        first_vertex_count,
        section(&bytes, 4) + 8 + 8 + 2 * (24 + 5) + 8 + 16 + 4 + 9,
    ] {
        let mut bad = bytes.clone();
        bad[offset..offset + 8].copy_from_slice(&u64::MAX.to_le_bytes());
        assert!(CookedBundle2d::decode(&bad).is_err());
    }
    for v in [-0., f64::INFINITY, f64::NAN] {
        let mut bad = bytes.clone();
        bad[first_vertex_count + 8..first_vertex_count + 16].copy_from_slice(&v.to_le_bytes());
        assert_eq!(CookedBundle2d::decode(&bad), Err(CookError::NonCanonical))
    }
    let mut bad = bytes.clone();
    bad[tiles + 32..tiles + 36].copy_from_slice(&1000u32.to_le_bytes());
    assert_eq!(
        CookedBundle2d::decode(&bad),
        Err(CookError::InvalidReference)
    );
    let mut bad = bytes.clone();
    let n = u64::from_le_bytes(
        bad[first_vertex_count..first_vertex_count + 8]
            .try_into()
            .unwrap(),
    ) as usize;
    let tri = first_vertex_count + 24 + n * 24;
    bad[tri..tri + 4].copy_from_slice(&u32::MAX.to_le_bytes());
    assert!(CookedBundle2d::decode(&bad).is_err());
    let mut cp = state();
    cp.policies
        .insert(OffMeshLinkId(1), OffMeshLinkPolicy::Closed);
    let mut bad = cp.encode().unwrap();
    let k = section(&bad, 4) + 8;
    bad[k + 9..k + 17].fill(0);
    assert_eq!(
        PortableCheckpoint::decode(&bad),
        Err(CookError::NonCanonical)
    );
    let mut bad = cp.encode().unwrap();
    let k = section(&bad, 4) + 8;
    bad[k..k + 8].copy_from_slice(&2u64.to_le_bytes());
    assert_eq!(
        PortableCheckpoint::decode(&bad),
        Err(CookError::NonCanonical)
    );
    let mut bad = cp.encode().unwrap();
    let k = section(&bad, 5) + 8 + 8 + 8;
    bad[k..k + 8].copy_from_slice(&u64::MAX.to_le_bytes());
    assert!(PortableCheckpoint::decode(&bad).is_err());
    let mut bad = compute_delta(&PortableCheckpoint::default(), &cp)
        .encode()
        .unwrap();
    let k = section(&bad, 5) + 8 + 8;
    bad[k] = 2;
    assert_eq!(SparseDelta::decode(&bad), Err(CookError::NonCanonical));
}
macro_rules! stress {
    ($ty:ty,$frame:expr) => {{
        let valid = $frame;
        for length in 0..valid.len() {
            assert!(<$ty>::decode(&valid[..length]).is_err());
        }
        let mut extra = valid.clone();
        extra.push(0);
        assert!(<$ty>::decode(&extra).is_err());
        let len = (extra.len() - 16) as u64;
        extra[8..16].copy_from_slice(&len.to_le_bytes());
        assert!(<$ty>::decode(&extra).is_err());
        let mut bad = valid.clone();
        bad[17] = 0xff;
        assert!(<$ty>::decode(&bad).is_err());
        let mut budget = BinaryBudget::default();
        <$ty>::decode_with_budget(&valid, &mut budget).unwrap();
        let used = budget.used();
        assert!(used > valid.len() as u64);
        let limits = BinaryLimits {
            max_payload_bytes: valid.len() as u64,
            max_total_bytes: used - 1,
        };
        assert_eq!(
            <$ty>::decode_with_limits(&valid, limits),
            Err(CookError::Wire(WireError::BudgetExhausted))
        );
        let mut budget = BinaryBudget::new(BinaryLimits {
            max_total_bytes: used * 2 - 1,
            ..limits
        });
        <$ty>::decode_with_budget(&valid, &mut budget).unwrap();
        assert_eq!(
            <$ty>::decode_with_budget(&valid, &mut budget),
            Err(CookError::Wire(WireError::BudgetExhausted))
        );
        assert_eq!(
            <$ty>::decode_with_limits(
                &valid,
                BinaryLimits {
                    max_payload_bytes: 0,
                    ..limits
                }
            ),
            Err(CookError::Wire(WireError::PayloadTooLarge))
        );
        let mut mutated = valid.clone();
        for i in 0..valid.len() {
            for bit in 0..8 {
                mutated[i] = valid[i] ^ (1 << bit);
                if let Ok(decoded) = <$ty>::decode(&mutated) {
                    assert_eq!(decoded.encode().unwrap(), mutated)
                }
            }
            mutated[i] = valid[i];
        }
    }};
}
#[test]
fn truncated_mutated_and_cumulatively_over_budget_frames() {
    let small = mesh(vec![[0., 0.], [2., 0.], [0., 1.]], vec![[0, 1, 2]]);
    stress!(
        CookedBundle2d,
        small.clone().compile(grid()).unwrap().encode().unwrap()
    );
    stress!(
        CookedBundle3d,
        ramp(small).compile(grid()).unwrap().encode().unwrap()
    );
    stress!(PortableCheckpoint, state().encode().unwrap());
    stress!(
        SparseDelta,
        compute_delta(&PortableCheckpoint::default(), &state())
            .encode()
            .unwrap()
    );
}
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
fn v1_wire_fingerprints() {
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
            "add0c014090d7b5dc17ebe311ea5dc1c6aed283ecbd0ab9d7c56a99a04195dc1",
            "8b45071271f02b02783c7fb56918818f473712bf2a7a9c14c33470b7197e2996",
            "1e2cefb2aabf19314c231eba935d2eadf3e2a119d9eea51329f545be4d2c5771",
            "bee87eceb97a1a0e0b3a52dcc030ebbc3635967e5a39748020c7a54234deebbb",
        ]
    );
}
