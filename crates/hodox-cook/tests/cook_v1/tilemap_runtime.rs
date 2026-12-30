use super::*;
use hodox::{
    MAX_ENDPOINT_INCIDENT_FACES, NavWorld2d, OffMeshLinkDesc2d, PathOutput2d, QueryBudget,
    QueryScratch, SearchOutcome,
};

fn filter() -> NavQueryFilter {
    NavQueryFilter::new(profile(), NavAreaMask::ALL)
}
fn path(world: &NavWorld2d, from: [f64; 2], to: [f64; 2]) -> SearchOutcome {
    world.view().query().find_path(
        DVec2::from_array(from),
        DVec2::from_array(to),
        filter(),
        QueryBudget(1_000_000),
        &mut QueryScratch::with_capacity(4096, 2048),
        &mut PathOutput2d::with_capacity(1024),
    )
}

fn full(chunks: &[TilemapChunk2d; 4], grid: TileGridSpec, mode: TilemapMeshMode) -> CookedBundle2d {
    let n = chunks[0].width;
    let mut map = Tilemap2d::from_bool_grid(n * 2, n * 2, 1., &vec![true; 4 * n * n], profile());
    map.wall_clearance = chunks[0].wall_clearance;
    map.area_costs = chunks[0].area_costs;
    for chunk in chunks {
        for (i, &cell) in chunk.cells.iter().enumerate() {
            let x = chunk.coord.0 as usize * n + i % n;
            let y = chunk.coord.1 as usize * n + i / n;
            map.cells[2 * n * y + x] = cell;
        }
    }
    compile_tilemap_2d(&map, grid, mode).unwrap()
}

fn neighbor_bytes(bundle: &CookedBundle2d) -> Vec<u8> {
    let mut neighbors = bundle.clone();
    neighbors.tiles.remove(&TileKey::default());
    neighbors
        .seams
        .retain(|_, s| s.tile_a != TileKey::default() && s.tile_b != TileKey::default());
    neighbors.encode().unwrap()
}

#[test]
fn dirty_tile_reconciles_to_full_bytes_and_portable_roots() {
    let grid = TileGridSpec::origin_zero(4.);
    for mode in [PerCell, GreedyRectMerged] {
        let mut chunks = [
            TileCoord(0, 0),
            TileCoord(0, 1),
            TileCoord(1, 0),
            TileCoord(1, 1),
        ]
        .map(|coord| {
            let mut c = chunk(4, coord);
            c.area_costs[2] = 3.;
            c
        });
        let mut products = chunks
            .each_ref()
            .map(|c| compile_tilemap_2d_tile(c, grid, mode).unwrap());
        let mut bundle = full(&chunks, grid, mode);
        let neighbors = neighbor_bytes(&bundle);
        let mut world = mount_bundle_2d(&bundle).unwrap();
        let mut seed = 0x8a08_757f_u32;
        for tick in 0..32 {
            let c = &mut chunks[0];
            for cell in &mut c.cells {
                seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                *cell = match seed >> 30 {
                    0 => None,
                    1 => Some(area(2)),
                    _ => Some(area(0)),
                };
            }
            // Alternate a fully closed border, an open gate and a loaded empty chunk.
            let empty = tick % 8 == 0;
            let gate = tick % 2 == 1;
            let north = tick % 4 >= 2;
            if empty {
                c.cells.fill(None);
            } else {
                for i in 0..4 {
                    c.cells[12 + i] = None;
                    c.cells[4 * i + 3] = None;
                }
                c.cells[if north { 9 } else { 6 }] = Some(area(0));
                c.cells[if north { 13 } else { 7 }] = gate.then_some(area(2));
            }
            products[0] = compile_tilemap_2d_tile(c, grid, mode).unwrap();
            if let Some(tile) = &products[0].tile {
                bundle.tiles.insert(TileKey::default(), tile.clone());
            } else {
                bundle.tiles.remove(&TileKey::default());
            }
            bundle.seams = reconcile_tilemap_seams_2d(&products).unwrap();
            let mut tx = world.begin_transaction();
            apply_tilemap_tile_2d(&mut tx, &products[0], &bundle.seams).unwrap();
            world.commit(tx).unwrap();
            let rebuilt = full(&chunks, grid, mode);
            assert_eq!(neighbor_bytes(&rebuilt), neighbors);
            let bytes = bundle.encode().unwrap();
            assert_eq!(bytes, rebuilt.encode().unwrap());
            let decoded = CookedBundle2d::decode(&bytes).unwrap();
            let checkpoint = export_checkpoint_2d(&world, &decoded).unwrap();
            let captured = capture_portable_2d(
                &world,
                RootProductSource::Runtime { grid },
                None,
                CaptureScope::Full,
            )
            .unwrap();
            assert_eq!(captured.checkpoint, checkpoint);
            assert_eq!(
                captured.bundles[&decoded.digest().unwrap()]
                    .encode()
                    .unwrap(),
                bytes
            );
            let cp = PortableCheckpoint::decode(&checkpoint.encode().unwrap()).unwrap();
            world = restore_checkpoint_2d(&cp, &decoded).unwrap();
            let fresh = mount_bundle_2d(&rebuilt).unwrap();
            let (start, end, expected) = if empty {
                ([4.5, 1.5], [4.5, 6.5], SearchOutcome::Complete)
            } else {
                (
                    if north { [1.5, 2.5] } else { [2.5, 1.5] },
                    if north { [1.5, 4.5] } else { [4.5, 1.5] },
                    if gate {
                        SearchOutcome::Complete
                    } else {
                        SearchOutcome::Unreachable
                    },
                )
            };
            assert_eq!(path(&world, start, end), expected);
            assert_eq!(path(&fresh, start, end), expected);
        }
    }
}

#[test]
fn removed_slot_cannot_alias_surviving_surface() {
    let grid = TileGridSpec::origin_zero(2.);
    let mut c = chunk(2, TileCoord(0, 0));
    let mut world = NavWorld2d::default();
    let install = |world: &mut NavWorld2d, c: &TilemapChunk2d| {
        let product = compile_tilemap_2d_tile(c, grid, PerCell).unwrap();
        let mut tx = world.begin_transaction();
        apply_tilemap_tile_2d(&mut tx, &product, &BTreeMap::new()).unwrap();
        world.commit(tx).unwrap();
    };
    install(&mut world, &c);
    let key = |world: &NavWorld2d, x| {
        world
            .view()
            .query()
            .nearest_surface(DVec2::new(x, 0.25), DVec2::splat(0.1), filter())
            .unwrap()
            .key
    };
    let (a, b) = (key(&world, 0.75), key(&world, 1.75));
    assert_eq!([a.face, b.face], [LogicalFaceId(0), LogicalFaceId(2)]);
    c.cells[0] = None;
    c.cells[1] = Some(area(2));
    install(&mut world, &c);
    assert!(world.view().resolve_surface(a).is_none());
    assert_eq!(key(&world, 1.75), b);
    assert_eq!(world.view().effective_area(b), Some(area(2)));
}

#[test]
fn links_snap_on_merged_room_vertices_and_interiors() {
    for n in [3, 5, 16] {
        let map = Tilemap2d::from_bool_grid(n, n, 1., &vec![true; n * n], profile());
        let bundle =
            compile_tilemap_2d(&map, TileGridSpec::origin_zero(n as f64), GreedyRectMerged)
                .unwrap();
        let tile = &bundle.tiles[&TileKey::default()];
        let mut world = mount_bundle_2d(&bundle).unwrap();
        let mut tx = world.begin_transaction();
        let mut ids = Vec::new();
        for &p in tile
            .vertices
            .iter()
            .chain(&[[n as f64 * 0.5; 2], [0.7, 1.22]])
        {
            let desc = OffMeshLinkDesc2d::new(DVec2::from_array(p), DVec2::new(0.19, 0.27));
            ids.push(tx.create_link(desc, OffMeshLinkPolicy::Open).unwrap());
        }
        world.commit(tx).unwrap();
        let view = world.view();
        for id in ids {
            let link = view.link(id).unwrap();
            assert!(
                link.incident_faces
                    .iter()
                    .all(|faces| (1..=MAX_ENDPOINT_INCIDENT_FACES).contains(&faces.len()))
            );
        }
    }
}

#[test]
fn axial_ring_routes_across_cuts_but_not_into_the_hole_or_island() {
    for orientation in [HexOrientation::Pointy, HexOrientation::Flat] {
        let bundle = compile_hex_tilemap_2d(&hex(orientation), grid()).unwrap();
        let world = mount_bundle_2d(&bundle).unwrap();
        let center = |q: f64| match orientation {
            HexOrientation::Pointy => [q * verim::sqrt_f64(3.), 0.],
            HexOrientation::Flat => [q * 1.5, q * verim::sqrt_f64(3.) / 2.],
        };
        assert!(
            world
                .view()
                .query()
                .nearest_surface(DVec2::ZERO, DVec2::splat(0.01), filter())
                .is_none()
        );
        assert_eq!(
            path(&world, center(-1.), center(2.)),
            SearchOutcome::Complete
        );
        assert_eq!(
            path(&world, center(2.), center(6.)),
            SearchOutcome::Unreachable
        );
    }
}

#[test]
fn full_compilation_reserves_deleted_slots_even_across_cuts() {
    let grid = TileGridSpec::origin_zero(4.);
    for origin in [0., 0.25, 2.25] {
        let mut map = Tilemap2d::from_bool_grid(2, 1, 1., &[true; 2], profile());
        map.origin[0] = origin;
        let mount = |m: &Tilemap2d| {
            mount_bundle_2d(&compile_tilemap_2d(m, grid, PerCell).unwrap()).unwrap()
        };
        let key = |world: &NavWorld2d, x| {
            world
                .view()
                .query()
                .nearest_surface(DVec2::new(origin + x, 0.25), DVec2::splat(0.01), filter())
                .unwrap()
                .key
        };
        let before = mount(&map);
        let removed = key(&before, 0.5);
        let survivor = key(&before, 1.5);
        assert_eq!(survivor.face.0 as u32, 2);
        map.cells[0] = None;
        let after = mount(&map);
        assert!(after.view().resolve_surface(removed).is_none());
        assert_eq!(key(&after, 1.5), survivor);
    }
}

#[test]
fn adjacent_replacements_publish_once_and_survive_checkpoint() {
    let grid = TileGridSpec::origin_zero(2.);
    for (count, dirty) in [(2, 2), (3, 3), (4, 2)] {
        let width = count * 2;
        let mut map = Tilemap2d::from_bool_grid(width, 2, 1., &vec![true; width * 2], profile());
        map.wall_clearance = WallClearanceConvention::ErodedAgentCenter;
        let mut world = mount_bundle_2d(&compile_tilemap_2d(&map, grid, PerCell).unwrap()).unwrap();
        let products: Vec<_> = (0..count)
            .map(|i| {
                let mut c = chunk(2, TileCoord(i as i32, 0));
                if i < dirty {
                    c.cells[0] = None;
                    map.cells[2 * i] = None;
                }
                compile_tilemap_2d_tile(&c, grid, PerCell).unwrap()
            })
            .collect();
        let seams = reconcile_tilemap_seams_2d(&products).unwrap();
        assert_eq!(seams.len(), 2 * (count - 1) - (dirty - 1));
        let duplicate: Vec<_> = seams.values().chain(seams.values()).cloned().collect();
        let mut tx = world.begin_transaction();
        apply_tilemap_tiles_2d(
            &mut tx,
            &products[..dirty].iter().rev().collect::<Vec<_>>(),
            &duplicate,
        )
        .unwrap();
        world.commit(tx).unwrap();
        let bundle = compile_tilemap_2d(&map, grid, PerCell).unwrap();
        assert_eq!(bundle.seams, seams);
        let checkpoint = export_checkpoint_2d(&world, &bundle).unwrap();
        let restored = restore_checkpoint_2d(&checkpoint, &bundle).unwrap();
        assert_eq!(world.digest(), restored.digest());
        for w in [&world, &restored] {
            assert_eq!(
                path(w, [0.25, 1.5], [width as f64 - 0.25, 1.5]),
                SearchOutcome::Complete
            );
        }
    }
}

#[test]
fn clipped_flat_hex_corner_binds_all_incidents() {
    let mut map = hex(HexOrientation::Flat);
    map.cells = vec![([0, 0], area(0)), ([0, 1], area(0)), ([1, 0], area(0))];
    let bundle = compile_hex_tilemap_2d(&map, TileGridSpec::new([-1.75, -2.5], 4.)).unwrap();
    let p = DVec2::new(0.5, verim::sqrt_f64(3.) / 2.);
    let mut degree = 0;
    for tile in bundle.tiles.values() {
        let mut counts = vec![0; tile.vertices.len()];
        for &v in tile.triangles.iter().flatten() {
            counts[v as usize] += 1;
        }
        assert!(
            counts.iter().all(|&n| n <= MAX_ENDPOINT_INCIDENT_FACES),
            "{counts:?}"
        );
        for (&vertex, n) in tile.vertices.iter().zip(counts) {
            if vertex == p.to_array() {
                degree += n;
            }
        }
    }
    let mut world = mount_bundle_2d(&bundle).unwrap();
    let mut tx = world.begin_transaction();
    let id = tx
        .create_link(
            OffMeshLinkDesc2d::new(p, DVec2::new(0.1, 0.2)),
            OffMeshLinkPolicy::Open,
        )
        .unwrap();
    world.commit(tx).unwrap();
    assert!(degree > 0);
    assert_eq!(
        world.view().link(id).unwrap().incident_faces[0].len(),
        degree
    );
}
