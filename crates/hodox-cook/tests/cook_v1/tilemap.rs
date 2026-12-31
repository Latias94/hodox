use super::*;
use TilemapMeshMode::{GreedyRectMerged, PerCell};

fn chunk(n: usize, coord: TileCoord) -> TilemapChunk2d {
    TilemapChunk2d {
        coord,
        width: n,
        height: n,
        cell_size: [1.; 2],
        cells: vec![Some(area(0)); n * n],
        layer_id: 0,
        profile: profile(),
        wall_clearance: WallClearanceConvention::ErodedAgentCenter,
        area_costs: [1.; AREA_COUNT],
    }
}

#[test]
fn alignment_empty_and_sliced_fallback() {
    let mut c = chunk(3, TileCoord(-2, 3));
    c.cells.fill(None);
    for mode in [PerCell, GreedyRectMerged] {
        let result = compile_tilemap_2d_tile(&c, TileGridSpec::origin_zero(3.), mode).unwrap();
        assert!(result.tile.is_none() && result.borders.is_empty());
        assert_eq!(
            compile_tilemap_2d_tile(&c, TileGridSpec::origin_zero(3.0000000000000004), mode),
            Err(CookError::GridMismatch)
        );
        let map = Tilemap2d::from_bool_grid_rect(2, 2, [1.25, 0.5], &[true; 4], None);
        let raw = compile_tilemap_2d_to_raw(&map).unwrap();
        assert_eq!(
            compile_tilemap_2d(&map, grid(), mode).unwrap(),
            raw.compile(grid()).unwrap()
        );
    }
    c.width = 0;
    assert_eq!(
        compile_tilemap_2d_tile(&c, grid(), PerCell),
        Err(CookError::GridMismatch)
    );
    c.width = usize::MAX;
    assert!(compile_tilemap_2d_tile(&c, grid(), PerCell).is_err());
}

#[test]
fn global_planes_and_layer_scoped_contracts() {
    let grid = TileGridSpec::new([-0.7, 0.2], 1.);
    let mut all = Vec::new();
    for layer in [0, u64::MAX] {
        for x in [-3, -2] {
            let mut c = chunk(10, TileCoord(x, -1));
            c.layer_id = layer;
            c.cell_size = [0.1, 0.2];
            c.height = 5;
            c.cells.truncate(50);
            let product = compile_tilemap_2d_tile(&c, grid, GreedyRectMerged).unwrap();
            assert_eq!(product.borders.len(), 30);
            assert!(
                product
                    .borders
                    .windows(2)
                    .all(|w| (w[0].side, w[0].edge_index) < (w[1].side, w[1].edge_index))
            );
            all.push(product);
        }
    }
    let seams = reconcile_tilemap_seams_2d(&all).unwrap();
    assert_eq!(seams.len(), 10);
    for (&id, s) in &seams {
        assert_eq!(
            s.seam.provenance,
            SeamProvenance::ExplicitBorderContract(id)
        );
        assert_eq!(s.tile_a.island, s.tile_b.island);
    }
    all.reverse();
    assert_eq!(seams, reconcile_tilemap_seams_2d(&all).unwrap());
    let mut conflict = [all[0].clone(), all[2].clone()];
    conflict[0].borders[0].border_id = conflict[1].borders[0].border_id;
    assert_eq!(
        reconcile_tilemap_seams_2d(&conflict),
        Err(CookError::InvalidSeam)
    );
    all[0].borders[0].vertices[0][1] += 0.01;
    assert_eq!(
        reconcile_tilemap_seams_2d(&all),
        Err(CookError::InvalidSeam)
    );
}

// Independent grid oracle. A vertex strictly inside any triangle edge is a
// T-junction even if the mesh's indexed adjacency does not report one.
fn geometry(tile: &CookedTile2d, cells: &[Option<NavAreaId>]) {
    let mut degrees = vec![0; tile.vertices.len()];
    let mut measures = [0.; AREA_COUNT];
    for (&t, area) in tile.triangles.iter().zip(&tile.areas) {
        let points = t.map(|i| tile.vertices[i as usize]);
        let det = orient_2d(points);
        assert!(det > 0.);
        measures[area.index()] += det * 0.5;
        for i in 0..3 {
            degrees[t[i] as usize] += 1;
            let (a, b) = (points[i], points[(i + 1) % 3]);
            for &p in &tile.vertices {
                if p != a
                    && p != b
                    && (0..2).all(|k| a[k].min(b[k]) <= p[k] && p[k] <= a[k].max(b[k]))
                {
                    assert_ne!(
                        (p[0] - a[0]) * (b[1] - a[1]),
                        (p[1] - a[1]) * (b[0] - a[0]),
                        "{p:?} on {a:?}..{b:?}"
                    );
                }
            }
        }
    }
    for a in cells.iter().flatten() {
        measures[a.index()] -= 1.;
    }
    assert_eq!(measures, [0.; AREA_COUNT]);
    assert!(degrees.iter().all(|d| (1..=8).contains(d)));
}

#[test]
fn merged_perimeter_strips_and_internal_breakpoints() {
    for n in [3, 5, 16] {
        let mut c = chunk(n, TileCoord(0, 0));
        let grid = TileGridSpec::origin_zero(n as f64);
        let result = compile_tilemap_2d_tile(&c, grid, GreedyRectMerged).unwrap();
        let room = result.tile.unwrap();
        assert_eq!(room.vertices.len(), 4 * n);
        assert_eq!(room.triangles.len(), 4 * n - 2);
        assert_eq!(result.borders.len(), 4 * n);
        assert!(
            room.vertices
                .iter()
                .all(|p| p.contains(&0.) || p.contains(&(n as f64)))
        );
        geometry(&room, &c.cells);
        for (i, cell) in c.cells.iter_mut().enumerate() {
            let (x, y) = (i % n, i / n);
            if x > n / 2 && y % 3 == 1 {
                *cell = None;
            } else if x > n / 3 && y % 2 == 0 {
                *cell = Some(area(2));
            }
        }
        let tile = compile_tilemap_2d_tile(&c, grid, GreedyRectMerged)
            .unwrap()
            .tile
            .unwrap();
        geometry(&tile, &c.cells);
    }
    for mask in 1..512 {
        let mut c = chunk(3, TileCoord(0, 0));
        for (i, cell) in c.cells.iter_mut().enumerate() {
            if mask & (1 << i) == 0 {
                *cell = None;
            }
        }
        let tile = compile_tilemap_2d_tile(&c, TileGridSpec::origin_zero(3.), GreedyRectMerged)
            .unwrap()
            .tile
            .unwrap();
        geometry(&tile, &c.cells);
        if mask == 17 {
            assert_eq!(tile.vertices.iter().filter(|&&p| p == [1., 1.]).count(), 2);
        }
    }
}

fn hex(orientation: HexOrientation) -> HexTilemap2d {
    let cells = [
        [1, 0],
        [0, 1],
        [-1, 1],
        [-1, 0],
        [0, -1],
        [1, -1],
        [2, 0],
        [6, 0],
    ]
    .into_iter()
    .map(|p| (p, area(1)))
    .collect();
    HexTilemap2d {
        orientation,
        origin: [0., 0.],
        radius: 1.,
        cells,
        profile: profile(),
        wall_clearance: WallClearanceConvention::SolidBoundary,
        area_costs: [1.; AREA_COUNT],
    }
}

#[test]
fn axial_indices_are_canonical_and_cut_without_cracks() {
    for orientation in [HexOrientation::Pointy, HexOrientation::Flat] {
        let mut map = hex(orientation);
        let mesh = compile_hex_tilemap_2d_to_raw(&map).unwrap();
        assert_eq!(mesh.triangles.len(), 32);
        assert_eq!(mesh.vertices.len(), 34);
        assert!(
            mesh.triangles
                .iter()
                .all(|t| orient_2d(t.map(|i| mesh.vertices[i as usize])) > 0.)
        );
        let bundle = compile_hex_tilemap_2d(&map, grid()).unwrap();
        check_seams(&bundle);
        assert_eq!(
            CookedBundle2d::decode(&bundle.encode().unwrap()).unwrap(),
            bundle
        );
        map.cells.reverse();
        assert_eq!(compile_hex_tilemap_2d_to_raw(&map).unwrap(), mesh);
        map.cells.push(map.cells[0]);
        assert!(compile_hex_tilemap_2d_to_raw(&map).is_err());
        map.cells.pop();
        for bad in [0., -1., f64::NAN, f64::INFINITY] {
            map.radius = bad;
            assert!(compile_hex_tilemap_2d_to_raw(&map).is_err());
        }
    }
}

#[cfg(feature = "2d")]
#[path = "tilemap_runtime.rs"]
mod runtime;

#[test]
fn dense_axial_fans_have_six_incidents_at_interior_corners() {
    for orientation in [HexOrientation::Pointy, HexOrientation::Flat] {
        let mut map = hex(orientation);
        map.cells = (-3..=3)
            .flat_map(|q| (-3..=3).map(move |r| ([q, r], area(0))))
            .collect();
        let mesh = compile_hex_tilemap_2d_to_raw(&map).unwrap();
        let mut counts = vec![0; mesh.vertices.len()];
        for i in mesh.triangles.iter().flatten() {
            counts[*i as usize] += 1;
        }
        assert_eq!(counts.iter().max(), Some(&6));
        assert_eq!(counts.iter().filter(|&&n| n == 6).count(), 72);
    }
}

#[test]
fn partial_tiles_match_explicit_blocked_padding() {
    let grid = TileGridSpec::new([-1., 0.], 2.);
    let mut map = Tilemap2d::from_bool_grid_rect(7, 3, [0.5, 1.], &[true; 21], None);
    map.origin = [-3., -2.];
    let mut padded = Tilemap2d::from_bool_grid_rect(8, 4, map.cell_size, &[false; 32], None);
    padded.origin = map.origin;
    for y in 0..3 {
        padded.cells[y * 8..y * 8 + 7].copy_from_slice(&map.cells[y * 7..y * 7 + 7]);
    }
    for mode in [PerCell, GreedyRectMerged] {
        let result = compile_tilemap_2d(&map, grid, mode).unwrap();
        assert_eq!(result.tiles.len(), 4);
        assert_eq!(result.seams.len(), 10);
        assert_eq!(result, compile_tilemap_2d(&padded, grid, mode).unwrap());
    }
}

#[test]
fn exact_pitch_and_full_tile_slot_budget_are_required() {
    let mut c = chunk(49, TileCoord(0, 0));
    c.cell_size = [1. / 49.; 2];
    assert_eq!(
        compile_tilemap_2d_tile(&c, grid(), PerCell),
        Err(CookError::GridMismatch)
    );
    let map = Tilemap2d::from_bool_grid(2, 1, 1., &[true; 2], None);
    assert_eq!(
        compile_tilemap_2d(&map, TileGridSpec::origin_zero(65536.), PerCell),
        Err(CookError::InvalidGeometry)
    );
}

#[test]
fn forged_and_repeated_border_declarations_fail_even_without_neighbors() {
    let result = compile_tilemap_2d_tile(
        &chunk(2, TileCoord(-2, 3)),
        TileGridSpec::origin_zero(2.),
        PerCell,
    )
    .unwrap();
    let invalid = |r| {
        assert_eq!(
            reconcile_tilemap_seams_2d(&[r]),
            Err(CookError::InvalidSeam)
        )
    };
    assert_eq!(
        reconcile_tilemap_seams_2d(&[result.clone(), result.clone()]),
        Err(CookError::InvalidSeam)
    );
    let mut forged = result.clone();
    forged.borders[0].border_id ^= 1;
    invalid(forged);
    let mut duplicate = result.clone();
    duplicate.borders.push(duplicate.borders[0]);
    invalid(duplicate);
    let [a, b] = [result.borders[0], result.borders[1]];
    let mut repeated_edge = result.clone();
    repeated_edge.borders[1] = TileBorderWitness2d {
        border_id: b.border_id,
        edge_index: b.edge_index,
        ..a
    };
    let mut swapped = repeated_edge.clone();
    swapped.borders[0] = TileBorderWitness2d {
        border_id: a.border_id,
        edge_index: a.edge_index,
        ..b
    };
    invalid(swapped);
    invalid(repeated_edge);
    let mut repeated_slot = result;
    repeated_slot.borders[1] = TileBorderWitness2d {
        border_id: a.border_id,
        edge_index: a.edge_index,
        ..b
    };
    invalid(repeated_slot);
}

#[test]
fn sliced_hex_degree_sweep() {
    for orientation in [HexOrientation::Flat, HexOrientation::Pointy] {
        let mut map = hex(orientation);
        map.cells = (-1..=1)
            .flat_map(|q| (-1..=1).map(move |r| ([q, r], area(0))))
            .collect();
        for x in -15..=0 {
            for y in -15..=0 {
                let grid = TileGridSpec::new([f64::from(x) / 4., f64::from(y) / 4.], 4.);
                let bundle = compile_hex_tilemap_2d(&map, grid).unwrap();
                for tile in bundle.tiles.values() {
                    let mut counts = vec![0; tile.vertices.len()];
                    for &i in tile.triangles.iter().flatten() {
                        counts[i as usize] += 1;
                    }
                    for (i, &n) in counts.iter().enumerate() {
                        assert!(
                            n <= 8,
                            "{grid:?} {orientation:?} {:?} {n}",
                            tile.vertices[i]
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn saddle_and_partial_tile_frames_keep_first_seen_vertex_order() {
    let mut map = Tilemap2d::from_bool_grid(7, 5, 1., &[true; 35], None);
    for i in [1, 7, 10, 18, 28] {
        map.cells[i] = None;
    }
    let hashes = [PerCell, GreedyRectMerged].map(|mode| {
        let bundle = compile_tilemap_2d(&map, TileGridSpec::origin_zero(4.), mode).unwrap();
        alloc::format!("{}", blake3::hash(&bundle.encode().unwrap()))
    });
    assert_eq!(
        hashes,
        [
            "dc91216ab78b481727cc1f291562caf0e2b27582b349cca8d6b5b1936046d250",
            "7bce412145c62b16577c27f178479eb5f374f4319c9a849ce9ab1a0b9752c955"
        ]
    );
}
