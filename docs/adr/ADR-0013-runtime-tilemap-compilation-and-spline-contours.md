# ADR-0013: Runtime zero-`spade` 2D tilemap compilation and offline spline contours

- **Status**: Accepted
- **Date**: 2026-12-30
- **Extends**: [ADR-0001](ADR-0001-workspace-and-dependency-law.md), [ADR-0002](ADR-0002-numerical-precision-and-seam-provenance.md) and [ADR-0010](ADR-0010-offline-2d-planar-arrangement.md)

## Context & Decision Drivers

2D top-down action games, procedural roguelikes and destructible tilemap levels author walkability as rectangular or hexagonal cell grids yet need smooth continuous funnel movement on `NavWorld2d` — including runtime chunk rebuilding in Wasm shipping builds without shipping `spade` or `hodox-bake`. Meanwhile, `hodox-bake`'s `tilemap2d.rs` already needed zero `spade` dependencies, while offline 2D spline terrain authoring still lacked clean helpers converting closed or stroked polylines into valid `RawSurface2d` inputs.

Incremental per-tile compilation introduces two critical hazards against ADR-0002 and ADR-0008:

1. Rebuilding one tile with greedy rectangle merging (or independent local vertex IDs) breaks reciprocal seam matching against untouched neighbor tiles unless shared tile borders remain deterministically partitioned at cell resolution with global border provenance.
2. Reindexing triangles from `0..N` after removing a cell causes existing `SurfaceKey` values to silently resolve to a different cell's geometry, and center-fan triangulation of merged rectangles can exceed `MAX_ENDPOINT_INCIDENT_FACES = 8`.

## Decision Outcome

### 1. Promote zero-`spade` `Tilemap2d` compilation into `hodox-cook`

Move canonical `Tilemap2d` compilation into `hodox-cook` (`default = []`, `#![no_std]` + `alloc`, zero `spade`), keeping `hodox-bake::tilemap2d` as a thin backwards-compatible re-export/wrapper:

- **`TilemapMeshMode`**:
  - `PerCell` (default) emits two CCW triangles per walkable source cell with checkerboard saddle corner splitting. Aligned full and single-tile builds reserve `(local_y * chunk_w + local_x) * 2 + half` for every slot, including blocked cells and implicit padding. Twice the full tile slot count must fit in `u32` or compilation returns `CookError::InvalidGeometry`. Unaligned full builds slice each source triangle using `(map_y * map_width + map_x) * 2 + half` in the low 32 bits and a tile-local fragment index in the high 32 bits. With fixed grid, origin, pitch and stride, deleting a cell cannot reassign its ID to another cell. `compile_tilemap_2d_to_raw` returns geometry alone and a separate `RawMesh::compile` uses dense source indices.
  - `GreedyRectMerged`: explicit opt-in mode that merges maximal same-area axis-aligned rectangles **strictly inside each `NavTile` boundary**, splits every potential cross-tile border edge at original 1-cell grid intervals (even when currently blocked across the border), splits internal T-junctions along merged edges, and triangulates merged polygons **using perimeter vertices only** (monotone/ear-clipping strip, never center-fanning, keeping vertex degree well below `MAX_ENDPOINT_INCIDENT_FACES = 8`). Cross-mode path-cost equivalence is explicitly not promised; same-mode incremental vs full-rebuild canonical equivalence is guaranteed.
- **Global plane & alignment contract for incremental per-tile compilation**:
  - Single-tile compilation (`compile_tilemap_2d_tile`) requires exact alignment:
    `chunk_width * cell_size[0] == grid.tile_size` and `chunk_height * cell_size[1] == grid.tile_size`, with tile origin aligned to `grid.bounds(coord)` via the shared global plane function (avoiding binary64 drift such as `3 * 0.1 != 0.3`). Misaligned grids return `CookError::GridMismatch` (callers use full `compile_tilemap_2d` slicing instead).
  - Within the slot budget, aligned `compile_tilemap_2d` and incremental `compile_tilemap_2d_tile` invoke the same per-tile compiler. `TileBakeResult2d` retains the full tile resolution so reconciliation can recompute each border ID and reject duplicate slots or triangle edges. For adjacent replacements, `apply_tilemap_tiles_2d` stages all mounts and removals before registering each incident border once.
  - **Global border provenance**: Each exposed walkable cell edge on a tile boundary emits a `TileBorderWitness2d` carrying a deterministic global edge identity (`layer_id`, axis, global edge index) and exact cell-edge endpoints. Reconciling two neighboring tiles (`reconcile_tilemap_seams_2d`) pairs matching global edge witnesses into canonical `CookedSeam` records using `SeamProvenance::ExplicitBorderContract` and globally collision-free `border_id`s (never `seams.len()`), allowing Tile A to be rebuilt and committed with updated seams while untouched Tile B remains **byte-for-byte identical** and passes `commit -> export_checkpoint_2d -> restore`.
  - Empty (all-blocked) chunks return `tile: None` with empty border witnesses so hosts explicitly distinguish "loaded all-blocked" from "unloaded" without fabricating walkable triangles.
- **Feature gating** (preserving `hodox-cook` law):
  - `Tilemap2d`, `HexTilemap2d`, `TilemapMeshMode`, `compile_tilemap_2d`, `compile_tilemap_2d_tile`, `reconcile_tilemap_seams_2d` and `compile_hex_tilemap_2d` compile under `default = []`.
  - Mounting / runtime `NavTile2d` bridge helpers remain gated behind `feature = "2d"`.

### 2. Full-map Hex tilemap → `NavMesh2d` compilation in `hodox-cook`

- Add `HexTilemap2d` (`HexOrientation::{Pointy, Flat}`, `origin`, `radius`, walkable cells keyed by axial `(q, r)` with `Option<NavAreaId>`) and `compile_hex_tilemap_2d` in `hodox-cook` (zero `spade`):
  - Each walkable hex emits 4 CCW triangles from its 6 corners keyed by exact canonical integer corner coordinates (so adjacent hexes share exact vertex indices with zero floating-point crack drift and zero T-junctions), feeding directly into `RawMesh2d::compile(grid)`.

### 3. Offline 2D spline/polyline helpers in `hodox-bake`

- Keep arbitrary polygon arrangement and `spade` strictly inside `hodox-bake/2d`.
- Add clean offline polyline-to-surface helpers in `hodox-bake`:
  - `contour_from_closed_polyline(points, tolerance)`: deterministic Ramer–Douglas–Peucker simplification + canonicalization producing a validated `Contour2d` ring.
  - `domains_from_stroked_polyline(points, half_width, cap_segments)`: converts an open or self-intersecting/folded 2D polyline into convex per-segment capsules/quads (`Vec<WalkableDomain2d>`) that feed directly into `RawSurface2d::from_domains` so `hodox-bake`'s exact planar arrangement unions overlapping/self-intersecting strokes cleanly without ever producing invalid self-intersecting single `Contour2d` rings.

## Consequences & Trade-offs

- **Gains** — Procedural 2D tilemap games and Wasm shipping builds gain millisecond zero-`spade` runtime `NavTile2d` compilation and neighbor-preserving incremental dirty-chunk rebuilds, plus Hex-to-NavMesh continuous movement and safe offline spline stroking.
- **Costs** — Incremental single-tile compilation requires chunk-to-tile size alignment (`GridMismatch` otherwise); `GreedyRectMerged` preserves single-cell border breaks along tile seams to guarantee zero neighbor retriangulation.

## Verification

- Randomized incremental tile edits verifying: (1) untouched neighbor Tile B base product is byte-for-byte unchanged, (2) incremental `NavWorld2d` matches same-mode full `compile_tilemap_2d` bundle, (3) `commit -> export_checkpoint_2d -> restore -> find_path` succeeds without `MissingProvenance`, (4) deleting cell A never resolves old `SurfaceKey` to cell B in `PerCell` mode, (5) every merged polygon vertex in `GreedyRectMerged` obeys `incident_faces <= MAX_ENDPOINT_INCIDENT_FACES` and zero T-junctions.
- `ci/check_boundaries.py` confirming zero `spade` / `rerecast` / `std` in `hodox-cook` and `hodox-grid` under `--no-default-features` and `wasm32-unknown-unknown`.
- Self-intersecting folded polyline stroke tests in `hodox-bake` verifying valid unioned `RawMesh2d` output with zero self-intersection errors.
