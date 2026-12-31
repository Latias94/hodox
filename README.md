<div align="center">

<img alt="hodox" src="https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark-512.png" width="76">

# hodox

**Deterministic navigation for Rust · v0.4.0**

Plan turns on square or hex grids, walk continuous 2D and 3D surfaces, steer around obstacles and rewind a simulation tick.

[![CI](https://github.com/Latias94/hodox/actions/workflows/ci.yml/badge.svg)](https://github.com/Latias94/hodox/actions/workflows/ci.yml)
[![Crates.io](https://img.shields.io/crates/v/hodox.svg)](https://crates.io/crates/hodox)
[![License](https://img.shields.io/badge/license-MIT%20or%20Apache--2.0-2dd4bf)](#license)
[![Rust](https://img.shields.io/badge/Rust-1.88%2B-f59e0b)](https://github.com/Latias94/hodox/blob/main/Cargo.toml)
[![no_std](https://img.shields.io/badge/no__std-%2B%20alloc-38bdf8)](#cargo-features)
[![WASM](https://img.shields.io/badge/WASM-simd128-0ea5e9)](#qualification)
[![Docs](https://img.shields.io/badge/docs-guide-0d9488)](https://frankorz.com/hodox/)

[**Live WASM Sandbox**](https://frankorz.com/hodox/sandbox/) · [**Guide**](https://frankorz.com/hodox/) · [**Host Integration**](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md) · [API Reference](https://docs.rs/hodox) · [Benchmarks](#benchmarks) · [Examples](#examples) · [Changelog](https://github.com/Latias94/hodox/blob/main/CHANGELOG.md)

</div>

## Highlights

- **Plan a turn.** Use `hodox-grid` for integer A\*, jump point search, movement ranges with zones of control, symmetric visibility and shared multi-goal flow fields. `ChunkedGrid::edit_batch` rebuilds each touched chunk once.
- **Build a surface from cells.** Compile rectangular or axial hex maps at runtime with `hodox-cook` without `spade`. Rebuild an aligned rectangular chunk while keeping neighboring geometry intact.
- **Plan and move.** Choose the cheapest reachable goal with `find_path_to_any`, stop or slide along walls and update the live corridor from the faces actually visited.
- **Edit a running world.** Change a face’s area without rebuilding geometry. Carve boxes or convex footprints on moving islands and publish both sides of a blocked seam together.
- **Board moving platforms.** Bind a gangplank to every connected incident face at its endpoints. Close admission while the host finishes committed crossings.
- **Steer one agent or a crowd.** `solve_orca_agent`, `PreparedAvoidScene` and `solve_orca_batch` share the same bit-exact ORCA kernel, with directed masks, symmetric priorities and a separate wall horizon.
- **Rewind or reconnect.** Retain copy-on-write snapshots locally (~0.003 µs capture). Keep `HODXBN v1` assets and exchange `HODXCP v2` checkpoints and `HODXDL v2` deltas (`apply_delta` / `apply_delta_owned`).

## Choose your crates

Every crate ships with `default = []`. Pull in only what your simulation needs:

| Game genre | Minimal crates | Start here |
| --- | --- | --- |
| Turn-based tactics, SLG, roguelike | `hodox-grid` | [Grid navigation guide](https://frankorz.com/hodox/guides/grid-navigation/) |
| RTS, horde survival, multi-exit flow | `hodox-grid` + `hodox-avoid` | [Local avoidance guide](https://frankorz.com/hodox/guides/local-avoidance/) |
| 2D action / roguelite on editable tilemaps | `hodox` (`2d`) + `hodox-cook` (`2d`) + `hodox-avoid` | [Runtime tilemaps](https://frankorz.com/hodox/guides/baking-and-cooking/#runtime-tilemaps) |
| 3D multi-floor, moving ships, destructibles, rollback | `hodox` (`3d`) + `hodox-cook` (`3d`) + `hodox-avoid` (+ offline `hodox-bake`) | [Host integration guide](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md) |

## 30-second quickstart

Use Rust **1.88+**. Choose the crate that matches how your units move.

### Grid · Plan a turn on axial hexes

Add `hodox-grid = "0.4"` to `[dependencies]`. A budget of 20 buys two default hex steps.

```rust
use hodox_grid::{verim::fp_guard::DeterministicFpGuard, *};

fn main() -> Result<(), GridError> {
    let _guard = DeterministicFpGuard::enter();
    let grid = ChunkedGrid::from_dimensions(GridTopology::Hex, 8, 8, 4)?;
    let mut scratch = GridScratch::with_capacity(64);
    let mut range = ReachableRange::with_capacity(64);
    compute_reachable_into(&grid, GridCell::axial(1, 2), 20,
        &AreaMaskRule::default(), SearchOptions::default(), &mut scratch, &mut range)?;
    assert_eq!(range.cost(GridCell::axial(3, 0)), Some(20));
    Ok(())
}
```

### Tilemap · Compile and mount two tiles at runtime

Use `hodox-cook = { version = "0.4", features = ["2d"] }`. Compilation works with empty features. The `2d` bridge mounts the result.

```rust
use hodox_cook::{TileGridSpec, Tilemap2d, TilemapMeshMode, compile_tilemap_2d,
    hodox::verim::fp_guard::DeterministicFpGuard, mount_bundle_2d};

fn main() {
    let _guard = DeterministicFpGuard::enter();
    let open = [true, false, true, true, true, true, true, true];
    let map = Tilemap2d::from_bool_grid(4, 2, 1., &open, None);
    let bundle = compile_tilemap_2d(&map, TileGridSpec::origin_zero(2.),
        TilemapMeshMode::PerCell).unwrap();
    assert_eq!(bundle.seams.len(), 1);
    let _world = mount_bundle_2d(&bundle).unwrap();
}
```

`PerCell` preserves logical face IDs per cell across aligned incremental edits (`compile_tilemap_2d_tile` + `reconcile_tilemap_seams_2d` + `apply_tilemap_tiles_2d`), while `GreedyRectMerged` merges same-area rectangles per tile. See the [runtime tilemap guide](https://frankorz.com/hodox/guides/baking-and-cooking/#runtime-tilemaps) for stride rules and multi-tile edits.

### Surface queries

Enable either `hodox` dimension or both.

```toml
[dependencies]
hodox = { version = "0.4", default-features = false, features = ["2d", "3d"] }
```

### 2D · Mount a tile, find a path, and walk the surface

```rust
use hodox::d2::prelude::*;

fn main() {
    let _guard = DeterministicFpGuard::enter();
    let profile = AgentProfile::humanoid_default();
    let tile = NavTile2d::from_triangles(
        [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y].map(|v| v * 4.0),
        [[0, 1, 2], [0, 2, 3]], profile, WallClearanceConvention::SolidBoundary,
    ).unwrap();

    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(TileCoord(0, 0), tile);
    world.commit(tx).unwrap();

    let view = world.view();
    let filter = NavQueryFilter::all(profile);
    let mut scratch = QueryScratch::with_capacity(32, 8);
    let mut route = PathOutput2d::with_capacity(8);
    let query = view.query();
    let start = DVec2::new(1., 3.);
    let goal = DVec2::new(3., 1.);
    let budget = QueryBudget(512);
    assert_eq!(
        query.find_path(start, goal, filter, budget, &mut scratch, &mut route),
        SearchOutcome::Complete,
    );
    let here = query.nearest_surface(start, DVec2::ZERO, filter).unwrap().location();
    let mut visits = [SurfaceVisit::default(); 8];
    let walk = query.move_along_surface(
        SurfaceMotionRequest::stop(here, goal - start, budget),
        filter, &mut scratch, &mut visits,
    );
    assert_eq!(walk.outcome, SurfaceMotionOutcome::Complete);
    assert_eq!(route.corridor.move_position(
        walk.location, &visits[..walk.visited_count], &view, filter,
    ), CorridorMoveOutcome::Valid);
}
```

### 3D · Climb a ramp and rewind a CoW snapshot

```rust
use hodox::d3::prelude::*;

fn main() {
    let _guard = DeterministicFpGuard::enter();
    let profile = AgentProfile::humanoid_default();
    let ramp = NavTile3d::from_triangles(
        [DVec3::ZERO, DVec3::new(4., 2., 0.), DVec3::Z * 4.],
        [[0, 1, 2]], profile, WallClearanceConvention::SolidBoundary,
    ).unwrap();

    let mut world = NavWorld3d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(TileCoord(0, 0), ramp);
    world.commit(tx).unwrap();

    let (snapshot, digest) = world.capture_with_digest();
    let hit = world.view().query().nearest_surface(
        DVec3::new(1., 0.6, 1.), DVec3::Y * 0.25, NavQueryFilter::all(profile),
    ).unwrap();
    assert_eq!(hit.point.y, 0.5);
    let mut tx = world.begin_transaction();
    tx.unmount_tile(TileCoord(0, 0));
    world.commit(tx).unwrap();
    assert_ne!(world.digest(), digest);
    world.restore(&snapshot);
    assert_eq!(world.digest(), digest);
}
```

[Integrate a fixed-tick host](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md) · [Run the examples](#examples)

## Benchmarks

Measured on Apple Silicon (`macos aarch64`, 14 logical CPUs) with `verim` NEON and Rust 1.101.0. The `v0.4.0` release harness uses one worker, one warm-up per workload and nearest-rank percentiles. Each sample times one operation except snapshot capture, which averages 128 captures. Reproduce with `cargo run --release --locked --manifest-path bench/Cargo.toml`.

In `nara`'s real `neon_swarm_2d` harbor workload (254 triangles, 49 rotating OBB barge poses), upgrading from `v0.3.0` to `v0.4.0` cut carving from **16.80 ms/pose** to **0.505 ms/pose** (**33.2× faster**) and sped up the full 180-tick offscreen simulation by **7.86×**.

| Workload | p50 (µs) | p95 (µs) | p99 (µs) |
| --- | ---: | ---: | ---: |
| Capture snapshot · 2,048 tiles | 0.003 | 0.004 | 0.005 |
| Carve rotated box · 2 of 254 faces | 348.500 | 418.709 | 443.459 |
| Nearest surface · 2,048 tiles | 0.917 | 1.958 | 2.333 |
| Nearest surface · unbounded extent | 1.084 | 1.417 | 1.792 |
| Square8 A\* · 64 × 64 | 222.709 | 252.709 | 296.041 |
| Batch edit · 256 cells | 9.291 | 9.542 | 11.500 |
| Apply owned delta · one face | 26.333 | 37.625 | 39.459 |
| ORCA · 32 peers, 2 walls | 1.333 | 1.667 | 2.458 |
| Prepared ORCA · 32 peers, 64 walls, 64 discs | 4.125 | 5.292 | 10.000 |
| ORCA · all 33 agents, 2 walls | 38.625 | 47.041 | 52.042 |

In the two-wall doorway, one `solve_orca_agent` decision with 32 supplied peers took **1.333 µs** at p50. The full 33-agent batch took **38.625 µs** and returned the same bits for that agent.

<details>
<summary>All 36 workloads</summary>

| Operation | Samples | p50 (µs) | p95 (µs) | p99 (µs) | Max (µs) |
| --- | ---: | ---: | ---: | ---: | ---: |
| `tier0_variant_switch` | 250 | 7.292 | 9.750 | 21.584 | 37.667 |
| `cow_snapshot_capture` | 250 | 0.003 | 0.004 | 0.005 | 0.189 |
| `cow_first_write_retained` | 250 | 7.291 | 7.459 | 9.500 | 11.750 |
| `cow_snapshot_restore` | 250 | 0.792 | 0.917 | 1.000 | 1.000 |
| `cow_snapshot_drop` | 250 | 0.709 | 0.916 | 2.792 | 3.333 |
| `tier1_carve_2d_cross_seam` | 50 | 173.083 | 212.750 | 249.792 | 249.792 |
| `tier1_carve_3d_sloped_ramp` | 50 | 70.000 | 80.541 | 82.834 | 82.834 |
| `tier1_carve_2d_sparse_obb_254` | 50 | 348.500 | 418.709 | 443.459 | 443.459 |
| `find_path_funnel_2d` | 250 | 65.708 | 77.167 | 99.083 | 130.500 |
| `set_face_area_commit` | 250 | 10.125 | 10.917 | 16.834 | 26.166 |
| `find_path_funnel_moving_ship` | 250 | 4.000 | 4.166 | 5.250 | 13.500 |
| `find_path_to_any_3_goals` | 250 | 34.959 | 44.667 | 51.916 | 55.292 |
| `move_along_surface_stop` | 250 | 1.750 | 1.834 | 2.167 | 2.542 |
| `move_along_surface_slide` | 250 | 4.708 | 6.000 | 7.709 | 22.208 |
| `nav_raycast_and_walls` | 250 | 14.959 | 18.500 | 25.917 | 30.875 |
| `nearest_surface_2048_tiles` | 250 | 0.917 | 1.958 | 2.333 | 2.625 |
| `nearest_surface_unbounded_2048` | 250 | 1.084 | 1.417 | 1.792 | 30.208 |
| `find_path_funnel_2048_tiles` | 50 | 1055.542 | 1206.416 | 1232.375 | 1232.375 |
| `collect_wall_segments_2048_tiles` | 250 | 49.750 | 60.750 | 67.334 | 93.750 |
| `grid_astar_square8_64x64` | 250 | 222.709 | 252.709 | 296.041 | 348.750 |
| `grid_edit_batch_256` | 250 | 9.291 | 9.542 | 11.500 | 21.791 |
| `cook_slice_and_encode_hodxbn` | 50 | 95.292 | 107.917 | 165.958 | 165.958 |
| `hodxdl_v2_one_face_encode` | 50 | 0.083 | 0.125 | 0.125 | 0.125 |
| `hodxdl_v2_one_face_decode` | 50 | 0.208 | 0.250 | 0.333 | 0.333 |
| `hodxdl_v2_one_face_apply` | 50 | 28.250 | 28.459 | 31.375 | 31.375 |
| `hodxdl_v2_one_face_apply_owned` | 50 | 26.333 | 37.625 | 39.459 | 39.459 |
| `capture_portable_2d` | 50 | 60.833 | 90.083 | 123.542 | 123.542 |
| `restore_portable_2d` | 50 | 398.500 | 452.916 | 609.708 | 609.708 |
| `checkpoint_export_delta_restore` | 50 | 506.084 | 581.333 | 600.000 | 600.000 |
| `orca_batch_30` | 250 | 22.917 | 29.250 | 33.417 | 35.292 |
| `orca_batch_32` | 250 | 36.625 | 43.750 | 54.833 | 55.167 |
| `orca_agent_32_peers` | 250 | 1.333 | 1.667 | 2.458 | 70.208 |
| `orca_prepared_scene_agent` | 250 | 4.125 | 5.292 | 10.000 | 12.208 |
| `orca_batch_33` | 250 | 38.625 | 47.041 | 52.042 | 57.417 |
| `orca_batch_200` | 250 | 411.250 | 483.167 | 558.416 | 695.541 |
| `orca_batch_1000` | 50 | 2535.083 | 2681.167 | 2757.791 | 2757.791 |

</details>

## Qualification

**Gate A · v0.4.0** — all five targets (`aarch64-macos+neon`, `x86_64-windows+sse2`, `x86_64-windows+avx2`, `wasm32-wasi+scalar`, `wasm32-wasi+simd128`) matched bit for bit. The five-scenario v3 BLAKE3 digest remains `27f5189c47fc5695a1d538ecd25220ca69f969d0ca39eee9f4539b2fe4e3061d`.

Scenario 5 follows grid paths and visibility through rollback, feeds flow and walls into ORCA and checks runtime tilemap recovery. The allocation counter observed zero heap allocations in the provisioned hot queries across all five scenarios. Run `cargo run --release --locked -p hodox-oracle --bin parity_runner` to compare digests.

**Gate B** passed in `nara` for `v0.4.0` (26/26 host tests across `hodox-grid`, `TileGridProjection2d` adapters, runtime tilemaps, 2D/3D surfaces, moving islands and rollback, plus `perf_soak` `tilemap_edit_sync` and `neon_swarm_2d` rotating barge carving at 0.505 ms/pose vs 16.80 ms/pose in `v0.3.0`). See [qualification evidence](https://frankorz.com/hodox/benchmarks/qualification/).

## Workspace architecture

All five publishable crates use Edition 2024, Rust 1.88+ and `#![forbid(unsafe_code)]`. The four runtime crates use `#![no_std]` with `alloc`.

| Crate | Role | `no_std` | Dependencies |
| --- | --- | :---: | --- |
| [hodox](https://github.com/Latias94/hodox/tree/main/crates/hodox) | 2D/3D routes, live corridors, motion, moving islands, area policy, carving and rollback | Yes (`alloc`) | `verim`, `blake3` (`pure`) |
| [hodox-avoid](https://github.com/Latias94/hodox/tree/main/crates/hodox-avoid) | Single-agent and batch ORCA, platform velocity frames | Yes (`alloc`) | `verim` only |
| [hodox-grid](https://github.com/Latias94/hodox/tree/main/crates/hodox-grid) | Square and hex routes, tactics, visibility, flow fields, walls and rollback | Yes (`alloc`) | `verim`, `blake3` (`pure`) |
| [hodox-cook](https://github.com/Latias94/hodox/tree/main/crates/hodox-cook) | Runtime tilemap and indexed mesh compilation, `HODXBN v1`, `HODXCP v2`, `HODXDL v2` and portable recovery | Yes (`alloc`) | `hodox`, `verim`, `blake3` |
| [hodox-bake](https://github.com/Latias94/hodox/tree/main/crates/hodox-bake) | Offline `WalkableDomain2d`, spline contours, heightfields and incremental `TiledBaker3d` | `std` | `hodox-cook`, optional `spade`, `rerecast`, `blake3` |

Verification and tooling live in [`hodox-oracle`](https://github.com/Latias94/hodox/tree/main/crates/hodox-oracle), [`bench/`](https://github.com/Latias94/hodox/tree/main/bench), [`fuzz/`](https://github.com/Latias94/hodox/tree/main/fuzz), [`sandbox/`](https://github.com/Latias94/hodox/blob/main/sandbox/README.md), and [`website/`](https://github.com/Latias94/hodox/tree/main/website).

## Cargo features

All five publishable crates use `default = []`. A 3D runtime with ORCA and bundle loading needs these dependencies.

```toml
[dependencies]
hodox = { version = "0.4", default-features = false, features = ["3d"] }
hodox-avoid = { version = "0.4", default-features = false }
hodox-cook = { version = "0.4", default-features = false, features = ["3d"] }
```

| Crate | Features | Effect |
| --- | --- | --- |
| `hodox` | `2d`, `3d`, `std` | Additive XY / XYZ facades (`hodox::d2`, `hodox::d3`) and optional `verim/std` AVX2 detection |
| `hodox-avoid` | `std` | Optional `verim/std` runtime SIMD detection |
| `hodox-grid` | `std` | All grid algorithms work with empty features. `std` forwards `verim/std` |
| `hodox-cook` | `2d`, `3d`, `std` | Enables dimension-specific mounting, `capture_portable_2d` / `capture_portable_3d` and restore bridges |
| `hodox-bake` | `2d`, `3d-rerecast` | Offline polyline helpers, `spade` 2D triangulation and `rerecast = "=1.0.0"` 3D baking |

## Examples

Run examples from the workspace root with `cargo run -p <crate> --example <name>`, adding the features listed below.

| Example | Crate & features | What it demonstrates |
| --- | --- | --- |
| [`hello_2d`](https://github.com/Latias94/hodox/blob/main/crates/hodox/examples/hello_2d.rs) | `hodox` (`2d`) | 2D route, surface raycast, corridor advance, funnel pull |
| [`hello_3d`](https://github.com/Latias94/hodox/blob/main/crates/hodox/examples/hello_3d.rs) | `hodox` (`3d`) | 3D ramp and stacked-sheet surface routing |
| [`moving_ship_boarding`](https://github.com/Latias94/hodox/blob/main/crates/hodox/examples/moving_ship_boarding.rs) | `hodox` (`3d`) | Moving `NavIsland` deck with `Open → DrainOnly → Closed` boarding |
| [`dynamic_carve_and_rollback`](https://github.com/Latias94/hodox/blob/main/crates/hodox/examples/dynamic_carve_and_rollback.rs) | `hodox` (`2d`) | Cross-seam Tier 1 carving, budget deferral, and CoW rollback |
| [`provisional_streaming`](https://github.com/Latias94/hodox/blob/main/crates/hodox/examples/provisional_streaming.rs) | `hodox` (`2d`) | Provisional tile replacement, cancel isolation, `TileOwner` retirement |
| [`tactics_and_flow`](https://github.com/Latias94/hodox/blob/main/crates/hodox-grid/examples/tactics_and_flow.rs) | `hodox-grid` | Square JPS, zones of control, hex A\*, visibility, two exits and directed walls |
| [`orca_doorway`](https://github.com/Latias94/hodox/blob/main/crates/hodox-avoid/examples/orca_doorway.rs) | `hodox-avoid` | Narrow-doorway crowd with single-radius wall clearance |
| [`bake_cook_mount`](https://github.com/Latias94/hodox/blob/main/crates/hodox-bake/examples/bake_cook_mount.rs) | `hodox-bake` (`2d,3d-rerecast`) | Offline 2D/3D bake → `HODXBN v1` encode → runtime mount |
| [`host_full_stack`](https://github.com/Latias94/hodox/blob/main/crates/hodox-oracle/examples/host_full_stack.rs) | `hodox-oracle` (`--all-features`) | Fixed-tick `solve_orca_agent`, `move_along_surface`, corridor update and `HODXCP/DL v2` recovery |

## Documentation & verification

- [Architecture overview](https://github.com/Latias94/hodox/blob/main/ARCHITECTURE.md) · [Host integration guide](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md) · [ADRs](https://github.com/Latias94/hodox/blob/main/docs/adr/README.md) · [Verification matrix](https://github.com/Latias94/hodox/blob/main/AGENTS.md) · [Website & WASM sandbox](https://frankorz.com/hodox/)

Clean-room pure-Rust design informed by public algorithms from [Recast & Detour](https://github.com/recastnavigation/recastnavigation), [Rerecast](https://github.com/janhohenheim/rerecast), [RVO2](https://gamma.cs.unc.edu/RVO2/), [Polyanya](https://github.com/vleue/polyanya), [Spade](https://github.com/Stoeoef/spade), and [`verim`](https://crates.io/crates/verim).

## License

Dual-licensed under either [Apache-2.0](https://github.com/Latias94/hodox/blob/main/LICENSE-APACHE) or [MIT](https://github.com/Latias94/hodox/blob/main/LICENSE-MIT), at your option.
