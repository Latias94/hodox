<div align="center">

<img alt="hodox" src="https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark-512.png" width="76">

# hodox

**Same inputs, same paths—on every platform, every replay.**

Pure-Rust 2D & 3D walkable-surface navigation with moving islands, exact dynamic obstacle carving, copy-on-write rollback, canonical wire codecs, and stateless ORCA avoidance—bit-identical across x86, ARM, and WebAssembly.

[![CI](https://github.com/Latias94/hodox/actions/workflows/ci.yml/badge.svg)](https://github.com/Latias94/hodox/actions/workflows/ci.yml)
[![Crates.io](https://img.shields.io/crates/v/hodox.svg)](https://crates.io/crates/hodox)
[![License](https://img.shields.io/badge/license-MIT%20or%20Apache--2.0-2dd4bf)](#license)
[![Rust](https://img.shields.io/badge/Rust-1.88%2B-f59e0b)](https://github.com/Latias94/hodox/blob/main/Cargo.toml)
[![no_std](https://img.shields.io/badge/no__std-%2B%20alloc-38bdf8)](#cargo-features)
[![WASM](https://img.shields.io/badge/WASM-simd128-0ea5e9)](#qualification)
[![Docs](https://img.shields.io/badge/docs-guide-0d9488)](https://frankorz.com/hodox/)

[**Live WASM Sandbox**](https://frankorz.com/hodox/sandbox/) · [**Guide**](https://frankorz.com/hodox/) · [**Host Integration**](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md) · [API Reference](https://docs.rs/hodox) · [Benchmarks](#benchmarks) · [Examples](#examples) · [Changelog](https://github.com/Latias94/hodox/blob/main/CHANGELOG.md)

</div>

From Ancient Greek *hodós* (“path” or “way”). Part of the Latias94 deterministic simulation family alongside [`verim`](https://crates.io/crates/verim), [`baryx`](https://crates.io/crates/baryx-3d), [`krisix`](https://crates.io/crates/krisix), [`prepose`](https://crates.io/crates/prepose), [`afterpose`](https://crates.io/crates/afterpose), [`reelback`](https://crates.io/crates/reelback), and [`nara`](https://github.com/Latias94/nara).

## Highlights

- **Cross-ISA 0-bit determinism.** Built on [`verim`](https://crates.io/crates/verim) 0.4 (`DeterministicFpGuard`, software subnormal/`-0.0` canonicalization, stable logical tie-breaking) with identical BLAKE3 digests across `aarch64 NEON`, `x86_64 SSE2`, `x86_64 AVX2`, `wasm32 Scalar4`, and `wasm32 SIMD128`.
- **Additive 2D & 3D walkable surfaces.** Enable `2d`, `3d`, or both in one build with provenance-checked inter-tile seams, stacked-floor profile admission, and `#![no_std]` + `alloc` (`#![forbid(unsafe_code)]`) zero-allocation hot queries.
- **Instant CoW rollback & clean-slate carving.** 32-way persistent `NavSnapshot` capture (`0.003 µs`) and restore (`0.67 µs`) over 2,048 tiles; Tier 1 exact dynamic carving masks cross-seam crossings immediately and publishes coupled tiles jointly from immutable bases.
- **Moving rigid islands & provisional streaming.** `NavIsland` poses (`2^24` origin rebasing), anchored `Open → DrainOnly → Closed` gangplanks, and `ProvisionalToken` streaming with generation-checked `TileOwner` retirement.
- **Stateless ORCA & bounded HODX Wire v1.** Standalone `verim`-only 3-tier avoidance (`hodox-avoid`) applying single-radius wall clearance, canonical `HODXBN`/`HODXCP`/`HODXDL v1` codecs (`hodox-cook`), and offline `spade`/`rerecast = "=1.0.0"` baking strictly isolated in `hodox-bake`.

## 30-second quickstart

Requires Rust **1.88+**. Add the dimensions you need:

```toml
[dependencies]
hodox = { version = "0.1", default-features = false, features = ["2d", "3d"] }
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
    tx.mount_tile(TileCoord(0, 0), tile.into());
    world.commit(tx).unwrap();

    let view = world.view();
    let filter = NavQueryFilter::all(profile);
    let mut scratch = QueryScratch::with_capacity(32, 8);
    let mut route = PathOutput2d::with_capacity(8);
    assert_eq!(
        view.query().find_path(DVec2::new(1., 3.), DVec2::new(3., 1.), filter, QueryBudget(512), &mut scratch, &mut route),
        SearchOutcome::Complete,
    );
    let walk = view.query().nav_raycast(DVec2::new(1., 3.), DVec2::new(2.25, 1.75), filter);
    assert_eq!(walk.outcome, NavRaycastOutcome::Clear);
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
    tx.mount_tile(TileCoord(0, 0), ramp.into());
    world.commit(tx).unwrap();

    let (snapshot, digest) = world.capture_with_digest();
    let hit = world.view().query().nearest_surface(DVec3::new(1., 0.6, 1.), DVec3::Y * 0.25, NavQueryFilter::all(profile)).unwrap();
    assert_eq!(hit.point.y, 0.5);
    world.restore(&snapshot);
    assert_eq!(world.digest(), digest);
}
```

> Integrating into a game engine, ECS loop, or rollback/AI stack? Read [**Host Engine Integration Best Practices**](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md) for canonical fixed-tick ordering, `1/256` m obstacle snapping, moving-island deadzones, ORCA wall rebasing, and flow-field projection.

## Benchmarks

Single-threaded release measurements on Apple Silicon (`aarch64-macos`, 14 logical CPUs, `verim` NEON, `cargo run --release --locked --manifest-path bench/Cargo.toml`). Hot query and avoidance paths sustain **0 B heap allocations** (verified by counting-allocator tests).

| Workload | p50 (µs) | p95 (µs) | p99 (µs) | Scale / notes |
| --- | ---: | ---: | ---: | --- |
| `cow_snapshot_capture` / `restore` | **0.003** / **0.67** | 0.003 / 0.83 | 0.003 / 1.04 | 2,048 tiles, 32-way persistent CoW |
| `cow_first_write_retained` | **6.54** | 6.75 | 8.04 | Single retained tile write on 2,048 tiles |
| `nearest_surface_2048_tiles` | **1.50** | 2.29 | 2.54 | `O(log N)` tile AABB culling |
| `find_path_funnel_2d` / `moving_ship` | **38.58** / **2.25** | 47.08 / 2.38 | 53.42 / 2.42 | 8 tiles / moving deck at `2^24` |
| `tier1_carve_2d_cross_seam` / `3d_ramp` | **866.2** / **553.0** | 1122.9 / 602.0 | 1278.6 / 621.2 | Exact clean-slate coupled carving |
| `orca_batch_30` / `200` / `1000` | **21.96** / **402.0** / **2696.5** | 29.33 / 479.3 / 2896.0 | 32.17 / 508.5 / 3013.8 | 2 walls, 0 B hot-path alloc |

<details>
<summary>All 18 measured workloads (including 2,048-tile pathing, walls, and HODXBN/CP/DL wire round-trips)</summary>

| Operation | Samples | p50 (µs) | p95 (µs) | p99 (µs) | max (µs) |
| --- | ---: | ---: | ---: | ---: | ---: |
| `tier0_variant_switch` | 250 | 5.92 | 7.13 | 8.88 | 9.75 |
| `cow_snapshot_capture` (2,048 tiles) | 250 | 0.003 | 0.003 | 0.003 | 0.003 |
| `cow_first_write_retained` (2,048 tiles) | 250 | 6.54 | 6.75 | 8.04 | 8.96 |
| `cow_snapshot_restore` (2,048 tiles) | 250 | 0.67 | 0.83 | 1.04 | 5.25 |
| `cow_snapshot_drop` (2,048 tiles) | 250 | 0.58 | 0.67 | 0.83 | 1.21 |
| `tier1_carve_2d_cross_seam` | 50 | 866.17 | 1122.92 | 1278.58 | 1278.58 |
| `tier1_carve_3d_sloped_ramp` | 50 | 553.00 | 602.04 | 621.21 | 621.21 |
| `find_path_funnel_2d` (8 tiles) | 250 | 38.58 | 47.08 | 53.42 | 65.04 |
| `find_path_funnel_moving_ship` (`2^24`) | 250 | 2.25 | 2.38 | 2.42 | 3.08 |
| `nav_raycast_and_walls` | 250 | 11.46 | 16.29 | 19.83 | 23.29 |
| `nearest_surface_2048_tiles` | 250 | 1.50 | 2.29 | 2.54 | 2.88 |
| `find_path_funnel_2048_tiles` | 50 | 3914.88 | 4407.96 | 4469.63 | 4469.63 |
| `collect_wall_segments_2048_tiles` | 250 | 37.92 | 48.38 | 51.88 | 53.33 |
| `cook_slice_and_encode_hodxbn` (32 tiles) | 50 | 76.58 | 116.75 | 147.92 | 147.92 |
| `checkpoint_export_delta_restore` | 50 | 381.38 | 464.58 | 472.17 | 472.17 |
| `orca_batch_30` | 250 | 21.96 | 29.33 | 32.17 | 36.38 |
| `orca_batch_200` | 250 | 402.04 | 479.29 | 508.50 | 521.75 |
| `orca_batch_1000` | 50 | 2696.54 | 2895.96 | 3013.75 | 3013.75 |

</details>

## Qualification

Both [ADR-0006](https://github.com/Latias94/hodox/blob/main/docs/adr/ADR-0006-wire-formats-and-qualification-gates.md) release gates pass on `v0.1.0`:

- **Gate A (5-target cross-ISA parity):** `parity_runner` replays four deterministic scenarios (siege breach + `HODXCP/DL v1`, cross-seam + 3D ramp carving + rollback, moving ship at `2^24`, and 30/200-agent ORCA) with identical BLAKE3 digest `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` across `aarch64-macos+neon`, `x86_64-windows+sse2`, `x86_64-windows+avx2`, `wasm32-wasi+scalar`, and `wasm32-wasi+simd128` (plus `BigRational`/Dijkstra oracles, `ddmin`, and 5,120-input fuzz smoke tests).
- **Gate B (`nara` host migration):** All four anchors pass on `aarch64-macos` + Wasm32 compilation (`tests/hodox_gate_b.rs` — 2D holes/doorway/ORCA, 3D stacked ramps + moving `NavIsland` gangplank, provisional streaming cancel/retire, and `F40 → F44` rollback during pending carve + active traversal + `krisix-spatial` FlowField projection + portable `HODXCP`/`HODXDL` recovery).

## Workspace architecture

Four publishable crates keep offline voxelization/triangulation strictly outside the `#![no_std]` runtime (`#![forbid(unsafe_code)]`, MSRV **1.88**):

| Crate | Role | `no_std` | Dependencies |
| --- | --- | :---: | --- |
| [hodox](https://github.com/Latias94/hodox/tree/main/crates/hodox) | 2D/3D surfaces, seams, hierarchical A\*, funnel, `PathCorridor`, CoW `NavSnapshot`, `NavIsland`, Tier 1 carve | Yes (`alloc`) | `verim`, `blake3` (`pure`) |
| [hodox-avoid](https://github.com/Latias94/hodox/tree/main/crates/hodox-avoid) | Standalone stateless 3-tier ORCA velocity solver & platform velocity frames | Yes (`alloc`) | `verim` only |
| [hodox-cook](https://github.com/Latias94/hodox/tree/main/crates/hodox-cook) | Provenance-preserving 2D/3D tile slicer, `HODXBN`/`CP`/`DL v1` codecs, `diff_checkpoints`, `NavWorld` bridge | Yes (`alloc`) | `hodox`, `verim`, `blake3` |
| [hodox-bake](https://github.com/Latias94/hodox/tree/main/crates/hodox-bake) | Offline 2D contours/tilemaps (`spade`) and 3D meshes/voxels/heightfields (`rerecast = "=1.0.0"`) | `std` | `hodox-cook`, optional `spade` / `rerecast` |

Unpublished verification and tooling packages: [`hodox-oracle`](https://github.com/Latias94/hodox/tree/main/crates/hodox-oracle), [`bench/`](https://github.com/Latias94/hodox/tree/main/bench), [`fuzz/`](https://github.com/Latias94/hodox/tree/main/fuzz), [`sandbox/`](https://github.com/Latias94/hodox/blob/main/sandbox/README.md), and [`website/`](https://github.com/Latias94/hodox/tree/main/website).

## Cargo features

All crates keep `default = []`. For a lean 3D `#![no_std]` runtime with ORCA and `HODXBN` mounting:

```toml
[dependencies]
hodox = { version = "0.1", default-features = false, features = ["3d"] }
hodox-avoid = { version = "0.1", default-features = false }
hodox-cook = { version = "0.1", default-features = false, features = ["3d"] }
```

| Crate | Features | Effect |
| --- | --- | --- |
| `hodox` | `2d`, `3d`, `std` | Additive XY / XYZ facades (`hodox::d2`, `hodox::d3`) and optional `verim/std` AVX2 detection |
| `hodox-avoid` | `std` | Optional `verim/std` runtime SIMD detection |
| `hodox-cook` | `2d`, `3d`, `std` | Enables `mount_bundle_{2d,3d}`, `export_checkpoint_{2d,3d}`, and `restore_checkpoint_{2d,3d}` |
| `hodox-bake` | `2d`, `3d-rerecast` | Offline `spade` 2D triangulation / tilemap baking and `rerecast = "=1.0.0"` 3D baking |

## Examples

Run any example from the workspace root (`cargo run -p <crate> --features <feat> --example <name>`):

| Example | Crate & features | What it demonstrates |
| --- | --- | --- |
| [`hello_2d`](https://github.com/Latias94/hodox/blob/main/crates/hodox/examples/hello_2d.rs) | `hodox` (`2d`) | 2D route, surface raycast, corridor advance, funnel pull |
| [`hello_3d`](https://github.com/Latias94/hodox/blob/main/crates/hodox/examples/hello_3d.rs) | `hodox` (`3d`) | 3D ramp and stacked-sheet surface routing |
| [`moving_ship_boarding`](https://github.com/Latias94/hodox/blob/main/crates/hodox/examples/moving_ship_boarding.rs) | `hodox` (`3d`) | Moving `NavIsland` deck with `DrainOnly` gangplank hysteresis |
| [`dynamic_carve_and_rollback`](https://github.com/Latias94/hodox/blob/main/crates/hodox/examples/dynamic_carve_and_rollback.rs) | `hodox` (`2d`) | Cross-seam Tier 1 carving, budget deferral, and CoW rollback |
| [`provisional_streaming`](https://github.com/Latias94/hodox/blob/main/crates/hodox/examples/provisional_streaming.rs) | `hodox` (`2d`) | Provisional tile replacement, cancel isolation, `TileOwner` retirement |
| [`orca_doorway`](https://github.com/Latias94/hodox/blob/main/crates/hodox-avoid/examples/orca_doorway.rs) | `hodox-avoid` | Narrow-doorway crowd with single-radius wall clearance |
| [`bake_cook_mount`](https://github.com/Latias94/hodox/blob/main/crates/hodox-bake/examples/bake_cook_mount.rs) | `hodox-bake` (`2d,3d-rerecast`) | Offline 2D/3D bake → `HODXBN v1` encode → runtime mount |
| [`host_full_stack`](https://github.com/Latias94/hodox/blob/main/crates/hodox-oracle/examples/host_full_stack.rs) | `hodox-oracle` (`--all-features`) | Fixed-tick host loop with `NavWorld`, `hodox-avoid`, and `HODXCP/DL v1` |

## Documentation & verification

- [Architecture overview](https://github.com/Latias94/hodox/blob/main/ARCHITECTURE.md) · [Host integration guide](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md) · [ADRs](https://github.com/Latias94/hodox/blob/main/docs/adr/README.md) · [Verification matrix](https://github.com/Latias94/hodox/blob/main/AGENTS.md) · [Website & WASM sandbox](https://frankorz.com/hodox/)

Clean-room pure-Rust design informed by public algorithms from [Recast & Detour](https://github.com/recastnavigation/recastnavigation), [Rerecast](https://github.com/janhohenheim/rerecast), [RVO2](https://gamma.cs.unc.edu/RVO2/), [Polyanya](https://github.com/vleue/polyanya), [Spade](https://github.com/Stoeoef/spade), and [`verim`](https://crates.io/crates/verim).

## License

Dual-licensed under either [Apache-2.0](https://github.com/Latias94/hodox/blob/main/LICENSE-APACHE) or [MIT](https://github.com/Latias94/hodox/blob/main/LICENSE-MIT), at your option.
