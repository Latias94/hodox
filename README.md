<p align="left">
  <img src="https://raw.githubusercontent.com/Latias94/hodox/main/docs/images/brand/hodox-mark-512.png" alt="hodox" width="76" />
</p>

# hodox

**Pure-Rust, `#![no_std]` + `alloc`, `#![forbid(unsafe_code)]`, cross-ISA bit-exact deterministic 2D & 2.5D/3D walkable-surface navigation and ORCA local avoidance microkernel.**

`hodox` handles tiled walkable surfaces, ramps, stacked floors, moving rigid islands, clean-slate dynamic obstacle carving, copy-on-write rollback snapshots, canonical wire serialization, and stateless local crowd avoidance — producing **0-bit deviation** across `Scalar4 == SSE2 == AVX2 == NEON == Wasm128`. The name comes from Ancient Greek *hodós*, meaning “path” or “way”.

[![Crates.io](https://img.shields.io/crates/v/hodox.svg)](https://crates.io/crates/hodox)
[![docs.rs](https://docs.rs/hodox/badge.svg)](https://docs.rs/hodox)
[![Docs & Live Sandbox](https://img.shields.io/badge/docs%20%26%20sandbox-frankorz.com-0d9488.svg)](https://frankorz.com/hodox/)
[![MSRV: 1.88](https://img.shields.io/badge/MSRV-1.88-orange.svg)](https://frankorz.com/hodox/reference/crates-and-msrv/)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](https://github.com/Latias94/hodox/blob/main/README.md#license)

[Live WASM Sandbox](https://frankorz.com/hodox/sandbox/) · [Quick Start](#quick-start) · [Examples](#runnable-examples) · [Host Integration](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md) · [Benchmarks](#measured-release-performance) · [Changelog](https://github.com/Latias94/hodox/blob/main/CHANGELOG.md) · [Documentation](https://frankorz.com/hodox/)

Part of the Latias94 deterministic simulation family alongside [`verim`](https://crates.io/crates/verim), [`baryx`](https://crates.io/crates/baryx-3d), [`krisix`](https://crates.io/crates/krisix), [`prepose`](https://crates.io/crates/prepose), [`afterpose`](https://crates.io/crates/afterpose), [`reelback`](https://crates.io/crates/reelback), and [`nara`](https://github.com/Latias94/nara).

---

## Core Design Pillars

- **Additive 2D & 2.5D/3D Walkable Surfaces with Seam Provenance**: Enable `2d`, `3d`, or both in one build with identical `verim` scalar types. Inter-tile portals require explicit `SeamProvenance` and profile-aware directed vertical interval admission so coincident walls stay closed and stacked floors never leak across layers.
- **5-Target Cross-ISA Bit-Exact Determinism**: Built on [`verim`](https://crates.io/crates/verim) 0.4 (`DeterministicFpGuard`, software subnormal/`-0.0` canonicalization, fixed reduction and stable logical-key tie-breaking) to guarantee **0-bit deviation** across `aarch64 NEON`, `x86_64 SSE2`, `x86_64 AVX2`, `wasm32 Scalar4`, and `wasm32 SIMD128` — verified against BLAKE3 golden digest `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809`.
- **32-Way Persistent CoW Snapshots & Clean-Slate Exact Carving**: `NavSnapshot2d`/`NavSnapshot3d` retain shared tile pages (`0.003 µs` capture, `0.67 µs` restore, `6.54 µs` single-tile retained write on 2,048 tiles) while regenerating branch-local publication authority on restore. Tier 1 dynamic obstacle carving masks cross-seam crossings immediately, rebuilds clean-slate from immutable base tiles via exact arithmetic, and publishes coupled tiles jointly under deterministic work budgets.
- **Moving Rigid `NavIsland`s, Anchored Links & Provisional Streaming**: Decouple rigid ship/elevator poses (`PoseRevision`, world/local rebasing up to `2^24`), manage boarding lifecycles with `OffMeshLinkPolicy::{Open, DrainOnly, Closed}` and dormant link rebinding, and stream region replacements via isolated `ProvisionalToken` candidates and generation-checked `TileOwner` retirement.
- **Stateless 3-Tier ORCA Avoidance (`hodox-avoid`)**: Standalone `#![no_std]` local velocity solver depending solely on `verim`. Pairs every wall segment with its `WallClearanceConvention` (`SolidBoundary` vs. `ErodedAgentCenter`) so agent radius is applied exactly once, converts moving-platform velocities cleanly, and runs with **0 heap allocations** on provisioned scratch.
- **Canonical Bounded HODX Wire v1 (`hodox-cook`) & Offline Baking (`hodox-bake`)**: `HODXBN v1` (cooked bundles), `HODXCP v1` (portable checkpoints including pending carve queues), `HODXDL v1` (base/target-verified sparse deltas), and structural `diff_checkpoints` all decode under a single cumulative `BinaryBudget`. Non-deterministic offline bakers (`spade` 2D, `rerecast = "=1.0.0"` 3D) stay strictly isolated in `hodox-bake`.

---

## Pipeline Architecture

```text
  2D Contours / Tilemaps  ·  3D Triangle Soups / Voxels / Heightfields
                                   │
                                   ▼
              hodox-bake   (offline std: spade 2D, rerecast 3D)
                                   │  RawMesh2d / RawMesh3d
                                   ▼
              hodox-cook   (#![no_std] + alloc: slicer + HODXBN / HODXCP / HODXDL v1)
                                   │  HODXBN v1 canonical asset
                                   ▼
                hodox      (#![no_std] + alloc, #![forbid(unsafe_code)])
                  ├── NavWorld2d / NavWorld3d  (tiles, seams, NavIsland, Tier 1 carve)
                  ├── NavSnapshot2d / 3d       (32-way CoW rollback + BLAKE3 digest)
                  └── NavView                  (A*, funnel, PathCorridor, raycast, walls)
                                   │  walls + clearance + platform frame
                                   ▼
              hodox-avoid  (#![no_std] + alloc, verim-only stateless 3-tier ORCA)
                                   │  feasible / fallback velocities
                                   ▼
              Host Engine  (commit motion via nav_raycast_from, rollback ring, flow fields)
```

---

## Workspace Crates & MSRV

The workspace targets **Rust 1.88** (`edition = "2024"`, resolver 3) and dual licensing under `MIT OR Apache-2.0`.

| Crate / Dir | Role | `no_std` | `forbid(unsafe)` |
|---|---|:---:|:---:|
| [`hodox`](https://github.com/Latias94/hodox/tree/main/crates/hodox) | 2D/3D surface topology, hierarchical Tile-Portal A\*, funnel, `PathCorridor`, raycast/walls, 32-way persistent CoW `NavSnapshot`, rigid moving `NavIsland`s, provisional streaming, and Tier 1 exact clean-slate carving. | Yes (`alloc`) | Yes |
| [`hodox-avoid`](https://github.com/Latias94/hodox/tree/main/crates/hodox-avoid) | Standalone stateless 3-tier ORCA/RVO local velocity solver depending solely on `verim`, with single-radius wall clearance, passive obstacles, priority weighting, and moving-platform frames. | Yes (`alloc`) | Yes |
| [`hodox-cook`](https://github.com/Latias94/hodox/tree/main/crates/hodox-cook) | Provenance-preserving 2D/3D tile slicer, bounded canonical `HODXBN`/`HODXCP`/`HODXDL v1` codecs, structural `diff_checkpoints`, and `NavWorld` mount/export/restore bridge. | Yes (`alloc`) | Yes |
| [`hodox-bake`](https://github.com/Latias94/hodox/tree/main/crates/hodox-bake) | Offline `std` baking for 2D contours/holes/tilemaps (`spade`) and 3D meshes/tiled voxels/heightfields (`rerecast = "=1.0.0"`) producing canonical `CookedBundle` assets. | `std` | Yes |
| [`hodox-oracle`](https://github.com/Latias94/hodox/tree/main/crates/hodox-oracle) | Unpublished test & qualification crate: independent exact `BigRational` geometry and exhaustive Dijkstra oracles, `ddmin` minimizer, counting-allocator gates, and cross-ISA `parity_runner`. | `std` | Yes |
| [`bench/`](https://github.com/Latias94/hodox/tree/main/bench) | Standalone 18-operation release percentile benchmark harness (`p50`/`p95`/`p99`/`max`). | `std` | Yes |
| [`fuzz/`](https://github.com/Latias94/hodox/tree/main/fuzz) | Five standalone fuzz drivers (`HODXBN`/`HODXCP`/`HODXDL`, Tier 1 carve, rollback state machine) with 5,120-input deterministic smoke suites and optional libFuzzer entrypoints. | `std` | Yes |
| [`sandbox/`](https://github.com/Latias94/hodox/blob/main/sandbox/README.md) | Interactive WASM32 + HTML5 Canvas demo covering moving ship boarding, cross-seam dynamic carving, siege breach rollback, and ORCA narrow-doorway crowds. | `std` | Yes |
| [`website/`](https://github.com/Latias94/hodox/tree/main/website) | Astro Starlight documentation site with architecture diagrams, example gallery, host integration guide, and embedded `/hodox/sandbox/` lab. | — | — |

---

## Feature Flags

All workspace crates keep `default = []` so host builds opt into only the dimensions and capabilities they need.

| Crate | Feature | Default | Description |
|---|---|:---:|---|
| `hodox` | `2d` | No | Enables the planar 2D facade (`NavWorld2d`, `NavTile2d`, `NavSnapshot2d`, `hodox::d2`). |
| `hodox` | `3d` | No | Enables the 2.5D/3D walkable-surface facade (`NavWorld3d`, `NavTile3d`, `NavSnapshot3d`, `hodox::d3`). Additive with `2d`. |
| `hodox` | `std` | No | Enables `verim/std` (runtime x86 AVX2 feature detection). |
| `hodox-avoid` | `std` | No | Enables `verim/std`. |
| `hodox-cook` | `2d` | No | Enables `hodox/2d` and `mount_bundle_2d` / `export_checkpoint_2d` / `restore_checkpoint_2d`. |
| `hodox-cook` | `3d` | No | Enables `hodox/3d` and `mount_bundle_3d` / `export_checkpoint_3d` / `restore_checkpoint_3d`. |
| `hodox-cook` | `std` | No | Enables `hodox/std` and `verim/std`. |
| `hodox-bake` | `2d` | No | Enables 2D contour/hole and `Tilemap2d` baking via `spade` (`std`). |
| `hodox-bake` | `3d-rerecast` | No | Enables 3D mesh, `TiledVoxelBaker`, and `Heightfield3d` baking via `rerecast = "=1.0.0"` (`std`). |

For a minimal `#![no_std]` + `alloc` 3D shipping runtime with local avoidance:

```toml
[dependencies]
hodox = { version = "0.1", default-features = false, features = ["3d"] }
hodox-avoid = { version = "0.1", default-features = false }
hodox-cook = { version = "0.1", default-features = false, features = ["3d"] }
```

---

## Quick Start

Mount a 2D walkable tile, find a route, advance along a surface raycast, capture a copy-on-write snapshot, and restore bit-identically:

```rust
use hodox::d2::prelude::*;

fn main() {
    // Scope the deterministic FP guard per simulation tick on each worker thread.
    let _guard = DeterministicFpGuard::enter();
    let profile = AgentProfile::humanoid_default();

    let tile = NavTile2d::from_triangles(
        [DVec2::ZERO, DVec2::X, DVec2::ONE, DVec2::Y].map(|v| v * 4.0),
        [[0, 1, 2], [0, 2, 3]],
        profile,
        WallClearanceConvention::SolidBoundary,
    )
    .unwrap();

    let mut world = NavWorld2d::new();
    let mut tx = world.begin_transaction();
    tx.mount_tile(TileCoord(0, 0), tile.into());
    world.commit(tx).unwrap();

    // Capture a zero-copy CoW rollback snapshot with canonical BLAKE3 digest.
    let (snapshot, digest) = world.capture_with_digest();

    // Provision scratch once and query without hot-path heap allocations.
    let view = world.view();
    let query = view.query();
    let filter = NavQueryFilter::all(profile);
    let budget = QueryBudget(512);
    let mut scratch = QueryScratch::with_capacity(32, 8);
    let mut route = PathOutput2d::with_capacity(8);

    let start = DVec2::new(1.0, 3.0);
    let goal = DVec2::new(3.0, 1.0);
    assert_eq!(
        query.find_path(start, goal, filter, budget, &mut scratch, &mut route),
        SearchOutcome::Complete
    );

    // Clamp movement on the surface and pull the remaining funnel corridor.
    let walk = query.nav_raycast(start, DVec2::new(2.25, 1.75), filter);
    assert_eq!(walk.outcome, NavRaycastOutcome::Clear);
    assert!(route.corridor.advance(walk.last.unwrap()));
    assert_eq!(
        query.pull_funnel(&route.corridor, budget, &mut scratch, &mut route.steps),
        SearchOutcome::Complete
    );

    // Restore the CoW snapshot and verify exact digest parity.
    world.restore(&snapshot);
    assert_eq!(world.digest(), digest);
}
```

---

## Runnable Examples

Eight self-contained examples cover every layer from single-tile 2D routes to full fixed-tick host loops:

```bash
# 1. Minimal 2D pathfind, surface raycast, corridor advance, and funnel pull
cargo run -p hodox --features 2d --example hello_2d

# 2. 3D ramp and stacked-sheet surface routing
cargo run -p hodox --features 3d --example hello_3d

# 3. Rigid moving NavIsland ship boarding with DrainOnly gangplank hysteresis
cargo run -p hodox --features 3d --example moving_ship_boarding

# 4. Cross-seam Tier 1 dynamic obstacle carving, budget deferral, and CoW rollback
cargo run -p hodox --features 2d --example dynamic_carve_and_rollback

# 5. Transactional provisional streaming, cancellation, and TileOwner retirement
cargo run -p hodox --features 2d --example provisional_streaming

# 6. Stateless 3-tier ORCA narrow-doorway crowd with single-radius wall clearance
cargo run -p hodox-avoid --example orca_doorway

# 7. Offline 2D/3D baking -> HODXBN v1 cooking -> runtime mount round-trip
cargo run -p hodox-bake --features 2d,3d-rerecast --example bake_cook_mount

# 8. Complete fixed-tick host loop combining NavWorld, hodox-avoid, and HODXCP/DL v1
cargo run -p hodox-oracle --all-features --example host_full_stack
```

For the fixed-tick integration pattern behind `host_full_stack` (including `1/256` m dyadic obstacle snapping, moving-island deadzones, and `krisix-spatial` flow-field projection), read the [host integration guide](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md).

---

## Qualification

Release `v0.1.0` satisfies both [ADR-0006](https://github.com/Latias94/hodox/blob/main/docs/adr/ADR-0006-wire-formats-and-qualification-gates.md) qualification gates on the same candidate.

### Gate A · Five-Target Cross-ISA Parity (Measured)

`hodox-oracle`'s `parity_runner` executes all four ADR-0006 flagship scenarios (siege breach + `HODXCP/DL v1`, cross-seam + 3D sloped ramp carving + rollback replay, moving ship boarding at `2^24` + origin rebase, and 30/200-agent ORCA narrow doorway) under `DeterministicFpGuard` and produces bit-identical BLAKE3 digests across all five executed targets:

| Executed target | Runtime / SIMD | Combined `gate_a_digest` |
| --- | --- | --- |
| `aarch64-macos+neon` | Native ARM64 NEON | `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` |
| `x86_64-windows+sse2` | Native x86-64 MSVC SSE2 (`auto=Avx2`) | `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` |
| `x86_64-windows+avx2` | Native x86-64 MSVC (`+avx2`) | `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` |
| `wasm32-wasi+scalar` | WASM32 WASI Scalar4 (Node WASI) | `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` |
| `wasm32-wasi+simd128` | WASM32 WASI SIMD128 (Node WASI) | `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` |

### Gate B · Host Migration (`nara`)

Verified on `aarch64-macos` (plus `wasm32-unknown-unknown` `full-2d`, `full-3d`, and `full-3d,ai-nav-3d` compilation checks) in `nara`'s `hodox_gate_b` harness (`nara_nav`, `nara_nav_bake`, `nara_cook`, `nara_ai`, `nara_net`, `reference-game`, `reference-game-3d`, and `ci/check_boundaries.py`):

| Gate B anchor | Verified host behavior |
| --- | --- |
| **1 · 2D map with holes** | Tilemap holes, nested island, single-radius narrow doorway, authored area costs, `HODXBN v1` digest determinism, Tier 1 dynamic carving, and `hodox-avoid` ORCA clamped via `nav_raycast_from`. |
| **2 · 3D layered & moving island** | Multi-layer 3D ramp/overpass profile admission, moving `NavIsland` pose deadzone, `Gangplank` `Open -> DrainOnly -> Closed` hysteresis, platform velocity applied once, and mid-crossing portable `HODXCP v1` restore. |
| **3 · Streaming cancel & retire** | Coupled 2-tile provisional replacement (`publish_provisional` / `provisional_view`), cancellation retaining dynamic obstacle safety masks, localized ordered `NavPublication` log, and stale `TileOwner` retirement ignored. |
| **4 · Rollback + traversal + FlowField** | `F40 -> F44` cross-seam mask, deferred Tier 1 carve, staged partial carve, active link traversal, ordered `NavPublication` -> `krisix-spatial` FlowField portal/cost bridge, `HODXDL v1` delta round-trip, stale transaction/token rejection, and bit-identical same-world & portable `NARA_PORTABLE_V1` (`HODXCP v1` + `KRISIXCP`) replay. |

---

## Measured Release Performance

Measured single-threaded on `aarch64-macos` (14 logical CPUs, `verim` NEON, release profile, via `cargo run --release --locked --manifest-path bench/Cargo.toml`, 2,048 tiles for CoW/large-grid benchmarks, 8 tiles for compact 2D queries, 32 tiles for wire cooking, moving ship at `2^24`, **0 B** hot-path heap allocations verified by counting-allocator tests):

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

---

## Verification & Quality Gates

Run from the workspace root with `CARGO_TARGET_DIR` outside the repository:

```bash
# 1. Dependency, feature-isolation, hygiene, formatting, Clippy, and Rustdoc gates
python3 ci/check_boundaries.py
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps --all-features

# 2. Full unit, integration, oracle, counting-allocator, and doctest suite
cargo nextest run --workspace --all-features
cargo test --doc --workspace --all-features

# 3. Isolated #![no_std] dimension facades and WebAssembly builds
cargo check -p hodox --no-default-features --features 2d
cargo check -p hodox --no-default-features --features 3d
cargo check -p hodox --no-default-features --features 2d,3d
cargo check -p hodox-avoid --no-default-features
cargo check -p hodox --target wasm32-unknown-unknown --no-default-features --features 2d
cargo check -p hodox --target wasm32-unknown-unknown --no-default-features --features 3d
cargo check -p hodox-avoid --target wasm32-unknown-unknown --no-default-features

# 4. Cross-ISA parity digest, 5,120-input fuzz smoke suite, and release benchmarks
cargo run --release --locked -p hodox-oracle --bin parity_runner
cargo test --release --locked --manifest-path fuzz/Cargo.toml
cargo run --release --locked --manifest-path bench/Cargo.toml
```

---

## Architecture & Acknowledgments

Follow a query from geometry to motion in [`ARCHITECTURE.md`](https://github.com/Latias94/hodox/blob/main/ARCHITECTURE.md), integrate a fixed-tick host with the [host integration guide](https://github.com/Latias94/hodox/blob/main/docs/host-integration.md), trace the [architecture decision records](https://github.com/Latias94/hodox/blob/main/docs/adr/README.md), or review release notes in [`CHANGELOG.md`](https://github.com/Latias94/hodox/blob/main/CHANGELOG.md).

`hodox` is a clean-room pure-Rust design informed by public algorithms and engineering lessons from the open-source navigation community, including:

- [**Recast & Detour**](https://github.com/recastnavigation/recastnavigation) (Zlib) — tiled walkable-surface decomposition, funnel string-pulling, off-mesh link lifecycles, and decades of edge-case terrain geometry research
- [**Rerecast**](https://github.com/janhohenheim/rerecast) (MIT / Apache-2.0) — pure-Rust 3D voxelization and polygon mesh baking integrated strictly offline in `hodox-bake`
- [**RVO2 / ORCA**](https://gamma.cs.unc.edu/RVO2/) (Apache-2.0) — reciprocal velocity obstacles and tiered 2D/3D linear-program fallback formulation
- [**Polyanya**](https://github.com/vleue/polyanya) & [**Spade**](https://github.com/Stoeoef/spade) (MIT / Apache-2.0) — constrained 2D polygonal triangulation and exact orientation insights
- [**verim**](https://crates.io/crates/verim) (MIT / Apache-2.0) — cross-ISA deterministic SIMD arithmetic and `DeterministicFpGuard` powering `hodox`'s five-target 0-bit parity

---

## License

Dual-licensed under either of:

- Apache License, Version 2.0 ([LICENSE-APACHE](https://github.com/Latias94/hodox/blob/main/LICENSE-APACHE) or <https://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](https://github.com/Latias94/hodox/blob/main/LICENSE-MIT) or <https://opensource.org/licenses/MIT>)

at your option.
