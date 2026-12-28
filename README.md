# hodox

**hodox** is a pure-Rust navigation microkernel for 2D and 2.5D/3D walkable surfaces in games and simulations.
Its contract is bit-exact results across instruction sets for identical inputs and simulation state, including rollback and replay.

The name comes from Ancient Greek *hodós*, meaning “path” or “way”.
hodox belongs to the Latias94 simulation family alongside `verim`, `baryx`, `krisix`, `prepose`, `afterpose`, `reelback` and `nara`.

**Status** — Milestones M0 through M7 (2D/3D surface runtime, paged copy-on-write snapshots, moving rigid `NavIsland`s, Tier 1 exact clean-slate dynamic obstacle carving, stateless `hodox-avoid` ORCA, `hodox-cook` `HODXBN/CP/DL v1` codecs and `NavWorld` bridge, `hodox-bake` 2D `spade`/tilemap and 3D `rerecast = "=1.0.0"` offline baking, `ddmin`, `bench/`, `fuzz/`, and the WASM32 `sandbox/`) are implemented and verified. Both [ADR-0006](docs/adr/ADR-0006-wire-formats-and-qualification-gates.md) release gates are satisfied on the `v0.1.0` release candidate: Gate A library determinism is verified bit-exact across 5 executed targets below, and Gate B consumer host migration is verified in `nara` (`tests/hodox_gate_b.rs`, all four anchors plus portable rollback and `krisix-spatial` flow-field projection).

## Workspace overview

The `2d` and `3d` features are additive and can coexist in one build with the same public scalar types. `2d` covers planar surfaces; `3d` follows walkable surfaces through ramps, bridges and overlapping floors.

Imagine a courier pushing a cart along a road beneath a bridge. To reach the deck, the courier needs a connecting ramp wide enough for the cart and gentle enough to climb.
If a crate blocks the ramp, the planner rules out that crossing immediately via a conservative mask and rebuilds the tile clean-slate without drifting the base mesh. Rolling back to the tick before the crate arrived reopens the ramp with bit-identical digests.

| Crate / Dir | Role in v0.1.0 |
| --- | --- |
| `crates/hodox` | `#![no_std]` + `alloc` 2D/3D surface topology, hierarchical A\*, funnel, `PathCorridor`, raycast/walls, 32-way persistent CoW `NavSnapshot`, rigid moving `NavIsland`s, and Tier 1 exact clean-slate carving |
| `crates/hodox-avoid` | `#![no_std]` + `alloc` stateless 3-tier ORCA/RVO local velocity solver depending solely on `verim` |
| `crates/hodox-cook` | `#![no_std]` + `alloc` provenance-preserving 2D/3D tile slicer, `HODXBN`/`HODXCP`/`HODXDL v1` canonical codecs, `diff_checkpoints`, and `NavWorld` checkpoint bridge |
| `crates/hodox-bake` | Offline `std` baking for 2D contours/holes/tilemaps (`spade`) and 3D meshes/tiled voxels/heightfields (`rerecast = "=1.0.0"`) |
| `crates/hodox-oracle` | Independent exact `BigRational`/Dijkstra/velocity oracles, `ddmin` failure minimizer, and cross-ISA `parity_runner` (`publish = false`) |
| `bench/` | Standalone 18-operation release percentile benchmark harness (`p50`/`p95`/`p99`/`max`) |
| `fuzz/` | Five standalone fuzz drivers (`HODXBN`/`HODXCP`/`HODXDL`, Tier 1 carve, rollback state machine) with 5,120-input deterministic smoke tests and optional libFuzzer entrypoints |
| `sandbox/` | Interactive WASM32 + HTML5 Canvas demo covering moving ship boarding, cross-seam dynamic carving, siege breach rollback, and ORCA narrow-doorway crowds ([sandbox guide](sandbox/README.md)) |
| `website/` | Astro Starlight documentation website with architecture diagrams, example gallery, host integration guide, and embedded `/hodox/sandbox/` lab ([website config](website/astro.config.mjs)) |

The runtime crates `hodox`, `hodox-avoid` and `hodox-cook` use `verim 0.4` for deterministic arithmetic and enforce `#![no_std]`, `extern crate alloc;` and `#![forbid(unsafe_code)]`.
The workspace targets Rust Edition 2024, MSRV `1.88` and dual licensing under `MIT OR Apache-2.0`.

## Gate A cross-ISA parity (measured)

`hodox-oracle`'s `parity_runner` executes all four ADR-0006 flagship scenarios (siege breach + `HODXCP/DL v1`, cross-seam + 3D sloped ramp carving + rollback replay, moving ship boarding at `2^24` + origin rebase, and 30/200-agent ORCA narrow doorway) under `DeterministicFpGuard` and produces bit-identical BLAKE3 digests across all five executed targets:

| Executed target | Runtime / SIMD | Combined `gate_a_digest` |
| --- | --- | --- |
| `aarch64-macos+neon` | Native ARM64 NEON | `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` |
| `x86_64-windows+sse2` | Native x86-64 MSVC SSE2 (`auto=Avx2`) | `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` |
| `x86_64-windows+avx2` | Native x86-64 MSVC (`+avx2`) | `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` |
| `wasm32-wasi+scalar` | WASM32 WASI Scalar4 (Node WASI) | `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` |
| `wasm32-wasi+simd128` | WASM32 WASI SIMD128 (Node WASI) | `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` |

## Gate B host migration (verified in `nara`)

Verified on `aarch64-macos` (plus `wasm32-unknown-unknown` `full-2d`, `full-3d` and `full-3d,ai-nav-3d` compilation checks) against the `v0.1.0` candidate in `nara`'s `hodox_gate_b` harness (`nara_nav`, `nara_nav_bake`, `nara_cook`, `nara_ai`, `nara_net`, `reference-game`, `reference-game-3d`, and `ci/check_boundaries.py`):

| Gate B anchor | Verified host behavior |
| --- | --- |
| **1 · 2D map with holes** | Tilemap holes, nested island, single-radius narrow doorway, authored area costs, `HODXBN v1` digest determinism, Tier 1 dynamic carving, and `hodox-avoid` ORCA clamped via `nav_raycast_from` |
| **2 · 3D layered & moving island** | Multi-layer 3D ramp/overpass profile admission, moving `NavIsland` pose deadzone, `Gangplank` `Open -> DrainOnly -> Closed` hysteresis, platform velocity applied once, and mid-crossing portable `HODXCP v1` restore |
| **3 · Streaming cancel & retire** | Coupled 2-tile provisional replacement (`publish_provisional` / `provisional_view`), cancellation retaining dynamic obstacle safety masks, localized ordered `NavPublication` log, and stale `TileOwner` retirement ignored |
| **4 · Rollback + traversal + FlowField** | `F40 -> F44` cross-seam mask, deferred Tier 1 carve, staged partial carve, active link traversal, ordered `NavPublication` -> `krisix-spatial` FlowField portal/cost bridge, `HODXDL v1` delta round-trip, stale transaction/token rejection, and bit-identical same-world & portable `NARA_PORTABLE_V1` (`HODXCP v1` + `KRISIXCP`) replay |

## Runnable examples

Run any example from the workspace root with `CARGO_TARGET_DIR` outside the repository:

```bash
cargo run -p hodox --features 2d --example hello_2d
cargo run -p hodox --features 3d --example hello_3d
cargo run -p hodox --features 3d --example moving_ship_boarding
cargo run -p hodox --features 2d --example dynamic_carve_and_rollback
cargo run -p hodox --features 2d --example provisional_streaming
cargo run -p hodox-avoid --example orca_doorway
cargo run -p hodox-bake --features 2d,3d-rerecast --example bake_cook_mount
cargo run -p hodox-oracle --all-features --example host_full_stack
```

For the fixed-tick integration pattern behind `host_full_stack`, read the [host integration guide](docs/host-integration.md).

## Measured release performance

Measured single-threaded on `aarch64-macos` (14 logical CPUs, `verim` NEON, release profile, via `cargo run --release --locked --manifest-path bench/Cargo.toml`, 2,048 tiles for CoW/large-grid benchmarks, 8 tiles for compact 2D queries, 32 tiles for wire cooking, moving ship at `2^24`, 0 B hot-path allocations verified by counting-allocator tests):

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

## Explore the design

Follow a query from geometry to motion in the [architecture overview](ARCHITECTURE.md), integrate a fixed-tick host with the [host integration guide](docs/host-integration.md), trace the [design decisions](docs/adr/README.md) or run the [workspace checks](AGENTS.md).
