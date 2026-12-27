# hodox

**hodox** is a pure-Rust navigation microkernel for 2D and 2.5D/3D walkable surfaces in games and simulations.
Its contract is bit-exact results across instruction sets for identical inputs and simulation state, including rollback and replay.

The name comes from Ancient Greek *hodós*, meaning “path” or “way”.
hodox belongs to the Latias94 simulation family alongside `verim`, `baryx`, `krisix`, `prepose`, `afterpose`, `reelback` and `nara`.

**Status** — Milestones M0 through M7 (2D/3D surface runtime, paged copy-on-write snapshots, moving rigid `NavIsland`s, Tier 1 exact clean-slate dynamic obstacle carving, stateless `hodox-avoid` ORCA, `hodox-cook` `HODXBN/CP/DL v1` codecs and `NavWorld` bridge, `hodox-bake` 2D `spade`/tilemap and 3D `rerecast = "=1.0.0"` offline baking, `ddmin`, `bench/`, `fuzz/`, and the WASM32 `sandbox/`) are implemented and verified. Gate A library determinism is verified bit-exact across 5 executed targets below; Gate B consumer host migration (e.g. `nara`) is qualified separately per [ADR-0006](docs/adr/ADR-0006-wire-formats-and-qualification-gates.md).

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
| `bench/` | Standalone release percentile benchmark harness (`p50`/`p95`/`p99`/`max`) |
| `fuzz/` | Five standalone fuzz drivers (`HODXBN`/`HODXCP`/`HODXDL`, Tier 1 carve, rollback state machine) with deterministic smoke tests and optional libFuzzer entrypoints |
| `sandbox/` | Interactive WASM32 + HTML5 Canvas demo covering moving ship boarding, cross-seam dynamic carving, siege breach rollback, and ORCA narrow-doorway crowds ([sandbox guide](sandbox/README.md)) |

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

## Measured release performance

Measured single-threaded on `aarch64-macos` (`verim` NEON, release profile, via `cargo run --release --manifest-path bench/Cargo.toml`, 2,048 tiles for CoW benchmarks, 8 tiles for 2D queries, moving ship at `2^24`):

| Operation | Samples | p50 (µs) | p95 (µs) | p99 (µs) | max (µs) |
| --- | ---: | ---: | ---: | ---: | ---: |
| `tier0_variant_switch` | 250 | 7.04 | 9.00 | 11.08 | 14.25 |
| `cow_snapshot_capture` (2,048 tiles) | 250 | 0.002 | 0.002 | 0.002 | 0.002 |
| `cow_first_write_retained` (2,048 tiles) | 250 | 3.42 | 3.83 | 6.21 | 8.42 |
| `cow_snapshot_restore` (2,048 tiles) | 250 | 0.42 | 0.54 | 2.04 | 7.46 |
| `cow_snapshot_drop` (2,048 tiles) | 250 | 0.33 | 0.50 | 0.83 | 4.71 |
| `tier1_carve_2d_cross_seam` | 50 | 729.13 | 966.79 | 1113.50 | 1113.50 |
| `tier1_carve_3d_sloped_ramp` | 50 | 527.50 | 655.58 | 698.63 | 698.63 |
| `find_path_funnel_2d` (8 tiles) | 250 | 40.71 | 48.25 | 55.50 | 183.54 |
| `find_path_funnel_moving_ship` (`2^24`) | 250 | 2.33 | 2.63 | 3.13 | 3.29 |
| `nav_raycast_and_walls` | 250 | 11.67 | 13.29 | 18.54 | 34.88 |
| `orca_batch_30` | 250 | 25.50 | 28.71 | 33.83 | 49.79 |
| `orca_batch_200` | 250 | 448.38 | 577.25 | 840.00 | 1014.08 |
| `orca_batch_1000` | 50 | 2822.67 | 3122.63 | 3232.63 | 3232.63 |

## Explore the design

Follow a query from geometry to motion in the [architecture overview](ARCHITECTURE.md), trace the [design decisions](docs/adr/README.md) or run the [workspace checks](AGENTS.md).
