# hodox

**hodox** is a pure-Rust navigation microkernel for 2D and 2.5D/3D walkable surfaces in games and simulations.
Its contract is bit-exact results across instruction sets for identical inputs and simulation state, including rollback and replay.

The name comes from Ancient Greek *hodós*, meaning “path” or “way”.
hodox belongs to the Latias94 simulation family alongside `verim`, `baryx`, `krisix`, `prepose`, `afterpose`, `reelback` and `nara`.

**Status · M0 / M1 / M5 Complete** — The five-crate workspace implements deterministic 2D and 3D walkable surfaces, single-owner seams, Tile-Portal hierarchical search, budgeted A\*, linear double-deque funneling, surface raycasting, wall extraction, stateless ORCA velocity avoidance (`hodox-avoid`), boundary checks, and exact-arithmetic/Dijkstra oracle qualification. Dynamic carving (M4), moving islands (M3), and full HODX cooking/baking (M6) follow next.

## Accepted design for v0.1.0

The `2d` and `3d` features can coexist in one build. `2d` covers planar surfaces. `3d` follows walkable surfaces through ramps, bridges and overlapping floors.

Imagine a courier pushing a cart along a road beneath a bridge. To reach the deck, the courier needs a connecting ramp wide enough for the cart and gentle enough to climb.
If a crate blocks the ramp, the planner rules out that crossing. Rolling back to the tick before the crate arrived reopens the ramp.

| Crate | Role in v0.1.0 |
| --- | --- |
| `hodox` | Surface topology, path queries, live edits and rollback snapshots |
| `hodox-avoid` | Stateless ORCA/RVO local velocity coordination using only `verim` |
| `hodox-cook` | Surface validation, tile compilation and HODX codecs |
| `hodox-bake` | Offline conversion of meshes, heightfields, contours and tilemaps |
| `hodox-oracle` | Independent geometry, search and replay checks for tests |

The runtime crates `hodox`, `hodox-avoid` and `hodox-cook` use `verim 0.4` for deterministic arithmetic and target `#![no_std]` with `alloc` and `#![forbid(unsafe_code)]`.
The workspace targets Rust Edition 2024, MSRV `1.88` and dual licensing under `MIT OR Apache-2.0`.

## Explore the design

Follow a query from geometry to motion in the [architecture overview](ARCHITECTURE.md), trace the [design decisions](docs/adr/README.md) or run the [workspace checks](AGENTS.md).
