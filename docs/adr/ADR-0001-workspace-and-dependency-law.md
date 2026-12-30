# ADR-0001: Workspace and dependency law

- **Status**: Accepted (workspace membership and runtime tilemap ownership extended by [ADR-0012](ADR-0012-deterministic-2d-grid-navigation.md) and [ADR-0013](ADR-0013-runtime-tilemap-compilation-and-spline-contours.md))
- **Date**: 2026-12-27

## Context & Decision Drivers

Headless simulation, an editor and a Wasm host need different parts of the same navigation pipeline. Cargo unifies features across consumers. A host combining planar gameplay and ramps must be able to name both APIs in one build. The editor's voxelizer and the test harness have different dependency budgets from replay code.

## Decision Outcome

The root workspace has five members targeting Rust Edition 2024, MSRV `1.88` and `MIT OR Apache-2.0`.

| Member | Owns | Dependency boundary |
| --- | --- | --- |
| `hodox` | Surface topology, queries, updates and rollback state | Deterministic runtime arithmetic and state hashing |
| `hodox-avoid` | Stateless ORCA/RVO velocity solving | `verim` is its only direct dependency |
| `hodox-cook` | Canonical geometry compilation, validation, provenance-preserving tile slicing, HODX Wire v1 and checkpoint diffs | Runtime-safe arithmetic and hashing, with zero `rerecast` dependencies |
| `hodox-bake` | Editor and offline input conversion | `std`, `#![forbid(unsafe_code)]` and `rerecast = "1.0"`, emitting canonical surfaces into `hodox-cook` |
| `hodox-oracle` | Independent geometry and search references, `ddmin`, cross-ISA differential and allocation tests | Test harness with `publish = false` |

### Runtime closure

`hodox`, `hodox-avoid` and `hodox-cook` use pure Rust, `#![no_std]` with `alloc`, and `#![forbid(unsafe_code)]`. Each uses `verim = { version = "0.4", default-features = false }`. The hashing dependency in `hodox` and `hodox-cook` is `blake3` with `default-features = false, features = ["pure"]`. Avoidance returns decisions to the caller, which owns any hashing of those decisions.

`hodox-bake` uses `rerecast` for 3D voxelization and heightfield fidelity. It also bakes 2D contours, holes and tilemaps. Only its canonical output crosses into the shipping or rollback pipeline. The editor and oracle depend on runtime contracts in one direction, keeping both tools outside runtime dependency closures.

### Additive dimensions

`hodox` starts with `default = []`. Shared topology, search and transaction internals support both sets of public facades.

| Feature | Mutable owner | Immutable read | Query |
| --- | --- | --- | --- |
| `2d` | `NavWorld2d` | `NavView2d` | `NavQuery2d` |
| `3d` | `NavWorld3d` | `NavView3d` | `NavQuery3d` |

Enabling `2d,3d` exposes both rows unchanged. Explicit coordinate and transform APIs express high-precision world positions. A consumer's feature selection leaves every other consumer's public scalar types intact.

### Enforcement

M0 introduces `ci/check_boundaries.py` to check resolved dependency purity, narrow feature graphs, crate attributes, the 100-line `AGENTS.md` budget and public-repository hygiene. Check runtime closures independently so a combined build cannot hide feature leakage. The [verification matrix](../../AGENTS.md) exercises individual dimensions, their union, standalone avoidance and Wasm builds.

Future `bench/`, `shootout/`, `fuzz/` and `sandbox/` workspaces each own a separate lockfile outside the root workspace. `sandbox/` hosts the interactive WASM32 demo. Dependency responsibilities determine membership. Source line counts and crate counts carry no quality threshold.

## Consequences & Trade-offs

- **Gains** — Hosts can adopt avoidance independently and validate cooked assets in a constrained runtime. Enabling another dimension preserves existing signatures.
- **Costs** — The facades need separate compile tests. Isolated tools manage their own dependency updates and compatibility checks.

## Considered Options

- Selected **five members with additive facades** for independent adoption and a testable runtime boundary.
- Rejected **a feature-switched `f64-world` public scalar** because feature unification could change another consumer's API.
- Rejected **one compiler with a voxelizer in its runtime closure** because every checkpoint reader would inherit offline dependencies.
