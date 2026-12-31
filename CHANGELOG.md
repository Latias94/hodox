# Changelog

All notable changes to `hodox`, `hodox-avoid`, `hodox-grid`, `hodox-cook`, and `hodox-bake` are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.4.0] - 2026-12-31

### Added

- Share validated walls and passive obstacles across single-agent ORCA queries with `PreparedAvoidScene`. Use `rebuild` to reuse scene storage and `reserve_scratch` and `can_fit_scratch` to size each worker.
- Apply terrain changes atomically with `ChunkedGrid::edit_batch`. Each touched chunk rebuilds once, and repeated writes keep the last value.
- Pass a disposable checkpoint to `apply_delta_owned` to reuse its storage while verifying both digests.
- Inspect a live `PathCorridor` with `local_goal()`, `layer()`, `first_surface()`, `last_surface()` and `remaining_len()`.

### Changed

- Tier 1 carving passes untouched faces through directly, filters exact predicates with conservative intervals, evaluates line and orientation signs without intermediate GCDs, and accelerates multi-limb division and GCD with Knuth and Lehmer algorithms. Nearest-surface queries prune distant bounds, and tile edits use indexed seam lookups.
- ORCA batches reuse speed estimates and constraint prefixes. Grid searches cache terrain lookups, and HODX encoders write measured headers directly.
- The release benchmark suite now covers 36 workloads, including sparse carving, wide projections, prepared avoidance, grid searches and edits, and owned delta application.
- `HODXBN v1`, `HODXCP v2`, `HODXDL v2` and the Gate A v3 digest remain unchanged.

### Fixed

- Exact point sorting propagates budget errors immediately. A disjoint blocker no longer consumes the limb budget checking discarded fragments.
- Tier 1 carving rejects lossy `SurfacePoint` conversions with `PrecisionLoss` and keeps the affected group masked.
- Saturated avoidance cells keep the neighbor stencil clear of the outlier sentinel. Grid batches stop reading at the first absent chunk.
- Oversized dense tilemap buffers return `CookError::InvalidGeometry` on reservation failure.

## [0.3.0] - 2026-12-30

### Added

- Plan on square and axial hex maps with the standalone `hodox-grid` crate. Use A\* or jump point search, movement ranges with zones of control, multi-goal flow fields, line of sight and symmetric visibility. Retain copy-on-write snapshots and extract directed walls for avoidance.
- Compile rectangular and hex tilemaps at runtime with `hodox-cook` without `spade`. Rebuild aligned rectangular tiles independently with `PerCell` or `GreedyRectMerged` and reconnect them using border witnesses.
- Turn sampled splines into closed contours or stroked walkable domains with `hodox-bake`.

### Changed

- `hodox-bake` reuses the rectangular tilemap compiler from `hodox-cook` and retains its offline entry points. The HODX wire formats are unchanged.
- Gate A now covers five scenarios, including grid steering, ORCA and tilemap recovery. The combined digest uses the `hodox.gate-a.v3` domain.

## [0.2.0] - 2026-12-29

### Breaking Changes

- Upgrade checkpoint and delta readers and writers together to `HODXCP v2` and `HODXDL v2`. Both reject v1 frames with `WireError::UnsupportedVersion`. Existing `HODXBN v1` assets keep their binary layout.
- Pass `time_step` directly to `solve_orca_batch`, allocate `AvoidBatchScratch::with_capacity(agents, obstacles, walls)` and specify the prediction horizon on each `AvoidAgentInput`.
- Read `NavPublication.changes` and `.delta` from `commit`. Use `NavChangeSet.tile_keys` for island-scoped edits and `PortalDelta.link_policies` and `.portals` for directed updates.
- Create links with `tx.create_link(desc, policy)`. Use `OffMeshKind` for the traversal and `LinkCrossingKey` for each directed portal. Update corridor consumers to use island-scoped `tile_keys()`.
- Supply `ReplacementFaceOrigins` for custom surface replacements and identify dirty tiles by island and coordinate. Construct obstacles with `DynamicObstacle::aabb`, `obb` or `convex`.
- Use `[f64; 2]` contour points and `RawSurface2d::from_contour` or `from_domains` for planar inputs. Set `Tilemap2d.cell_size` to `[width, height]` and replace `Bake3dSettings.builder` with typed sampling, winding and area volume fields.

### Added

- Choose among goals with `find_path_to_any`, inspect incident surfaces and run bounded wall-distance, visitation and sampling queries on the connected sheet.
- Stop or slide with `move_along_surface`, update the live route with `PathCorridor::move_position` and refresh corners with `pull_funnel_from`. Save a `CorridorState` and restore it with `rebind_into`.
- Relabel a parent and its carved children with `set_face_area` or `set_surface_area`. Sparse copy-on-write `area_overrides` change admission without rebuilding geometry.
- Carve oriented boxes and convex footprints in moving island frames with `.on_island(...)`.
- Solve one agent against host-provided `AvoidNeighbor` values with `solve_orca_agent` and `AvoidScratch::with_capacity`. The same inputs produce the same decision as the batch solver.
- Capture and restore committed and provisional roots with independent `ProductBinding` values. `RawMesh::compile_single_tile` preserves the indices of a canonical mesh within one grid cell.
- Bake nested `WalkableDomain2d` regions, overlapping obstacles and rectangular tilemaps. Rebuild individual 3D tiles with `TiledBaker3d` and merge revision-checked results with `TiledBuild3d`.

### Changed

- Off-mesh endpoints retain multiple connected incident faces. Carving can hide crossings while preserving the binding for recovery.
- Reciprocal avoidance uses complementary shares from `u8` priorities, directed masks, a per-tick `speed_limit` and a separate `wall_horizon`. The solver also exposes 2D platform velocity conversions.
- Portable state preserves face origins, obstacle shapes and islands, multi-incident links and deferred work. A single committed face edit encodes to 131 bytes with either 1 or 4,096 existing overrides. Removals use explicit canonical tombstones.

### Fixed

- Allow zero climb and compute the same shared-edge elevation from both triangle windings so a continuous floor remains traversable.
- Preserve disc separation when a large common velocity would otherwise hide the correction for reciprocal agents or passive obstacles.
- Check the output speed disc exactly so rounding cannot admit a velocity just above `speed_limit`.
- Prevent repeatedly deferred carve groups from starving independent dirty work under a small tick budget.

### Removed

- Removed the global `WIRE_VERSION`. Query `WireProtocol::version()` for each protocol.
- Removed view-local polygon handles and slot binding. Persist `SurfaceKey` and look it up with `NavView::resolve_surface`.
- Removed `AvoidParams`, `AvoidOptions` and `solve_orca_batch_with_options` in favor of explicit solver inputs.
- Removed `mount_tile_owned` and `mount_tile_package`. Pass a tile, shared tile or `TilePackage` directly to `tx.mount_tile`. Use `TilePackage::with_owner` for generation-checked retirement.

## [0.1.0] - 2026-12-28

### Added

- `hodox`: Added `#![no_std]` + `alloc` (`#![forbid(unsafe_code)]`, MSRV `1.88`) deterministic 2D and 2.5D/3D walkable-surface navigation (`NavWorld2d`, `NavWorld3d`, `NavView`, `NavTile`, `NavTransaction`) with additive `2d` and `3d` features sharing the same `verim` 0.4 scalar types and `DeterministicFpGuard` execution contract.
- `hodox`: Added provenance-checked inter-tile seams (`CanonicalSeam`, `SeamBinding`, `SeamProvenance`, `SeamHeightProfile`) with profile-aware directed vertical interval admission and per-edge `WallClearanceConvention` (`SolidBoundary` vs. `ErodedAgentCenter`) so touching walls stay closed and local avoidance applies agent radius exactly once.
- `hodox`: Added hierarchical Tile-Portal A\* search, funnel pulling, retained `SurfaceLocation` / `SurfaceKey` handles (`find_path_from`, `nav_raycast_from`, `resolve_face`, `validate_location`), `PathCorridor` incremental invalidation (`NavChangeSet`, `PortalDelta`), `O(log N)` tile AABB culling, and zero-allocation hot-path queries with caller-owned `QueryScratch` and `PathOutput`.
- `hodox`: Added rigid moving `NavIsland` support (`IslandPose`, `PoseRevision`, world/local frame rebasing up to `2^24`), typed anchored off-mesh links (`LinkAnchor`, `OffMeshLinkPolicy::{Open, DrainOnly, Closed}`, dormant link rebinding), and transactional streaming (`publish_provisional`, `provisional_view`, `finalize_provisional`, `cancel_provisional`, generation-checked `TileOwner` retirement).
- `hodox`: Added 32-way persistent paged copy-on-write snapshots (`NavSnapshot2d`, `NavSnapshot3d`, `capture`, `capture_with_digest`, `restore`, `digest`) with incremental hierarchy updates, branch-local publication authority regeneration on restore, and clean-slate exact-rational Tier 1 dynamic obstacle carving (`DynamicObstacle`, `CarveBudget`, `step_tier1_carving_at`) with immediate cross-seam conservative masking and coupled joint tile publication.
- `hodox-avoid`: Added standalone `#![no_std]` + `alloc` (`verim`-only, `#![forbid(unsafe_code)]`) stateless 3-tier ORCA/RVO local velocity coordination (`solve_orca_batch`, `solve_orca_batch_with_options`, `AvoidScratch`, `AvoidOutcome::{Feasible, Infeasible}`, `PassiveObstacle`, `WallSegment`) with exact fixed-width swept wall-clearance checks, priority responsibility weighting, moving-platform velocity frame transforms (`platform_world_velocity`, `platform_local_velocity`), and zero-allocation steady-state batches.
- `hodox-cook`: Added `#![no_std]` + `alloc` provenance-preserving 2D/3D tile slicing (`RawMesh2d`, `RawMesh3d`, `TileGridSpec`, `TileGridSpec2d`), canonical bounded HODX Wire v1 codecs (`HODXBN v1` `CookedBundle`, `HODXCP v1` `PortableCheckpoint`, `HODXDL v1` `SparseDelta`, cumulative `BinaryBudget`/`BinaryLimits`), structural checkpoint differencing (`diff::diff_checkpoints`), and the `NavWorld` mount/export/restore bridge (`mount_bundle_{2d,3d}`, `export_checkpoint_{2d,3d}`, `restore_checkpoint_{2d,3d}`).
- `hodox-bake`: Added offline `std` surface baking for 2D contours/holes and solid tilemaps (`bake_2d_contours`, `Tilemap2d` via `spade`, `2d` feature) and 3D triangle soups, tiled voxel worlds, and heightfields (`bake_3d_mesh`, `TiledVoxelBaker`, `Heightfield3d` via `rerecast = "=1.0.0"`, `3d-rerecast` feature) with translation-invariant and triangle-permutation-invariant canonical bundle output.
- Tooling, Verification & Docs: Added `hodox-oracle` (`BigRational` exact geometry and exhaustive Dijkstra oracles, `ddmin` failure minimizer, counting-allocator zero-allocation gates, and 5-target cross-ISA `parity_runner` matching BLAKE3 digest `b5764cc2525fe970123b8a7d441b8acec3bb229bb4a5f84e46c5a6fb8b613809` across `aarch64-macos+neon`, `x86_64-windows+sse2`, `x86_64-windows+avx2`, `wasm32-wasi+scalar`, and `wasm32-wasi+simd128`), 8 runnable examples, host integration guide, 18-operation release percentile benchmark harness (`bench/`), 5 fuzz drivers (`fuzz/`), interactive WASM32 sandbox (`sandbox/`), Astro Starlight documentation site (`website/`), and verified ADR-0006 Gate B host migration in `nara`.

[Unreleased]: https://github.com/Latias94/hodox/compare/v0.4.0...HEAD
[0.4.0]: https://github.com/Latias94/hodox/compare/v0.3.0...v0.4.0
[0.3.0]: https://github.com/Latias94/hodox/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/Latias94/hodox/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/Latias94/hodox/releases/tag/v0.1.0
