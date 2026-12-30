# ADR-0012: Deterministic 2D discrete grid navigation (`hodox-grid`)

- **Status**: Accepted
- **Date**: 2026-12-30
- **Extends**: [ADR-0001](ADR-0001-workspace-and-dependency-law.md) and [ADR-0007](ADR-0007-avoid-single-agent-and-symmetric-priority.md)

## Context & Decision Drivers

2D tactics (SLG), roguelikes, tower defense, isometric RPGs and dense survivor games require discrete cell-based pathfinding, bounded movement-range flood fills, 2D flow fields, symmetric line of sight / field of view, and local wall extraction for ORCA avoidance. Hosts such as `nara_nav` previously maintained ad-hoc `std` + `HashMap` + `thread_local!` square grids that lacked Hex/Isometric support, `#![no_std]` determinism, CoW rollback snapshots, caller-owned zero-allocation scratch buffers, and vision queries.

Putting discrete grid algorithms inside `hodox` core would inflate compile time and cognitive load for pure polygon-NavMesh consumers, whereas coupling `hodox-avoid` to grids would violate `hodox-avoid`'s `verim`-only independence law.

## Decision Outcome

### 1. Standalone runtime crate `hodox-grid`

Add `crates/hodox-grid` to the root workspace as a peer of `hodox-avoid`:

- `#![forbid(unsafe_code)]`, `#![no_std]` with `extern crate alloc;`, `default = []`, optional `std = ["verim/std"]`, Edition 2024, MSRV `1.88`.
- Direct dependencies: ONLY `verim = { version = "0.4", default-features = false }` and `blake3 = { version = "1.8", default-features = false, features = ["pure"] }`. Zero dependency on `hodox`, `hodox-avoid`, `hodox-cook`, `hodox-bake`, `spade`, `rerecast` or `glam`.

### 2. Three-layer separation: Topology, Coordinate Adapter and Projection

1. **Logical cell & topology** (`GridCell { x: i32, y: i32 }`, `GridTopology`):
   - Only two genuine graph topologies exist:
     - `GridTopology::Square4` (4 cardinal neighbors);
     - `GridTopology::Square8 { corner_cutting: CornerCutting }` (`Never`, `AtLeastOne`, `Always`);
     - `GridTopology::Hex` (6 uniform axial neighbors `(q = x, r = y, s = -(q as i64) - (r as i64))`).
   - All arithmetic inside neighbor stepping, heuristics, bounds and distances uses widened checked integers (`i64`/`u64`/`i128`) so extreme `i32` coordinates terminate cleanly without wrapping.
2. **Coordinate adapters** (`StaggeredIsoAdapter`, `HexOffsetAdapter`):
   - Staggered isometric layouts (`StaggerAxis::{X, Y}`, `StaggerParity::{Odd, Even}`) and offset-stored hex layouts convert bidirectionally between rectangular storage `(col, row)` and canonical `GridCell` coordinates (`Square` diamond or `Hex` axial), with parity-aware dirty-rectangle conversion. `IsoStaggered` is never mixed into `GridProjection` or graph search.
3. **Continuous projection** (`GridProjection`):
   - Stateless `verim::DVec2` ↔ `GridCell` mappings: `Orthogonal { origin, cell_size }`, `IsoDiamond { origin, tile_size }`, `HexPointy { origin, radius }`, `HexFlat { origin, radius }`.
   - Validation rejects incompatible `(GridTopology, GridProjection)` pairs (e.g. `Hex` with `IsoDiamond`) and non-finite/non-positive dimensions.
   - `world_to_cell` uses Euclidean floor/half-open boundaries for squares/diamonds and deterministic canonical cube rounding for hexes.

### 3. Chunked CoW storage and host-compatible cell model

- **`CellData`** separates movement from vision and preserves multi-bit terrain masks for host compatibility:
  - `blocked: bool` (movement passability),
  - `opaque: bool` (vision/LOS obstruction; pits/water may be blocked yet transparent, smoke walkable yet opaque),
  - `cost: u16` (`0` = blocked, default `DEFAULT_CELL_COST = 10`),
  - `area_mask: u32` (bitmask; passable when `(cell.area_mask & filter.area_mask) != 0`, matching `nara_nav` semantics).
- **`ChunkedGrid`**:
  - Signed `ChunkCoord { x: i32, y: i32 }` with Euclidean chunk addressing (`div_euclid` / `rem_euclid`) and configurable `chunk_size: u16` (`1..=64`).
  - Directory stored as `Arc<BTreeMap<ChunkCoord, Arc<GridChunk>>>`: snapshot capture (`GridSnapshot`) is `O(1)` via `Arc::clone`; mutating a chunk detaches only the directory (when shared) and the touched chunk.
  - Per-chunk `revision: u64`, world `revision: u64`, and canonical dirty-chunk tracking (`dirty_chunks`, `clear_dirty_chunks`).
  - Canonical `digest() -> [u8; 32]` via `blake3` over logical topology, chunk size, resident chunk coordinates and cell data only — independent of caches, addresses or mutation history.
  - Unresident chunks are non-walkable and opaque by default. Streaming preparation/activation keys stay in the host.
  - **Multi-cell square footprint clearance**: `GridChunk` may cache static-blocked maximum square clearance (`u8`, bottom-left anchored `[x..x+N, y..y+N]`) strictly as a fast-reject upper bound; final admissibility always checks every cell in the footprint against `area_mask` and custom `GridRule`. Multi-cell Hex footprints are deferred (`footprint == 1` for `Hex`).

### 4. Pure-integer search, unified Dijkstra core and explicit scratch

- **Zero `thread_local!`**: Every query accepts caller-owned `&mut GridScratch` and provides both convenience allocating wrappers and zero-allocation `_into` entry points returning `Err(GridError::ScratchTooSmall)` when fixed capacity is exceeded.
- **Exact `10 / 14` integer step cost**: Entering a cell with cost `c` pays `u64::from(c)` on cardinal / hex moves and `(14 * u64::from(c) + 5) / 10` on square diagonals. Heuristics use consistent admissible integer bounds (`(max - min) * min_cost + min * ((14 * min_cost + 5) / 10)` octile or `min_cost * hex_dist`) with canonical tie-break `(f, h, y, x)`.
- **A\* and `Never`-only JPS**:
  - `find_path_astar` / `find_path_astar_into`: supports all topologies, arbitrary weights, `area_mask`, square `footprint >= 1`, `GridRule` (`Passable` / `Stoppable` / `StopOnEnter` ZOC), and explicit `max_expansions` + `max_scans` work budgets.
  - `find_path_jps` / `find_path_jps_into`: runs Jump Point Search ONLY on uniform-cost `GridTopology::Square8 { corner_cutting: CornerCutting::Never }` with `footprint == 1` and standard mask filtering, enforcing `max_scans` work budgets and checked `i32` bounds across chunk seams. Any other configuration cleanly falls back to exact A\* (`Always`/`AtLeastOne` JPS are deferred until independent pruning proofs are added).
  - Optional lossless turn compression (`smooth: bool`) preserving exact cells and cost.
- **Unified internal Dijkstra kernel**:
  - Forward bounded search → **`ReachableRange`** (from unit origin with `max_cost`, tracking `cost`, `stoppable`, parent links for instant `reconstruct_path`, and respecting `StopOnEnter` ZOC).
  - Reverse multi-goal search → **`GridFlowField`** (relaxing predecessor `u` from `v` by `w(u, v)`, selecting discrete `best_neighbor = argmin(w(u, v) + D(v))`, plus an independent obstacle-aware smoothed steering helper `sample_flow_direction` returning `verim::Vec2` without altering discrete successors).
- `GridLink` portals/teleporters are intentionally deferred from `v0.3.0` so octile/hex heuristics remain strictly admissible without hidden `h = 0` cliffs.

### 5. Exact zero-float visibility (LOS & Symmetric FOV)

- **Square**:
  - Albert Ford's Symmetric Shadowcasting using exact `i64`/`i128` rational slopes — guaranteed symmetric (`sees(a, b) == sees(b, a)`), zero floats, configurable radius metric (`Chebyshev`, `Manhattan`, `EuclideanSquared`).
  - Exact integer line-of-sight (`SquareLosMode::{Bresenham, Supercover}`) and cell raycast returning ordered crossed cells and first blocker.
- **Hex**:
  - Exact rational axial line-of-sight using the canonical regular-hexagon inequalities (`|2q + r| <= 1`, `|q + 2r| <= 1`, `|q - r| <= 1`) evaluated via exact `i128` interval arithmetic — eliminating standard cube-lerp missed cells (e.g. `(2, 1)` on `(0, 0) -> (6, 1)`) and shared-edge asymmetry, with explicit `EdgePolicy::{BlockOnTouch, PassOnTouch}`.
  - Symmetric Hex FOV (`compute_fov`) backed by exact rational LOS checks within the requested radius, verified 100% symmetric and rotation/reflection invariant.

### 6. Oriented wall-segment extraction for `hodox-avoid`

- `extract_wall_segments_into` collects exposed boundary edges between walkable and blocked/unresident cells within `(center, radius)` in `DVec2` space, without depending on `hodox-avoid`:
  - **Orientation invariant**: walkable space is always on the **left** of each directed segment (outer boundaries CCW, interior obstacle holes CW), matching `hodox-avoid`'s left-normal recovery convention.
  - Checkerboard saddle corners keep separate non-crossing edge fans; thin 1-cell walls retain both physical sides; collinear consecutive segments with no branch and matching clearance are merged in canonical logical order (independent of chunk load order).
  - Returns `GridWallSegment { start: DVec2, end: DVec2, clearance: GridWallClearance }` with `try_rebase_f32(origin: DVec2) -> Option<[Vec2; 2]>` to prevent $2^{24}$ `f32` precision collapse.

## Consequences & Trade-offs

- **Gains** — Complete, `#![no_std]`, zero-`unsafe`, cross-ISA bit-deterministic 2D discrete navigation toolkit cleanly decoupled from `hodox` NavMesh and `hodox-avoid`, directly replacing `nara_nav`'s legacy `std`/`HashMap`/`thread_local!` `grid2d` implementation.
- **Costs** — `GridLink` portals, `Always`/`AtLeastOne` JPS and multi-cell Hex footprints are deferred to a later minor release; `GridSnapshot` clones an `Arc<BTreeMap>` so the first mutation after capture copies the chunk directory.

## Verification

- Exhaustive oracle differential tests in `hodox-grid` and `hodox-oracle`:
  - All 512 3x3 obstacle layouts (9,216 ordered start-goal queries) + random multi-chunk signed grids verifying `Never` JPS == A\* == independent Dijkstra;
  - 28,056+ single-blocker Hex LOS cases verifying exact symmetry and 6-fold rotational/reflection invariance;
  - Square Symmetric Shadowcasting symmetry, expansive-wall and zero-float invariants;
  - Dedicated allocation-counting tests verifying 0 heap allocations on `_into` A\*, JPS, Dijkstra/FlowField, FOV and wall-segment extraction after warmup;
  - Gate A 5-target 0-bit digest parity across `aarch64-macos+neon`, `x86_64-windows+sse2`, `x86_64-windows+avx2`, `wasm32-wasi+scalar` and `wasm32-wasi+simd128`.
