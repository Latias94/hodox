# Integrating hodox into a fixed-tick host

This reference targets `hodox v0.4.0` (`Rust 1.88+`, Edition 2024, `#![no_std]` + `alloc` runtime crates, `#![forbid(unsafe_code)]`).

Consider a pedestrian walking toward a moving ship while a falling crate blocks a tile seam, the deck rotates, and a rollback rewinds four ticks. Who decides whether the pedestrian finishes boarding?

- **The host** owns the fixed clock, entity motion, boarding commitments, input log and history ring.
- **`hodox`** publishes the walkable surface, tracks topology/pose/admission revisions and decides whether a **new** crossing may begin.
- **`hodox-grid`** owns discrete cell graphs, movement ranges, visibility and multi-goal flow fields.
- **`hodox-avoid`** proposes a planar velocity in the single frame supplied by the host.

Keep those boundaries explicit so every subsystem rolls back and replays bit for bit across x86_64, ARM64 and WebAssembly.

Start with the runnable reference loop from the workspace root:

```sh
cargo run -p hodox-oracle --all-features --example host_full_stack
```

The example runs two rooms, one pedestrian and four physics ticks at `2^24` world coordinates. The first crate invalidates the corridor; the second lands in the other room and leaves the route usable. It rewinds to an earlier `NavSnapshot`, replays the same ticks and checks `HODXCP v2` / `HODXDL v2` recovery against the world digest. `hodox-oracle` only hosts the executable—production games depend solely on the runtime crates they use.

## 1. Choose your navigation stack

Enable only the crates and additive feature flags your genre needs (every crate ships with `default = []`).

| Game genre / workload | Minimal crates & features | Recommended workflow |
| --- | --- | --- |
| Turn-based tactics, SLG, traditional roguelike | `hodox-grid` | `ChunkedGrid` (`Square4`/`Square8`/`Hex`), `compute_reachable_into`, `compute_fov_into`, `GridSnapshot` rollback. |
| RTS, horde survival, multi-exit crowd flow | `hodox-grid` + `hodox-avoid` | `compute_flow_field_into` + `extract_wall_segments_into` -> `try_rebase_f32` -> `PreparedAvoidScene` / `solve_orca_agent`. |
| 2D action / roguelite on editable tilemaps | `hodox` (`2d`) + `hodox-cook` (`2d`) + `hodox-avoid` | Runtime `compile_tilemap_2d_tile` + `reconcile_tilemap_seams_2d` + `apply_tilemap_tiles_2d`, continuous `find_path` & `move_along_surface`. |
| 3D multi-floor, ramps, moving ships, destructibles, rollback | `hodox` (`3d`) + `hodox-cook` (`3d`) + `hodox-avoid` (+ offline `hodox-bake` `3d-rerecast`) | Offline `TiledBaker3d` -> `HODXBN v1`, `NavIsland` decks, Tier 0/1 carving, `NavSnapshot` + `HODXCP v2` / `HODXDL v2`. |

## 2. Separate the Sim World and View World

| Owner | Store here | Update rule |
| --- | --- | --- |
| Sim World | Integer tick, authoritative transforms, velocities, goals, profile, corridor progress, island attachment, active traversals and deterministic input log | Step by fixed `dt`. Capture and restore all future-affecting state together. |
| Navigation writer | One `NavWorld2d` / `NavWorld3d` (and/or `ChunkedGrid`) per logical world plus retained CoW snapshots | Serialize mutations. Hand readers immutable `NavView` values only at defined tick barriers. |
| View World | Render transforms, camera, interpolation, animation blending, debug meshes and visual error offsets | Read latest committed poses. Decay visual correction offsets over render frames; never feed them back into simulation. |

**Determinism contract at the host boundary:**

- Call `DeterministicFpGuard::enter()` **on every simulation worker for every tick** and hold the guard across all deterministic work. A guard on the scheduler thread does not configure worker threads.
- Sort simultaneous inputs by stable logical IDs and an explicit sequence number. Never branch on `HashMap` iteration order, pointer addresses, wall-clock timers, script-engine raw floats or task completion order.
- After a rollback correction, restore the Sim World immediately, store `previous_render_pose - corrected_pose` in the View World and decay it exponentially over render frames.
- Avoid holding stale `NavView` handles across many frames in render/debug code—copy debug triangles once so expired CoW pages can be freed promptly.

### Coordinate conventions

- **2D (`hodox/2d`)**: XY plane (`DVec2`), positive yaw counterclockwise about +Z (+X toward +Y). Convert screen-down Y once at import. See [hello_2d.rs](../crates/hodox/examples/hello_2d.rs).
- **3D (`hodox/3d`)**: XZ ground with +Y up (`DVec3`), positive right-handed yaw about +Y (+X toward −Z). Preserve foot elevation: two floors at the same XZ require tight vertical half-extents in `nearest_surface`. See [hello_3d.rs](../crates/hodox/examples/hello_3d.rs).
- **Large coordinates**: Keep simulation positions and island poses in `f64`. Subtract a nearby batch or agent origin via `sub_to_f32` and `try_rebase_f32` before handing geometry to `f32` avoidance or rendering.

### Grid worlds, runtime tilemaps and offline baking

- **Discrete grids (`hodox-grid`)**: Pair `ChunkedGrid::capture_snapshot()` with host turn state; call `restore_snapshot(&saved)` on rollback and recompute derived flow/FOV caches. Separate `StaggeredIsoAdapter` / `HexOffsetAdapter` storage indices from logical `GridCell` coordinates and `GridProjection` world positions. See [tactics_and_flow.rs](../crates/hodox-grid/examples/tactics_and_flow.rs).
- **Runtime 2D tilemaps (`hodox-cook` + `2d`)**: Compile rectangular or hex maps at runtime without `spade`. For incremental rectangular edits, align each chunk to one `TileGridSpec` tile, cache every `TileBakeResult2d` (including empty blocked chunks), recompile dirty chunks with `compile_tilemap_2d_tile`, reconcile borders with retained neighbors via `reconcile_tilemap_seams_2d`, and submit the whole dirty batch once through `apply_tilemap_tiles_2d(&mut tx, &dirty, &seams)?` so each shared seam is registered once. Reserve `apply_tilemap_tile_2d` for isolated single-tile edits. Update the host bundle mirror after commit so portable checkpoint exports stay valid.
- **Offline assets (`hodox-bake`)**: Keep `hodox-bake` (`spade` / `rerecast = "=1.0.0"`) strictly inside offline tools. Use `RawSurface2d::from_domains` + `bake_surface_2d` for nested 2D domains/holes/islands and `contour_from_closed_polyline` / `domains_from_stroked_polyline` for sampled splines. Use `TiledBaker3d` + `TiledBuild3d` for incremental 3D voxel rebuilds (pass increasing request revisions and submit empty results too). Ship `HODXBN v1` bytes to runtime `mount_bundle_2d` / `mount_bundle_3d`. See [bake_cook_mount.rs](../crates/hodox-bake/examples/bake_cook_mount.rs).

## 3. The canonical fixed-tick host loop

```text
Physics(F) -> NavTransaction & immediate masks(F) -> budgeted carve(F+1)
           -> corridor validation -> rebased ORCA -> move_along_surface
           -> corridor update & funnel pull -> commit motion & capture snapshot
```

Follow `Planner::tick` and `Planner::steer` in [host_full_stack.rs](../crates/hodox-oracle/examples/host_full_stack.rs):

1. **Finish physics `F`.** Collect final collider footprints, island poses and link policies in deterministic key order. Publish through `begin_transaction_at(F)` and `world.commit(tx)`. If a transaction fails, the previous root stays intact—hold affected movement until safety edits publish.
2. **Apply masks immediately.** Keep both `NavPublication.changes` (`NavChangeSet`) and `NavPublication.delta` (`PortalDelta`). Invalidate affected route suffixes against this view before any agent moves. A blocked bridge stays closed even with zero carve budget.
3. **Spend the `F+1` carve allowance.** Call `step_tier1_carving_at(F + 1, max_tiles, limits)`. Consume every `report.publications` entry even when `report.deferred` is non-empty. Forward `changes` and directed `delta` records in strict tick order to macro planners (such as a `krisix-spatial` 2.5D FlowField at `F+2`) so navigation remains the single source of truth for passability.
4. **Validate corridors.** Apply `corridor.validate(&changes, &view)` for each publication in order (preserving earlier failures with `&=`). Call `corridor.revalidate(&view, filter)` when a filter changes. `CostChanged` stays traversable at a new price; replan on `Blocked`, `TopologyChanged` or a changed goal.
5. **Steer from one committed view.** Read all agent states before writing back any displacement. Reuse per-worker `QueryScratch`, `PathOutput`, `AvoidScratch` and `GridScratch` buffers.
6. **Walk the connected surface.** Validate every proposed velocity via `move_along_surface`, apply host physics sweeps, update the corridor from the actually visited faces and derive committed velocity from `applied_displacement / dt`.
7. **Capture the tick.** Store `world.capture()` alongside host components, corridor progress, input cursor and traversal commitments. Compare world digests and host digests separately—a navigation digest only covers navigation state.

### Select surfaces, goals and local probes

Persist `SurfaceKey` rather than raw triangle indices. Resolve saved keys via `NavView::resolve_surface`, verify the face is unmasked and admissible, or call `validate_location` with the active filter. Acquire fresh locations via `nearest_surface(point, half_extents, filter)` and take `.location()`. Use `collect_incident_surfaces` at ambiguous vertices/seams.

For multi-exit queries, pass explicit goal locations to `find_path_to_any` (or `find_path_from_to_any` with a retained start) and read `selected_goal`. For local probes on the connected sheet (excluding off-mesh links), use `visit_reachable_in_radius`, `sample_reachable_in_radius` and `distance_to_wall` (only `LocalQueryOutcome::Complete` certifies the minimum wall distance).

| `SearchOutcome` | Host response |
| --- | --- |
| `Complete` | Follow `steps` and retain `corridor`. `cost` includes the terminal segment before funnel pulling. |
| `Partial` | Opt in via `QueryBudget(n).with_partial()`. Follow the verified prefix and keep the original goal pending. |
| `Unknown` | Check start/goal/profile and unstreamed tiles. Call `set_connectivity_complete(false)` while border regions are missing. |
| `Unreachable` | Record disconnection under current topology and filter; retry only when those inputs change. |
| `BudgetExhausted` | Reschedule with a fixed deterministic budget. |
| `ScratchTooSmall` | Grow `QueryScratch` or `PathOutput` capacity and retry. |
| `Invalidated` | Acquire a fresh `NavView` and replan. |

### Move and maintain live corridors (zero-clone hot path)

1. Build `SurfaceMotionRequest::stop(start, displacement, budget)` or `SurfaceMotionRequest::slide(...)` using world-space displacement (including ramp travel length). Pass a caller-owned `SurfaceVisit` slice to `move_along_surface`.
2. Check `motion.outcome`. `Complete`, `StoppedAtWall` and `SlidToStop` represent verified travel; ignore `location` on `InvalidStart`, retry with larger storage on `ScratchTooSmall`, and keep only the recorded prefix on `BudgetExhausted`. If host physics alters the step, retrace the actual displacement before consuming visits.
3. Advance the route with `corridor.move_position(motion.location, &visits[..motion.visited_count], &view, filter)`. Accept `Valid`, `Spliced` or `CostChanged`; replan on `Blocked`/`Invalidated`; call `corridor.reserve_for(...)` and retry on `ScratchTooSmall`. Walking never auto-consumes a pending off-mesh link.
4. Refresh corners with `query.pull_funnel_from(motion.location, &corridor, max_steps, budget, &mut scratch, &mut steps)`. The start counts toward `max_steps` and pulling stops at the first pending link.
5. **Inspect live corridors without cloning.** In `v0.4.0`, use `corridor.first_surface()`, `corridor.last_surface()`, `corridor.local_goal()`, `corridor.layer()` and `corridor.remaining_len()` for O(1), zero-allocation checks (for example, re-anchoring a route after a local carve cut). Reserve `corridor.export_state()` (`CorridorState`) strictly for snapshots and serialization; restore it after rollback with `corridor.rebind_into(&state, &view, filter)` and require `CorridorStatus::Valid`.
6. **Restore spare capacity after `Clone`.** `Vec::clone` discards spare capacity. When forking a `PathCorridor` from a host checkpoint, call `corridor.reserve_for(corridor.len() + headroom, corridor.tile_keys().count() + headroom)` so the first post-rollback `move_position` does not allocate or return `ScratchTooSmall`.

## 4. Wall clearance and local avoidance

**Charge the agent radius exactly once per wall fragment.** In a 1.0 m doorway, an agent of radius 0.2 m has 0.6 m of navigable center width; double-charging shrinks it to 0.2 m and jams opposing lanes. See [orca_doorway.rs](../crates/hodox-avoid/examples/orca_doorway.rs).

| `WallClearanceConvention` | Meaning of wall endpoints | Extra radius added by ORCA |
| --- | --- | --- |
| `SolidBoundary` | Physical obstacle jambs (1.0 m apart) | `1 × radius` per side |
| `ErodedAgentCenter` | Pre-eroded agent-center limits (0.6 m apart) | `0` |

Read `fragment.clearance` on **every** returned `NavWallSegment`—a carved tile mixes original `SolidBoundary` walls with newly carved `ErodedAgentCenter` edges. Always rebase endpoints and height spans via `fragment.try_rebase_f32(origin)` before narrowing so walls at `2^24` never collapse. If `try_rebase_f32` returns `None`, pick a closer origin or hold the agent. Keep the full disc radius for agent-agent pairs in both conventions.

### Choose the right ORCA entry point

| Entry point | Use when… | Scratch & memory behavior |
| --- | --- | --- |
| `solve_orca_agent` | Each agent has its own local origin rebase (e.g. large worlds at `2^24` where every agent centers itself at `Vec2::ZERO`) or custom per-agent neighbor filtering (`nara_nav` pattern). | One `AvoidScratch` per worker; zero allocations once sized. |
| `PreparedAvoidScene` + `scene.solve_orca_agent` | Many agents share **one common coordinate frame** with the same walls and passive obstacles (e.g. room crowds, grid flow fields, arenas with 10+ walls/discs). | Call `scene.rebuild(&discs, &walls)?` once per change and `scene.reserve_scratch(&mut worker, max_peers)` per worker; validates walls/discs once and achieves 0-byte steady-state solves. |
| `solve_orca_batch` | An entire crowd shares one coordinate frame and you want built-in canonical spatial hashing and simultaneous solve. | One `AvoidBatchScratch` + `out` slice; 0-bit identical to calling `solve_orca_agent` with all other agents as peers. |

**Key solver inputs & failure handling:**

- Keep `speed_limit` in `0..=max_speed`, and keep both `horizon` and `wall_horizon` finite and `>= time_step`.
- Reciprocal peers split corrections via `priority: u8` (higher priority yields less; equal priorities split evenly). Use `AvoidNeighbor::avoidance_layers(group, mask)` for directed filtering (one-way avoidance assigns 100% correction to the avoiding agent). Place prescribed movers in `PassiveObstacle`.
- Walls take strict precedence over passive obstacles, then reciprocal agents. On `AvoidError`, discard stale output. On `AvoidOutcome::Infeasible { fallback, violation }`, log IDs and violation, then hold, slow or validate `fallback` geometrically against the surface. Even a `Feasible` velocity is only a proposal until `move_along_surface` and host collision accept it.

## 5. Moving islands and boarding

Mount moving decks with `tx.mount_island(id, pose)` and `tx.mount_tile_on_island(id, coord, tile)`. Rigid motion advances `PoseRevision` without rebuilding tile meshes or invalidating intra-island corridors (refresh world-space corners, and still validate pending cross-island links against anchor drift and `max_snap_distance`). See [moving_ship_boarding.rs](../crates/hodox/examples/moving_ship_boarding.rs).

### Filter physics micro-jitter with deadzones and hysteresis

Physics solvers (`baryx` floating hulls, lifts, siege towers) exhibit tiny residual jitter at rest. In the physics-to-navigation glue layer:

- Apply a deterministic position and yaw **deadzone** before staging `tx.set_island_pose` so `PoseRevision` only advances on meaningful motion.
- Drive boarding link states (`Open -> DrainOnly -> Closed`) with **hysteresis** (distinct engage/release distance thresholds plus a minimum dwell tick count stored in host state) so wave bobbing never chatters a gangplank.

### Apply platform velocity exactly once

```text
v_world = v_island + omega × r + R * v_local
```

Here `r` is the **world-space** lever arm from the island's rotating origin to the passenger, `omega` is angular velocity about +Y (or +Z in 2D), and `R` rotates local deck axes into world axes.

- **Deck-only avoidance**: Query `collect_wall_segments_on_island` and `nav_raycast_on_island`, solve ORCA entirely in deck-local axes, and let the parent deck transform carry passengers.
- **Cross-frame avoidance**: Convert local velocities to world space with `platform_world_velocity` (`platform_world_velocity_2d` for XY) before solving, then convert back via `platform_local_velocity` (`platform_local_velocity_2d`) before writing to a deck-local controller. Never add deck displacement twice.
- **Origin shifting**: `world.shift_origin` shifts `world.to_local` without mutating tile geometry. Keep world-space query inputs absolute and convert once before narrowing to `f32`.

### Close a gangplank safely

Stage links with `tx.create_link(desc, OffMeshLinkPolicy::Open)` and update state with `tx.set_link_policy`. Check `view.link_binding(id)` and `view.policy(id)`—a structurally active anchor can still be masked. Revalidate the exact `LinkCrossingKey` from `corridor.link_crossings()` at departure.

| `OffMeshLinkPolicy` | Host responsibility |
| --- | --- |
| `Open` | Verify admission at departure and record a host commitment (link ID, passenger, start, landing, progress). Planning alone reserves nothing. |
| `DrainOnly` | Reject new entries; let already-committed passengers finish under host motion rules. Call `corridor.complete_next_link(id)` upon landing and validate the suffix. |
| `Closed` | Close once drained. For emergency closures, execute a deterministic abort/recovery policy recorded in host history. |

## 6. Dynamic carving, resimulation and streaming

### Choose the cheapest edit tier (measured `v0.4.0` Apple Silicon p50)

| Tier | Typical p50 | API | When to use |
| --- | ---: | --- | --- |
| Tier 0 variant switch | **~7 µs** | `tx.set_tile_variant(coord, id)` | Authored discrete states (doors, drawbridges, prebaked breach meshes). Zero selects the base. |
| Area policy override | **~10 µs** | `tx.set_face_area` / `tx.set_surface_area` | Permission or cost changes (fire, mud, faction locks). Advances `AdmissionRevision` only; sparse CoW `area_overrides` inherit across carved children via `ReplacementFaceOrigins`. |
| Tier 1 AABB carve | **~173 µs** | `tx.upsert_obstacle(id, DynamicObstacle::aabb(...))` | Axis-aligned runtime crates, walls, barricades; cross-seam pairs mask immediately and publish together. |
| Tier 1 rotated OBB / convex carve | **~348 µs** (2/254 faces) | `DynamicObstacle::obb(...)` / `::convex(...)` (+ `.on_island(id)`) | Arbitrary-angle vehicles, barges, siege debris; exact rational carving with interval filters and untouched-face passthrough. |

Rebuild always starts clean-slate from the immutable base tile and active obstacle set, so removing an obstacle recovers the original geometry without accumulated sliver drift. Snap settled physics footprints outward onto a dyadic grid (such as `1/256` m) to avoid unnecessary sub-millimeter re-carves.

See [dynamic_carve_and_rollback.rs](../crates/hodox/examples/dynamic_carve_and_rollback.rs) for coupled cross-seam deferral and replay. Monitor `view.dirty_group_count()` and `view.oldest_dirty_tick()`; never clear a safety mask to meet a frame deadline.

### Optional geometry memoization during rollback

`step_tier1_carving_at` needs no cache for normal play. For heavy rollback resimulation with custom `step_dirty_queue` builders, memoize only pure `TileReplacement` geometry keyed by canonical bits of: builder version, limits, selected base/variant, profile, clearance overrides, sorted obstacle definitions, peer products, incident seam evidence and height intervals (a tile revision alone can collide across branches). Preserve `ReplacementFaceOrigins`, queue order, attempt accounting and publication ticks across cache hits and misses; verify cold vs warm replay digests match on every tick.

### Two-phase streaming activation barrier

1. **Prepare**: Stage colliders and streaming resources privately, call `world.publish_provisional(tx)` and retain the `ProvisionalToken`. Ordinary `world.view()` readers continue seeing the prior region while `provisional_view()` exposes the candidate. Only one provisional gate may be open per world.
2. **Decide**: While pending, independent obstacle-only transactions may still `commit` so safety masks protect surviving occupants on both roots. Queue conflicting mounts, pose edits and carve publications until the barrier resolves. On consensus, pause readers at a tick boundary, call `finalize_provisional(&token)`, activate host resources and release readers together. On failure, call `cancel_provisional(&token)` (preserving committed safety edits on the prior root).
3. **Retire & rollback**: Tag replaced tiles with `TilePackage::with_owner(TileOwner { .. })` including generation so delayed cleanup cannot evict a newer mount. After rollback, discard stale tokens (late calls fail with `StaleToken`) and reacquire `world.provisional_token()` if a pending gate was restored. See [provisional_streaming.rs](../crates/hodox/examples/provisional_streaming.rs).

## 7. Performance budgets and host anti-patterns

Distilled from `hodox v0.4.0` benchmarks and production integration in `nara` (`neon_swarm_2d` rotating barge carving dropped from `16.80 ms/pose` to `0.505 ms/pose`):

| Host anti-pattern | Why it hurts | Best practice |
| --- | --- | --- |
| Calling `corridor.export_state()` on every tick or carve cut check | Allocates and clones the entire visit vector just to inspect endpoints or goal. | Use `first_surface()`, `last_surface()`, `local_goal()`, `layer()` and `remaining_len()` on hot paths; reserve `export_state()` for serialization/snapshots. |
| Stuffing a 5,000-triangle dynamic arena into one monolithic tile | Even though untouched faces pass through in ~4 µs, `NavTile` rebuilds BVH + adjacency for the whole tile (`O(T log T)`). | Partition dynamic regions into **50–300 faces per tile** via `TileGridSpec` so each Tier 1 carve stays sub-millisecond (~0.35 ms). |
| Re-carving a moving obstacle on every tiny physics jitter tick | Triggers repeated OBB rebuilds even when the collider moved < 1 mm. | Apply a deterministic pose deadzone / cadence gate and snap settled footprints outward to a dyadic grid (`1/256` m); use Tier 0 variants or `set_face_area` whenever topology is fixed. |
| Passing per-agent rebased walls into `PreparedAvoidScene` (or re-passing 64 shared walls into `solve_orca_agent`) | Rebuilding `PreparedAvoidScene` per agent defeats wall sharing; conversely, passing 64 shared walls to `solve_orca_agent` re-validates them per agent. | Use `solve_orca_agent` when each agent rebases walls around its own origin; use `PreparedAvoidScene` when many agents share one frame with 10+ walls/discs. |
| Calling `ChunkedGrid::set_cell` in a 256-iteration loop | Rebuilds the chunk's cost index and CoW page 256 times instead of once. | Use `ChunkedGrid::edit_batch` for sparse multi-cell updates (rebuilds each touched chunk once; ~9.3 µs for 256 cells), `mount_chunk` for dense rectangle patches, and `set_cell` only for isolated edits. |
| Permanently keeping high-water `PathOutput` capacity after one spike, or forgetting `reserve_for` after `Corridor::clone` | One freak 4,096-step query bloats every future entity allocation; conversely, `Vec::clone` drops spare capacity so post-rollback `move_position` hits `ScratchTooSmall`. | Keep per-worker scratch reusable and reset/cap transient output buffers after abnormal spikes; call `corridor.reserve_for(...)` when forking live corridors from checkpoints. |
| Using unbounded `nearest_surface` extents on multi-floor 3D levels | Can snap onto an unintended upper/lower floor at the same XZ even though BVH branch-and-bound keeps lookups fast (~1.08 µs). | Always pass tight vertical half-extents matching the expected floor band in 3D. |
| Re-encoding or cloning a disposable checkpoint before `apply_delta` | Duplicates the entire `PortableCheckpoint` unnecessarily during network catch-up. | Use `apply_delta_owned(base, &delta)` whenever the caller can consume the baseline; keep `apply_delta(&base, &delta)` only when a rollback ring must retain the base. |

## 8. Three persistence tiers and desync forensics

| Lifetime | Representation | What to retain |
| --- | --- | --- |
| Local rollback (same process) | `NavSnapshot` / `GridSnapshot` | `Arc` CoW root per tick + host state; `capture_with_digest` records canonical BLAKE3 world digest (~0.003 µs/capture). |
| Reconnect / cross-machine replay | `HODXCP v2` + `HODXDL v2` | Portable checkpoint with independent committed/provisional `ProductBinding`s, verified delta chain and host checkpoint. |
| Long-term savegame (across patches) | Host semantic schema | Content version, stable entity/island IDs, `SurfaceKey`, local position, goal, traversal metadata and migration rules. Never store raw runtime snapshots as savegames. |

### Portable round-trip (`HODXCP v2` / `HODXDL v2`)

```rust
use hodox::d2::prelude::*;
use hodox_cook::{
    BinaryBudget, CaptureScope, CookedBundle2d, PortableCheckpoint, RootProductSource,
    capture_portable_2d, restore_portable_2d,
};

fn round_trip(world: &NavWorld2d, bundle: &CookedBundle2d) {
    let _guard = DeterministicFpGuard::enter();
    let saved = capture_portable_2d(
        world, RootProductSource::Installed(bundle), None, CaptureScope::Full,
    ).unwrap();
    let bytes = saved.checkpoint.encode().unwrap();
    let mut budget = BinaryBudget::default();
    let checkpoint = PortableCheckpoint::decode_with_budget(&bytes, &mut budget).unwrap();
    let restored = restore_portable_2d(&checkpoint, &saved.bundles, &mut budget).unwrap();
    assert_eq!(restored.digest(), world.digest());
}
```

- **Capture & transmit**: Use `capture_portable_2d` / `capture_portable_3d` with `RootProductSource::{Empty, Installed, Runtime}` for each root. Retain installed `HODXBN v1` bundles for sliced products. Compute sparse updates with `compute_delta(&base, &target)` (a single committed face area edit encodes to 131 bytes regardless of existing override count, with explicit tombstones for removals).
- **Decode & apply**: Both `HODXCP v2` and `HODXDL v2` reject v1 frames with `WireError::UnsupportedVersion`. Share one cumulative `BinaryBudget` with host-selected `BinaryLimits` across a checkpoint + delta stream. Use `apply_delta_owned(base, &delta)` when consuming the base, or `apply_delta(&base, &delta)` when retaining it. Both verify base and target digests before returning.
- **Isolate a divergence**: Binary-search per-tick world digests to find the first differing tick. Export direct vs delta-applied checkpoints at that tick and diff them with [`diff_checkpoints`](../crates/hodox-cook/src/diff.rs) (`section`, `path`, `kind`, `left_bits`, `right_bits`—a missing key differs from a zero value, and queue-age divergence can precede visible geometry differences). If navigation digests match, inspect host inputs, corridor cursors and committed velocities.
- **Minimize regressions**: Feed the command trace and a deterministic replay predicate into [`ddmin_checked`](../crates/hodox-oracle/src/ddmin.rs) from the last matching checkpoint, requiring the exact same first failing invariant, and commit the reduced sequence as a regression test.
- **Rebind semantic saves**: Verify content mapping on load, resolve saved `SurfaceKey`s explicitly, and rebind saved link traversals with `view.find_link_by_endpoints(start, end, bidirectional, tag, area)` (exact direction wins, then allowed reverse, then smallest ID). Never silently snap a stale key onto the nearest floor without checking the intended sheet.

## 9. Competitor pitfall checklist

Each row maps a real-world navigation integration hazard to its regression contract in `hodox` (without making claims about current upstream releases of other engines):

| Ecosystem hazard | Host invariant to preserve | Regression contract |
| --- | --- | --- |
| Recast/Detour · Tile border admits excessive step | Require border provenance and profile-directed vertical seam intervals for both paths and rays. | [`recast_793_one_climb_across_stacked_tile_edges`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress.rs) |
| Recast · Wall slide starts past the wall | Continue from the returned `position`; never reconstruct it from parametric `t`. | [`recast_377_zero_gap_slides_keep_the_departure_component`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/sliding.rs) |
| Recast · Carve covers a link anchor | Respect immediate masks and re-resolve the link after publication/recovery. | [`recast_139_195_link_masks_carves_and_recovers_through_delta`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/links.rs) |
| Recast · Switchback overlaps lower floor | Keep lifted ramp creases in traversal order and include terminal segment costs. | [`recast_735_221_222_stacked_hairpin_preserves_both_creases`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/routes.rs) |
| Recast · Triangle order varies across exports | Keep each face paired with its area label; `hodox-bake` emits permutation-invariant bundles. | [`recast_232_triangle_permutation_produces_identical_bundle`](../crates/hodox-bake/tests/spatial/stress.rs) |
| Rerecast · Large coordinates lose voxel detail | Rasterize locally with `bake_tiled_3d_to_bundle` / `TiledBaker3d` and retain binary64 origin. | [`rerecast_29_large_coordinates_require_local_rasterization`](../crates/hodox-bake/tests/spatial/stress.rs) |
| Polyanya · Vertex/seam snaps to wrong floor | Bound vertical probe extents and break ties by logical identity. | [`recast_416_polyanya_66_three_floors_at_vertices_and_seams`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress.rs) |
| Landmass · Streamed endpoint leaves stale crossing | Keep link dormant until both anchors resolve; recheck direction on remount. | [`recast_477_235_116_landmass_192_streamed_link_rebinds_in_both_modes`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress.rs) |
| RVO2/Dodgy · Head-on encounters diverge | Use stable IDs, consistent passing bias and simultaneous solves. | [`rvo2_dodgy_symmetric_head_on_pass_is_deterministic_for_sixty_ticks`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/avoidance.rs) |
| Godot NavigationServer · Passive disc yields | Pass prescribed movers as `PassiveObstacle` so active agents take full correction. | [`godot_60354_64220_passive_disc_never_shares_responsibility`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/avoidance.rs) |
| A\* Pathfinding Project · Deck walls collapse at `2^24` | Always call `NavWallSegment::try_rebase_f32` (and `GridWallSegment::try_rebase_f32`) before avoidance. | [`astar_moving_ship_subtracts_binary64_origin_before_wall_conversion`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/avoidance.rs) |

See the [architecture map](../ARCHITECTURE.md) and [decision index](adr/README.md) for the underlying contracts.
