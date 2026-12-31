# Integrating hodox into a fixed-tick host

This guide targets `hodox v0.4.0`. A pedestrian walks toward a ship. A crate lands across a tile seam, the deck turns, and the server corrects the last four ticks. Who decides whether the pedestrian can finish boarding?

The host records the boarding commitment and the pedestrian’s motion. `hodox` publishes the walkable surface and decides whether a **new** crossing can start. `hodox-avoid` proposes a velocity in the frame the host supplies. Keep those responsibilities separate through rollback.

Start with the [runnable host loop](../crates/hodox-oracle/examples/host_full_stack.rs) from the workspace root.

```sh
cargo run -p hodox-oracle --all-features --example host_full_stack
```

The example uses two rooms, one pedestrian and four physics frames. The first crate invalidates the pedestrian’s corridor. The second lands in the other room and leaves the route usable. The example restores an earlier root, repeats the inputs and verifies a portable recovery against the same world digest. `hodox-oracle` hosts the executable so production crates can stay independent. Your game needs only the runtime crates it uses.

## 1. Separate the Sim World and View World

| Owner | Store here | Update rule |
| --- | --- | --- |
| Sim World | Integer simulation tick, authoritative transforms, velocity, goals, profile, route progress, platform attachment, active traversal and deterministic input log | Advance by a fixed `dt`. Restore all future-affecting state together. |
| Navigation writer | One `NavWorld2d` or `NavWorld3d` per logical world, plus retained `NavSnapshot` roots | Serialize edits. Hand readers immutable `NavView` values at a defined tick boundary. |
| View World | Render transforms, camera, interpolation, animation blending and correction offsets | Sample the latest committed poses. Decay visual error over render frames. |

In Bevy, schedule the writer and its dependent readers in ordered fixed-update sets. In a custom ECS, enforce the same ordering with a publication barrier. Enter `DeterministicFpGuard::enter()` **on every simulation worker for each tick** and retain the guard through that worker’s deterministic work. A guard on the scheduler thread cannot configure a job running elsewhere.

Sort simultaneous commands by stable logical IDs and an explicit sequence number. Record the seed and state of any simulation RNG. Keep wall-clock randomness, `HashMap` iteration order, script-engine floating-point calculations and job completion order out of decisions. Convert script requests to validated tick inputs. Use `verim` math on the simulation side.

After a correction, restore the Sim World immediately. In the View World, save `previous_render_pose - corrected_pose` as a visual offset and decay it toward zero. Never feed the smoothed transform back into a projection, obstacle or velocity request.

### Choose the coordinate frame at import

- [Planar surfaces](../crates/hodox/examples/hello_2d.rs) use XY. Positive yaw is counterclockwise about +Z. Convert screen-down Y once at the boundary.
- [Ramps and bridges](../crates/hodox/examples/hello_3d.rs) use XZ with +Y up. Positive right-handed yaw about +Y takes +X toward −Z. Keep the character’s foot elevation. At the same XZ, a probe at Y = 0.1 and another at Y = 3.1 can belong to different floors. Limit `nearest_surface` with world half-extents appropriate to the expected floor.
- [Bake and mount](../crates/hodox-bake/examples/bake_cook_mount.rs) uses offline `hodox-bake`, then `hodox-cook` to encode, decode and mount HODXBN v1. Use the selected product’s `AgentProfile` in the filter. Two endpoints touching at a tile cut need source connectivity and an admitted interval for that profile. Preserve source indices and register both sides of a seam in one transaction.

### Run a grid turn or rebuild a continuous surface

For discrete movement, keep a `hodox_grid::ChunkedGrid` in the Sim World. Capture a copy-on-write `GridSnapshot` with `capture_snapshot()` alongside the host tick. On correction, call `restore_snapshot(&saved)` and restore occupancy, orders and queued jobs from that same tick. `digest()` checks logical terrain. Recompute derived fields after a rollback.

Give each worker a `GridScratch` sized for discovered cells including the frontier, pending shadow rows and nearby boundary cells. Provision separate output buffers. On `GridError::ScratchTooSmall`, discard partial output and retry with larger buffers. The [tactics example](../crates/hodox-grid/examples/tactics_and_flow.rs) separates a unit’s `StopOnEnter` rule from the squad’s shared terrain field.

For steering, scale `sample_flow_direction` by desired speed. Call `extract_wall_segments_into` with the same projection and area mask. Preserve endpoint order and clearance, use `try_rebase_f32` with the agent’s local origin, supply a height span and pass the resulting `hodox_avoid::WallSegment` values to `solve_orca_agent`.

For continuous movement, use `hodox-cook` with `2d` to mount a rectangular or hex map. For incremental rectangular edits, align each chunk to one `TileGridSpec` tile. Cache `TileBakeResult2d` values, including loaded empty chunks. Rebuild dirty chunks with `compile_tilemap_2d_tile`, reconcile their border witnesses with retained neighbors using `reconcile_tilemap_seams_2d`, then pass the entire dirty batch to `apply_tilemap_tiles_2d` once. For example, when adjacent `a` and `b` are both dirty, collect `let seams: Vec<_> = reconciled.into_values().collect()` and call `apply_tilemap_tiles_2d(&mut tx, &[&a, &b], &seams)?` before `world.commit(tx)?`. This registers the shared border once. Reserve `apply_tilemap_tile_2d` for isolated edits. Update the bundle used for checkpoint export after a successful commit. [Scenario 5](../crates/hodox-oracle/src/parity/grid.rs) compares an incremental edit with a full rebuild in each mesh mode.

### Prepare assets offline

Use `RawSurface2d::from_domains` and `bake_surface_2d` for a union of `WalkableDomain2d` regions. A walkable island in a hole is another domain. Subtract global obstacles after the union. For rectangular cells use `Tilemap2d::from_bool_grid_rect` with `bake_tilemap_2d`.

For a voxelized level, create `TiledBaker3d` from indexed geometry or `TiledBaker3d::from_soup`. Use `occupied_tiles` for the initial build and `affected_tiles` over the old and new obstacle bounds for edits. Run `bake_tile` with increasing request revisions and the applicable `VoxelObstacle3d` inputs. Submit each result, even an empty one, to `TiledBuild3d::replace`. Check `compile()` for an empty scene. Recreate the build when the source or settings change.

`hodox-cook` accepts `RawMesh2d` and `RawMesh3d` directly. Use `compile` for slicing, or `RawMesh::compile_single_tile(coord, grid, island, variant)` for one canonical indexed mesh whose vertices all fit the closed cell. Mount the resulting `HODXBN v1` asset with `mount_bundle_2d` or `mount_bundle_3d`. For direct mounts, `tx.mount_tile(coord, tile)` accepts a tile, shared tile or `TilePackage`.

## 2. The canonical host tick loop

```text
Physics(F) -> NavTransaction & masks(F) -> budgeted carve(F+1)
           -> corridor validation -> rebased ORCA -> move_along_surface
           -> commit motion and capture host state + navigation root
```

Follow `Planner::tick` and `Planner::steer` in [host_full_stack.rs](../crates/hodox-oracle/examples/host_full_stack.rs). The example asserts its fixed scene and buffer bounds. Use explicit recovery policies for live inputs.

1. **Finish physics F.** Gather final poses, obstacle bounds and boarding policy. Publish them with `begin_transaction_at(F)` and `world.commit(tx)`. A rejected transaction leaves the old root intact. Stop affected movement until the missing safety edits can be published.
2. **Apply masks immediately.** Keep both fields of the returned `NavPublication`. Its `changes` is a `NavChangeSet` and its `delta` is a `PortalDelta`. Invalidate affected route suffixes against this view before anyone can move. A blocked bridge must stay blocked even with zero rebuild budget.
3. **Spend the F+1 allowance.** Call `step_tier1_carving_at(F + 1, max_tiles, limits)`. Consume every `report.publications` entry, even when `report.deferred` also contains failures. Forward `changes` and directed `delta` records in order to macro planners such as a `krisix-spatial` flow field at F+2.
4. **Validate the route.** Apply `corridor.validate(&changes, &view)` for each publication in order. Preserve earlier failures. Use `revalidate(&view, filter)` to inspect the remaining dependencies under a new filter. `CostChanged` permits travel at a new price. Replan on `Blocked`, `TopologyChanged` or a changed goal.
5. **Steer from one view.** Gather positions, current and preferred velocities, neighbors and walls before writing any decisions back. Reuse `QueryScratch`, `PathOutput` and solver storage per worker. `find_path` already supplies pulled `steps`.
6. **Walk the connected surface.** Check each proposal with `move_along_surface`, apply host collision constraints and update the corridor from the actual walk as described below. Commit velocities from applied displacement divided by the fixed step.
7. **Capture the tick.** Save the navigation root with host components, route progress, input cursor and traversal commitments. Compare world and host digests separately. A navigation digest cannot detect divergent velocities stored only in the ECS.

### Select a surface and goal

Persist `SurfaceKey` and resolve it in the current view with `NavView::resolve_surface`. A resolved face can still be `masked`. Check the profile and effective `area`, then use `validate_location` with the filter to validate a retained `SurfaceLocation`. To acquire a new location use `nearest_surface` with tight half-extents and take the projection’s `location()`. Use `collect_incident_surfaces(point, extents, filter, &mut out)` at ambiguous edges or vertices.

For several exits, pass a slice of explicit goal locations to `find_path_to_any`. It ignores inadmissible goals and returns the input index in `selected_goal` on success. Use `find_path_from_to_any` for an already identified start. For local probes, `visit_reachable_in_radius`, `sample_reachable_in_radius` and `distance_to_wall` stay on connected surfaces inside the search ball and exclude links. Only `LocalQueryOutcome::Complete` certifies the nearest wall result.

| Search outcome | Host response |
| --- | --- |
| `Complete` | Follow the returned route. The cost includes the terminal segment and describes the discrete search before pulling. |
| `Partial` | With `budget.with_partial()`, pursue only the verified prefix and keep the original goal pending. |
| `Unknown` | Check the start, goal, profile and missing streamed tiles. Use `set_connectivity_complete(false)` while relevant connections are unknown. |
| `Unreachable` | Record the disconnection against the current topology and admission rules. Reconsider when those inputs change. |
| `BudgetExhausted` | Reschedule with a deterministic work allowance. |
| `ScratchTooSmall` | Increase state, corridor or output capacity and retry. |
| `Invalidated` | Acquire a fresh view and replan the affected route. |

### Move and keep the live corridor

1. Form `SurfaceMotionRequest::stop(start, displacement, budget)` for `SurfaceMotionMode::Stop`, or `SurfaceMotionRequest::slide` for `Slide`. Supply the world-space displacement, including the travel length on a ramp. Pass the request, filter, scratch and a writable `SurfaceVisit` slice to `move_along_surface`.
2. Inspect `motion.outcome`. `Complete`, `StoppedAtWall` and `SlidToStop` describe actual travel. Ignore the location on `InvalidStart`. On `BudgetExhausted` use only a verified prefix or retry. On `ScratchTooSmall` provide more visit slots and retry. The host still owns capsule sweeps and contacts. If physics changes the displacement, trace the corrected walk before using its visits.
3. Call `corridor.move_position(motion.location, &visits[..motion.visited_count], &view, filter)`. `Valid` and `Spliced` retain the suffix. `CostChanged` also reprices it. `Blocked`, `Invalidated` and `ScratchTooSmall` preserve the prior route. Replan or reserve space and retry before steering. A walk cannot consume a pending off-mesh action.
4. Call `query.pull_funnel_from(motion.location, &corridor, max_steps, budget, &mut scratch, &mut steps)`. The start counts toward `max_steps`. Pulling stops at the first link. `Complete` covers the requested lookahead, which may end before the goal.
5. Save `corridor.export_state()` as host-owned `CorridorState`. After restoring the world, call `corridor.rebind_into(&state, &view, filter)`. Only `CorridorStatus::Valid` restores a populated route. Otherwise replan from the verified current location.

## 3. Wall clearance and local avoidance

**Charge the radius once per wall fragment.** In a one-meter doorway, a disc of radius 0.2 has 0.6 meters of usable center width. Charging twice leaves just 0.2 meters and can turn two lanes into a queue. The [30-agent doorway](../crates/hodox-avoid/examples/orca_doorway.rs) runs both representations of that opening.

| `WallClearanceConvention` | Input for the doorway | Extra radius in ORCA |
| --- | --- | --- |
| `SolidBoundary` | Physical jambs 1.0 m apart | 0.2 m per side |
| `ErodedAgentCenter` | Center limits 0.6 m apart for this profile | 0 m |

Read `NavWallSegment::clearance` on **each** fragment. A single tile can contain original walls and carved center limits. Map the enum explicitly into `hodox_avoid::WallClearanceConvention`. Retain the disc radius for agent-agent collisions in both cases.

### Prepare one velocity frame

Collect all relevant walls with `collect_wall_segments` and consume only the returned count. On insufficient capacity, retry or hold. Cover the distance each agent could travel during `wall_horizon` plus its radius. At `2^24` a one-meter wall can collapse if narrowed first. Subtract the common origin in binary64. Use `sub_to_f32` for centers and `try_rebase_f32` for wall endpoints, elevation bounds and clearance. On failure choose a closer origin and retry. In 3D project onto XZ and use the same vertical datum for the agents’ closed height spans.

Build each `AvoidAgentInput` with `new(id, position, radius, max_speed, horizon)` or `from_neighbor`. The shared `agent` is an `AvoidNeighbor`. Give every agent a unique stable ID. Keep prescribed movers in `PassiveObstacle` inputs.

| Input | Meaning |
| --- | --- |
| `max_speed`, `speed_limit` | Motion capability for neighbor reach and the current speed disc respectively. Keep `speed_limit` in `0..=max_speed`. |
| `horizon`, `wall_horizon` | Agent prediction and wall prediction/sweep windows. Both must cover the positive finite `time_step` in seconds. |
| `priority` | Reciprocal peers split corrections with complementary shares. Higher `u8` priority takes less. Equal priorities split evenly. |
| `avoidance_group`, `avoidance_mask` | Use `AvoidNeighbor::avoidance_layers(group, mask)` or the individual builders. If only one mask selects the other group, that agent takes the full correction. |
| `velocity`, `preferred_velocity` | Measured motion and desired motion in the same frame. |

### Choose the solve

- For one owner, provision `AvoidScratch::with_capacity(neighbors, obstacles, walls)`. Call `solve_orca_agent(&owner, &peers, &obstacles, &walls, time_step, &mut scratch)` with all relevant neighbors except the owner.
- For several owners sharing walls and discs, call `PreparedAvoidScene::rebuild` once when those inputs change. Call `reserve_scratch` for each worker before dispatch and `scene.solve_orca_agent` for each owner.
- For a whole crowd, provision `AvoidBatchScratch::with_capacity(agents, obstacles, walls)` and one output slot per agent. Call `solve_orca_batch(&agents, &obstacles, &walls, time_step, &mut scratch, &mut out)` with the same frame inputs.

On `AvoidError` discard stale output. Walls take precedence over passive obstacles and then agents. Treat `AvoidOutcome::Infeasible { fallback, violation }` as a recovery decision. Log affected IDs and the deficit, then hold, yield or check the fallback geometrically. Even a `Feasible` velocity must pass surface and physics checks.

## 4. Moving islands and boarding

Mount a ship with `tx.mount_island(id, pose)` and `tx.mount_tile_on_island(id, coord, tile)`. Each `NavIsland` carries its own local tiles. An `IslandPose` applies translation and yaw. Use `local_to_world` for points and `local_dir_to_world` for headings. Rigid motion advances `PoseRevision` without rebuilding the tile mesh or invalidating an intra-island corridor. Refresh world corners. Pending cross-island links still require validation against anchor displacement and `max_snap_distance`.

### Filter physics micro-jitter with deadzones and hysteresis

Rigid-body solvers (such as `baryx` floating hulls, suspended lifts or settling siege towers) produce tiny per-tick residual jitter even at rest. In the physics-to-navigation glue layer:

- Apply a deterministic position and yaw **deadzone** before calling `set_island_pose`, advancing `PoseRevision` only when displacement exceeds the deadzone.
- Drive cross-island link transitions (`Open -> DrainOnly -> Closed`) with **hysteresis**—distinct engage and release distance thresholds plus a minimum dwell tick count—so wave bobbing never chatters a gangplank between states or thrashes corridor validation.

### Apply platform motion once

```text
v_world = v_island + omega × r + R * v_local
```

Here `r` is the **world-space** offset from the rotating origin to the passenger, `omega` is angular velocity about +Y and `R` rotates deck axes into world axes. With a stationary origin, `omega_y = 1` rad/s and `r = (2, 0, 0)`, a standing passenger moves at `(0, 0, -2)` in world units per second.

- For a deck-only batch, query with `collect_wall_segments_on_island` and `nav_raycast_on_island`. Keep agents and walls in deck axes. Let the parent transform carry them.
- When comparing world velocities, use `platform_world_velocity` for current and preferred velocities. Convert back with `platform_local_velocity` before assigning a parent-relative velocity. Adding deck displacement again would carry the passenger twice. `WallSegment` is stationary in its batch frame. Keep moving walls in their own frame or handle their motion in physics.
- At large coordinates retain absolute `f64` island poses. `shift_origin` changes the origin used by `world.to_local`, preserving tile geometry. World-space query inputs stay absolute. Convert to local coordinates once before narrowing for rendering or avoidance.

### Close a gangplank safely

Use `OffMeshLinkDesc::new` with `LinkAnchor::World` or `LinkAnchor::IslandLocal` at each end. Stage `tx.create_link(desc, OffMeshLinkPolicy::Open)` and use the returned ID only after successful publication. Apply later policy changes with `tx.set_link_policy`. `view.link_binding(id)` exposes structural state and incident faces. `view.policy(id)` reports policy. A structurally active anchor can still be masked. Revalidate the specific `LinkCrossingKey` from `corridor.link_crossings()` before departure.

See [moving_ship_boarding.rs](../crates/hodox/examples/moving_ship_boarding.rs) for a ship at `16_777_216`.

| Policy | Host action |
| --- | --- |
| `Open` | Resolve `LinkAnchor` endpoints. At departure verify admission and record a host commitment with link ID, passenger, source, landing and progress. A planned step alone reserves nothing. |
| `DrainOnly` | Reject new entries. Allow passengers already crossing to finish under the recorded motion policy. On actual landing call `complete_next_link(id)` and validate the remaining suffix. |
| `Closed` | Close after the last passenger lands. For emergency closure define a deterministic abort or recovery destination and record it in the host history. |

`next_link()` describes the corridor’s pending requirement. Read current admission from the fresh view. Revalidate even when the link ID survives. If an endpoint streams out, the link can become dormant until both anchors resolve again.

## 5. Dynamic carving, resimulation and streaming

### Choose the least expensive edit that represents the change

**Tier 0** suits authored states. Package the door’s open and closed meshes under `TileVariantId` values. Zero selects the mounted base. Use `set_tile_variant` for the discrete switch, a query filter for agent-specific permissions or a link policy for boarding. Reapplying an unchanged selection has no additional effect.

**Area policy** changes permissions or costs. Call `tx.set_face_area(base, area)` with a current `BaseFaceRef` or `tx.set_surface_area(key, area)` with a visible `SurfaceKey`. A base reference has no incarnation. Resolve saved keys afresh. Use `clear_face_area` or `clear_surface_area` to restore the authored label. An effective policy-only change advances `AdmissionRevision` alone. Sparse CoW `area_overrides` apply to every visible child of the same parent through `ReplacementFaceOrigins`. Check `view.effective_area(key)` before making a policy decision.

**Tier 1** suits new geometry. Pass `tx.upsert_obstacle(id, obstacle)` a `DynamicObstacle::aabb(min, max)`, `DynamicObstacle::obb(center, half_extents, yaw_rad)` or `DynamicObstacle::convex(footprint, height_span)`. The convex footprint is a `CarvePolygon2d`. For a deck, author coordinates in deck space and append `.on_island(ship)` to the obstacle. An unqualified shape uses the static island. The 3D height span can block only part of a ramp. `with_padding` adds clearance beyond the profile radius. Use `tx.remove_obstacle(id)` to remove a footprint.

A host can snap settled footprints outward to a dyadic grid such as `1/256` m before submitting them. Preserve conservative coverage. Rebuild from the selected immutable base and the current obstacle set so removing a crate restores the floor.

The [coupled carve replay](../crates/hodox/examples/dynamic_carve_and_rollback.rs) demonstrates a useful acceptance test.

| Tick | Expected visible state |
| --- | --- |
| 40 | Both tiles are masked and the seam is closed in the obstacle commit. |
| 41 | An intentionally tiny `CarveBudget` defers construction. Both masks remain. |
| 42 | One replacement is staged privately. The seam remains closed. |
| 43 | Both replacements publish together. The seam opens only on the two surviving intervals. |

`max_tiles` limits attempts, including failures. `CarveBudget` limits per-face pieces, output faces and arithmetic limbs per construction. The queue prefers lower `deferral_count`, then earlier enqueue ticks and stable tile keys. A failed group keeps its masks and increments every member’s count, giving independent groups a turn. Monitor `dirty_group_count()` and `oldest_dirty_tick()` on the view. If a group never fits, revise the content or agree on a larger deterministic budget. Never clear its safety mask to meet a frame deadline.

### Cache geometry during rollback resimulation

The built-in queue works without a cache. For expensive repeated inputs, a host using a custom builder can memoize immutable `TileReplacement` values by content hash. Include the builder version, construction limits, selected base and variant, profile, clearance overrides, sorted obstacle IDs, islands, shapes, padding and activation state, peer products, incident seam evidence and height intervals. Hash canonical bits. A tile coordinate or revision alone can name different input on a different branch.

Preserve each child’s unique parent in `ReplacementFaceOrigins`. Keep queue order, attempt accounting and publication tick identical on cache hits and misses. The custom `step_dirty_queue` charges completed work, while `step_tier1_carving_at` charges attempts. Match the chosen schedule during both forward simulation and replay. With explicit staging, obtain current work from `next_dirty_tile`, verify all inputs and use current publication authority with `stage_tile_replacement`. Discard stale worker results. Never cache a token, a completed group decision or a removed mask. Test cold and warm replays against every tick digest.

### Make activation a two-phase host barrier

1. **Prepare.** Stage physics colliders and streaming resources. Build a transaction with replacement products and renewed seam evidence. Call `publish_provisional` and retain its `ProvisionalToken`. Only `provisional_view()` sees the candidate. Ordinary readers continue using `view()`. Allow one pending decision per world.
2. **Decide.** While waiting, serialize independent obstacle-only transactions through `commit` so surviving island occupants receive safety edits on both roots. Queue conflicting mounts, pose changes and carve publications until the gate closes. When all participants are ready, pause readers at a tick boundary, call `finalize_provisional`, install the prepared host resources and release readers together. On preparation failure call `cancel_provisional` and discard only the candidate resources.

The host owns cross-subsystem atomicity. Handle failed decisions before releasing readers. Retire displaced products by `TileOwner` including generation so delayed cleanup cannot evict the next occupant. After rollback, reject old completions, recheck subsystem readiness and reacquire `provisional_token()` for a restored pending decision. [provisional_streaming.rs](../crates/hodox/examples/provisional_streaming.rs) checks both rejection and mask survival.

## 6. Three persistence tiers and desync forensics

| Lifetime | Representation | What to retain |
| --- | --- | --- |
| Rollback in one process | `NavSnapshot` | An `Arc` root per retained tick plus the corresponding host state. `capture_with_digest` also records the canonical BLAKE3 world digest. |
| Reconnect or replay on another machine | `HODXCP v2` and `HODXDL v2` | A checkpoint with independent root bindings, a verified chain of deltas and the matching host checkpoint. |
| Savegame across content versions | Host semantic schema | Content version, stable entity and island identities, `SurfaceKey`, local position, goal, traversal metadata and migration policy. |

### Roll back a tick

Use `capture()` after motion commitment. Retained roots share copy-on-write pages. Size the ring for the rollback window and release expired roots. On `restore`, restore host data at the same tick, reacquire views and replay the recorded inputs in order. Pending masks, partially staged groups, link allocation state and queue order affect future ticks. A list of visible triangles cannot reconstruct them. Restore sparse area policy and deferral counts with the root. Discard previously issued publication authority and rebind saved corridors in the new view.

### Capture a mounted world

This round trip assumes a single installed 2D bundle and no pending candidate. The receiver already has the matching asset. In a live host, handle decode and restore errors before publishing the recovered world.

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

### Reconnect and diagnose

1. Use the dimension-specific `capture_portable` bridge (`capture_portable_2d` or `capture_portable_3d`). Pass the world, committed `RootProductSource`, optional provisional source and scope. `CaptureScope::Full` needs a source for any pending candidate. `CaptureScope::Committed` keeps only the cancellation root. Choose `Empty { grid }` for no surfaces, `Installed(&bundle)` for a known asset or `Runtime { grid }` for indexed products with verifiable provenance. Retain installed assets for sliced products whose cut lineage cannot be reconstructed.
2. Transfer `PortableCapture.checkpoint` and any missing assets from `bundles`. Each root independently uses `ProductBinding::Empty` or `ProductBinding::Bundle` keyed by the stripped `HODXBN v1` digest. `HODXCP v2` section 12 holds `area_overrides`. The checkpoint also retains `PortableFaceOrigins`, `PortableObstacleShape::{Aabb, Obb, Convex}` with `island`, multi-incident `PortableLink` bindings and `PortableDirtyWork.deferral_count`. Use `compute_delta(&base, &target)` for `HODXDL v2`. Section 13 updates individual committed faces and requires explicit removal tombstones. A single edit is 131 bytes with either 1 or 4,096 existing overrides. A `PortalDelta` only updates planners.
3. Reject incompatible frames. Checkpoint and delta v1 frames produce `WireError::UnsupportedVersion`. Use `decode_with_budget` on exact frames with one `BinaryBudget` and host-selected `BinaryLimits`. `apply_delta` verifies base and target digests. `apply_delta_owned` reuses a disposable base and drops it on error. Request a fresh checkpoint on a missing or mismatched base. Use the matching `restore_portable` bridge (`restore_portable_2d` or `restore_portable_3d`) with the reconstructed checkpoint, bundle map and remaining budget. Compare same-tick world digests separately from checkpoint and host digests.
4. Find the first divergent tick from recorded per-tick hashes. Compare a direct export and a delta-applied export at that tick using canonical encoded bytes and [`diff_checkpoints`](../crates/hodox-cook/src/diff.rs). Record `section`, `path`, `kind`, `left_bits` and `right_bits`. A missing key differs from a present zero. If navigation matches, inspect host inputs, active traversal, frame conversion and applied velocities.
5. In the offline test harness, run [`ddmin_checked`](../crates/hodox-oracle/src/ddmin.rs) from the last matching checkpoint. Replay each candidate command subsequence with original tick numbers, fixed budgets and stable order. Require the same divergence signature and reject invalid input sequences. Keep the reduced trace as a regression. `ddmin` finds a sequence where no single deletion preserves the failure, which may still be longer than another possible trigger.

### Rebind a semantic save

Preserve `SurfaceKey` including island incarnation, tile, sheet and logical face. Verify the content mapping on load. For a saved traversal, resolve the ordered endpoint keys and call `view.find_link_by_endpoints(start, end, bidirectional, tag, area)`. Exact direction wins, then an allowed reverse match, then the smallest ID. Recheck current admission before a new departure. If a product changed or an endpoint is missing, load the required region, migrate the key or move to a designated safe spawn and replan. Never bind an old slot to the nearest floor without checking the intended sheet.

## 7. Competitor pitfall checklist

These cases describe integration hazards. Each link names a regression run against hodox. They make no claim about current releases of the other libraries.

| Ecosystem and trap | Guard to keep in the host | Regression contract |
| --- | --- | --- |
| Recast/Detour · A tile edge admits too large a step | Require provenance and the profile’s directed seam intervals. Check both path and ray. | [`recast_793_one_climb_across_stacked_tile_edges`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress.rs) |
| Recast · A slide starts on the far side of a wall | Continue from the returned `position`. Reconstructing it from `t` loses the inward rounding. | [`recast_377_zero_gap_slides_keep_the_departure_component`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/sliding.rs) |
| Recast · A carve covers a link endpoint | Respect the immediate mask and resolve the link again after publication. | [`recast_139_195_link_masks_carves_and_recovers_through_delta`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/links.rs) |
| Recast · A switchback overlaps the floor below | Keep the lifted corners in traversal order, including changes of slope. | [`recast_735_221_222_stacked_hairpin_preserves_both_creases`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/routes.rs) |
| Recast · Export order varies between builds | Keep each triangle paired with its area tag when reordering the soup. | [`recast_232_triangle_permutation_produces_identical_bundle`](../crates/hodox-bake/tests/spatial/stress.rs) |
| Rerecast · Large world coordinates lose voxel detail | Rasterize locally with `bake_tiled_3d_to_bundle` and retain the binary64 grid origin. | [`rerecast_29_large_coordinates_require_local_rasterization`](../crates/hodox-bake/tests/spatial/stress.rs) |
| Polyanya · A vertex or seam selects a different floor | Bound the vertical probe and resolve ties by logical identity. | [`recast_416_polyanya_66_three_floors_at_vertices_and_seams`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress.rs) |
| Landmass · A streamed endpoint leaves a stale crossing | Keep the link dormant until both anchors resolve. Recheck direction after remount. | [`recast_477_235_116_landmass_192_streamed_link_rebinds_in_both_modes`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress.rs) |
| RVO2/Dodgy · Symmetric head-on encounters diverge | Use stable IDs, consistent passing preferences and a simultaneous solve. | [`rvo2_dodgy_symmetric_head_on_pass_is_deterministic_for_sixty_ticks`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/avoidance.rs) |
| Godot NavigationServer · An obstacle is expected to yield | Use `PassiveObstacle` and assign the full correction to the pedestrian. | [`godot_60354_64220_passive_disc_never_shares_responsibility`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/avoidance.rs) |
| A\* Pathfinding Project · Deck walls collapse during float conversion | Call `rebased_ends_f32` and `rebased_height_span_f32` before handing walls to avoidance. | [`astar_moving_ship_subtracts_binary64_origin_before_wall_conversion`](../crates/hodox-oracle/tests/contracts/m8_competitor_stress/avoidance.rs) |

See the [architecture map](../ARCHITECTURE.md) and [decision index](adr/README.md) for the navigation contracts.
