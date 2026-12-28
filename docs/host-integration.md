# Integrating hodox into a fixed-tick host

A pedestrian walks toward a ship. A crate lands across a tile seam, the deck turns, and the server corrects the last four ticks. Who decides whether the pedestrian can finish boarding?

The host records the boarding commitment and the pedestrian’s motion. `hodox` publishes the walkable surface and decides whether a **new** crossing can start. `hodox-avoid` proposes a velocity in the frame the host supplies. Keep those responsibilities separate through rollback.

Start with the [runnable host loop](../crates/hodox-oracle/examples/host_full_stack.rs) from the workspace root.

```sh
cargo run -p hodox-oracle --all-features --example host_full_stack
```

The example uses two rooms, one pedestrian and four physics frames. The first crate invalidates the pedestrian’s corridor. The second lands in the other room and leaves the route usable. The example restores an earlier root, repeats the inputs and verifies a portable recovery against the same world digest. `hodox-oracle` hosts the executable so production crates can stay independent. Your game needs only the runtime crates it uses.

## 1. Separate the Sim World and View World

| Owner | Store here | Update rule |
| --- | --- | --- |
| Sim World | Integer `SimTick`, authoritative transforms, velocity, goals, profile, route progress, platform attachment, active traversal and deterministic input log | Advance by a fixed `dt`. Restore all future-affecting state together. |
| Navigation writer | One `NavWorld2d` or `NavWorld3d` per logical world, plus retained `NavSnapshot` roots | Serialize edits. Hand readers immutable `NavView` values at a defined tick boundary. |
| View World | Render transforms, camera, interpolation, animation blending and correction offsets | Sample the latest committed poses. Decay visual error over render frames. |

In Bevy, schedule the writer and its dependent readers in ordered fixed-update sets. In a custom ECS, enforce the same ordering with a publication barrier. Enter `DeterministicFpGuard::enter()` **on every simulation worker for each tick** and retain the guard through that worker’s deterministic work. A guard on the scheduler thread cannot configure a job running elsewhere.

Sort simultaneous commands by stable logical IDs and an explicit sequence number. Record the seed and state of any simulation RNG. Keep wall-clock randomness, `HashMap` iteration order, script-engine floating-point calculations and job completion order out of decisions. Convert script requests to validated tick inputs. Use `verim` math on the simulation side.

After a correction, restore the Sim World immediately. In the View World, save `previous_render_pose - corrected_pose` as a visual offset and decay it toward zero. Never feed the smoothed transform back into a projection, obstacle or velocity request.

### Choose the coordinate frame at import

- [Planar surfaces](../crates/hodox/examples/hello_2d.rs) use XY. Positive yaw is counterclockwise about +Z. Convert screen-down Y once at the boundary.
- [Ramps and bridges](../crates/hodox/examples/hello_3d.rs) use XZ with +Y up. Positive right-handed yaw about +Y takes +X toward −Z. Keep the character’s foot elevation. At the same XZ, a probe at Y = 0.1 and another at Y = 3.1 can belong to different floors. Limit `nearest_surface` with world half-extents appropriate to the expected floor.
- [Bake and mount](../crates/hodox-bake/examples/bake_cook_mount.rs) uses offline `hodox-bake`, then `hodox-cook` to encode, decode and mount HODXBN v1. Use the selected product’s `AgentProfile` in the filter. Two endpoints touching at a tile cut need source connectivity and an admitted interval for that profile. Preserve source indices and register both sides of a seam in one transaction.

## 2. The canonical host tick loop

```text
Physics(F) -> NavTransaction & masks(F) -> budgeted carve(F+1)
           -> corridor validation -> rebased ORCA -> nav_raycast clamp
           -> commit motion and capture host state + navigation root
```

Follow `Planner::tick` and `Planner::steer` in [host_full_stack.rs](../crates/hodox-oracle/examples/host_full_stack.rs). The example asserts its fixed scene and buffer bounds. Use explicit recovery policies for live inputs.

1. **Finish physics F.** Gather final poses, obstacle bounds and boarding policy. Publish them with `begin_transaction_at(F)` and `world.commit(tx)`. A rejected transaction leaves the old root intact. Stop affected movement until the missing safety edits can be published.
2. **Apply masks immediately.** Keep the returned `NavChangeSet` and `PortalDelta`. Invalidate affected route suffixes against this view before anyone can move. A blocked bridge must stay blocked even with zero rebuild budget.
3. **Spend the F+1 allowance.** Call `step_tier1_carving_at(F + 1, max_tiles, limits)`. Consume `report.publications` in order, including each `changes` and `delta`. A deferred group can coexist with successful publications. Forward `NavChangeSet` and directed `PortalDelta` records to downstream macro planners—such as a `krisix-spatial` 2.5D FlowField scheduled at `F+2`—in strict tick order as the **single source of truth** for local passability. Never maintain an independent passability grid in a macro planner; if `hodox` applies a conservative safety mask or clips a 3D height band, the macro layer must observe the exact same blockage so crowds never charge into closed seams.
4. **Validate the remaining corridor.** Apply `PathCorridor::validate` for every change set, retaining any earlier failure. Check the final view before steering. Replan on failure or a host-side goal or filter change. A global revision change alone is insufficient reason to rerun A* for every pedestrian.
5. **Solve one batch from one view.** Gather positions, current velocities, preferences, obstacles and walls before writing any velocity back. Keep `QueryScratch`, `PathOutput` and `AvoidScratch` per worker. A valid `find_path` already includes pulled `steps`. Use `pull_funnel` to refresh a retained corridor after motion. Its first point is the stored entry to the current face. Steer from the actual position toward the next unconsumed corner.
6. **Clamp every proposed walk.** Trace `nav_raycast(start, start + velocity * dt, filter)` on the same view. On `Clear`, use the returned surface position, including ramp height. On `Hit`, stop at or before the returned position and recheck any slide with a new trace. On `NoSurface`, hold position and recover an admitted start on the intended sheet. Feed back the applied displacement divided by `dt`. Call `corridor.advance(last)` only for the face actually reached. If the key is absent, discard the route with `PathOutput::clear()` and replan.
7. **Capture a consistent tick.** Save the navigation root beside host components, input cursor and commitments. Record the world digest separately from a digest of the host state. A navigation digest cannot detect divergent velocities stored only in the ECS.

`nav_raycast` traces a point through continuous portals. It cannot sweep a physical capsule or board an off-mesh link. For physical boundaries also enforce body clearance with the host controller or a suitable center-space product. Recheck any correction that moves the center off the traced segment.

| Search outcome | Host response |
| --- | --- |
| `Complete` | Follow the returned route. The cost includes the terminal segment and describes the discrete search before pulling. |
| `Partial` | With `budget.with_partial()`, pursue only the verified prefix and keep the original goal pending. |
| `Unknown` | Check the start, goal, profile and missing streamed tiles. Use `set_connectivity_complete(false)` while relevant connections are unknown. |
| `Unreachable` | Record the disconnection against the current topology and admission rules. Reconsider when those inputs change. |
| `BudgetExhausted` | Reschedule with a deterministic work allowance. |
| `ScratchTooSmall` | Increase state, corridor or output capacity and retry. |
| `Invalidated` | Acquire a fresh view and replan the affected route. |

## 3. Wall clearance and local avoidance

**Charge the radius once per wall fragment.** In a one-meter doorway, a disc of radius 0.2 has 0.6 meters of usable center width. Charging twice leaves just 0.2 meters and can turn two lanes into a queue. The [30-agent doorway](../crates/hodox-avoid/examples/orca_doorway.rs) runs both representations of that opening.

| `WallClearanceConvention` | Input for the doorway | Extra radius in ORCA |
| --- | --- | --- |
| `SolidBoundary` | Physical jambs 1.0 m apart | 0.2 m per side |
| `ErodedAgentCenter` | Center limits 0.6 m apart for this profile | 0 m |

Read `NavWallSegment::clearance` on **each** fragment. A single tile can contain original walls and carved center limits. Map the enum explicitly into `hodox_avoid::WallClearanceConvention`. Retain the disc radius for agent-agent collisions in both cases.

### Assemble the batch

1. Choose a common origin, axes and vertical datum. Cover every agent’s possible travel over the prediction horizon plus its radius in the wall query bounds. For multiple floors, use closed height spans and separate batches where sheets should never interact.
2. Use `collect_wall_segments` and consume exactly the returned count. On capacity failure, hold the batch or retry with larger buffers. A truncated wall set can admit an unsafe velocity.
3. Convert centers with `sub_to_f32(batch_origin)` and walls with `rebased_ends_f32(batch_origin)`. Both subtract in `f64` before narrowing to `f32`. For 3D, project the centers into XZ and pair `rebased_height_span_f32(batch_origin.y)` with similarly rebased agent spans. At 2²⁴, casting first can collapse a one-meter segment to a point. Reject collapsed segments and rebuild the batch in a closer frame.
4. Give each steering peer a stable, unique `AvoidAgentId`. Model a prescribed cart as a `PassiveObstacle`, so the pedestrian takes the full correction. Two reciprocal pedestrians normally split it equally. For symmetric approaches give both a consistent keep-right preference, with stable IDs resolving ties. Avoid per-frame random perturbations.
5. Preallocate `AvoidScratch::with_batch_capacities(agents, obstacles, walls)` and one output slot per agent. `solve_orca_batch` uses a 1/60 s emergency step. For another fixed rate, pass the actual `time_step` to `solve_orca_batch_with_options`. Tune the prediction horizon separately. A longer horizon can make a tight turn infeasible.

The solver prioritizes walls, then passive obstacles, then reciprocal agents. `AvoidOutcome::Infeasible { fallback, violation }` reports a best effort and a positive constraint deficit in distance units. Log the deficit and affected IDs. A host can hold, queue, yield or ask its contact solver to separate overlapping bodies. Check any fallback geometrically. Even a `Feasible` proposal must pass the post-ORCA `nav_raycast` clamp. On `AvoidError`, discard the previous output still in the buffer.

## 4. Moving islands and boarding

Author a ship as a `NavIsland` with immutable local tiles. An `IslandPose` applies translation and yaw. Use `local_to_world` for points and `local_dir_to_world` for headings. Rigid motion advances `PoseRevision` without rebuilding the tile mesh or invalidating an intra-island corridor. Refresh world corners. Pending cross-island links still require validation against anchor displacement and `max_snap_distance`.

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

**Tier 1** suits new footprints. Submit `DynamicObstacle` bounds in the static island frame. Keep `padding` for extra margin because the profile radius already expands the box. In 3D include the vertical span so a beam can obstruct the top of a ramp without closing the lower floor. Rebuild from the selected immutable base with the current obstacle set. Repeatedly clipping yesterday’s overlay causes drift and cannot restore removed material.

When a settled physics body (for example from `baryx`) becomes a Tier 1 obstacle, snap its axis-aligned bounds in the host glue to a deterministic power-of-two **dyadic grid** (such as `1/256` m or `1/1024` m, exact in binary floating-point with zero rounding ambiguity) before calling `add_obstacle`. Snapping keeps exact rational denominators compact and prevents overlapping arbitrary-bit-width obstacles from inflating arithmetic limb counts toward `CarveBudget`.

The [coupled carve replay](../crates/hodox/examples/dynamic_carve_and_rollback.rs) demonstrates a useful acceptance test.

| Tick | Expected visible state |
| --- | --- |
| 40 | Both tiles are masked and the seam is closed in the obstacle commit. |
| 41 | An intentionally tiny `CarveBudget` defers construction. Both masks remain. |
| 42 | One replacement is staged privately. The seam remains closed. |
| 43 | Both replacements publish together. The seam opens only on the two surviving intervals. |

`max_tiles` limits attempts, including failures. `CarveBudget` limits per-face pieces, output faces and arithmetic limbs per construction. Monitor deferred groups and oldest waiting age. If a group never fits, revise the content or agree on a larger deterministic budget. Never clear its safety mask to meet a frame deadline.

### Cache geometry during rollback resimulation

The built-in queue works without a cache. For expensive repeated inputs, a host using a custom builder can memoize immutable `TileReplacement` values by content hash. Include the builder version, construction limits, selected base and variant, profile, clearance overrides, sorted obstacle IDs and bounds, peer products, incident seam evidence and height intervals. Hash canonical bits. A tile coordinate or revision alone can name different input on a different branch.

Keep queue order, attempt accounting and publication tick identical on cache hits and misses. The custom `step_dirty_queue` charges completed work, while `step_tier1_carving_at` charges attempts. Match the chosen schedule during both forward simulation and replay. With explicit staging, obtain current work from `next_dirty_tile`, verify all inputs and use current publication authority with `stage_tile_replacement`. Discard stale worker results. Never cache a token, a completed group decision or a removed mask. Test cold and warm replays against every tick digest.

### Make activation a two-phase host barrier

1. **Prepare.** Stage physics colliders and streaming resources. Build a transaction with replacement products and renewed seam evidence. Call `publish_provisional` and retain its `ProvisionalToken`. Only `provisional_view()` sees the candidate. Ordinary readers continue using `view()`. Allow one pending decision per world.
2. **Decide.** While waiting, serialize independent obstacle-only transactions through `commit` so both roots retain safety edits. Queue conflicting mounts, pose changes and carve publications until the gate closes. When all participants are ready, pause readers at a tick boundary, call `finalize_provisional`, install the prepared host resources and release readers together. On preparation failure call `cancel_provisional` and discard only the candidate resources.

The host owns cross-subsystem atomicity. Handle failed decisions before releasing readers. Retire displaced products by `TileOwner` including generation so delayed cleanup cannot evict the next occupant. After rollback, reject old completions, recheck subsystem readiness and reacquire `provisional_token()` for a restored pending decision. [provisional_streaming.rs](../crates/hodox/examples/provisional_streaming.rs) checks both rejection and mask survival.

## 6. Three persistence tiers and desync forensics

| Lifetime | Representation | What to retain |
| --- | --- | --- |
| Rollback in one process | `NavSnapshot` | An `Arc` root per retained tick plus the corresponding host state. `capture_with_digest` also records the canonical BLAKE3 world digest. |
| Reconnect or replay on another machine | HODXCP v1 and HODXDL v1 | A checkpoint bound to the stripped HODXBN asset digest, a verified chain of deltas and the matching host checkpoint. |
| Savegame across content versions | Host semantic schema | Content version, stable entity and island identities, `SurfaceKey`, local position, goal, traversal metadata and migration policy. |

### Roll back a tick

Use `capture()` after motion commitment. Retained roots share copy-on-write pages. Size the ring for the rollback window and release expired roots. On `restore`, restore host data at the same tick, reacquire views and replay the recorded inputs in order. Pending masks, partially staged groups, link allocation state and queue order affect future ticks. A list of visible triangles cannot reconstruct them. Keep `PolyHandle` within its owning view and discard previously issued publication authority.

### Reconnect and diagnose

1. Verify both peers have the same asset and protocol versions. Export using `export_checkpoint_2d` or `export_checkpoint_3d` against the matching bundle. Save the base checkpoint before computing `compute_delta(&base, &target)`. A runtime `PortalDelta` serves regional planners only.
2. Decode exact frames with a shared `BinaryBudget` and host-selected `BinaryLimits`. `apply_delta` checks base and target digests. If the base is missing or mismatched, request a fresh checkpoint. Choose a full checkpoint when a large replacement makes the delta more expensive.
3. Restore with `restore_checkpoint_2d` or `restore_checkpoint_3d`. Compare the recovered world digest with the sender’s world digest at the same tick. Compare checkpoint digests only with checkpoint digests. Validate host state separately.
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

For the underlying guarantees, see the [architecture map](../ARCHITECTURE.md), [publication rules](adr/ADR-0003-identities-revisions-and-nav-transactions.md), [carving and rollback contract](adr/ADR-0004-dynamic-topology-tier1-carving-and-cow-rollback.md), [query and avoidance contract](adr/ADR-0005-search-hierarchy-moving-islands-and-avoidance.md) and [wire formats](adr/ADR-0006-wire-formats-and-qualification-gates.md).
