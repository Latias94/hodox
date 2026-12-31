# hodox architecture

In `v0.4.0`, a host can plan on a discrete grid, a continuous navigation surface or both. One writer publishes each surface world. Workers plan and move against immutable views. The host commits motion and retains history. The [decision index](docs/adr/README.md) tracks ADR-0001 through ADR-0013, including the contracts that supersede earlier decisions.

## Geometry and dependencies

[ADR-0001](docs/adr/ADR-0001-workspace-and-dependency-law.md) separates the four `#![no_std]` + `alloc` libraries from offline `std` baking. All five publishable crates use Edition 2024, require Rust 1.88 and forbid unsafe code. Additive `2d` and `3d` facades share scalar types. XY represents planar motion. XZ with Y elevation represents walkable sheets, including overlapping floors.

1. **Author offline.** In `hodox-bake`, the [2D planar arrangement](docs/adr/ADR-0010-offline-2d-planar-arrangement.md) (ADR-0010) unions `WalkableDomain2d` regions after subtracting each domain’s holes, then subtracts global obstacles and applies area regions. For sampled splines, `contour_from_closed_polyline` simplifies a ring and `domains_from_stroked_polyline` produces domains for the arrangement to union. The [incremental 3D pipeline](docs/adr/ADR-0011-offline-3d-incremental-tiled-baking.md) (ADR-0011) uses `TiledBaker3d` for padded voxel jobs. `TiledBuild3d` checks source identity and tile revisions, retains empty results and reconciles reciprocal border evidence. Keep `rerecast` offline.
2. **Cook indexed geometry.** `hodox-cook` slices surfaces while retaining source connectivity. `RawMesh::compile_single_tile` preserves indices for an already canonical mesh inside one closed grid cell. `CookedBundle` uses the unchanged `HODXBN v1` layout.
3. **Admit crossings.** Under [ADR-0002](docs/adr/ADR-0002-numerical-precision-and-seam-provenance.md), a seam needs source evidence and the active profile’s directed height intervals. Touching walls stay closed. Carry each wall’s `WallClearanceConvention` through to avoidance so the radius is charged once.

## Two ways to navigate a tilemap

**Discrete turns.** [ADR-0012](docs/adr/ADR-0012-deterministic-2d-grid-navigation.md) keeps `hodox-grid` independent of the surface and avoidance crates. Convert staggered or offset storage to square or axial `GridCell` coordinates. A\*, jump point search, Dijkstra and visibility use integer cells. `GridProjection` maps them to world positions for steering and wall extraction. The host passes the sampled flow direction and rebased walls to `hodox-avoid`.

`ChunkedGrid` shares its directory and chunks with `GridSnapshot` through copy-on-write. Its digest covers topology, chunk size and resident cell contents. Store host inputs and pending work separately. Reuse a `GridScratch` and fixed outputs per worker.

**Continuous movement.** Under [ADR-0013](docs/adr/ADR-0013-runtime-tilemap-compilation-and-spline-contours.md), `hodox-cook` compiles rectangular and axial hex maps at runtime without `spade`. For aligned rectangular chunks, `PerCell` keeps stable slot IDs and `GreedyRectMerged` merges same-area rectangles within one tile. Both preserve cell-sized border witnesses. Reconcile a rebuilt tile against retained neighbors and commit geometry and seams together. Hex compilation operates on the full map. Only the runtime bridge needs `2d`.

## Publication, policy and moving islands

[ADR-0003](docs/adr/ADR-0003-identities-revisions-and-nav-transactions.md) and [ADR-0008](docs/adr/ADR-0008-surface-motion-incident-resolution-and-area-policies.md) define identity and transactions. Mount packages and submit all edits through `NavTransaction`. A commit returns `NavPublication` with `NavChangeSet` for remaining route dependencies and `PortalDelta` for the same directed regional graph used by search. Persist `SurfaceKey` and call `NavView::resolve_surface` to check the current incarnation, parent, effective area and mask.

| Revision | Example | Consequence |
| --- | --- | --- |
| `TopologyRevision` | Replace a product or publish a carve | Recheck affected geometry and connectivity. |
| `PoseRevision` | Translate or yaw a rigid island | Refresh world corners and check pending cross-island anchor displacement. Deck-local geometry stays fixed. |
| `AdmissionRevision` | Change a link policy or an effective face area | Recheck affected permissions and costs. A pure area edit leaves topology and pose intact. |

`set_face_area` addresses an immutable parent by `BaseFaceRef`. `set_surface_area` resolves a visible child to that parent. Sparse copy-on-write `area_overrides` are keyed by product and authored face. `ReplacementFaceOrigins` maps each replacement triangle to exactly one parent, so all its children see the same policy across rebuilds.

Each off-mesh link (`NavPathStep::OffMeshLink`) has three layers.

1. `tx.create_link(desc, policy)` allocates the ID and stages the authored `OffMeshLinkDesc` with world or island-local anchors.
2. Structural binding records the connected incident faces at each endpoint on the selected immutable products. A missing destination can leave a link dormant.
3. Visible crossings depend on child containment, masks and admission. `LinkCrossingKey` identifies a directed pair by link, direction, source and destination. A carve over an anchor can suppress all crossings without snapping to another floor.

The host records active traversals. `DrainOnly` prevents new departures while committed passengers finish.

## Carving and rollback

[ADR-0004](docs/adr/ADR-0004-dynamic-topology-tier1-carving-and-cow-rollback.md) and ADR-0008 distinguish authored variant switches from Tier 1 carving. `upsert_obstacle` accepts AABBs, oriented boxes and convex footprints in the target `NavIsland` frame. An edit masks coupled tiles immediately. Rebuild each tile from its selected immutable base and the current obstacle set. Publish the group and seams together, keeping masks active on failure.

`step_tier1_carving_at` charges attempts. The queue orders eligible work by deferral count, enqueue tick and logical tile key. Deferring a group increments its members’ counts so an expensive group cannot monopolize a small budget. A local `NavSnapshot` shares pages and preserves future decisions, including private stages, scheduling order, area overrides, link allocation and a pending streaming candidate. Restore issues fresh publication authority.

## From a goal to a committed step

- **Plan.** [ADR-0005](docs/adr/ADR-0005-search-hierarchy-moving-islands-and-avoidance.md) and ADR-0008 connect regional portals, triangle A\* and the funnel. `find_path_to_any` compares goals in one search. Bounded local queries include `distance_to_wall`, `visit_reachable_in_radius` and `sample_reachable_in_radius`.
- **Steer.** Under [ADR-0007](docs/adr/ADR-0007-avoid-single-agent-and-symmetric-priority.md), `hodox-avoid` depends only on `verim`. `solve_orca_agent` accepts a host neighborhood and `solve_orca_batch` solves a whole frame. Both take an explicit `time_step`, use complementary shares for symmetric `u8` priorities and separate `wall_horizon` from agent prediction.
- **Walk.** `move_along_surface` stops or slides on a continuous sheet. Give the actual visits to `PathCorridor::move_position`, then call `pull_funnel_from` at the live location. The host handles contacts, traversal progress and final displacement. Save `CorridorState` with host state and use `rebind_into` after recovery.

Enter `DeterministicFpGuard` on every worker for each tick. Break ties by stable logical keys. Schedule publication and downstream planning in causal order, `PhysicsStep(F) → NavPlan(F+1) → FlowField(F+2..F+n)`. The host owns conversions to physics, animation and macro planners, plus its rollback ring and transport. See the [fixed-tick guide](docs/host-integration.md).

## Portable state and verification

[ADR-0006](docs/adr/ADR-0006-wire-formats-and-qualification-gates.md) and [ADR-0009](docs/adr/ADR-0009-portable-bindings-and-wire-v2.md) separate portable state from process-local snapshots. `HODXCP v2` gives committed and provisional roots independent `ProductBinding::{Empty, Bundle}` values. Section 12 carries `area_overrides`. `HODXDL v2` section 13 changes individual committed faces with explicit removal tombstones. Validate both digests when applying a delta.

`hodox-oracle` checks geometry and route costs against independent references. Gate A checks cross-target replay. Gate B checks a real host migration. Gate B passed in `nara` for `v0.3.0`. The `v0.4.0` replay retains the fifth scenario for grid queries, flow-driven ORCA, incremental tile replacement and hex compilation. Host migration needs separate evidence for this release.
