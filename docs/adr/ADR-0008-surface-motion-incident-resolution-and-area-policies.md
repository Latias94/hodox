# ADR-0008: Surface motion, incident resolution, area policies and runtime cleanup

- **Status**: Accepted
- **Date**: 2026-12-29
- **Supersedes**: Selected runtime contracts in [ADR-0003](ADR-0003-identities-revisions-and-nav-transactions.md), [ADR-0004](ADR-0004-dynamic-topology-tier1-carving-and-cow-rollback.md), and [ADR-0005](ADR-0005-search-hierarchy-moving-islands-and-avoidance.md)

## Context & Decision Drivers

Production integration in `nara` and dual-model review against Recast/Detour, Unreal, Godot, and Unity exposed five structural runtime gaps plus several dead/over-abstracted v0.1.0 surfaces:
1. **Dynamic area relabeling vs immutable products**: Mutating triangle areas forced hosts to clone and remount `NavTile`s, breaking `hodox-cook` bundle validation (`product.areas() == source.areas`) and mixing carved visible face indices with asset base indices.
2. **Surface-constrained motion & live corridors**: `nav_raycast_from` stops at the first wall hit, `pull_funnel` starts at stale portal midpoints for the whole route, `PathCorridor::advance` rejects 1-triangle ORCA side-steps, and naive 3D chord clamping lifts agents off folded slope creases (`0.105573m` counterexample).
3. **Incident-face & endpoint resolution**: Single-face `OffMeshLink` binding (`ResolvedLink.faces: [SurfaceKey; 2]`) fails on shared edges/vertices between allowed and forbidden areas, forcing `nara` to perturb coordinates by `1e-12` and clone the entire world per filtered query.
4. **Transactional obstacle shapes & moving-island carving**: `hodox::carve` already implements exact rational `CarvePolygon2d`, yet `DynamicObstacle` was hardcoded to AABBs on `IslandId(0)` and swallowed `CarveError` into opaque `Deferred`.
5. **Runtime ergonomics & dead abstractions**: `ViewPoly`/`PolyHandle`/`ViewEpoch` allocated an `Arc<()>` per view and cloned it per projection while zero query methods accepted it; `allocate_link_id` mutated world state outside transactions; `AgentProfile::new` rejected `max_climb == 0.0`.

## Decision Outcome

### 1. Parent-face provenance and world-level sparse `area_overrides`

- Define canonical product and base-face identity once in `hodox::identity`:

```rust
pub struct TileProductKey { pub island: IslandId, pub coord: TileCoord, pub variant: TileVariantId }
pub struct BaseFaceRef { pub product: TileProductKey, pub face: u32 }
```

- Retain first-class **`ReplacementFaceOrigins`** (`Identity` or `Parents(Arc<[u32]>)`) inside `TileReplacement::Surface` and `TileReplacement::Inherited` (`FullyBlocked` carries none). Built-in Tier-1 carving preserves its already-computed `parents` map; custom overlays MUST satisfy the unique-parent contract (one base face per replacement triangle, validated at staging and restore against parent bounds, sheet, coplanarity, authored area, and clearance provenance).
- Store runtime area overrides in a world-level paged CoW directory:
  `area_overrides: PagedCowMap<TileProductKey, Arc<[(u32, NavAreaId)]>>` (sorted, deduplicated, never storing empty entries or overrides equal to authored base area).
- Route EVERY runtime area read (`search`, `projection`, `sampling`, `walk`, `hierarchy`, `corridor`) through one internal `effective_face(SurfaceKey)` helper: `visible_face -> parent_face -> area_override.unwrap_or(base.areas()[parent])`.
- `NavTransaction::{set_face_area(BaseFaceRef, NavAreaId), clear_face_area(BaseFaceRef), clear_tile_area_overrides(TileProductKey)}`:
  - Keep policy-only tiles in a separate `policy_tiles` set (never entering structural tile replacement or revoking seams), advancing **`AdmissionRevision`** only (never `TopologyRevision`).
  - Refresh regional area presence bitsets, emit affected tiles in `NavChangeSet.tile_keys` and updated `PortalDelta` (keeping geometry/product stamp separate from policy stamp so cost-only changes do not invalidate untouched corridors), and update `NavWorld::digest()` (domains `hodox.world.2d.v2` / `hodox.world.3d.v2`).
  - `set_face_area` and `carve` commute identically regardless of order. Variant switching preserves each variant's overrides independently; real product replacement, tile retirement, or island unmount clears overrides for that product.
- Expose read-only inspection on `NavView`: `resolve_surface(SurfaceKey)`, `effective_area(SurfaceKey)`, `base_face(SurfaceKey)`, `base_face_area(BaseFaceRef)`, `is_surface_masked(SurfaceKey)`, `surface_points(SurfaceKey)`, `tile_package(TileKey)`, `selected_product(TileKey)`, `dirty_tile_count()`, `dirty_group_count()`, `oldest_dirty_tick()`.

### 2. Three-layer multi-incident `OffMeshLink` binding, crossing identity and transactional allocation

- Separate three explicit layers for every off-mesh link:
  1. **Authored link (`OffMeshLinkDesc<V>`)**: unified `start: LinkAnchor<V>`, `end: LinkAnchor<V>` (with `impl<V> From<V> for LinkAnchor<V>`) and `OffMeshKind(pub u32)` (removing dead `NavTraversalKind::Surface`).
  2. **Structural binding (`LinkBindingState::{Active, WaitingForDestination, Suspended}`)**: snaps each endpoint onto immutable base/selected products using pure geometric distance + logical identity tie-break (never dynamic `area_overrides`), recording the single owning `(IslandId, IslandIncarnation, AgentProfile)`, local anchor point, and up to `MAX_ENDPOINT_INCIDENT_FACES = 8` canonically sorted coincident base faces (max `64` directed crossings; overflow fails with `TransactionError::InvalidLink`; never merges disconnected sheets or distinct islands).
  3. **Visible crossings**: derived deterministically from structural binding + current `ReplacementFaceOrigins` + point-in-child containment + mask + profile. When carving cuts a hole over an anchor, visible crossings empty without re-snapping across the hole; removing the obstacle restores the binding cleanly.
- Give each directed link crossing an unambiguous identity:

```rust
pub struct LinkCrossingKey {
    pub link: OffMeshLinkId,
    pub reverse: bool,
    pub from: SurfaceKey,
    pub to: SurfaceKey,
}
```

  `PortalId::Link(LinkCrossingKey)`, `Arrival::Link(LinkCrossingKey)`, `PathCorridor`, and `PortalDelta` carry `LinkCrossingKey` so `2×2` shared-edge links never collide in the regional graph.
- Make link allocation transactional: `NavTransaction::allocate_link_id(&mut self)` / `tx.create_link(desc, policy)` capture `next_link_id` at `begin_transaction()` and commit atomically. Provisional successors allow monotonic `candidate.next_link_id >= committed.next_link_id` (rolling back on `cancel_provisional`, advancing on `finalize_provisional`); out-of-transaction metadata link allocation is rejected while a provisional candidate is open.

### 3. Surface-constrained motion, incident queries, multi-goal search and live corridors

- **`NavQuery::move_along_surface(SurfaceMotionRequest<V>, filter, scratch, visited_out: &mut [SurfaceVisit]) -> SurfaceMotionResult<V>`**:
  - Modes: `SurfaceMotionMode::{Stop, Slide}` (bounded max 4 tangent slide iterations, zero-progress termination, charges `QueryBudget` per portal/face/slide, never teleports across walls or enters off-mesh links, 0 heap allocations).
  - Consumes world distance budget **piecewise per triangle** across slope creases so returned positions always lie strictly on `result.location`.
  - Records explicit `SurfaceVisit { surface: SurfaceKey, entered_via: Option<SurfaceCrossing> }` preserving exact crossing side and portal interval (overflow returns `SurfaceMotionOutcome::ScratchTooSmall` without false success).
- **`NavQuery::pull_funnel_from(start: SurfaceLocation<V>, corridor, max_steps, budget, scratch, out)`**: live-position lookahead string-pulling bounded by `max_steps` and `QueryBudget` (0-alloc with provisioned scratch).
- **`PathCorridor`**:
  - Records per-visit effective `NavAreaId`; adds filter-aware `revalidate(view, filter) -> CorridorStatus::{Valid, CostChanged, Blocked, TopologyChanged}` alongside conservative `validate()`.
  - Adds `move_position(current: SurfaceLocation<V>, visited: &[SurfaceVisit], view, filter) -> CorridorMoveOutcome::{Valid, Spliced, Blocked, Invalidated, ScratchTooSmall}` validating adjacency & admission, refusing to skip pending `OffMeshLink`s, pre-checking capacity before mutation, and updating `visits[0].entry`.
  - Adds `goal(&self, view: &NavView<V>) -> Option<SurfaceLocation<V>>` and logical export/rebind state (`CorridorState` / `PathCorridor::rebind`) so spliced corridors survive host portable rollback.
- **`NavQuery::collect_incident_surfaces(point, filter, out: &mut [SurfaceProjection<V>]) -> Result<usize, QueryCapacityError>`**: fills caller slice directly with all coincident admissible faces sorted canonically without connecting disconnected sheets.
- **`NavQuery::find_path_to_any(start, goals: &[SurfaceLocation<V>], filter, budget, scratch, out)`**: single A* pass using the proven discounted-link lower bound (falling back to Dijkstra across islands), charging per-goal evaluations against `QueryBudget`, retaining the winning goal index/location, and verified against a multi-goal exhaustive Dijkstra oracle.
- **`NavQuery::distance_to_wall`**, **`sample_reachable_in_radius`**, and **`visit_reachable_in_radius`**: bounded connected-sheet queries using caller-owned `QueryScratch` (`QueryScratch::for_sampling(max_faces)` avoids allocating full A* buffers for sampling).

### 4. Transactional convex/OBB & moving-island obstacles + structured diagnostics

- Generalize `DynamicObstacle<V>`:

```rust
pub enum ObstacleShape<V> {
    Aabb { min: V, max: V },
    Obb { center: V, half_extents: V, yaw_rad: f64 },
    Convex { footprint: Arc<CarvePolygon2d>, height_span: [f64; 2] },
}
pub struct DynamicObstacle<V> {
    pub island: IslandId,
    pub shape: ObstacleShape<V>,
    pub padding: f64,
    pub active: bool,
}
```

- Thread full `TileKey = (IslandId, TileCoord)` through `dirty_queue`, `rebuild.rs`, `dependencies.rs`, `validation.rs`, `stage_tile_replacement(key, ...)`, `carve_dirty_tile`, and `logical.rs`. Bind obstacle footprints to island occupants (clearing on island unmount/incarnation change; masking old and new islands atomically on cross-island moves).
- Use conservative AABB for broad-phase tile discovery and exact expanded blocker geometry (`profile.radius() + padding` conservative outward expansion) for subtraction, ramp height clipping, and post-carve intrusion verification.
- Upgrade `StepCarveReport.deferred` to `Vec<DeferredCarve { group, tile, reason: CarveFailure }>`.

### 5. Shared geometry primitives and runtime cleanups

- Expose **`hodox::geometry::split_segments_2d`** (narrow exact-rational planar segment splitter keeping `ExactRat`/`ExactInt` private inside `hodox`, performing exact deduplication and verified single-rounding `f64` embedding for reuse by `hodox-bake`) and checked **`hodox::spatial::Bvh::try_build`** (validating `N > 0`, finite ordered bounds, `u32` node bounds).
- Remove dead **`ViewPoly` / `PolyHandle` / `ViewEpoch`** (making `SurfaceProjection: Copy` and `NavWorld::view()` a zero-alloc `Arc` clone; logical isolation/incarnation/rollback authority remain strictly enforced via `SurfaceKey`, `NavView::resolve_surface`, and `PublicationToken`).
- Add **`NavSnapshot::diff(before, after) -> NavPublication`** (covering both structural and `area_overrides` changes), named **`PortalDelta { pub link_policies, pub portals }`** (`is_empty()`), **`NavPublication { pub changes, pub delta }`**, `NavChangeSet::static_tiles()` (dropping redundant `tiles: Vec<TileCoord>`), `PathCorridor::tile_keys()` (dropping island-stripping `tiles()`), `NavTile::edge_clearance_overrides()`, unified `NavTransaction::{mount_tile, mount_tile_on_island}` + `TilePackage::with_owner`, allow `AgentProfile::new` with `max_climb >= 0.0` (canonicalizing `-0.0 -> +0.0`), and remove no-op `NavWorld::recycle` and `NavWorld::cancel`.

## Consequences & Trade-offs

- **Gains** — Closes all P0/P1 runtime gaps (`area_overrides`, parent provenance, `move_along_surface`, multi-incident links, OBB/island carving, transactional link IDs, local queries), deletes host workarounds in `nara`, and maintains `#![no_std]` + `#![forbid(unsafe_code)]` + 0-alloc hot query paths.
- **Costs** — Pre-1.0 breaking API refresh for v0.2.0; custom overlays must satisfy unique-parent provenance.

## Verification

- V05–V10, V13–V15, V20 from the v0.2.0 acceptance matrix: `2×2` multi-incident links + carved endpoint recovery, dual-island OBB carving + rollback, unique-parent rejection of forged multi-parent origins, `set_face_area <-> carve` commutativity, transactional `create_link` provisional capture/cancel/finalize, folded-plane `0.105573m` slope-budget `move_along_surface`, multi-goal Dijkstra oracle, spliced corridor portable rebind, and counting-allocator 0-byte hot paths.
