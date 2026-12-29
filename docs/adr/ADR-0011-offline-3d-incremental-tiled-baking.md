# ADR-0011: Offline 3D incremental tiled baking and typed Bake3dSettings

- **Status**: Accepted
- **Date**: 2026-12-29
- **Extends**: [ADR-0001](ADR-0001-workspace-and-dependency-law.md) and [ADR-0002](ADR-0002-numerical-precision-and-seam-provenance.md)

## Context & Decision Drivers

`hodox-bake v0.1.0` (`3d-rerecast` feature) could only bake complete triangle soups in one pass, enforced one global Y datum (failing when distant unrelated platforms differed by `5,000m`), leaked `rerecast::ConfigBuilder` (silently overwriting 6 fields) and 1-based `rerecast::AreaType` offsets, accepted `f32` volume coordinates before tile rebasing, and lacked persistent indexed geometry, per-tile dirty rebaking with per-request clearance-column obstacles, `Ok(None)` empty-tile outcomes, and stable BLAKE3 source fingerprints.

## Decision Outcome

### 1. Typed `Bake3dSettings` and `AreaVolume3d` (zero leaky Recast defaults)

- Replace raw `rerecast::ConfigBuilder` inside `Bake3dSettings` with explicit typed parameters defaulting to **`AgentProfile::humanoid_default()`**:
  - `profile: AgentProfile`
  - `wall_clearance: WallClearanceConvention`
  - `area_costs: [f64; AREA_COUNT]`
  - `face_sidedness: FaceSidedness` (`UpwardOnly` respecting triangle winding normals, or `DoubleSided` matching v0.1 upward normalization)
  - `cell_size: f32`, `cell_height: f32`, `min_region_area: u16`, `merge_region_area: u16`, `max_edge_len: u16`, `max_simplification_error: f32`, `detail_sample_dist: f32`, `detail_sample_max_error: f32` (preserving explicit voxel vs world unit documentation and validating Recast compact-heightfield `u8` climb/height limits)
  - `area_volumes: Vec<AreaVolume3d>` where `AreaVolume3d { vertices: Vec<[f64; 2]>, min_y: f64, max_y: f64, modifier: AreaModifier3d::{Block, Area(NavAreaId)} }` — coordinates stay `f64` until per-tile rebasing, and `hodox-bake` exclusively manages `rerecast::AreaType` encoding (`0` = block, `1..=64` = area `id + 1`).

### 2. Persistent `TiledBaker3d`, global-voxel `BorderWitness` and `TiledBuild3d`

- Introduce persistent indexed source and obstacle hook:

```rust
pub struct IndexedSurface3d {
    pub vertices: Vec<[f64; 3]>,
    pub triangles: Vec<[u32; 3]>,
    pub areas: Option<Vec<NavAreaId>>,
}

pub trait VoxelObstacle3d {
    fn bounds(&self) -> Aabb<3>;
    fn intersects_box(&self, bounds: Aabb<3>) -> bool;
}
```

- **`TiledBaker3d`**: holds validated indexed geometry + `hodox::spatial::Bvh<2>` (zero `rstar` dependency, preserves MSRV `1.88`) + `TileGridSpec` + reconciled voxel parameters + streaming `blake3` `fingerprint(&self) -> [u8; 32]` (gated on `3d-rerecast` optional `blake3` dependency):
  - Getters: `fingerprint()`, `grid()`, `required_border() -> f64` (`(walkable_radius + 3) * cell_size`), `cell_size() -> f64`, `cell_height() -> f64`.
  - Queries: `occupied_tiles() -> Result<Vec<TileCoord>, BakeError>`, `affected_tiles(&self, bounds: Aabb<3>) -> Result<Vec<TileCoord>, BakeError>` (expanding by exact aligned `required_border()` plus adjacent border neighbors).
  - Single-tile bake: `bake_tile(&self, coord: TileCoord, request_revision: u64, obstacles: &[&dyn VoxelObstacle3d]) -> Result<TileBakeResult, BakeError>`:
    - Explicit `f64` triangle clipping against padded tile bounds (preserving vertical walls).
    - Per-tile **`TileVerticalFrame { base_cell: i64 }`** aligned to a shared vertical voxel phase (`global_cell = checked_add(base_cell, local_span_y)`, `world_y = phase + (global_cell - 1) * cell_height`, keeping detail-mesh `-2 * cell_height` compensation separate).
    - Applies static blocking volumes and per-request `VoxelObstacle3d` clearance columns `[y - cell_height, y + headroom]` BEFORE radius erosion, then ordered area overrides (never reopening blocked spans).
    - Captures opaque **`BakedTile3d`** retaining `LocalSurface` + **`BorderEvidence`** with **global `i64` voxel witnesses** (`BorderWitness { lower_cell: i64, upper_cell: i64 }`) so adjacent tiles with different `base_cell`s reconcile accurately and distinct floors with equal local `span.y` never falsely weld.
    - Returns **`TileBakeResult { coord, source_fingerprint, request_revision, product: Option<BakedTile3d> }`** so empty tiles carry full provenance and stale empty results cannot overwrite newer tiles.
  - Full-scene bake: `bake_all(&self)` and `bake_all_with_obstacles(&self, obstacles: &[&dyn VoxelObstacle3d]) -> Result<TiledBuild3d, BakeError>`.
- **`TiledBuild3d`**:
  - `replace(&mut self, result: TileBakeResult) -> Result<(), BakeError>` validates `source_fingerprint` and rejects stale revisions (`result.request_revision < current_revision`).
  - `compile(&self) -> Result<Option<CookedBundle3d>, BakeError>` reconciles reciprocal global-voxel witnesses and dual height profiles across cached tiles through `Stitch` + `hodox-cook`, returning `Ok(None)` when all tiles are empty (mapping cleanly to ADR-0009 `ProductBinding::Empty`).
  - `bake_tiled_3d_to_bundle` delegates directly to `TiledBaker3d::from_soup(...).bake_all()?.compile()`.

### 3. Hard offline boundary

- `TiledBaker3d` is strictly **offline / editor / static asset pipeline** tooling (`std` only, non-cross-ISA-deterministic).
- Deterministic lockstep/rollback simulation ticks MUST NEVER invoke `TiledBaker3d::bake_tile`; runtime dynamics in deterministic games stay exclusively on `hodox` Tier 0 prebaked variants and Tier 1 exact-rational carving. Migrating host runtime tiled loops off live Rerecast is tracked separately from offline asset baking.

## Consequences & Trade-offs

- **Gains** — Incremental dirty-tile voxelization with exact reciprocal-span seam parity to full-world bakes, zero `rstar` dependency (MSRV `1.88` intact), per-tile vertical range independence, typed `f64` area volumes, and clean host adapter hook for arbitrary rotated/scaled obstacles.
- **Costs** — `TiledBuild3d::compile()` performs global canonical seam/sheet assembly over cached `BakedTile3d` products (incremental voxelization + full canonical cook).

## Verification

- V16: Adjacent tiles spanning a ramp where one tile has lower geometry forcing distinct `base_cell`s — verify identical reciprocal seams and dual height profiles.
- V17: Distinct world floors with identical local `span.y` across different `base_cell`s — verify zero false welds.
- V18: Last non-empty tile becoming empty (`compile() -> Ok(None)`) and stale empty `TileBakeResult` rejection.
- V19: `FaceSidedness::UpwardOnly` vs `DoubleSided`, `max_climb == 0`, thin 2 cm vertical wall `VoxelObstacle3d`, `Y = -5000` distant platform, and `area = 0 / 1 / 63` overlapping `AreaVolume3d`s.
- Incremental-vs-full parity oracle: `TiledBuild3d` after arbitrary dirty `replace` sequences (with obstacles) produces byte-identical `CookedBundle3d` to `bake_all_with_obstacles()?.compile()`.
