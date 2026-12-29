# ADR-0009: Portable product bindings, single-tile cooking and HODX Checkpoint/Delta Wire v2

- **Status**: Accepted
- **Date**: 2026-12-29
- **Supersedes**: Checkpoint/Delta wire version and schema in [ADR-0006](ADR-0006-wire-formats-and-qualification-gates.md)

## Context & Decision Drivers

Integrating `hodox-cook v0.1.0` into `nara`'s portable rollback (`NARNAV v1`) revealed four structural gaps:
1. `hodox/src/wire.rs` pinned one global `WIRE_VERSION = 1` across all protocols, and `HODXCP v1` / `HODXDL v1` cannot represent runtime `area_overrides`, replacement parent-face `origins`, moving-island OBB/convex obstacles, or multi-incident link crossings.
2. `HODXCP v1` required one `bundle_digest` shared by both committed and provisional roots and could not represent an empty world retaining origin, revisions, islands, obstacles, and allocators, forcing `nara` to maintain 485 lines of custom bundle assembly and empty-world serialization in `portable/roots.rs`.
3. `RawMesh::compile` always ran grid slicing (rotating vertex fans and pruning unreferenced vertices), forcing standalone hosts to patch vertex and triangle arrays afterward to preserve asset indices.
4. `hodox-cook` must continue compiling cleanly with `--no-default-features` (without `hodox/2d` or `hodox/3d`).

## Decision Outcome

### 1. Per-protocol wire versions (`HODXBN v1`, `HODXCP v2`, `HODXDL v2`)

- Keep **`HODXBN v1`** wire layout unchanged and keep `bridge.rs` strict product integrity verification (`product.areas() == source.areas`, geometry, sheets, logical faces, cooked costs) intact. Note that widening `AgentProfile.max_climb >= 0.0` (canonicalizing `-0.0 -> +0.0`) leaves all existing valid v1 bundles byte-identical while newly generated zero-climb bundles require v0.2 readers.
- Replace global `WIRE_VERSION` in `hodox/src/wire.rs` with per-protocol `WireProtocol::version(self) -> u16`:
  - `WireProtocol::Bundle => 1`
  - `WireProtocol::Checkpoint => 2`
  - `WireProtocol::Delta => 2`
- `HODXCP v2` and `HODXDL v2` reject v1 payloads with `WireError::UnsupportedVersion`.
- Retain `CookedEnvelope` and `validate_quantization_2d` (actively used by envelope diffing and quantization oracles).

### 2. Field-level `HODXCP v2` and `HODXDL v2` specification

- Unify `BundleTileKey` in `hodox-cook` as a type alias to `hodox::identity::TileProductKey { island, coord, variant }` (zero duplicate definitions).
- Replace `WorldMetadata.bundle_digest: [u8; 32]` with typed **`ProductBinding`**:

```rust
pub enum ProductBinding {
    Empty { grid: TileGridSpec },     // tag 0
    Bundle { digest: [u8; 32] },      // tag 1
}
```

  - `Empty { grid }` forbids mounted tiles, seams, overlays, and area overrides while preserving origin, revisions, islands, retired islands, allocator cursors, obstacles, and dormant link slots.
  - Committed and provisional roots carry independent `ProductBinding`s (`Empty -> Bundle`, `Bundle A -> Bundle B`, `Bundle A -> Empty`, `Bundle A -> Bundle A` policy-only) while enforcing full structural/revision/monotonic-allocator successor invariants (`candidate.next_link_id >= committed.next_link_id`).
- Dimension-free portable DTOs (compiling under `hodox-cook --no-default-features`):
  - **`PortableObstacleShape`**: `Aabb { min: [f64; 3], max: [f64; 3] }` (tag 0), `Obb { center: [f64; 3], half_extents: [f64; 3], yaw_rad: f64 }` (tag 1), `Convex { footprint: Vec<[f64; 2]>, height_span: [f64; 2] }` (tag 2, open canonical CCW starting at lexicographic minimum, bounded vertices); `PortableObstacle` adds `island: IslandId` and `shape: PortableObstacleShape`.
  - **`PortableReplacement`**: adds `origins: PortableFaceOrigins` (`Identity` tag 0, `Parents(Vec<u32>)` tag 1; omitted for `FullyBlocked`). Applied identically to published overlays and `PortableDirtyWork.staged`.
  - **`PortableLink`**: encodes explicit `LinkBindingState` (`Active`, `WaitingForDestination`, `Suspended`), authored `LinkAnchor` endpoints, and canonical sorted incident base faces per endpoint (bounded by `MAX_ENDPOINT_INCIDENT_FACES = 8`).
  - **`PortableTileState`**: renames `variant_overrides` to `variant_edge_clearance`.
  - **`PortableCheckpoint.area_overrides`**: `BTreeMap<TileProductKey, Vec<(u32, NavAreaId)>>` (section tag 12; also serialized in fixed field order for nested provisional `Wire`), strictly increasing unique faces, non-empty groups, validated against bound products on restore (including inactive variants).
- **`SparseDelta` (`HODXDL v2`)**:
  - `MetadataDelta.binding: Option<ProductBinding>`.
  - Section tag 13: **`area_overrides: Changes<(TileProductKey, u32), NavAreaId>`** providing face-level sparse deltas (`O(changed faces)` encoded size) on the committed root; provisional successor remains whole-candidate replacement.
  - Explicit canonical tombstone rule: removing a tile/variant emits explicit tombstones for all of its prior `area_overrides` so every canonical delta has a unique encoding.
  - Two-stage validation: `apply_delta` checks structural validity and exact digest transitions; `restore_portable` validates every override, face origin, and binding against concrete products before publishing.
- **`diff::diff_checkpoints`**: localizes differences across `binding`, `area_overrides[product].face[i]`, `origins`, `PortableObstacleShape` + `island`, `PortableLink` states/incident faces, `dirty_queue`, and `provisional`.

### 3. Explicit multi-root portable capture, budgeted restore and single-tile cooking

- Retain strict `export_checkpoint_{2d,3d}(world, bundle)` and `restore_checkpoint_{2d,3d}(cp, bundle)` for single-bundle worlds.
- Add explicit multi-root portable capture & budgeted restore:

```rust
pub enum RootProductSource<'a, const D: usize> {
    Empty { grid: TileGridSpec },
    Installed(&'a CookedBundle<D>),
    Runtime { grid: TileGridSpec },
}
```

  - `capture_portable_{2d,3d}` accepts explicit committed and optional provisional `RootProductSource`s (with `CaptureScope::{Committed, Full}`), returning `PortableCapture<D> { checkpoint, bundles: BTreeMap<[u8; 32], Arc<CookedBundle<D>>> }`.
  - `Runtime { grid }` self-assembles products ONLY when vertices fit the grid, source provenance is present, and island seam IDs do not collide; otherwise returns structured `CookError::{MissingProvenance, GridMismatch, BorderIdentityConflict}` — **never** silently downgrading provenance to `ExplicitBorderContract`.
  - `restore_portable_{2d,3d}(checkpoint, bundles, budget: &mut BinaryBudget) -> Result<NavWorld<V>>` charges concrete product, index, directory, and provisional reconstruction costs to `BinaryBudget`.
- Add **`RawMesh::{compile_single_tile}`** (2D & 3D) compiling one indexed mesh directly into a validated single-tile `CookedBundle` preserving vertex order, valid unreferenced vertices, triangle order, areas, and provenance (requiring canonical CCW input and vertices within the selected grid cell, with no fan rotation or cross-tile slicing).

## Consequences & Trade-offs

- **Gains** — Every legal bounded runtime state (empty, multi-root provisional, dynamic area policies, OBB/island obstacles, multi-incident links) round-trips canonically through `hodox-cook`, shrinking single-face area deltas to `O(changed faces)` and retiring custom bundle assembly in `nara`.
- **Costs** — `HODXCP` and `HODXDL` bump to v2; host wrappers (`NARNAV`) version-bump accordingly.

## Verification

- V07–V13, V20: canonical round-trip + fuzz coverage across all `ProductBinding` combinations, `Bundle A -> Bundle B` provisional swaps, duplicate border ID rejection across islands, `area_overrides` face-level sparse deltas + inactive-variant validation, `compile_single_tile` index preservation, and zero-panic cumulative `BinaryBudget` fuzzing.
