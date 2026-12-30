# ADR-0010: Offline 2D planar arrangement and rectangular tilemap baking

- **Status**: Accepted (runtime zero-`spade` `Tilemap2d` compilation extended by [ADR-0013](ADR-0013-runtime-tilemap-compilation-and-spline-contours.md))
- **Date**: 2026-12-29
- **Extends**: [ADR-0001](ADR-0001-workspace-and-dependency-law.md) and [ADR-0002](ADR-0002-numerical-precision-and-seam-provenance.md)

## Context & Decision Drivers

`hodox-bake v0.1.0` (`2d` feature) rejected crossing or touching rings, lacked arbitrary-depth walkable islands inside holes, lacked isolated corner contacts, lacked overlapping obstacle unions, lacked overlapping priority-ordered area regions clipped to walkable space, split outer rings across `contour` + `additional_contours`, leaked `spade::Point2<f64>` into the public API, supported only square `Tilemap2d` cells, and defaulted to a different `AgentProfile` than `hodox::AgentProfile::humanoid_default()`. As a result, `nara_nav_bake` had to keep a duplicate 526-line `contours.rs` + `triangulation.rs` Spade pipeline.

## Decision Outcome

### 1. Explicit domain-owned boolean semantics and clean public API

- Define **`pub type Contour2d = Vec<[f64; 2]>;`** (removing leaked `spade::Point2` from public `hodox-bake` API).
- Define explicit domain ownership so arbitrary nesting (walkable islands inside holes) and overlapping obstacle unions have one unambiguous mathematical meaning:

```rust
pub struct WalkableDomain2d {
    pub outer: Contour2d,
    pub holes: Vec<Contour2d>,
}

pub struct RawSurface2d {
    pub domains: Vec<WalkableDomain2d>,
    pub obstacles: Vec<Contour2d>,
    pub regions: Vec<AreaRegion2d>,
    pub default_area: NavAreaId,
    pub area_costs: [f64; AREA_COUNT],
    pub profile: AgentProfile, // defaults to AgentProfile::humanoid_default()
    pub wall_clearance: WallClearanceConvention,
}
```

- Exact boolean set semantics:

```text
Walkable = (Union_i (Outer_i \ Union_j Hole_{i,j})) \ Union_k Obstacle_k
```

  - Walkable islands inside holes are expressed as additional `WalkableDomain2d` entries (arbitrary alternating depth supported cleanly!).
  - Overlapping or edge-sharing `holes` within a domain union without XOR inversion; global `obstacles` subtract cleanly across all domains; `regions` clip to `Walkable` and label faces by maximum `(priority, declaration_ordinal)`.
  - Arbitrary input winding orders and optional single repeated closing vertex are accepted and normalized.
  - Isolated corner contacts between disjoint domains or holes are preserved without merging diagonal-only components (verified via vertex-fan edge connectivity).
  - Provide convenience constructors `RawSurface2d::from_contour(outer)` and `RawSurface2d::from_domains(domains)`.
  - Defer mitered polygon offset erosion (`ErodeMitered`) to a subsequent focused iteration so v0.2.0 arrangement ships with verified exact topology first.

### 2. Pure-Rust exact planar arrangement pipeline

1. Normalize and validate finite simple rings (canonicalize `-0.0`, reject self-intersections, zero-area spikes, and duplicate internal vertices).
2. Broad-phase segment pair discovery using `hodox::spatial::Bvh<2>` (zero `rstar` dependency).
3. Exact planar segment splitting via `hodox::geometry::split_segments_2d` (narrow public entry point in `hodox`, keeping `ExactRat`/`ExactInt` private) producing canonical deduplicated vertices, `AtomicEdge { vertices, memberships }`, and verified single-rounding binary64 embedding (returning `BakeError::PrecisionLoss` if two distinct exact vertices collapse or invert local edge order).
4. `Spade` constrained Delaunay triangulation (`try_add_constraint`) + dual-graph face classification over explicit domain/hole/obstacle/region memberships — cross-checked in tests against the symbolic interior point-in-polygon oracle.
5. Canonical connected vertex fans and deterministic ordering into `RawMesh2d` -> `hodox-cook`.

### 3. Rectangular `Tilemap2d` cells

- Extend `Tilemap2d` to store `cell_size: [f64; 2]` (non-square rectangular cells supported natively alongside existing square constructors `from_bool_grid` / `from_area_grid`), defaulting `AgentProfile::humanoid_default()`.

## Consequences & Trade-offs

- **Gains** — Pure-Rust, zero-C++ planar arrangement handling real 2D/HD-2D level geometry (nested islands, touching corners, obstacle unions, overlapping area zones, non-square tilemaps), retiring `nara_nav_bake`'s duplicate Spade contour pipeline and removing `spade` from `hodox-bake`'s public types.
- **Costs** — Pre-1.0 breaking change to `RawSurface2d`; polygon miter erosion remains deferred so arrangement topology ships rock-solid.

## Verification

- Symbolic interior oracle cross-checking dual-graph classification across: depth >= 3 islands-in-holes, isolated corner contacts (diagonal components stay disconnected), overlapping rectangular & general polygonal hole/obstacle unions, overlapping area regions with `(priority, ordinal)` ties, collinear edge overlaps, arbitrary windings, and rectangular `Tilemap2d` cells.
- Precision-loss regression cases verifying `BakeError::PrecisionLoss` instead of silent topology corruption.
