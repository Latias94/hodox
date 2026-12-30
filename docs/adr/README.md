# Architecture decision records

These records define the `v0.1.0`, `v0.2.0` and `v0.3.0` contracts. **Accepted** records settle design choices. Implementation and release evidence are tracked separately through [the qualification gates](ADR-0006-wire-formats-and-qualification-gates.md).

| Decision | Consult when changing |
| --- | --- |
| [ADR-0001 · Workspace and dependency law](ADR-0001-workspace-and-dependency-law.md) | Crate ownership, feature unification, dependency checks or build isolation (extended by ADR-0012 and ADR-0013) |
| [ADR-0002 · Precision and seam provenance](ADR-0002-numerical-precision-and-seam-provenance.md) | Coordinate conversion, profile layers, border admission or wall clearance |
| [ADR-0003 · Identities, revisions and navigation transactions](ADR-0003-identities-revisions-and-nav-transactions.md) | View lifetimes, publication rights, invalidation, streaming or tick order (partially superseded by ADR-0008) |
| [ADR-0004 · Dynamic topology and rollback](ADR-0004-dynamic-topology-tier1-carving-and-cow-rollback.md) | Obstacle clipping, coupled publication, dirty work or snapshot contents (partially superseded by ADR-0008) |
| [ADR-0005 · Search, moving islands and avoidance](ADR-0005-search-hierarchy-moving-islands-and-avoidance.md) | Route costs, query outcomes, traversal admission or velocity frames (partially superseded by ADR-0007 and ADR-0008) |
| [ADR-0006 · Wire formats and qualification](ADR-0006-wire-formats-and-qualification-gates.md) | Portable state, decoder limits, checkpoint comparison or release evidence (partially superseded by ADR-0009) |
| [ADR-0007 · Single-agent ORCA and symmetric priorities](ADR-0007-avoid-single-agent-and-symmetric-priority.md) | `hodox-avoid` single-agent/batch API, complementary binary64 priorities, masks, wall horizon or scratch |
| [ADR-0008 · Surface motion, incident resolution and area policies](ADR-0008-surface-motion-incident-resolution-and-area-policies.md) | `area_overrides`, parent provenance, multi-incident links, `move_along_surface`, OBB/island carving or query cleanup |
| [ADR-0009 · Portable bindings and Wire v2](ADR-0009-portable-bindings-and-wire-v2.md) | `HODXCP v2`, `HODXDL v2`, `ProductBinding`, multi-root portable capture or single-tile cooking |
| [ADR-0010 · Offline 2D planar arrangement](ADR-0010-offline-2d-planar-arrangement.md) | `hodox-bake` 2D exact arrangement, `WalkableDomain2d`, nested islands, obstacle unions or rectangular tilemaps (tilemap runtime compilation extended by ADR-0013) |
| [ADR-0011 · Offline 3D incremental tiled baking](ADR-0011-offline-3d-incremental-tiled-baking.md) | `hodox-bake` `TiledBaker3d`, `TileVerticalFrame`, global-voxel witnesses, `VoxelObstacle3d` or typed `Bake3dSettings` |
| [ADR-0012 · Deterministic 2D discrete grid navigation](ADR-0012-deterministic-2d-grid-navigation.md) | `hodox-grid` Square/Hex topologies, staggered/hex adapters, projections, CoW chunks, A*/JPS, Dijkstra/FlowField, LOS/FOV or wall extraction |
| [ADR-0013 · Runtime zero-`spade` 2D tilemap compilation and spline contours](ADR-0013-runtime-tilemap-compilation-and-spline-contours.md) | `hodox-cook` zero-`spade` PerCell/GreedyRectMerged/Hex tilemap compilation, incremental border witnesses, or `hodox-bake` spline polyline helpers |

## Evolving a decision

Use the next `ADR-NNNN-slug.md` for one decision. Record its status, date, context and drivers, positive contract, consequences and considered options. Include a way to verify the contract.

Preserve accepted records. A replacement names its predecessor in `Supersedes` and links to it. Update only the previous record's `Status` to `Superseded by ADR-NNNN` with a link back, then update this index and the [architecture map](../../ARCHITECTURE.md) as needed.
