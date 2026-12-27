# hodox architecture

This map describes the accepted `v0.1.0` design. The [decision index](docs/adr/README.md) links each boundary to its contract.

## From source geometry to a query

1. An editor can use **`hodox-bake`** to turn heightfields, meshes, contours or tilemaps into canonical surfaces. Producers with surface data can enter directly at the next step.
2. **`hodox-cook`** validates surfaces, slices tiles and preserves source connectivity across cuts. Each tile package carries explicit agent profiles. The compiler and HODX codecs can run in a shipping build. Baking stays offline.
3. **`hodox`** mounts packages through a `NavTransaction`. A world publishes immutable views of the surface, island poses and admission rules. Readers see a consistent selection of tiles and seams.
4. A query selects a profile, plans through the Tile-Portal graph, refines the route with triangle A* and pulls a path through the corridor with a linear double-deque funnel. Surface raycasts and local wall extraction read the same view.
5. The host can pass walls, agent states and preferred velocities in one frame of reference to **`hodox-avoid`**. This independent ORCA/RVO solver returns a velocity decision for each agent. The host commits motion.

**`hodox-oracle`** checks the implementation independently with exact arithmetic, exhaustive search and differential replay. Its dependencies stay in the test environment.

## One simulation update

Consider a moving platform docking beside two tiles while a crate blocks the seam between them.

- The host submits the platform pose, typed `OffMeshLink` policy and obstacle footprint. The pose moves the platform's local corridor with it. Admission determines who may board.
- A transaction masks both affected tiles in the same tick. Readers can use unaffected surfaces while replacement geometry is staged. The two tiles and their shared seam become visible together.
- Commit emits a local `NavChangeSet` for corridor validation and a `PortalDelta` from the same regional graph used by search. Consumers schedule work in causal order, `PhysicsStep(F) -> NavPlan(F+1) -> FlowField(F+2..F+n)`.
- The host records a paged copy-on-write `NavSnapshot` in its history ring. Restoring a masked tick also restores pending work. Fresh publication authority protects the restored branch from late results.

## Ownership in the Latias94 family

| Owner | Responsibility |
| --- | --- |
| `verim` | Cross-ISA deterministic arithmetic and floating-point environment control |
| `hodox` | Walkable surface topology, queries, island transforms, link admission, transactions, snapshots and portal changes |
| `hodox-avoid` | Stateless local velocity coordination |
| `krisix` / `krisix-spatial` / `krisix-crowd` | Macroscopic 2.5D `FlowField`, influence grids, CSR tactical graphs, EQS, HTN and SIMD decision-making for 50k-agent crowds |
| `baryx` | Rigid body, character, vehicle, ragdoll and soft-body physics, including fracture |
| `prepose` / `afterpose` | Skeletal pose compression, Motion Matching and Motion Warping |
| `reelback` / host | Rollback history rings, input queues and transport |
| Host | Tick scheduling, traversal progression, motion commitment and conversions between libraries |

Consumer-side bridges to `baryx`, `krisix`, `afterpose` and `reelback` let each repository release independently. Promote a conversion to a shared crate only after at least two hosts demonstrate a stable contract.

## Where a surface ends

`2d` covers planar walkable surfaces. `3d` covers walkable sheets embedded in 3D, including ramps, bridges and overlapping floors. A change of sheet requires explicit connectivity or an admitted link.

The host's `nara_nav` owns discrete `GridNav2d` tilemap A*/JPS until a second independent headless consumer justifies extraction. A future sibling `hodox-svo` could own volumetric free-flight and underwater navigation.
