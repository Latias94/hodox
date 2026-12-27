# ADR-0002: Numerical precision, seam provenance and agent profiles

- **Status**: Accepted
- **Date**: 2026-12-27

## Context & Decision Drivers

A tile cut can split a walkable ramp or follow two unrelated walls. The resulting edges may have identical coordinates in both cases. Overlapping floors, narrow passages and low beams also make walkability depend on the surface sheet and the agent's full dimensions. Cooking and replay must agree on those distinctions at large world offsets.

## Decision Outcome

### Authoritative coordinates

Preserve high-precision local geometry through compilation, queries and edits. Use `verim` deterministic arithmetic for bit-exact results across ISAs. Express world transforms with explicit `f64` or split coordinates and rebase the origin before reducing to local coordinates. Changing the origin leaves local topology, area and identities intact.

The fidelity suite compares exact tilemap areas, winding, connectivity and ultra-thin legal triangles at the `1e-20` scale before and after slicing and rebasing. Exercise world offsets of `16_777_216` and beyond, including nearby points that would coincide after premature conversion to `f32`.

Compact wire quantization is opt-in. Decode the candidate representation and compare winding, adjacency and protected narrow passages with the authoritative surface. Report `QuantizationLoss` with the affected geometry and failed check when compact output changes a protected property. Retain full precision as the lossless path.

### One seam per boundary pair

Both tiles reference one canonical record. It carries the border in a common parameterization, a directed interval, source connectivity provenance, surface sheet identity, outgoing and incoming height functions over the interval, and conservative step-height intervals. A reverse traversal reads the same record with direction and height roles exchanged.

1. The slicer records which source adjacency or continuous source surface produced the two sides. Geometric coincidence alone leaves adjacent wall edges disconnected.
2. Match the source connection and sheet, then intersect the directed interval with the selected profile's walkable spans.
3. Evaluate the height difference over each span, including interior changes of slope. Admit only sub-intervals whose conservative bounds satisfy the directional step policy. Preserve the remaining spans as walls.

For example, the two height functions can agree at both ends of a border while one surface rises above the climb limit in the middle. The interior interval must remain blocked even when both endpoint tests pass.

### Clearance belongs to a profile

Each tile package carries explicit layers or products for `AgentProfile { radius, height, max_climb, max_slope }`. Select a compatible product across both sides of a crossing. Evaluate footprint, headroom, slope and step constraints together. A wider agent may need different connectivity even where a smaller agent can stand upright.

Wall extraction supplies `WallClearanceConvention` with each segment. The host forwards that meaning to [avoidance](ADR-0005-search-hierarchy-moving-islands-and-avoidance.md) in the selected profile's frame.

| Convention | Geometry supplied | Radius applied by avoidance |
| --- | --- | --- |
| `SolidBoundary` | Physical obstacle boundary | Apply the agent radius once |
| `ErodedAgentCenter` | Allowed center boundary already eroded for this profile | Zero additional radius |

### Floating-point environment

The host scopes `verim::fp_guard::DeterministicFpGuard` once per simulation tick on each worker thread, enclosing all deterministic work on that thread. The Clippy disallowed-methods and disallowed-types lists in `clippy.toml` select raw `f32`/`f64` `sqrt`, `recip` and `mul_add`, and nondeterministic `HashMap`/`HashSet` use for denial. Use `verim` operations and collections with deterministic ordering. CI treats these lints as errors.

## Consequences & Trade-offs

- **Gains** — Tile boundaries preserve the source's connectivity. Profiles share the same interpretation of clearance from cooking through motion planning.
- **Costs** — Profile products and piecewise height data consume memory. Compact export requires a validation pass and can fail for otherwise legal geometry.

## Considered Options

- Selected **local precision, shared seam provenance and explicit profile products** because each crossing has a reproducible geometric justification.
- Rejected **mandatory `u16` quantization and endpoint matching** because narrow triangles can collapse and unrelated walls can acquire false portals.
- Rejected **one clearance scalar per half-edge and one ceiling per face** because width and headroom can vary together within a face or across an interval.
