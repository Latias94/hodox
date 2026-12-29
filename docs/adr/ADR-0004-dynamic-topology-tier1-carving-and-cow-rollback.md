# ADR-0004: Dynamic topology, Tier 1 carving and paged CoW rollback

- **Status**: Partially superseded by [ADR-0008](ADR-0008-surface-motion-incident-resolution-and-area-policies.md) (parent-face provenance, moving-island OBB/convex obstacles and area policies)
- **Date**: 2026-12-27

## Context & Decision Drivers

One obstacle can affect several tiles. Replacing just one side of a seam can expose a phantom corridor for one tick. Repeated clipping can accumulate geometric drift. A rollback to a partially rebuilt world must reproduce both the visible surface and the order in which future work completes.

## Decision Outcome

All three update tiers use the [same transaction and evaluation order](ADR-0003-identities-revisions-and-nav-transactions.md).

| Tier | Change | Source of truth |
| --- | --- | --- |
| 0 | Area masks, cost overrides, `Open` / `DrainOnly` / `Closed` link policy and idempotent prebaked `TileVariant` selection | Selected policy and variant. Reapplying the same selection has no additional effect |
| 1 | Dynamic obstacle carving | Selected immutable `Arc<BaseTile>` and the current obstacle set for each profile |
| 2 | Streamed tiles and prebaked `NavIsland` mount or unmount | Validated packages and transaction ownership |

### Rebuild one parent at a time

1. Start each rebuild from the selected immutable `Arc<BaseTile>`. Gather current obstacles in stable logical order. Removing all obstacles recovers the original surface, independent of the edit history.
2. Treat each parent triangle as an independent bounded planar clipping domain. Intersect the obstacle footprint with that domain and the vertical overlap region for the active profile.
3. Use exact predicates for orientation, sidedness and ordering. Construct intersections with exact rational or wide-integer arithmetic capable of handling 129-bit or larger numerators, or use verified topology-preserving snap-rounding. Verify shared-edge cuts in one canonical parameterization before accepting either side.
4. Subtract the union of blocked regions. Apply deterministic constrained triangulation to the remaining regions, terminating at the required constraints without recursive Steiner quality refinement.
5. Children inherit the parent height plane, area and sheet. Adjacent children share matching edge cut parameters. Reconcile border cuts through the [single-owner seam record](ADR-0002-numerical-precision-and-seam-provenance.md).
6. On arithmetic, construction or work budget overflow, fail closed. Keep the affected region conservatively masked until a validated replacement is available.

For a point `p = (x, z)` on a ramp, let `h(x,z) = ax + bz + c` and `H = AgentProfile.height`. An obstacle spanning `[y_min, y_max]` blocks the part of its footprint satisfying both inequalities.

```text
h(p) <= y_max && h(p) + H >= y_min
```

The inequalities clip the parent plane in the footprint. A beam may clear the lower end of a ramp and block only the upper end. A test at the centroid would lose that distinction.

### Publish a coupled set

Three states coexist while a replacement is built.

| State | Visibility and lifetime |
| --- | --- |
| Published topology | Immutable root for readers, subject to the current safety mask |
| Pending conservative mask | Effective over every touched tile and seam in the obstacle update tick, before deferred work begins |
| Staged replacement | Private tile and seam results tied to the same validated inputs and publication authority |

The first commit makes the complete mask effective together. Even a zero work budget leaves the crossing blocked. An age-fair dirty queue spends deterministic work units and carries unfinished work forward. Preserve waiting age across repeated edits so a stream of new requests cannot starve older work. Break ties by logical key.

When every coupled tile and seam is ready, revalidate the inputs and atomically replace the set and clear its resolved mask. A superseding edit invalidates stale results and keeps the required coverage. Test a two-tile crossing with a budget that finishes one side first. Every intermediate view must still block the crossing.

### Capture and replay

`NavSnapshot` shares paged island and tile directories and single-owner seam records. Copy-on-write (CoW) detaches changed pages while retained snapshots and immutable views keep their old contents. The host or `reelback` exclusively owns the history ring.

| Operation | Contract |
| --- | --- |
| `capture` | Retain a consistent root and all state needed to continue the simulation |
| `capture_with_digest` | Capture the same state and compute its canonical BLAKE3 digest |
| `restore` | Reinstate the captured state and issue fresh branch-local publication authority |
| `recycle` | Release the caller's snapshot storage for reuse subject to outstanding references |

The digest covers every field that can influence future evolution in canonical logical order. Include identities and allocation state, topology, seams, pose, revisions, policy, selected products, obstacles, overlays, masks, queue ages and ordering, work progress and any staged state affecting future publication. Physical addresses, page sharing and external `PublicationToken` values are outside simulation identity.

Restore a snapshot taken between the two tile completions and replay identical inputs and budgets. Compare every subsequent digest, visible crossing and publication tick. A late result from the abandoned branch must fail the authority check.

## Consequences & Trade-offs

- **Gains** — Repeated edits preserve the base surface. Readers see a safe crossing policy throughout a rebuild, and rollback reproduces pending work.
- **Costs** — A blocked region may stay wider than the final cut. Exact construction, staged geometry and retained CoW pages consume time and memory.

## Considered Options

- Selected **immutable parents, coupled publication and paged snapshots** to make geometric recovery and replay independently testable.
- Rejected **cumulative carving with exact predicates alone** because rounded intersection coordinates can still drift or create mismatched cuts.
- Rejected **per-tile publication and geometry-only snapshots** because a mixed seam can briefly reopen and lost queue state changes future publication ticks.
