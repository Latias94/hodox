# ADR-0005: Search hierarchy, moving islands and stateless avoidance

- **Status**: Partially superseded by [ADR-0007](ADR-0007-avoid-single-agent-and-symmetric-priority.md) and [ADR-0008](ADR-0008-surface-motion-incident-resolution-and-area-policies.md)
- **Date**: 2026-12-27

## Context & Decision Drivers

Two paths into one triangle can have different remaining costs. A discounted ferry can beat a short walk. A moving deck can carry a corridor without changing its local shape. The planner must preserve these distinctions while reporting what it proved within a budget. A separate local solver needs enough information to coordinate velocities on that deck.

## Decision Outcome

### Two levels of search

The Tile-Portal hierarchy uses a Regional Portal Graph for coarse planning (HPA*) and triangle A* for refinement. The regional graph is the single source of `PortalDelta`. Long-range planning budgets both levels and verifies each candidate transition against the active view and profile.

Current component labels allow an O(1) rejection when two endpoints lie in disconnected components of a graph covering all permitted connections, including links. A shared component does not prove directional reachability. If streaming leaves possible connections unknown, continue with available evidence or report `Unknown`.

Search distinguishes `Start`, directed `Portal` entries with their sub-intervals, directed `Link` exits and `Goal`. Reaching the goal triangle permits a goal-arrival transition. Charge the final segment to the actual destination before settling `Goal`, even for a same-triangle query. Keep distinct arrivals when they imply different continuation costs. Resolve ties by [logical identity](ADR-0003-identities-revisions-and-nav-transactions.md), direction and interval in stable order.

Use an admissible lower bound accounting for discounted links. Fall back to Dijkstra with a zero heuristic when a positive bound cannot be justified. Compare exact search against exhaustive Dijkstra on the same state and cost model. A coarse route alone establishes neither optimality nor unreachability.

### Search evidence

| `SearchOutcome` | What the caller may conclude |
| --- | --- |
| `Complete` | A validated corridor reaches the requested goal with the final segment cost included |
| `Partial` | A verified prefix reaches an explicit intermediate endpoint under the requested partial-path policy |
| `Unreachable` | A valid disconnection proof or exhaustive search over known complete connectivity rules out a route |
| `Unknown` | Missing surface or connectivity information prevents a conclusion |
| `BudgetExhausted` | The work allowance ended before a result was established |
| `ScratchTooSmall` | Caller-provided storage cannot represent the required working set |
| `Invalidated` | Dependencies required to continue or use the query have changed |

### Corridors and surface queries

A value-type `PathCorridor` retains the logical dependencies needed to validate remaining segments. Consume completed segments as the agent advances. Use localized changes to recheck the remainder, including affected link anchors.

String-pull each continuous surface run with a linear double-deque funnel. Charge work against a bounded allowance. Lift the path back onto the surface at slope creases and preserve both sides of seam height jumps. Represent each off-mesh traversal as a separate step for the host.

`nav_raycast` follows continuous surface crossings only. It returns `Clear` for a fully covered segment, `Hit` at a blocking boundary or `NoSurface` when a surface cannot be established. Off-mesh links participate in route planning and require explicit traversal. The same view supports seeded sampling of reachable locations, local wall-segment extraction and diagnostics identifying unreachable surfaces.

### Islands and typed links

In v0.1 a moving `NavIsland` uses rigid translation and yaw about the gravity axis. These preserve gravity, slope, headroom and the local corridor. Authoritative `f64` or split world poses let `shift_origin` update island transforms in O(islands) while retaining local geometry.

Typed `OffMeshLink` endpoints may follow moving anchors. Validate all anchors against the final proposed state so cycles of anchor swaps publish atomically. Save rebinding resolves logical endpoints and matches `(direction, tag, area)` to distinguish otherwise coincident links.

| Admission | New traversals | Existing commitments |
| --- | --- | --- |
| `Open` | Admit eligible agents | Host progresses the traversal |
| `DrainOnly` | Decline entry | Existing traversals may finish |
| `Closed` | Decline entry | Host handles outstanding commitments under its motion policy, with the link closed to navigation |

`hodox` owns admission. The host owns the active traversal, its progress, animation and motion commitment across ticks and rollback.

### One velocity frame per batch

`hodox-avoid` exposes stateless `solve_orca_batch` with caller-owned `AvoidScratch`. The host supplies stable identities, height spans, current and preferred velocities, a waypoint horizon, passive and moving obstacles, and walls with the [clearance convention](ADR-0002-numerical-precision-and-seam-provenance.md). The host converts navigation data into solver inputs, preserving the solver's independence.

Use one common frame for every position, obstacle and velocity in a batch. For an agent on a moving island the host converts local velocity using

```text
v_world = v_island + omega x r + R * v_local
```

Here `v_island` is the world velocity of the island origin, `omega x r` is the cross product of angular velocity with the world-space lever arm, and `R` rotates local vectors into the world. Apply platform motion once. Feed the resulting velocity back in the same declared frame.

The spatial hash enumerates all relevant neighbors without truncation. Filter by height overlap and order constraints stably. With adequate scratch, the hot path allocates zero times and reports `Feasible` or `Infeasible` explicitly. Report insufficient storage separately so capacity pressure cannot masquerade as an infeasible velocity or a safe, incomplete neighbor set.

## Consequences & Trade-offs

- **Gains** — Route costs include real arrivals, unreachable claims require evidence, and platform motion preserves local work. Hosts can use the velocity solver independently.
- **Costs** — Directed interval states require more scratch than face-only search. Hosts must manage traversal state, capacity and frame conversion.

## Considered Options

- Selected **regional planning, directed refinement and independent ORCA** to keep each result tied to a specific surface view or velocity batch.
- Rejected **one A* state per triangle with a straight-line heuristic** because it can merge unequal arrivals and overestimate the cost of a discounted link.
- Rejected **arbitrary island rotation and implicit platform velocity** because pitch and roll can change walkability and implicit conversion can apply deck motion twice.
