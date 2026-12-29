# ADR-0007: Single-agent ORCA, symmetric binary64 priorities and avoidance cleanup

- **Status**: Accepted
- **Date**: 2026-12-29
- **Supersedes**: Avoidance section of [ADR-0005](ADR-0005-search-hierarchy-moving-islands-and-avoidance.md)

## Context & Decision Drivers

`hodox-avoid v0.1.0` exposes only `solve_orca_batch` / `solve_orca_batch_with_options` with one batch-wide `horizon`, one scalar `responsibility: f32`, and no single-agent entry point. Large-world ECS hosts such as `nara` maintain per-agent origin rebasing (at `2^24`), moving-island `frame_velocity`, per-agent horizons, per-agent wall sets, and waypoint-speed retries. Calling `solve_orca_batch` per agent solves every neighbor redundantly (`32 -> 1,024` and `512 -> 262,144` LP solves), rebuilds the spatial hash per agent, and suffers a 1-ULP symmetry failure when hosts compute `1.0_f32 - share` (`f32(1/3) = 0x3eaaaaab` vs `1.0_f32 - f32(2/3) = 0x3eaaaaaa`, failing on `26,946 / 65,536` `u8 × u8` priority pairs). Separately, `spatial_hash.rs` rounds cell width to exact powers of two without slack, allowing a pair separated by exact reach across zero (`x = -1e-17_f32` vs `1.0_f32` at `width = 1.0`) to land two cells apart and miss the 3×3 neighborhood query.

## Decision Outcome

### 1. Clean data model separating peer state from owner intent

- **`AvoidNeighbor`** (read-only reciprocal peer state): `id: AvoidAgentId`, `position: Vec2`, `velocity: Vec2`, `radius: f32`, `height_span: [f32; 2]`, `max_speed: f32` (immutable broad-phase motion capability), `horizon: f32` (agent prediction window, must satisfy `horizon >= time_step`), `priority: u8`, `avoidance_group: u32` (default `1`), `avoidance_mask: u32` (default `u32::MAX`).
- **`AvoidAgentInput`** (owner input): `agent: AvoidNeighbor`, `preferred_velocity: Vec2`, `speed_limit: f32` (current-tick LP speed disc radius, must satisfy `0.0 <= speed_limit <= agent.max_speed`, so waypoint-speed retry never alters reciprocal broad-phase reach), `wall_horizon: f32` (defaults to `agent.horizon`, must satisfy `wall_horizon >= time_step`).
- **`PassiveObstacle`** and **`WallSegment`** remain distinct value types (full agent responsibility, no reciprocal priority).

### 2. Two first-class entry points over one bit-exact mathematical core

```rust
pub fn solve_orca_agent(
    agent: &AvoidAgentInput,
    neighbors: &[AvoidNeighbor],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    time_step: f32,
    scratch: &mut AvoidScratch,
) -> Result<AvoidOutcome, AvoidError>;

pub fn solve_orca_batch(
    agents: &[AvoidAgentInput],
    obstacles: &[PassiveObstacle],
    walls: &[WallSegment],
    time_step: f32,
    scratch: &mut AvoidBatchScratch,
    out: &mut [AvoidOutcome],
) -> Result<(), AvoidError>;
```

- Remove `AvoidParams`, `AvoidOptions`, and `solve_orca_batch_with_options`. `time_step` is explicit at the call site.
- Reject `agent.horizon < time_step`, `wall_horizon < time_step`, `speed_limit > agent.max_speed`, duplicate IDs, or owner ID inside `neighbors` with `AvoidError::InvalidInput`.
- Both entry points call one private `solve_prepared` kernel with canonical internal ordering (ID order for neighbors, canonical coordinate order for walls and passive obstacles) regardless of caller slice order.
- **Bit-exact parity invariant**: for identical inputs in one frame, `solve_orca_batch(A)[i]` MUST match `solve_orca_agent(&A[i], A \ A[i])` bit-for-bit across outcome discriminant, velocity/fallback `to_bits()`, and `violation.to_bits()`.

### 3. Exactly complementary binary64 priority shares and directed mask truth table

- Compute pairwise responsibility in `f64` from `(own.priority, other.priority)` using larger-share normalization (Sterbenz-exact complement):

```rust
fn responsibility(own: u8, other: u8) -> f64 {
    let a = u16::from(own) + 1;
    let b = u16::from(other) + 1;
    let larger = f64::from(a.max(b)) / f64::from(a + b);
    if b >= a { larger } else { 1.0 - larger }
}
```

  Across all `65,536` pairs: `ab + ba == 1.0_f64` exactly in binary64 and exact rationals, `1.0 - ab == ba` bit-for-bit, independent of entity IDs or call order.
- Formal directed mask truth table for pair `(A, B)`:

| `A` avoids `B` (`A.mask & B.group != 0`) | `B` avoids `A` (`B.mask & A.group != 0`) | Constraint on `A` | LP Tier |
| :---: | :---: | --- | --- |
| No | No | None | — |
| No | Yes | None | — |
| Yes | No | Full responsibility (`1.0`) over `A.horizon` assuming `B`'s current velocity is prescribed (not mutually collision-safe if `B` accelerates) | Passive tier (ordered by `B.id` after static `PassiveObstacle`s) |
| Yes | Yes | Complementary `responsibility(A.priority, B.priority)` over `min(A.horizon, B.horizon)` | Reciprocal tier (ordered by `B.id`) |

- Walls use `agent.wall_horizon` for both half-plane construction and continuous `clear_sweep` verification (`wall_horizon >= time_step` guarantees full-tick sweep safety). Passive obstacles use `agent.agent.horizon` **without** swept-AABB half-plane culling (culling passive obstacles alters LP solutions for off-axis preferred velocities). Contact/overlap recovery uses `time_step`.

### 4. Spatial-hash boundary fix, split scratch and 2D platform frame helpers

- Compute the batch spatial-hash broad-phase using a unified conservative upper bound `H_max = max_i horizon_i`, `R_i = radius_i + H_max * max(max_speed_i, |velocity_i|)` with `(1.0 + 8.0 * f64::EPSILON)` rounding slack before power-of-two width alignment. Both batch and single-agent paths then execute the exact same directed pair predicate (height overlap, directed mask, and effective pair reach).
- Split scratch cleanly by responsibility:
  - `AvoidScratch` (single-agent: `neighbor_order`, `one_way_order`, `obstacle_order`, `wall_order`, `lines`, `projected`) with `with_capacity(neighbors, obstacles, walls)`, `reserve_for(...)`, and `can_fit(...)`.
  - `AvoidBatchScratch` (wraps `AvoidScratch` + `agent_order` + `grid`) with `with_capacity(agents, obstacles, walls)`, `reserve_for(...)`, and `can_fit(...)`.
  - Remove the 3 legacy `AvoidScratch` constructors and full-batch `line_capacity_precheck` pre-scan; validate explicit capacity upper bounds before writing `out`.
- Add 2D moving-platform velocity helpers `platform_world_velocity_2d` / `platform_local_velocity_2d` (`+Z` CCW yaw) alongside the existing 3D `+Y` helpers in `frame.rs`.

## Consequences & Trade-offs

- **Gains** — Eliminates `32×`–`512×` redundant LP solves in ECS hosts, guarantees exact binary64 complementary weights across all 65,536 priority pairs, fixes the `2^k` zero-crossing spatial-hash bug, adds doorway-safe `wall_horizon >= time_step`, and keeps batch/single bit-identical.
- **Costs** — Pre-1.0 breaking API refresh (`AvoidParams`/`AvoidOptions` removed). Eroded-corner tangent bias, host wall spatial queries, and waypoint-speed retries remain host responsibilities.

## Verification

- V01: Exhaustive test over all `65,536` `(u8, u8)` priority pairs asserting exact `f64` and rational sum `= 1`.
- V02: Differential test asserting bit-exact equality between `solve_orca_batch` and `solve_orca_agent` across all 4 mask directions, heterogeneous horizons, high-speed peers, walls, passive obstacles, and `2^k` zero-crossing layouts.
- V03: Regression test verifying passive obstacle at `D = 2.0625` is NOT silently culled.
- V04: Reject `wall_horizon < time_step` and `horizon < time_step` with `InvalidInput`; verify `clear_sweep` over `wall_horizon`.
- V20: Counting-allocator 0-byte hot-path tests and `ScratchTooSmall` non-mutation tests for both entry points; Gate A parity runner exercises both.
