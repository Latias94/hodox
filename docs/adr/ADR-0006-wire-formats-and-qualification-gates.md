# ADR-0006: HODX wire formats and qualification gates

- **Status**: Partially superseded by [ADR-0009](ADR-0009-portable-bindings-and-wire-v2.md) (HODXCP/DL v2 and portable product bindings)
- **Date**: 2026-12-27

## Context & Decision Drivers

An asset loader, a replay tool and a rollback loop need different representations of navigation state. A divergence report must identify the first differing field even when two hosts lay out their pages differently. Release evidence must cover both the library in isolation and the host's integration of surface, motion and history.

## Decision Outcome

### Four representations

`hodox-cook` owns the three portable HODX Wire v1 protocols. Each has a distinct identity and version check. `hodox` owns the in-process snapshot.

| Representation | Purpose | Reader contract |
| --- | --- | --- |
| `HODXBN v1` | Cooked assets | Validate canonical tile geometry, profile products and seam provenance before mounting |
| `HODXCP v1` | Portable checkpoint | Reconstruct the logical simulation state needed to resume, including pending work and its order |
| `HODXDL v1` | Sparse delta | Validate the expected base checkpoint and apply the changes to produce the target state |
| `NavSnapshot` | In-process rollback | Retain and restore shared pages through the [snapshot lifecycle](ADR-0004-dynamic-topology-tier1-carving-and-cow-rollback.md) |

Use a checkpoint for portable recovery and `HODXDL` for sparse checkpoint changes. The runtime `PortalDelta` describes regional graph changes for planners. A restored world resolves logical references into fresh views and regenerates branch-local publication authority.

### Bounded, canonical decoding

1. Apply safe-default `BinaryLimits` to every decoder. Check protocol, version, lengths, counts, ranges and references before accepting data.
2. Charge one cumulative `BinaryBudget` across all sections and nested reads. Use checked arithmetic for offsets, products and sums before slicing or reserving memory. Many individually legal sections can exhaust the total budget.
3. Validate canonical ordering and representation. For every accepted byte sequence, decoding and re-encoding with the same protocol and version must reproduce the input byte for byte.
4. Return a structured error for malformed, unsupported or over-budget data. Publish only validated state. Exercise truncation, inconsistent counts, arithmetic overflow and adversarial inputs under fuzzing with zero panics.

Offline `hodox_cook::diff::diff_checkpoints` compares checkpoint sections structurally. Report the section, logical field and differing bits, preserving the distinction between absent data and a changed value. Compare a delta-applied checkpoint against a direct capture with both canonical bytes and the structural diff.

### Delivery sequence

`M0 -> M1 -> M2 -> M3 -> M4 -> M5 -> M6 -> M7` is the internal progression toward one full `v0.1.0` release. The breakdown of work across M1 through M6 is a suggested sequence. Both release gates apply regardless of scheduling.

| Milestone | Evidence to collect |
| --- | --- |
| M0 | Workspace, dependency checks and the [verification commands](../../AGENTS.md) |
| M1 | Precision, profile and seam fixtures checked against exact geometry |
| M2 | Surface queries, hierarchy, funnel and route costs checked against reference cases |
| M3 | Island poses, typed links, localized transactions and portal changes |
| M4 | Coupled carving, dirty queue fairness and rollback through partial work |
| M5 | Avoidance batches, velocity frames, scratch bounds and allocation counts |
| M6 | Portable round trips, checkpoint diffs, fuzzing and cross-ISA replay |
| M7 | Completed Gate A and Gate B evidence for the release candidate |

### Gate A · Standalone library qualification

- Replay identical fixtures and seeds on x86-64 `Scalar4`, `SSE2` and `AVX2`, ARM64 `NEON`, and Wasm128 via `wasmtime`. Compare result bits, canonical checkpoint bytes and per-tick BLAKE3 digests, including restore and replay. Wasm compilation is the earlier build check. Execution supplies the differential evidence.
- Have `hodox-oracle` check geometry with independent exact arbitrary-precision arithmetic and search with exhaustive Dijkstra. Include thin triangles, false seam matches, directed intervals, terminal costs and discounted links. Reduce failures with `ddmin` and retain reproducible regression cases.
- Use a counting allocator after setup to require zero allocations on designated hot query and avoidance paths with provisioned scratch. Exercise insufficient capacity separately.
- Run `cargo-fuzz` against all wire decoders and check cumulative limits, zero panics and canonical round trips. Verify sparse application against a full checkpoint and localize injected differences with the structural diff.

### Gate B · Host migration readiness

Run the host's migration scenarios with real tick ordering and recorded inputs. Keep reproducible anchors for all four areas.

| Anchor | Required observation |
| --- | --- |
| 2D | A tilemap with holes preserves area, wall clearance and reachable paths through cooking and host movement |
| 3D | Ramps, stacked sheets and moving links preserve profile admission, traversal commitment and platform velocity |
| Streaming | Mount, cancellation, ownership-checked retirement and coupled replacement preserve valid routes and emit localized changes in order |
| Rollback | Restore during pending work, reject stale publication and reproduce later digests, route decisions and host traversal progress |

Gate B includes the handoff from physics through navigation to subsequent flow-field updates. The host supplies history, input and motion state alongside the library snapshot. Record both gates against the same candidate before releasing `v0.1.0`.

### Performance reporting

Label latency results **Measured** and report `p50/p95/p99/max` with units, host class, ISA, backend, workload scale and sampling conditions. Publish measured distributions only for configurations actually exercised. The release contract sets correctness and allocation requirements independently of latency observations.

## Consequences & Trade-offs

- **Gains** — Portable data survives layout changes, replay failures have field-level explanations, and qualification exposes integration errors that standalone queries cannot reveal.
- **Costs** — Each protocol needs its own fixtures and bounded decoder tests. The release requires access to multiple execution backends and representative host scenarios.

## Considered Options

- Selected **three portable protocols, a local snapshot and two release gates** so each consumer can verify the guarantees it relies on.
- Rejected **serialization of live memory pages** because page layout and branch-local references would leak into portable state.
- Rejected **qualification by compilation or a single latency target** because neither establishes bit-exact replay, safe decoding or host migration readiness.
