# ADR-0003: Identities, revisions and atomic navigation transactions

- **Status**: Partially superseded by [ADR-0008](ADR-0008-surface-motion-incident-resolution-and-area-policies.md) (logical handles, transactional link allocation and area policies)
- **Date**: 2026-12-27

## Context & Decision Drivers

A tile can be unloaded, replaced and restored while a worker still holds a result from a discarded timeline. A moving platform can also carry a valid route through many pose changes. The system needs distinct answers to three questions. Which surface is this? Where can this view read it? May this staged result still publish?

## Decision Outcome

### Identity domains

| Identity | Scope and use | Validity rule |
| --- | --- | --- |
| `SurfaceKey` | Canonical source or island incarnation, tile coordinate, surface sheet and logical face or edge ID | Order A* ties, reference assets and rebind saves by logical identity across physical layouts |
| `PolyHandle` | Compact 64-bit index into one immutable `NavView` | Resolve only through the owning view. Reacquire from the logical key for another view |
| `PublicationToken` | Authorization for an external or staged build on one branch | Check at publication, regenerate across rollback branches and exclude from cross-host digests |

Each world allocates `OffMeshLinkId` deterministically from world-local state. Preserve the allocation state on restore. Physical slots, worker completion order and activity in other worlds have no role in logical ordering.

### Revision domains

| Revision | Changes when | Reader response |
| --- | --- | --- |
| `TopologyRevision` | Tiles, seams, selected variants or carving change the surface | Check affected remaining corridor spans against the new topology |
| `PoseRevision` | A moving island's rigid pose changes | Transform local points and recheck affected external anchors. Intra-island corridors retain validity |
| `AdmissionRevision` | Link admission (`Open`, `DrainOnly`, `Closed`) or area policy changes | Recheck affected access and cost decisions |

A transaction can advance several domains together. Use the affected keys and intervals in `NavChangeSet` to limit revalidation. A revision mismatch alone does not require every agent to replan.

### One publication protocol

`NavTransaction` governs Tiers 0, 1 and 2, including streaming mounts, cancellations and retirement. The lifecycle is `Prepare -> Validate -> Provisional -> Commit / Cancel -> Retire`.

| Phase | Observable guarantee |
| --- | --- |
| `Prepare` | Bind inputs to a base root, ownership, upstream revisions and publication authority |
| `Validate` | Check ownership, input compatibility, profile products and coupled seam dependencies |
| `Provisional` | Stage replacements separately. Transactions can publish a conservative mask while the replacement remains pending |
| `Commit` | Recheck authority and dependencies, then atomically publish one consistent root with its revision changes and outputs |
| `Cancel` | Discard the candidate and preserve the prior topology root. An already committed safety mask stays effective until a validated update resolves it |
| `Retire` | Release only the retired owner's resources matching `(region, instance, generation)` once outstanding readers and snapshots permit reclamation |

A late retire for a previous occupant leaves a newly mounted region intact. A restored branch requires fresh authorization even if every logical key and revision matches the discarded branch.

### One evaluation order

`MountedBase -> SelectedVariant -> ValidatedOverlay -> PendingConservativeMask -> AreaAndProfileFilter -> LinkAdmission`

The mounted base selects the available variants. The selected immutable geometry supplies the overlay's input. Any upstream change that makes an overlay stale invalidates it and applies the conservative mask in the same publication. The filter narrows the surviving surface for the requested area policy and profile. Link admission acts on the surviving endpoints. Later stages preserve earlier exclusions.

### Observable changes

`NavTransaction::commit` emits a localized `NavChangeSet` and the runtime `PortalDelta` derived from the [Tile-Portal graph](ADR-0005-search-hierarchy-moving-islands-and-avoidance.md). Both describe the same committed transition, including newly effective masks. Provisional geometry stays private to the build.

The host consumes changes in tick order, `PhysicsStep(F) -> NavPlan(F+1) -> FlowField(F+2..F+n)`. Navigation sees completed physics inputs. A macroscopic field can incorporate the resulting portal changes over subsequent ticks.

## Consequences & Trade-offs

- **Gains** — Slot reuse cannot turn an old handle into a new island reference. Local changes preserve unrelated paths, and cancelled work leaves a usable prior root.
- **Costs** — Persistent references require rebinding. Staged builds carry dependency and ownership metadata, and the host must distinguish the three revision domains.

## Considered Options

- Selected **scoped identities and transactional publication** because safe access, portable identity and publication rights have different lifetimes.
- Rejected **a reusable packed slot and short generation** because wraparound can recreate an old handle (the ABA problem). For example, a 16-bit generation reused 60 times a second wraps in about 18 minutes. Island slot reuse creates the same aliasing risk.
- Rejected **a process-global atomic link counter and one world revision** because unrelated worlds would affect IDs and platform motion would invalidate otherwise stable routes.
