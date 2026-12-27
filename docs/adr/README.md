# Architecture decision records

These records define the `v0.1.0` contracts. **Accepted** records settle design choices. Implementation and release evidence are tracked separately through [the qualification gates](ADR-0006-wire-formats-and-qualification-gates.md).

| Decision | Consult when changing |
| --- | --- |
| [ADR-0001 · Workspace and dependency law](ADR-0001-workspace-and-dependency-law.md) | Crate ownership, feature unification, dependency checks or build isolation |
| [ADR-0002 · Precision and seam provenance](ADR-0002-numerical-precision-and-seam-provenance.md) | Coordinate conversion, profile layers, border admission or wall clearance |
| [ADR-0003 · Identities, revisions and navigation transactions](ADR-0003-identities-revisions-and-nav-transactions.md) | View lifetimes, publication rights, invalidation, streaming or tick order |
| [ADR-0004 · Dynamic topology and rollback](ADR-0004-dynamic-topology-tier1-carving-and-cow-rollback.md) | Obstacle clipping, coupled publication, dirty work or snapshot contents |
| [ADR-0005 · Search, moving islands and avoidance](ADR-0005-search-hierarchy-moving-islands-and-avoidance.md) | Route costs, query outcomes, traversal admission or velocity frames |
| [ADR-0006 · Wire formats and qualification](ADR-0006-wire-formats-and-qualification-gates.md) | Portable state, decoder limits, checkpoint comparison or release evidence |

## Evolving a decision

Use the next `ADR-NNNN-slug.md` for one decision. Record its status, date, context and drivers, positive contract, consequences and considered options. Include a way to verify the contract.

Preserve accepted records. A replacement names its predecessor in `Supersedes` and links to it. Update only the previous record's `Status` to `Superseded by ADR-NNNN` with a link back, then update this index and the [architecture map](../../ARCHITECTURE.md) as needed.
