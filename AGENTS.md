# hodox verification

```bash
python3 ci/check_boundaries.py
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo nextest run --workspace --all-features
cargo check -p hodox --no-default-features --features 2d
cargo check -p hodox --no-default-features --features 3d
cargo check -p hodox --no-default-features --features 2d,3d
cargo check -p hodox-avoid --no-default-features
cargo check -p hodox-grid --no-default-features
cargo run -p hodox-grid --no-default-features --example tactics_and_flow
cargo check -p hodox --target wasm32-unknown-unknown --no-default-features --features 2d
cargo check -p hodox --target wasm32-unknown-unknown --no-default-features --features 3d
cargo check -p hodox-avoid --target wasm32-unknown-unknown --no-default-features
cargo check -p hodox-grid --target wasm32-unknown-unknown --no-default-features
RUSTFLAGS="-C target-feature=+simd128" cargo check -p hodox-grid --target wasm32-unknown-unknown --no-default-features
cargo check -p hodox-cook --target wasm32-unknown-unknown --no-default-features --features 2d,3d
```

Run from the workspace root with `CARGO_TARGET_DIR` outside the repository. Install Clippy, rustfmt, cargo-nextest and the `wasm32-unknown-unknown` target first.

## Before changing a boundary

- Start with [ARCHITECTURE.md](ARCHITECTURE.md) for ownership and data flow.
- Consult the [decision index](docs/adr/README.md) for the relevant contract and its evidence requirements.
- Change an accepted decision through a superseding ADR and update the earlier record's status.

## Invariants across crates

- Keep `2d` and `3d` additive. Both facades must coexist with the same public scalar types.
- Keep `hodox-avoid` independent with `verim` alone. Route offline `rerecast` output through `hodox-cook`.
- Keep `hodox-grid` independent with only `verim` and pure `blake3`. Use caller-owned scratch and outputs for hot queries.
- Compile tilemaps in `hodox-cook` without `spade`. Reconcile border witnesses and publish replacement tiles with their seams.
- Scope `DeterministicFpGuard` per tick on each simulation worker. Use stable logical keys for every tie.
- Admit a seam crossing from source connectivity and the active profile's interval data. Touching walls stay walls.
- Pair wall segments with their clearance convention so avoidance applies the radius exactly once.
- Persist `SurfaceKey`. Resolve surfaces through `NavView::resolve_surface` and refresh publication authority on rollback.
- Publish all `NavWorld` edits through `NavTransaction`, including link allocation and sparse `area_overrides`. Mask coupled carves immediately and replace together.
- Rebuild each carve from its immutable base with unique-parent `ReplacementFaceOrigins`. Keep conservative masks active on failure.
- Track topology, pose and admission separately. Revalidate only affected, remaining corridor segments and policy dependencies.
- Preserve every future-affecting field in `NavWorld` snapshots and digests, including pending work, `area_overrides` and scheduling order.
- Use HODX wire protocols (`HODXBN v1`, `HODXCP v2`, `HODXDL v2`) for portable data. Keep `NavSnapshot` and `GridSnapshot` local to the process.
- Check geometry and route costs against independent oracles. Retain minimized counterexamples as regression cases.
- Keep active traversals, rollback rings and ecosystem conversions in the host.
- Qualify library determinism and host migration separately. Record evidence for each release and target.
