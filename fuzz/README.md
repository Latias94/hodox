# hodox fuzz drivers

Use an external `CARGO_TARGET_DIR`. From the repository root, run the stable suite with

```sh
: "${CARGO_TARGET_DIR:?Set an external build directory first}"
cargo test --release --locked --manifest-path fuzz/Cargo.toml --target-dir "$CARGO_TARGET_DIR"
```

Each driver receives its seeds and 1,024 distinct SplitMix64 mutations. Eight nextest cases partition the rollback corpus after deduplication. The five libFuzzer binaries exercise raw input directly. A four-byte input also modifies a shared seed using its seed index, little-endian 16-bit byte offset and XOR mask. Indices wrap within the seed list and the selected input.

- `hodxbn_decode` checks both dimensions of HODXBN v1. `hodxcp_decode` and `hodxdl_decode` check v2 frames, including empty and bound roots, sparse parent labels, pending work, carved geometry and provisional links. Forward and reverse patches use their matching base checkpoints. Successful decodes and restores are retried with one byte less than their measured budget.
- `tier1_carve` uses the high bit of the first byte to select the policy and shape cases. These compare both orderings of a carve and a parent-label edit on static or moving islands. The remaining inputs exercise planar seam and spatial ramp boxes.
- `rollback_state_machine` consumes up to 64 instructions. The low nibble selects the operation and the high nibble supplies its argument. Each tick is checked against logical reconstruction and a second replay. Operations include provisional link allocation, surface motion, corridor repair and a checkpoint plus delta restore with a shared budget.

For coverage-guided runs, install `cargo-fuzz` and nightly Rust. Select `hodxbn_decode`, `hodxcp_decode`, `hodxdl_decode`, `tier1_carve` or `rollback_state_machine`. For example, run

```sh
target=tier1_carve
mkdir -p "$CARGO_TARGET_DIR/corpus/$target"
cargo +nightly fuzz run --features libfuzzer --target-dir "$CARGO_TARGET_DIR" \
  "$target" "$CARGO_TARGET_DIR/corpus/$target" -- -runs=10000
```

A downhill ray's binary64 position can round past a sloped height boundary. The driver independently tests the exit triangle and rejects a walkable point inside the box. Contour rays and 2D rays check the returned horizontal coordinates directly.
