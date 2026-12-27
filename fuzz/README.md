# hodox fuzz drivers

Use an external `CARGO_TARGET_DIR`. From the repository root, run the stable suite with

```sh
: "${CARGO_TARGET_DIR:?Set an external build directory first}"
cargo test --release --locked --manifest-path fuzz/Cargo.toml --target-dir "$CARGO_TARGET_DIR"
```

Each driver receives its original seeds and 1,024 distinct SplitMix64 mutations. The wire seeds include both surface dimensions, a pending carve and forward and reverse checkpoint deltas. Rollback programs consume up to 64 instructions. Each replay checks every tick against logical reconstruction and the prior run.

For coverage-guided runs, install `cargo-fuzz` and nightly Rust. Select `hodxbn_decode`, `hodxcp_decode`, `hodxdl_decode`, `tier1_carve` or `rollback_state_machine`. For example, run

```sh
target=tier1_carve
mkdir -p "$CARGO_TARGET_DIR/corpus/$target"
cargo +nightly fuzz run --features libfuzzer --target-dir "$CARGO_TARGET_DIR" \
  "$target" "$CARGO_TARGET_DIR/corpus/$target" -- -runs=10000
```

A downhill ray's binary64 position can round past a sloped height boundary. The driver independently tests the exit triangle and rejects a walkable point inside the box. Contour rays and 2D rays check the returned horizontal coordinates directly.
