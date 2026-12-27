# hodox navigation lab

A browser demo of moving islands, transaction commits, coupled carving and local avoidance. Rust owns the simulation. The canvas draws the horizontal projection of each frame. A fixed tick advances the host by 1/30 second.

## Run locally

Use stable Rust with the `wasm32-unknown-unknown` target, Python 3 and the `wasm-bindgen` CLI matching this workspace's lockfile. Set `CARGO_TARGET_DIR` to an absolute build directory outside the checkout. From the repository root, run

```sh
: "${CARGO_TARGET_DIR:?Set an external build directory first}"
rustup target add wasm32-unknown-unknown
cargo install wasm-bindgen-cli --version 0.2.130 --locked
cargo test --locked --manifest-path sandbox/Cargo.toml --target-dir "$CARGO_TARGET_DIR"
cargo build --release --locked --target wasm32-unknown-unknown \
  --manifest-path sandbox/Cargo.toml --target-dir "$CARGO_TARGET_DIR"
site="$CARGO_TARGET_DIR/web"
mkdir -p "$site"
wasm-bindgen "$CARGO_TARGET_DIR/wasm32-unknown-unknown/release/hodox_sandbox.wasm" \
  --target web --out-dir "$site/pkg"
cp sandbox/index.html sandbox/app.js "$site/"
python3 -m http.server 8000 --bind localhost --directory "$site"
```

Open <http://localhost:8000/>. Skip the installation commands when the tools are already available. The generated site needs no package manager or remote assets.

## Scenarios

| ID | Scene | What to try |
| --- | --- | --- |
| 0 | Moving ship | Drain the gangplank while an agent is crossing. `DrainOnly` lets committed travelers finish. `Closed` sends unfinished crossings back to the pier. Reopen to let the queue board. |
| 1 | Dynamic carving | Place a one-meter box on the center seam. Watch the mask, a private staging step and the two published openings. Click a box to remove it. Up to 12 boxes can be active. A deferred rebuild keeps its mask until a new edit triggers work. |
| 2 | Siege breach | Switch the left tile from variant 0 to 1. The cooked shared edge restores both directed portals. Inspect `PortalDelta`, roll back and compare the full BLAKE3 digests. |
| 3 | ORCA crowd | Compare `SolidBoundary` with `ErodedAgentCenter`. The latter uses expanded jambs. The solver receives each wall's clearance convention. The fallback counter reports best-effort decisions on the current tick. |

**Capture** replaces the saved tick. **Rollback** restores the retained `NavSnapshot` and the matching host state, then pauses. **Step** advances one tick and stays paused. Resetting or choosing a scene starts a new history. Digests cover the active navigation world. ORCA is stateless, so its scene saves host positions and velocities and omits the navigation digest.

## Embedding

Initialize the generated web module and construct `new SandboxSim()`. Call `set_scenario(id)` and `step()` from the host. `toggle_gate()`, `toggle_obstacle(x, y)`, `toggle_breach()` and `toggle_clearance()` affect their respective scenes. Box coordinates use a 16 by 8 frame with the origin at the upper left. `capture_snapshot()` and `restore_snapshot()` control the saved tick.

`JSON.parse(sim.render_state_json())` returns `scenario`, `tick`, `savedTick`, `digest`, `savedDigest` and the active scene's geometry and metrics. Coordinates are in meters. The JSON is a display frame. Use the snapshot methods for recovery.
