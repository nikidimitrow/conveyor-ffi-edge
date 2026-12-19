# Zone B — Safe Rust Edge Telemetry & Advisory ML Daemon

Zone B runs on the edge Linux host (development PC, then cross-compiled `aarch64-unknown-linux-gnu` for **i.MX 8M Plus**) and enforces Freedom From Interference (FFI) at compile time and in CI:

- **`#![forbid(unsafe_code)]`** on every crate in the workspace.
- **Zero external crate dependencies** in `v0.1` — pure Rust standard library (instant offline builds, zero transitive license risk, deterministic deployment).
- **Type-level read-only Modbus TCP (`modbus-ro-client`):** only `FC03` (Read Holding Registers) and `FC04` (Read Input Registers) exist in the codec; write function codes (`FC05`/`FC06`/`FC15`/`FC16`) cannot be constructed.

## Workspace Crates

| Crate | Responsibility |
|---|---|
| [`crates/modbus-ro-client`](crates/modbus-ro-client/src/lib.rs) | Atomic 12-register Modbus TCP FC03/FC04 reader, `TelemetryFrame` decoder (`contracts/modbus_registers.json`), wrapping `HeartbeatTracker` (stall & dropped-poll detection). |
| [`crates/telemetry-logger`](crates/telemetry-logger/src/lib.rs) | Bounded-memory `RingBuffer`, pure-Rust FIPS 180-4 `Sha256`, streaming CSV writer + `manifest.json` integrity emitter (`contracts/telemetry_schema.json`). |
| [`crates/anomaly-core`](crates/anomaly-core/src/lib.rs) | Physics feature extractor (`s(t)`, `cv(dt)`, dropout checks, `f64`/`f32` parity verified in CI); default thresholds are uncalibrated pre-Gate-0 placeholders until LODO fitting on real bench data (`v0.2`). |
| [`crates/edge-daemon`](crates/edge-daemon/src/main.rs) | CLI binary `conveyor-edge-daemon` with `probe` (Gate 0 address discovery), `poll`, `replay`, and `selftest` subcommands. |

## Build & Verify

```bash
cd zone_b_edge
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
cargo run --bin conveyor-edge-daemon -- selftest
```
