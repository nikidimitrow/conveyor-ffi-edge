# conveyor-ffi-edge

[![CI](https://github.com/nikidimitrow/conveyor-ffi-edge/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/nikidimitrow/conveyor-ffi-edge/actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)

**Freedom-From-Interference (FFI) industrial conveyor PLC safety architecture** separating a deterministic IEC 61131-3 Structured Text controller (**Arduino Opta WiFi `AFX00002`**) from a strictly **read-only Safe Rust** Modbus TCP edge telemetry & physics-grounded anomaly/OOD daemon (`PC` → `aarch64` **i.MX 8M Plus**).

> **Zero private data · Zero proprietary PLC IDE dumps · Pure Apache-2.0 · CI-enforced FFI boundary.**
> Hardware verification (`v0.1` → `v0.2`) follows strict **Gate 0 first** discipline: no synthetic ML scores or fabricated weights are published prior to real multi-day physical bench capture.

---

## Architecture — CI-Enforced Freedom From Interference (FFI)

```text
┌──────────────────────────────────────────────────────────────────────────┐
│ ZONE A — Hard Real-Time Safety (Arduino Opta WiFi AFX00002 + Hardware)   │
│  • IEC 61131-3 ST 4-state FSM (I1..I8 + USER, 10 ms) + first-out latch   │
│  • Fail-safe NC inputs (I3..I6) + active-low Grove A1101 Hall (F_TRIG)   │
│  • FB_SlipMonitor hard trip (>15% slip) + on-PLC dt_drive_ms/dt_tail_ms  │
│  • Hardware E-stop path (Level 1 NC / Level 2 safety relay + EDM)        │
│  • Invariant: ZERO mb_* registers are ever read back into PLC logic      │
└────────────────────────────────────┬─────────────────────────────────────┘
                                     │  Strictly READ-ONLY Modbus TCP
                                     │  FC03 / FC04 ONLY (Ethernet RJ-45)
                                     │  Contract: contracts/modbus_registers.json
                                     ▼
┌──────────────────────────────────────────────────────────────────────────┐
│ ZONE B — Safe Rust Edge Telemetry & Advisory ML (#![forbid(unsafe_code)])│
│  • modbus-ro-client  (type-level FC03/FC04 only + HeartbeatTracker)      │
│  • telemetry-logger  (bounded RingBuffer + CSV + FIPS 180-4 SHA-256)     │
│  • anomaly-core      (physics features s(t)/cv(dt), f64↔f32 parity)      │
│  • edge-daemon       (probe / poll / replay / selftest — ZERO writes)    │
└──────────────────────────────────────────────────────────────────────────┘
```

If Ethernet is unplugged or the Linux edge node crashes, Zone A safety protection continues operating 100% deterministically. Because inter-pulse Hall periods (`mb_dt_drive_ms`, `mb_dt_tail_ms`) are measured **inside Opta**, Ethernet/TCP jitter never contaminates the physical velocity signal.

---

## Repository Layout

| Path | Contents |
|---|---|
| [`contracts/`](contracts/modbus_registers.json) | Single-source-of-truth **READ-ONLY** 12-register Modbus TCP map ([`modbus_registers.json`](contracts/modbus_registers.json), base offset verified in Gate 0 via `probe`) and anonymized CSV + SHA-256 manifest schema ([`telemetry_schema.json`](contracts/telemetry_schema.json)). |
| [`zone_a_plc/`](zone_a_plc/README.md) | IEC 61131-3 ST safety controller grounded on real Opta `I1`–`I8` + `USER` ([`conveyor_fsm.st`](zone_a_plc/src/conveyor_fsm.st)), active-low `F_TRIG` [`slip_monitor.st`](zone_a_plc/src/slip_monitor.st), [`conveyor_estop.st`](zone_a_plc/src/conveyor_estop.st), and scan-by-scan scenario tests. |
| [`zone_b_edge/`](zone_b_edge/README.md) | Zero-dependency Safe Rust workspace (`#![forbid(unsafe_code)]`): `modbus-ro-client`, `telemetry-logger`, `anomaly-core` (physics feature extractor; thresholds uncalibrated pre-Gate-0), and `conveyor-edge-daemon` (`probe`, `poll`, `replay`, `selftest`). |
| [`sim/`](sim/README.md) | Offline OpenPLC Editor v4 plant simulation ([`conveyor_plant`](sim/openplc/conveyor_plant/project.json), active-low Grove A1101), discrete Hall slip model ([`slip_model.py`](sim/models/slip_model.py)), and EN ISO 13849-1 single-fault power-circuit model ([`power_circuit_model.py`](sim/models/power_circuit_model.py)). |
| [`pipeline/`](pipeline/README.md) | Python `f64` reference physics features ([`features.py`](pipeline/features.py)) + automated **Python ↔ compiled Rust binary** parity test ([`test_features_parity.py`](pipeline/tests/test_features_parity.py)); post-Gate-0 Leave-One-Day-Out (LODO) ML & ONNX export. |
| [`safety/`](safety/ffi_architecture.md) | [`ffi_architecture.md`](safety/ffi_architecture.md), [`stpa_analysis.md`](safety/stpa_analysis.md), [`iso13849_estop.md`](safety/iso13849_estop.md), and [`hardware_spec.md`](safety/hardware_spec.md) (Opta `AFX00002`, `Allegro A1101`, `P10` aliasing, `R-10` TON offset). |
| [`protocols/`](protocols/gate0_bench_verification.md) | [`gate0_bench_verification.md`](protocols/gate0_bench_verification.md) (4 physical bench checks before ML) and [`fault_injection_protocol.md`](protocols/fault_injection_protocol.md) (3-day LODO baseline + reversible fault injection + Lead Time @ 0 FA/h). |
| [`tools/`](tools/check_ffi_boundary.py) | Zero-dependency Python stdlib verifiers: [`check_ffi_boundary.py`](tools/check_ffi_boundary.py) (CI FFI gate), [`st_check.py`](tools/st_check.py) (ST parser/linter/simulator with `VAR CONSTANT`), [`openplc_project.py`](tools/openplc_project.py), [`md_check.py`](tools/md_check.py). |

---

## Physics-Grounded Signal Model (Zone B Advisory)

From on-PLC Hall inter-pulse periods (`dt_drive_ms`, `dt_tail_ms`), Zone B computes physically interpretable features rather than black-box raw-log embeddings:

- **Micro-slip:** $s(t) = 1 - \dfrac{\Delta t_{\text{drive}}}{k_{\text{cal}} \cdot \Delta t_{\text{tail}}}$ — designed to detect creeping tension loss tens of seconds before Zone A's hard **15%** PLC alarm (thresholds and `k_cal = sum(N8)/sum(N7)` fitted only after Gate 0 + 3-day LODO capture).
- **Mechanical Degradation vs. Sensor OOD Separation:** rolling inter-pulse coefficient of variation ($\text{CV}(\Delta t) = \sigma_{\Delta t}/\mu_{\Delta t}$) and dropout tracking separate smooth mechanical slip (`ADVISORY_EARLY_SLIP_DRIFT`) from loose magnets, skipped pulses, or wiring faults (`OOD_HIGH_JITTER`, `OOD_SENSOR_DROPOUT`).
- **Evaluation Discipline:** strictly grouped **Leave-One-Day-Out** (no row-wise time-series splits); primary metric is **Lead Time (seconds before hard PLC alarm) at 0 false alarms/hour on unseen days**.

---

## Quick Verification (Local = CI 1:1)

Only Python 3.10+ (stdlib only) and Rust (`stable`) are required — zero third-party packages to download:

```bash
# 1. CI FFI boundary & Markdown link integrity
python3 tools/check_ffi_boundary.py .
python3 -m unittest discover -s tools/tests -v
python3 tools/md_check.py .

# 2. Zone A IEC 61131-3 ST strict linting, OpenPLC simulation & unit tests
python3 -m compileall -q tools zone_a_plc sim pipeline
python3 tools/st_check.py --strict zone_a_plc/src/slip_monitor.st
python3 tools/st_check.py --strict --input reset_btn zone_a_plc/src/slip_monitor.st zone_a_plc/src/conveyor_fsm.st
python3 tools/st_check.py --strict --input reset_btn zone_a_plc/src/conveyor_estop.st
python3 tools/openplc_project.py --strict sim/openplc/conveyor_plant
python3 -m unittest discover -s zone_a_plc/tests -v
python3 -m unittest discover -s sim/tests -v

# 3. Zone B Safe Rust workspace (fmt, clippy -D warnings, unit + loopback TCP tests, selftest)
cargo fmt --manifest-path zone_b_edge/Cargo.toml --all -- --check
cargo clippy --manifest-path zone_b_edge/Cargo.toml --workspace --all-targets --locked -- -D warnings
cargo test --manifest-path zone_b_edge/Cargo.toml --workspace --locked
cargo run --manifest-path zone_b_edge/Cargo.toml --locked --bin conveyor-edge-daemon -- selftest

# 4. Cross-language Python f64 <-> compiled Rust binary parity
python3 -m unittest discover -s pipeline/tests -v
```

---

## Release Roadmap

- **`v0.1` (Current):** FFI architecture, CI-enforced RO boundary gate, Zone A FSM + on-PLC Hall timing + fail-safe E-stop ST, OpenPLC & single-fault power models, Safe Rust read-only Modbus TCP client + SHA-256 logger + physics/OOD detector, Python↔Rust parity, Gate 0 & LODO protocols.
- **`v0.2` (Post-Gate-0):** Physical Gate 0 bench sign-off (`AFX00002` + `RD-09`), 3-day baseline + reversible tension/load/OOD fault-injection dataset (`CC-BY-4.0`), Leave-One-Day-Out benchmarks (Lead Time @ 0 FA/h), lightweight `<100 KiB` ONNX/Rust export + `aarch64` deployment on **i.MX 8M Plus**.
- **`v0.3` (Phase 2 Non-Invasive Sensors):** Isolated split-core CT motor current (`SCT-013`) + bearing MEMS accelerometer (`ADXL345`/`LSM6DSO`) on Zone B.

---

## Safety Disclaimer & License

> **Safety Notice:** This software and documentation are provided for research and educational laboratory testbeds. Emergency-stop functions must always be implemented in certified hardware independent of any PLC or edge software (EN ISO 13850 / EN ISO 13849-1). Never rely on software-only interlocks or Zone B advisory alerts to protect personnel.

Licensed under the **Apache License 2.0** — see [LICENSE](LICENSE).
