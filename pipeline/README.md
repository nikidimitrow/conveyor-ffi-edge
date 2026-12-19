# Reproducible Physics Feature & ML Pipeline

This directory holds the offline Python reference feature extraction (`f64`) and, starting in `v0.2` after physical Gate 0 and multi-day hardware sessions are recorded, the zero-leakage **Leave-One-Day-Out (LODO)** evaluation and lightweight ONNX model export.

## Current Status (`v0.1` — Pre-Gate-0)

- **No synthetic ML scores or fabricated weights are published.** Following strict hardware-verified ML discipline, real anomaly/OOD model weights and Lead Time benchmarks will only be trained and released once Gate 0 and the 3-day physical baseline + fault-injection protocol ([`protocols/fault_injection_protocol.md`](../protocols/fault_injection_protocol.md)) are completed on the conveyor bench.
- [`features.py`](features.py) implements the exact `f64` physics equations (`micro_slip`, inter-pulse `dt` coefficient of variation, and advisory vs OOD separation).
- [`tests/test_features_parity.py`](tests/test_features_parity.py) runs the compiled Safe Rust binary (`conveyor-edge-daemon replay`) against [`features.py`](features.py) in CI to enforce `< 1e-6` cross-language parity.

## Planned (`v0.2`, Post-Gate-0)

- `eval_lodo.py` — Strictly grouped Leave-One-Day-Out / Leave-One-Session-Out evaluation reporting **Lead Time (seconds before hard PLC alarm) at 0 false alarms/hour on unseen days**.
- `export_onnx.py` — Lightweight ONNX / pure-Rust model export (`<100 KiB`, `<1 ms` on `aarch64` i.MX 8M Plus) with CI `f64 ↔ f32` golden-vector parity.
- Public `CC-BY-4.0` anonymized CSV/Parquet telemetry dataset with SHA-256 manifests.
