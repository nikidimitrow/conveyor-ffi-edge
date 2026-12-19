# Offline Plant Simulation & Physics Models

This directory provides hardware-free verification of Zone A PLC logic and fault-injection physics before touching the 110 V AC conveyor bench.

## Contents

- [`openplc/conveyor_plant/`](openplc/conveyor_plant/) — OpenPLC Editor v4 project pairing `plant.st` (RD-09 motor dynamics, REL0 5 s delay, REL1–REL4 interlocks, dual Hall pulse trains, lateral drift, overload, E-stop rope) with `control.st`. Validated in CI with [`tools/openplc_project.py`](../tools/openplc_project.py); generated `build/` artifacts are excluded via [`.gitignore`](../.gitignore).
- [`models/slip_model.py`](models/slip_model.py) — Scan-by-scan Python reference of `FB_SlipMonitor` for evaluating scan-cycle aliasing limits (P10), start-up blanking, and calibrated slip ratios.
- [`models/power_circuit_model.py`](models/power_circuit_model.py) — Boolean single-fault power-circuit model comparing the baseline software-only E-stop (`sw_only`) against Level 1 (`level1_nc`) and Level 2 (`level2_sr`) hardware E-stop architectures (EN ISO 13849-1).
- [`tests/`](tests/) — Automated unit tests executed on every push in GitHub Actions.
