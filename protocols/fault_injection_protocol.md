# Zero-Leakage Data Collection & Fault-Injection Protocol

Random row-wise train/test splitting on time-series telemetry produces inflated `0.99` AUROC scores due to temporal autocorrelation. Every dataset session logged by `conveyor-edge-daemon` follows a strictly grouped **Leave-One-Day-Out (LODO) / Leave-One-Session-Out** evaluation protocol.

## 1. Normal Baseline Collection

Record **10–15 healthy baseline sessions** (3–5 minutes each at `20–50 Hz`) spanning **at least 3 distinct calendar days** (`day_01`, `day_02`, `day_03`, ...):

- Include both **cold-start** (`baseline_cold`: first run of the day, cold grease/belt) and **warm steady-state** (`baseline_warm`: after ≥15 min motor runtime) regimes.
- Each session MUST include at least one full start-up ramp (`IDLE -> PRESTART -> RUNNING`) and coast-down stop (`RUNNING -> IDLE`) to capture `tau_start` and `tau_coastdown`.
- Every session directory is frozen with its `manifest.json` (`csv_sha256` + `day_id` + `label`).

## 2. Controlled, Reversible Fault Injection

All fault injections must be physically reversible and logged in separate sessions with explicit labels (`contracts/telemetry_schema.json`):

| Label | Physical Manipulation (Reversible) | Target Physics Signal | Expected Zone B Output |
|---|---|---|---|
| `fault_injection_tension` | Loosen tail-drum tension screw in calibrated steps (`0.5` / `1.0` / `1.5` turns) | Gradual increase in `s(t) = 1 - dt_drive / (k_cal * dt_tail)` from `2%` → `15%+` with low `dt` jitter | `ADVISORY_EARLY_SLIP_DRIFT` **before** Zone A hard `15%` trip (`first_out_fault = 5`) |
| `fault_injection_load` | Apply calibrated drag / weight on belt or roller (below `I6` mechanical trip) | Drift in `dt_drive_ms`, `tau_start`, `tau_coastdown` (+ Phase-2 CT motor current) | Early mechanical load anomaly without false OOD |
| `fault_injection_ood_sensor` | Temporarily mask one magnet or widen Hall air gap | Sudden `2x` spike in `dt_tail_ms` (`dt_tail_cv > 0.12` provisional placeholder) or `dt == 0` | `OOD_HIGH_JITTER` / `OOD_SENSOR_DROPOUT` — **must NOT be conflated with normal operation** |

## 3. Evaluation Discipline & Primary Metrics

- **Splitting rule:** Train and tune thresholds strictly on days `{d_1, ..., d_{k-1}}`; evaluate exclusively on the completely unseen held-out day `d_k` (**Leave-One-Day-Out**). Zero samples from day `d_k` may appear in scaling, PCA/OOD fitting, or threshold calibration.
- **Primary Case Study Metric:**
  1. **Lead Time (seconds)** between the first persistent Zone B advisory alert and the Zone A hard PLC alarm (`mb_fsm_state == 3`, `FAULT`), measured at:
  2. **0 false alarms per hour (0 FA/h)** on all unseen healthy baseline days;
  3. **OOD Separation Rate:** fraction of `fault_injection_ood_sensor` events flagged as OOD rather than normal or smooth mechanical slip.
- **Dataset Publication:** Anonymized CSV/Parquet sessions with SHA-256 manifests will be published separately under **`CC-BY-4.0`** once physical collection is complete (no private lab identifiers or raw images).
