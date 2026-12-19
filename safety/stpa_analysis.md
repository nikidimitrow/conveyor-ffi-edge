# STPA Safety Analysis (System-Theoretic Process Analysis)

High-level STPA for the dual-zone conveyor testbed (`Zone A` Safety PLC + `Zone B` Edge Telemetry/ML Daemon).

## 1. Losses & System-Level Hazards

| ID | Loss |
|---|---|
| `L-1` | Injury to operator/student (finger pinch or entanglement at drive/tail drum nip points, or electric shock from 110/230 V AC) |
| `L-2` | Mechanical/electrical damage to belt, `RD-09` motor-reducer, or control panel |
| `L-3` | Loss of valid experimental telemetry integrity (corrupted timestamps / undetected frame drops) |

| ID | System Hazard | Linked Losses |
|---|---|---|
| `H-1` | Conveyor motor remains energized during an emergency stop, lateral drift, overload, or sustained belt slip | `L-1`, `L-2` |
| `H-2` | Conveyor restarts automatically after fault clearance, power-up, or `RESET` without a deliberate `Start` + 5 s pre-start warning | `L-1` |
| `H-3` | Edge software or Ethernet traffic interferes with Zone A control cycle or actuates the conveyor | `L-1`, `L-2` |
| `H-4` | Network jitter or sensor OOD dropout is misclassified as normal operation or corrupts velocity physics | `L-3` |

## 2. Unsafe Control Actions (UCAs) & Safety Constraints

| UCA | Controller | Unsafe Action / Condition | Hazard | Enforced Safety Constraint |
|---|---|---|---|---|
| `UCA-1` | Zone A PLC | Continues commanding `out1 = TRUE` while an NC safety input (`I3`, `I4`, `I5`, `I6`) is `FALSE` or `FB_SlipMonitor` trips | `H-1` | Immediate transition to `ST_FAULT` (`out1 := FALSE`) in same scan; hardware Level 1/2 E-stop cuts motor power independently |
| `UCA-2` | Zone A PLC | Transitions `FAULT -> RUNNING` directly on `RESET`, or starts on power-up with stuck `start_in1` | `H-2` | `FAULT -> IDLE` only on fresh rising-edge `reset_btn` when healthy; `firstScan` suppresses stuck `start_in1`; `PRESTART` enforces 5 s warning |
| `UCA-3` | Zone A PLC | Accepts `RESET` while fault condition persists or `reset_btn` is held continuously across fault clearance | `H-2` | `R1 := resetEdge.Q AND NOT fault_*` requires cause cleared **before** a fresh rising edge |
| `UCA-4` | Zone B Edge | Sends Modbus write command (`FC05`/`FC06`/`FC15`/`FC16`) or causes Zone A scan overrun | `H-3` | **CI FFI Gate (`tools/check_ffi_boundary.py`):** Zone A never reads `mb_*` registers; Zone B implements only `FC03`/`FC04` under `#![forbid(unsafe_code)]` |
| `UCA-5` | Zone B Edge | Computes Hall velocity from Linux receive timestamps or treats a dropped Hall sensor as zero slip | `H-4` | On-PLC `mb_dt_drive_ms` / `mb_dt_tail_ms` + `mb_heartbeat` drop detection + explicit `SensorDropoutOod` / `HighJitterOod` states in `anomaly-core` |
