# Physical Bench Hardware Specification & Hall Sensor Physics

Distilled datasheet and bench-verified electrical parameters for the conveyor belt testbed used by Zone A (`Arduino Opta WiFi AFX00002`) and Zone B (`PC` / `i.MX 8M Plus`).

> **Mains & 110 V AC Safety Notice:** The control panel is fed from a single 230 V AC plug supplying both the 12 V DC PSU and a `TC-100` step-down converter (likely an **autotransformer**, not galvanically isolated from mains). Treat all `110 V AC` motor terminals with full mains precautions and unplug before wiring checks.

## 1. Controller — Arduino Opta WiFi (`AFX00002`)

Reference: [Arduino Opta Datasheet](https://docs.arduino.cc/resources/datasheets/AFX00001-AFX00002-AFX00003-datasheet.pdf)

| Parameter | Specification | Notes for Bench / Gate 0 |
|---|---|---|
| Variant | `AFX00002` (Opta WiFi) | Ethernet RJ-45 (Modbus TCP), RS-485, Wi-Fi, Bluetooth |
| Supply | 12–24 V DC nominal (10.2–27.6 V) | Powered by 12 V DC / 2 A DIN-rail PSU |
| Digital inputs `I1`–`I8` | Logic `0`: **≤ 4.0 V**; Logic `1`: **≥ 5.9 V** | **Undefined deadband: 4.0–5.9 V** — verify Hall sensors (`I7`, `I8`) cross cleanly outside this band in Gate 0 |
| Input impedance / max freq | 8.9 kΩ (~1.1 mA @ 10 V); 4.5 kHz hardware | Software polling in 10 ms `Task Fast` requires pulse & gap ≥ 30 ms (`≥ 3` scans) |
| Relay outputs `Q1`–`Q4` | 4 × NO, 10 A / 250 V AC (DC1: 0.3 A @ 110 V DC) | Switch 12 V DC coils of external relays `REL0`–`REL4` |
| USB-C | Programming & CPU power only | Does **not** power inputs `I1`–`I8` or relay outputs (12 V DC PSU required) |

## 2. Actuators, Relays & Safety Switches

| Subsystem | Component | Key Parameters | Bench Status |
|---|---|---|---|
| Step-down converter | `Seven Star TC-100` (100 W) | `220 V -> 110 V` outlet feeds `RD-09` (~13 VA load); likely autotransformer (not isolated) | Verified |
| Drive motor | Geared AC motor `RD-09` | Nameplate `127 V / 50 Hz / 0.1 A`, `1/137` reduction (~8.7 rpm nominal, starting torque `≥ 1.27 N·m`); powered from `110 V` | Verified running |
| Pre-start timer | `REL0` (`K023` board) | 12 V DC, 5 s delay before `REL1` energizes | Verified |
| Power / alarm relays | 4 × `Schrack RT424012` | 12 V DC coil (360 Ω, ~33 mA), DPDT 8 A / 250 V AC; `REL1` uses `NO2` (21–24), `REL2`–`REL4` series `NC2` (21–22) | `REL1` & `REL4` mapped; `REL2`/`REL3` checked in Gate 0 |
| Overload (`I6`) | `Omron D4MC-5040` | Top roller plunger, IP67, wired **NC** (`TRUE` at rest, `FALSE` on overload; red=COM `+12 V`, yellow=NC to `I6`) | Verified |
| Emergency rope (`I3`) | Pull-cord switch | Wired **NC** (`TRUE` at rest); currently **software-only** (not yet in 110 V path — see [`iso13849_estop.md`](iso13849_estop.md)) | Verified NC in Watch |
| Belt drift (`I4`, `I5`) | Optical slot sensors (Rohm) | Wired **NC** (`TRUE` at rest, `FALSE` on drift) | Verified NC in Watch |

## 3. Hall Sensors — Seeed Grove Hall (`Allegro A1101`, `I7` / `I8`)

Reference: [Seeed Studio Wiki — Grove Hall Sensor (SKU 101020046)](https://wiki.seeedstudio.com/Grove-Hall_Sensor/)

| Parameter | Specification | Impact on PLC & ML Pipeline |
|---|---|---|
| Sensor IC | `Allegro A1101` unipolar Hall switch | Triggers **only on the south pole** of the magnet |
| Supply / current | `3.8–24 V DC`, `4.1–24 mA` | Since Opta Watch reads `TRUE` (`≥ 5.9 V`) at rest on the bench, sensors are likely supplied from 12 V DC (**confirm `V_high`/`V_low` in Gate 0**; a 5 V supply sits inside Opta's `4.0–5.9 V` undefined deadband!) |
| Output polarity | **Active-low** (`TRUE` at rest, brief `FALSE` when south pole passes) | Zone A (`conveyor_fsm.st`, `slip_monitor.st`) counts **falling edges (`F_TRIG`: `TRUE -> FALSE`)** |

## 4. Hall Pulse Aliasing, Quantization & Calibration Physics (Critical for ML)

These analytical constraints govern whether `10 ms` PLC polling is lossless and prevent systematic bias in Zone B ML features:

1. **Scan-cycle aliasing rule (`P10`):**
   - Pulse frequency: `f = n · m / 60` (`n` in rpm, `m` magnets per drum).
   - Pulse duration: `t_pulse ≈ b / v`, where `b` is the magnet trigger zone (~magnet diameter) and `v = 2π · r · n / 60` is the magnet linear speed at radius `r`.
   - **Requirement:** both `t_pulse` and the inter-pulse gap must be **`≥ 3` PLC scans (`≥ 30 ms` at `10 ms` `Task Fast`)**, capping lossless PLC-task polling at `~15 Hz`.

   Example sizing (`b = 10 mm`, `10 ms` PLC scan):

   | Drum speed `n` (rpm) | Magnets `m` | Radius `r` (mm) | Freq `f` (Hz) | `t_pulse` (ms) | Lossless in 10 ms PLC task? |
   |---|---|---|---|---|---|
   | 8.7 (RD-09 1/137) | 8 | 35 | ~1.16 | ~310 | Yes (slow; needs more magnets or `dt_ms`) |
   | 30 | 8 | 35 | 4.0 | ~90 | Yes |
   | 76 | 4 | 35 | 5.1 | ~36 | Borderline |
   | 185 | 2 | 35 | 6.2 | ~15 | **No** (pulses missed; move to shaft or interrupt) |
   | 185 | 2 | 10 (shaft) | 6.2 | ~52 | Yes |

2. **Window quantization error (`±1` pulse):**
   - Counting pulses over a fixed window `T_Window` has `±1` edge quantization uncertainty. Keeping quantization error below `~5%` requires `≥ 20` drive pulses per window: `T_Window ≥ 20 / f`.
   - At `~1.16 Hz` (`8.7 rpm × 8 magnets`), `20` pulses takes `~17 s` — which is why Zone A exports **per-pulse inter-pulse periods (`mb_dt_drive_ms`, `mb_dt_tail_ms`)** in addition to `FB_SlipMonitor` window counts.

3. **Zero-slip ratio calibration (`K`):**
   - Theoretical `K = (m_tail / m_drive) · (D_drive / D_tail)`, shifted in practice by belt thickness and wear.
   - Calibrate empirically on a well-tensioned unloaded belt across 3 runs (`≥ 1 min` each): `k_cal = sum(N_tail) / sum(N_drive)`.

4. **Known 2-scan `TON` self-reset offset (`R-10`):**
   - Calling `tWindow(IN := Run AND tStart.Q AND NOT tWindow.Q, PT := T_Window)` once per scan uses 1 scan with `IN = FALSE` after each `tWindow.Q` pulse, making every window after the first `T_Window + 2 scans` (`10,020 ms` instead of `10,000 ms` at `10 ms` scan).
   - This does **not** affect the ratio `N_tail / N_drive` inside a window, but raw counts-per-window have a `0.2%` period bias — another reason Zone B ML features operate on on-PLC inter-pulse intervals `mb_dt_drive_ms` / `mb_dt_tail_ms`.

## 5. Optional Phase-2 Non-Invasive Edge Sensors (Zone B Only)

Completely isolated from Zone A and the 110 V AC wiring (~€15–€30):

- Split-core current transformer (e.g. `SCT-013`) clipped around one insulated motor conductor → torque / load proxy before `I6` trips.
- 3-axis MEMS accelerometer (e.g. `ADXL345` or `LSM6DSO`) on the drive bearing housing → vibration FFT spectrum sampled by `i.MX 8M Plus` / dedicated MCU.
