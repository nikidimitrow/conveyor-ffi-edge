# Physical Bench Hardware Specification

Distilled datasheet and bench-verified electrical parameters for the conveyor belt testbed used by Zone A (`Arduino Opta WiFi AFX00002`) and Zone B (`PC` / `i.MX 8M Plus`).

> **Mains & 110 V AC Safety Notice:** The control panel is fed from a single 230 V AC plug supplying both the 12 V DC PSU and a `TC-100` step-down converter (likely an **autotransformer**, not galvanically isolated from mains). Treat all `110 V AC` motor terminals with full mains precautions and unplug before wiring checks.

## Controller — Arduino Opta WiFi (`AFX00002`)

Reference: [Arduino Opta Datasheet](https://docs.arduino.cc/resources/datasheets/AFX00001-AFX00002-AFX00003-datasheet.pdf)

| Parameter | Specification | Notes for Bench / Gate 0 |
|---|---|---|
| Variant | `AFX00002` (Opta WiFi) | Ethernet RJ-45 (Modbus TCP), RS-485, Wi-Fi, Bluetooth |
| Supply | 12–24 V DC nominal (10.2–27.6 V) | Powered by 12 V DC / 2 A DIN-rail PSU |
| Digital inputs `I1`–`I8` | Logic `0`: **≤ 4.0 V**; Logic `1`: **≥ 5.9 V** | **Undefined deadband: 4.0–5.9 V** — verify Hall sensors (`I7`, `I8`) cross cleanly outside this band in Gate 0! |
| Input impedance / max freq | 8.9 kΩ (~1.1 mA @ 10 V); 4.5 kHz hardware | Software polling in 10 ms `Task Fast` requires pulse & gap > ~30 ms (`>3` scans) |
| Relay outputs `Q1`–`Q4` | 4 × NO, 10 A / 250 V AC | Switch 12 V DC coils of external relays `REL0`–`REL4` |

## Actuators, Relays & Sensors

| Subsystem | Component | Key Parameters | Bench Status |
|---|---|---|---|
| Drive motor | Geared AC motor `RD-09` | Nameplate `127 V / 50 Hz / 0.1 A`, `1/137` gear ratio (~8.7 rpm nominal); powered from `110 V` outlet of `TC-100` | Verified running |
| Pre-start timer | `REL0` (`K023` board) | 12 V DC, 5 s delay before `REL1` energizes | Verified |
| Power / alarm relays | 4 × `Schrack RT424012` | 12 V DC coil (360 Ω, ~33 mA), DPDT 8 A / 250 V AC; `REL1` uses `NO2` (21–24), `REL2`–`REL4` use series `NC2` (21–22) | `REL1` & `REL4` mapped; `REL2`/`REL3` positions verified in bench test |
| Overload (`I6`) | `Omron D4MC-5040` | Mechanical roller limit switch, wired **NC** (`TRUE` at rest, `FALSE` on overload) | Verified |
| Emergency rope (`I3`) | Pull-cord switch | Wired **NC** to `I3` (`TRUE` at rest); currently **software-only** (not yet in 110 V power path — see [`iso13849_estop.md`](iso13849_estop.md)) | Verified NC in Watch |
| Belt drift (`I4`, `I5`) | Optical switches (left/right) | Wired **NC** (`TRUE` at rest, `FALSE` on drift) | Verified NC in Watch |
| Speed / slip (`I7`, `I8`) | `Seeed Grove Hall` sensors | Active-low (`TRUE` at rest, `FALSE` facing magnet) | Mounted; voltage & pulse width verified in Gate 0 |

## Optional Phase-2 Non-Invasive Edge Sensors (Zone B Only)

Completely isolated from Zone A and the 110 V AC wiring (~€15–€30):

- Split-core current transformer (e.g. `SCT-013`) clipped around one insulated motor conductor → motor torque / load proxy before `I6` trips.
- 3-axis MEMS accelerometer (e.g. `ADXL345` or `LSM6DSO`) mounted on the drive bearing housing → vibration FFT spectrum sampled by `i.MX 8M Plus` / dedicated MCU.
