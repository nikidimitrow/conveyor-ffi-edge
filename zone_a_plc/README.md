# Zone A — Hard Real-Time Safety PLC (Arduino Opta WiFi)

Zone A owns all deterministic control, interlocks, fault latching, and physical Hall pulse timing on the **Arduino Opta WiFi (`AFX00002`)** running IEC 61131-3 Structured Text (`TASK Fast`, 10 ms scan interval).

## Files

- [`src/conveyor_fsm.st`](src/conveyor_fsm.st) — Deterministic 6-state FSM (`IDLE`, `PRESTART`, `RUNNING`, `MANUAL`, `FAULT`, `MAINTENANCE`), fail-safe NC safety inputs, first-out fault capture, on-PLC Hall inter-pulse period measurement (`mb_dt_drive_ms`, `mb_dt_tail_ms`), and unidirectional read-only Modbus TCP telemetry publication.
- [`src/slip_monitor.st`](src/slip_monitor.st) — `FB_SlipMonitor` function block comparing drive (`I7`) and tail (`I8`) Hall pulses with start-up blanking, consecutive-window debouncing, and fail-safe dead-sensor detection.
- [`src/conveyor_estop.st`](src/conveyor_estop.st) — Minimal fail-safe E-stop reference program for post-rewiring Level 1 / Level 2 hardware emergency stop.
- [`tests/test_zone_a_plc.py`](tests/test_zone_a_plc.py) — Scan-by-scan IEC 61131-3 simulation tests verified in CI.

## Arduino Opta Local I/O Mapping

Proprietary Arduino PLC IDE project files (`.plcprj`, `.imgx`) are intentionally **not** committed to keep this repository 100% clean Apache-2.0. To deploy in Arduino PLC IDE:

1. Create a new project for target **Opta 1.3** (`AFX00002`), cyclic task `Fast` at `10 ms`.
2. Map physical terminals under **Resources → Opta → Local I/O Mapping**:

| Terminal | Direction | Variable | Polarity on Verified Bench |
|---|---|---|---|
| `I1` | Digital Input | `start_in1` | NO (`FALSE` at rest) |
| `I2` | Digital Input | `stop_in2` | NO (`FALSE` at rest; invert if rewired NC) |
| `I3` | Digital Input | `estop_in3` | NC (`TRUE` = healthy, `FALSE` = tripped / broken wire) |
| `I4` | Digital Input | `drift_left_in4` | NC (`TRUE` = healthy, `FALSE` = left drift / open) |
| `I5` | Digital Input | `drift_right_in5` | NC (`TRUE` = healthy, `FALSE` = right drift / open) |
| `I6` | Digital Input | `overload_in6` | NC (`TRUE` = healthy, `FALSE` = D4MC-5040 tripped) |
| `I7` | Digital Input | `hall_drive_in7` | Hall sensor, drive drum (Grove active-low) |
| `I8` | Digital Input | `hall_tail_in8` | Hall sensor, tail/return drum (Grove active-low) |
| `USER` | Button Input | `reset_btn` | NO, rising-edge only |
| `Q1`–`Q4` | Relay Outputs | `out1`..`out4` | `REL0→REL1`, `REL2`, `REL3`, `REL4` |
| `STATUS 1`–`4` | LED Outputs | `led1`..`led4` | Mirror `out1`..`out4` |

3. Map the 12 `mb_*` status variables in **Modbus TCP Server (Read-Only Holding/Input Registers, addresses 0..11)** matching [`contracts/modbus_registers.json`](../contracts/modbus_registers.json).
4. **Never** map `start_in1`, `stop_in2`, `reset_btn`, `manual_mode`, `maint_mode`, or `out1`..`out4` to writable Modbus registers.

## Why Timing Lives Inside Zone A

Measuring Hall inter-pulse periods by timestamping Modbus TCP packet arrival on Linux introduces Ethernet queuing, TCP retransmission, and OS scheduling jitter directly into the physical velocity signal. Instead, `conveyor_fsm.st` counts pulses and measures `mb_dt_drive_ms` / `mb_dt_tail_ms` deterministically inside Opta and exports finished 16-bit integers alongside a monotonic `mb_heartbeat` counter.
