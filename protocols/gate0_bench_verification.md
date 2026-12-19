# Gate 0 — Physical Bench Verification Protocol

**Hard rule:** Zero ML models are trained and zero ML metrics are claimed before all 4 physical Gate 0 checks pass on the real conveyor bench (`Arduino Opta WiFi AFX00002` + `RD-09` motor).

> **Safety prerequisite:** Until the hardware emergency-stop rewiring ([`safety/iso13849_estop.md`](../safety/iso13849_estop.md)) is installed, one person must keep a hand ready at the `TC-100` `110 V` white plug during every powered motor test.

## Check 1 — Live Interlock Verification Under Motor Load (`I2`–`I5`)

With `conveyor_fsm.st` (or baseline `opta73_fixed`) loaded and the belt running steadily:

- [ ] Press `Stop` (`I2`) → verify `out1` drops immediately and belt coasts to rest.
- [ ] Pull emergency rope (`I3`, NC → `FALSE`) → verify `out1` drops, `out2`/`LED2` latches, `mb_first_out_fault = 1`, belt stops, and `RESET` alone never restarts the belt.
- [ ] Trigger left drift optocoupler (`I4`, NC → `FALSE`) and right drift (`I5`, NC → `FALSE`) individually → verify immediate stop, `out3`/`LED3` latch, `mb_first_out_fault = 2 / 3`, and no auto-restart.
- [ ] Identify and label physical relay positions `2` and `3` (`REL2` vs `REL3`) by triggering only `I3`.

## Check 2 — Empirical Hall Sensor Voltage, Polarity & Pulse-Width Audit (`I7`, `I8`)

Resolves the Arduino Opta input deadband (`4.0–5.9 V`), `Allegro A1101` polarity, and scan-aliasing question (`P10`, see [`safety/hardware_spec.md`](../safety/hardware_spec.md#4-hall-pulse-aliasing-quantization--calibration-physics-critical-for-ml)):

- [ ] Measure voltage at `I7` and `I8` (with respect to Opta `GND`) both at rest (no magnet → `TRUE`) and with magnet south pole aligned directly under the Seeed Grove `Allegro A1101` sensor (`FALSE`):
  - **Pass criterion:** `V_low ≤ 4.0 V` AND `V_high ≥ 5.9 V` (strictly outside Opta's `4.0–5.9 V` undefined deadband).
- [ ] With belt running at nominal `110 V` speed, measure with multimeter/oscilloscope (and Opta Watch):
  - Actual drive & tail drum RPM (`n_drive`, `n_tail`) and drum diameters (`D_drive`, `D_tail`)
  - Number of magnets `m` per drum and empirical zero-slip ratio over 3 runs (`≥ 1 min` each): `k_cal = sum(N8) / sum(N7)`
  - True active-low pulse width `t_low` and high gap `t_high` in milliseconds:
    - If `min(t_low, t_high) >= 30 ms` (`>= 3 × 10 ms` scan cycles): PLC `Task Fast` `F_TRIG` counting is lossless.
    - If `< 30 ms`: enable interrupt/high-speed counting in the Opta sketch and pass counts via shared variables.

## Check 3 — Ethernet Modbus TCP Read-Only Probe & Smoke Test

- [ ] Connect `RJ-45` Ethernet cable from `Arduino Opta WiFi (AFX00002)` to edge Linux PC (static LAN subnet, port `502`).
- [ ] First discover/verify the exact Opta PLC IDE Modbus register base address & function code (`FC03` vs `FC04`) using `probe`:
  ```bash
  cargo run --manifest-path zone_b_edge/Cargo.toml --bin conveyor-edge-daemon -- selftest
  cargo run --manifest-path zone_b_edge/Cargo.toml --bin conveyor-edge-daemon -- \
    probe --addr <OPTA_IP>:502 --unit-id 1 --fc 3 --start-addr 0 --count 12
  ```
- [ ] Once the base address is confirmed (and `contracts/modbus_registers.json` updated if Opta uses a non-zero offset), run a 60-second read-only poll:
  ```bash
  cargo run --manifest-path zone_b_edge/Cargo.toml --bin conveyor-edge-daemon -- \
    poll --addr <OPTA_IP>:502 --unit-id 1 --hz 20 \
    --out runs/gate0_smoke --label commissioning_gate0 --day day_00 --max-samples 1200
  ```
- [ ] Verify:
  - `protocol_version == 1`, `scan_ms == 10`, `dropped_polls == 0`, `stalled_polls == 0`.
  - Unplugging Ethernet cable mid-run produces **zero** disturbance to Zone A belt motion or safety trips (FFI physical verification!).

## Check 4 — On-PLC Timing Invariance Check

- [ ] Compare `mb_dt_drive_ms` and `mb_dt_tail_ms` logged at `20 Hz` vs `50 Hz` polling rates during steady belt operation.
- [ ] **Pass criterion:** `mean(mb_dt_drive_ms)` and `std(mb_dt_drive_ms)` are invariant to polling frequency (confirming network jitter does not leak into the inter-pulse period registers).

## Gate 0 Sign-Off Record

| Item | Measured Value | Pass / Fail | Date |
|---|---|---|---|
| `I2`–`I5` stop under motor load | *pending bench run* | — | — |
| `I7`/`I8` `V_low` / `V_high` (V) | *pending bench run* | — | — |
| `min(t_high, t_low)` (ms) & `k_cal` | *pending bench run* | — | — |
| Modbus TCP 20 Hz dropped / stalled polls | *pending bench run* | — | — |
| Ethernet unplug FFI test | *pending bench run* | — | — |
