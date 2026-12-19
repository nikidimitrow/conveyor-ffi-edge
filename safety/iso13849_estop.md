# EN ISO 13849-1 Emergency Stop Architecture Analysis

Evaluates the emergency-stop safety function ("pulling the emergency rope de-energizes the `RD-09` conveyor drive motor and prevents unintended restart") against **EN ISO 13850** and **EN ISO 13849-1** (reference methodology: IFA Report 2/2017e).

## Risk & Required Performance Level (`PLr`)

For a low-speed laboratory conveyor (`~0.036 m/s`, `RD-09` `0.1 A` geared motor, pinch/entanglement hazard at drum nips):

- **S** (Severity): `S1` (slight/reversible) to `S2` (finger pinch at nip point)
- **F** (Frequency): `F1` (intermittent laboratory sessions)
- **P** (Possibility of avoidance): `P1` (slow belt speed)
- Resulting target: **`PLr = b` to `c`** (with `PLr = c/d` recommended as an engineering best-practice demonstration).

## Architecture Comparison (Verified by `sim/models/power_circuit_model.py`)

| Architecture | Model Variant | Single-Fault Behaviour | Estimated Category / PL | Restart Prevention |
|---|---|---|---|---|
| **Current Bench Baseline** (rope wired only to PLC `I3`) | `sw_only` | **FAILS** if PLC hangs, `Q2` sticks open, or `REL2` coil opens | Does **not** meet EN ISO 13850 (PLC is sole stop path) | Software only (`conveyor_fsm.st`) |
| **Level 1 — Hardware NC Contact** (positive-opening NC in 110 V motor phase + separate NC to `I3`) | `level1_nc` | Stops motor on PLC hang, `REL2` failure, welded `REL1`, or severed cable; single-channel short across NC contact still relies on PLC | **Cat. 1 / PL b–c** (bounded by single channel & non-force-guided `REL1` without EDM) | Relies on PLC (`I3` diagnostic + rising-edge `RESET` + rising-edge `Start`) |
| **Level 2 — Dual-Channel Safety Relay** (2× NC rope → 24 V DC safety relay with monitored manual restart + dual series output contacts; optional EDM on series contactors) | `level2_sr` | **Stops motor under every single fault** in `FAULTS` and locks out restart on cross-channel short | **Cat. 3 / PL d** (with dual positive-opening contacts + EDM feedback) | Hardware monitored manual restart (rising + falling edge) **plus** PLC reset |

## Automated Verification

[`sim/tests/test_power_circuit.py`](../sim/tests/test_power_circuit.py) injects all 8 single-point hardware/PLC faults into [`sim/models/power_circuit_model.py`](../sim/models/power_circuit_model.py) and proves:
- `sw_only` fails under `plc_hung` (characterizing the open hardware hazard on the un-rewired bench);
- `level1_nc` stops the motor independently of the PLC;
- `level2_sr` stops the motor under every single fault and detects a bridged channel on the next pull.
