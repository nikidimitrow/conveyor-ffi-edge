# Freedom From Interference (FFI) Architecture

## Objective

This repository implements an explicit **Freedom From Interference (FFI)** boundary between deterministic industrial safety/control (**Zone A**) and non-safety edge telemetry & advisory machine learning (**Zone B**), following the architectural separation principles of IEC 61508 / EN ISO 13849-1.

```text
┌────────────────────────────────────────────────────────────────────────────┐
│ ZONE A — Hard Real-Time Safety (Arduino Opta WiFi AFX00002 + Hardware)    │
│                                                                            │
│  Physical I/O (I1..I8, USER, Q1..Q4)                                       │
│    ├── Deterministic IEC 61131-3 ST FSM (10 ms Task Fast)                  │
│    ├── Fail-safe NC inputs (I3 E-stop, I4/I5 Drift, I6 Overload)           │
│    ├── FB_SlipMonitor (hard PLC trip at >15% sustained slip)               │
│    ├── On-PLC Hall pulse counting & dt_drive_ms / dt_tail_ms timing        │
│    └── Hardware E-stop path (Level 1 NC / Level 2 safety relay + EDM)      │
│                                                                            │
│  Exposure: 12 contiguous 16-bit registers (mb_*, addresses 0..11)          │
│  Invariant: ZERO mb_* variables are EVER read back by PLC control logic    │
└────────────────────────────────────┬───────────────────────────────────────┘
                                     │
                 Strictly READ-ONLY  │  Modbus TCP (FC03 / FC04 ONLY)
                 Unidirectional      │  FC05 / FC06 / FC15 / FC16 FORBIDDEN
                 (Ethernet RJ-45)    │  Contract: contracts/modbus_registers.json
                                     ▼
┌────────────────────────────────────────────────────────────────────────────┐
│ ZONE B — Safe Rust Edge Telemetry & Advisory ML (PC / i.MX 8M Plus)        │
│                                                                            │
│  #![forbid(unsafe_code)] across all workspace crates                       │
│    ├── modbus-ro-client  (type-level FC03/FC04 only + HeartbeatTracker)    │
│    ├── telemetry-logger  (bounded RingBuffer + CSV + FIPS 180-4 SHA-256)   │
│    ├── anomaly-core      (<1 ms micro-slip drift vs Hall OOD detector)     │
│    └── edge-daemon       (advisory warnings only — ZERO actuator writes)   │
└────────────────────────────────────────────────────────────────────────────┘
```

## Non-Interference Failure Modes

| Zone B / Network Failure Mode | Required Zone A Behaviour | Mechanism |
|---|---|---|
| Ethernet RJ-45 cable unplugged mid-run | Conveyor continues operating normally; all safety interlocks (`I3`–`I8`, `REL1`–`REL4`) remain active | Zone A never awaits Zone B acknowledgements or heartbeats |
| Linux / i.MX 8M Plus kernel panic or daemon crash | Zero effect on PLC scan cycle or safety trips | Strictly passive read-only Modbus polling |
| Malformed or malicious Modbus write (`FC05`/`FC06`/`FC15`/`FC16`) on LAN | Cannot start, stop, reset, or bypass any interlock | Zone A never maps coils/inputs to writable Modbus addresses AND `conveyor_fsm.st` never reads any `mb_*` register |
| High Ethernet latency / TCP retransmissions | Does not corrupt Hall inter-pulse velocity/slip physics | `mb_dt_drive_ms` and `mb_dt_tail_ms` are measured inside Zone A (`conveyor_fsm.st`), never from Linux packet arrival timestamps |
| Advisory ML false alarm or OOD mis-classification | Cannot trip or override conveyor actuators | Zone B output is strictly advisory (logs / operator dashboard) |

## CI-Enforced FFI Gate

[`tools/check_ffi_boundary.py`](../tools/check_ffi_boundary.py) runs on every push and pull request and fails the build if:

1. Any register in [`contracts/modbus_registers.json`](../contracts/modbus_registers.json) is not `access: "RO"` or any write function code (`FC05`, `FC06`, `FC15`, `FC16`) is permitted.
2. Any `mb_*` variable is **read** inside [`zone_a_plc/src/conveyor_fsm.st`](../zone_a_plc/src/conveyor_fsm.st) (AST-level unidirectional dataflow proof).
3. Any crate in [`zone_b_edge/`](../zone_b_edge/) omits `#![forbid(unsafe_code)]`, introduces `unsafe`, references Modbus write helpers, uses the connection to the PLC for anything but the encoded read request, or drifts from [`contracts/modbus_registers.json`](../contracts/modbus_registers.json).
4. Any proprietary PLC IDE binary/XML dump (`.plcprj`, `.imgx`, `.wkpx`), third-party PDF/DOCX, or OpenPLC `build/` artifact enters the repository.
