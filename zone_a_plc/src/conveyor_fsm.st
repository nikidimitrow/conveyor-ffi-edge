(*
  conveyor_fsm.st - Zone A Hard Real-Time Safety PLC Controller
  -------------------------------------------------------------
  Target: Arduino Opta WiFi (AFX00002), Task Fast = 10 ms.

  Architectural invariants (enforced by CI via tools/check_ffi_boundary.py):
    1. Deterministic Finite State Machine (FSM):
         0 = IDLE         (safe stopped, healthy)
         1 = PRESTART     (5 s audible/visual pre-start warning via REL0)
         2 = RUNNING      (steady motor operation via REL1)
         3 = MANUAL       (local jog while start_in1 held; stops on release)
         4 = FAULT        (latched fault; requires healthy inputs + rising RESET)
         5 = MAINTENANCE  (local maintenance lock; motor unconditionally off)
    2. Fail-safe NC safety inputs (TRUE = healthy, FALSE = tripped/broken wire):
         estop_in3 (I3), drift_left_in4 (I4), drift_right_in5 (I5),
         overload_in6 (I6).
    3. First-out fault latching:
         Captures the first root-cause fault code before secondary faults
         cascade; cleared only on a fresh rising edge of reset_btn when all
         fault causes are gone. Never auto-restarts after RESET.
    4. On-PLC Hall pulse & inter-pulse timing:
         drive_pulse_count, tail_pulse_count, dt_drive_ms, and dt_tail_ms are
         measured deterministically inside Opta so Ethernet/Modbus jitter never
         corrupts physical inter-pulse intervals.
    5. Freedom From Interference (FFI):
         All 12 Modbus telemetry registers with the mb_ prefix are STRICTLY
         WRITE-ONLY from this program (unidirectional Zone A -> Zone B
         dataflow). Zero mb_ globals are ever read back into PLC logic.
*)

CONFIGURATION Opta
  RESOURCE OptaCPU ON PLC
    VAR_GLOBAL
      (* ---- Physical digital inputs I1..I8 ---- *)
      start_in1             : BOOL;          (* I1 - Start pushbutton, NO *)
      stop_in2              : BOOL;          (* I2 - Stop pushbutton, NO (change to NOT if NC) *)
      estop_in3             : BOOL := TRUE;  (* I3 - E-stop rope / safety relay diagnostic, NC *)
      drift_left_in4        : BOOL := TRUE;  (* I4 - Left belt-drift optical sensor, NC *)
      drift_right_in5       : BOOL := TRUE;  (* I5 - Right belt-drift optical sensor, NC *)
      overload_in6          : BOOL := TRUE;  (* I6 - Overload limit switch Omron D4MC-5040, NC *)
      hall_drive_in7        : BOOL := TRUE;  (* I7 - Drive drum Hall sensor *)
      hall_tail_in8         : BOOL := TRUE;  (* I8 - Tail/return drum Hall sensor *)

      (* ---- Local operator controls (NOT network writable) ---- *)
      reset_btn             : BOOL;          (* Opta USER button *)
      manual_mode           : BOOL;          (* Local manual/jog mode selector *)
      maint_mode            : BOOL;          (* Local maintenance lockout selector *)

      (* ---- Physical relay outputs Q1..Q4 ---- *)
      out1                  : BOOL;          (* Q1 -> REL0 (5 s) -> REL1 motor run *)
      out2                  : BOOL;          (* Q2 -> REL2 E-stop alarm *)
      out3                  : BOOL;          (* Q3 -> REL3 belt-drift alarm *)
      out4                  : BOOL;          (* Q4 -> REL4 overload / slip alarm *)

      (* ---- On-controller STATUS LEDs 1..4 ---- *)
      led1                  : BOOL;
      led2                  : BOOL;
      led3                  : BOOL;
      led4                  : BOOL;

      (* ---- Strictly READ-ONLY Modbus TCP registers (contracts/modbus_registers.json) ---- *)
      mb_heartbeat          : UINT;          (* Reg 0: monotonic scan counter *)
      mb_fsm_state          : UINT;          (* Reg 1: FSM state enum 0..5 *)
      mb_fault_bitmask      : UINT;          (* Reg 2: active/latched fault bits *)
      mb_first_out_fault    : UINT;          (* Reg 3: first-out fault code 0..6 *)
      mb_drive_pulse_count  : UINT;          (* Reg 4: wrapping I7 pulse count *)
      mb_tail_pulse_count   : UINT;          (* Reg 5: wrapping I8 pulse count *)
      mb_dt_drive_ms        : UINT;          (* Reg 6: last I7 inter-pulse period, ms *)
      mb_dt_tail_ms         : UINT;          (* Reg 7: last I8 inter-pulse period, ms *)
      mb_slip_permille      : INT;           (* Reg 8: signed slip in 0.1% units *)
      mb_io_flags           : UINT;          (* Reg 9: coherent output/input-health bits *)
      mb_scan_ms            : UINT := 10;    (* Reg 10: nominal scan interval, ms *)
      mb_protocol_version   : UINT := 1;     (* Reg 11: contract schema version *)
    END_VAR

    TASK Fast (INTERVAL := T#10ms, PRIORITY := 0);
    PROGRAM ctrl0 WITH Fast : conveyor_fsm;
  END_RESOURCE
END_CONFIGURATION


PROGRAM conveyor_fsm
  VAR_EXTERNAL
    start_in1, stop_in2, estop_in3, drift_left_in4, drift_right_in5,
    overload_in6, hall_drive_in7, hall_tail_in8 : BOOL;
    reset_btn, manual_mode, maint_mode : BOOL;
    out1, out2, out3, out4 : BOOL;
    led1, led2, led3, led4 : BOOL;
    mb_heartbeat, mb_fsm_state, mb_fault_bitmask, mb_first_out_fault : UINT;
    mb_drive_pulse_count, mb_tail_pulse_count : UINT;
    mb_dt_drive_ms, mb_dt_tail_ms : UINT;
    mb_slip_permille : INT;
    mb_io_flags, mb_scan_ms, mb_protocol_version : UINT;
  END_VAR

  VAR
    (* Constants *)
    SCAN_MS         : UINT := 10;
    PROTO_VER       : UINT := 1;
    ST_IDLE         : UINT := 0;
    ST_PRESTART     : UINT := 1;
    ST_RUNNING      : UINT := 2;
    ST_MANUAL       : UINT := 3;
    ST_FAULT        : UINT := 4;
    ST_MAINTENANCE  : UINT := 5;

    (* Edge detectors, latches, timers, and slip FB *)
    startEdge       : R_TRIG;
    resetEdge       : R_TRIG;
    edgeDrive       : R_TRIG;
    edgeTail        : R_TRIG;
    estopLatch      : RS;
    driftLeftLatch  : RS;
    driftRightLatch : RS;
    overloadLatch   : RS;
    tPrestart       : TON;
    slipMon         : FB_SlipMonitor;

    (* Internal FSM & safety state *)
    firstScan       : BOOL := TRUE;
    state           : UINT := 0;
    firstOut        : UINT := 0;
    faultEstop      : BOOL;
    faultDriftL     : BOOL;
    faultDriftR     : BOOL;
    faultOverload   : BOOL;
    anyFaultLatched : BOOL;
    runCmd          : BOOL;
    motorActive     : BOOL;
    faultMask       : UINT;
    ioFlags         : UINT;
    fm0, fm1, fm2, fm3, fm4, fm5 : UINT;
    if0, if1, if2, if3, if4, if5, if6, if7 : UINT;

    (* On-PLC telemetry & timing accumulators; never read back from mb_ globals *)
    hbCounter       : UINT := 0;
    driveCount      : UINT := 0;
    tailCount       : UINT := 0;
    ageDriveMs      : UINT := 0;
    ageTailMs       : UINT := 0;
    dtDriveMs       : UINT := 0;
    dtTailMs        : UINT := 0;
    seenDrive       : BOOL := FALSE;
    seenTail        : BOOL := FALSE;
    slipPermille    : INT  := 0;
  END_VAR

  (* ---- 1. Edge detection with power-up stuck-Start guard ---- *)
  startEdge(CLK := start_in1 OR firstScan);
  resetEdge(CLK := reset_btn);
  edgeDrive(CLK := hall_drive_in7);
  edgeTail(CLK := hall_tail_in8);

  (* ---- 2. Live fail-safe NC fault evaluation ---- *)
  faultEstop    := NOT estop_in3;
  faultDriftL   := NOT drift_left_in4;
  faultDriftR   := NOT drift_right_in5;
  faultOverload := NOT overload_in6;

  (* ---- 3. Slip & Hall sensor monitor (active only while in RUNNING) ---- *)
  slipMon(
    Run        := (state = ST_RUNNING),
    HallDrive  := hall_drive_in7,
    HallTail   := hall_tail_in8,
    Reset      := reset_btn,
    K_Ratio    := 1.0,
    SlipMax    := 0.15,
    T_Start    := T#5s,
    T_Window   := T#10s,
    N_MinDrive := 10,
    BadWindows := 2
  );

  (* ---- 4. Fault latches (fresh rising-edge RESET only when cause cleared) ---- *)
  estopLatch(S := faultEstop, R1 := resetEdge.Q AND NOT faultEstop);
  driftLeftLatch(S := faultDriftL, R1 := resetEdge.Q AND NOT faultDriftL);
  driftRightLatch(S := faultDriftR, R1 := resetEdge.Q AND NOT faultDriftR);
  overloadLatch(S := faultOverload, R1 := resetEdge.Q AND NOT faultOverload);

  anyFaultLatched := estopLatch.Q1 OR driftLeftLatch.Q1 OR driftRightLatch.Q1
                     OR overloadLatch.Q1 OR slipMon.SlipAlarm OR slipMon.SensorAlarm;

  (* ---- 5. First-out fault capture (priority: E-stop > Drift > Overload > Slip > Sensor) ---- *)
  IF firstOut = 0 THEN
    IF estopLatch.Q1 THEN
      firstOut := 1;
    ELSIF driftLeftLatch.Q1 THEN
      firstOut := 2;
    ELSIF driftRightLatch.Q1 THEN
      firstOut := 3;
    ELSIF overloadLatch.Q1 THEN
      firstOut := 4;
    ELSIF slipMon.SlipAlarm THEN
      firstOut := 5;
    ELSIF slipMon.SensorAlarm THEN
      firstOut := 6;
    END_IF;
  ELSIF NOT anyFaultLatched THEN
    firstOut := 0;
  END_IF;

  (* ---- 6. Pre-start warning timer (mirrors REL0 5 s hardware delay) ---- *)
  tPrestart(IN := (state = ST_PRESTART) AND NOT anyFaultLatched AND NOT stop_in2 AND NOT maint_mode,
            PT := T#5s);

  (* ---- 7. Deterministic FSM state transitions ---- *)
  IF anyFaultLatched THEN
    state := ST_FAULT;
  ELSIF maint_mode THEN
    state := ST_MAINTENANCE;
  ELSIF state = ST_FAULT THEN
    (* All latches cleared by valid RESET -> return safely to IDLE, never auto-start *)
    state := ST_IDLE;
  ELSIF state = ST_MAINTENANCE THEN
    (* Maintenance switch released -> return safely to IDLE *)
    state := ST_IDLE;
  ELSIF state = ST_IDLE THEN
    IF NOT firstScan AND NOT stop_in2 THEN
      IF manual_mode AND start_in1 THEN
        state := ST_MANUAL;
      ELSIF NOT manual_mode AND startEdge.Q THEN
        state := ST_PRESTART;
      END_IF;
    END_IF;
  ELSIF state = ST_PRESTART THEN
    IF stop_in2 OR manual_mode THEN
      state := ST_IDLE;
    ELSIF tPrestart.Q THEN
      state := ST_RUNNING;
    END_IF;
  ELSIF state = ST_RUNNING THEN
    IF stop_in2 OR manual_mode THEN
      state := ST_IDLE;
    END_IF;
  ELSIF state = ST_MANUAL THEN
    IF stop_in2 OR NOT manual_mode OR NOT start_in1 THEN
      state := ST_IDLE;
    END_IF;
  END_IF;

  (* ---- 8. Physical relay & LED outputs (single unconditional write per coil) ---- *)
  runCmd := (state = ST_PRESTART) OR (state = ST_RUNNING) OR (state = ST_MANUAL);
  motorActive := (state = ST_RUNNING) OR (state = ST_MANUAL);

  out1 := runCmd;
  led1 := runCmd;
  out2 := estopLatch.Q1;
  led2 := estopLatch.Q1;
  out3 := driftLeftLatch.Q1 OR driftRightLatch.Q1;
  led3 := driftLeftLatch.Q1 OR driftRightLatch.Q1;
  out4 := overloadLatch.Q1 OR slipMon.SlipAlarm OR slipMon.SensorAlarm;
  led4 := overloadLatch.Q1 OR slipMon.SlipAlarm OR slipMon.SensorAlarm;

  (* ---- 9. On-PLC Hall pulse counting & inter-pulse period measurement ---- *)
  IF runCmd THEN
    IF ageDriveMs <= 65525 THEN
      ageDriveMs := ageDriveMs + SCAN_MS;
    ELSE
      ageDriveMs := 65535;
    END_IF;
    IF ageTailMs <= 65525 THEN
      ageTailMs := ageTailMs + SCAN_MS;
    ELSE
      ageTailMs := 65535;
    END_IF;

    IF edgeDrive.Q THEN
      IF driveCount >= 65535 THEN
        driveCount := 0;
      ELSE
        driveCount := driveCount + 1;
      END_IF;
      IF seenDrive THEN
        dtDriveMs := ageDriveMs;
      END_IF;
      ageDriveMs := 0;
      seenDrive := TRUE;
    END_IF;

    IF edgeTail.Q THEN
      IF tailCount >= 65535 THEN
        tailCount := 0;
      ELSE
        tailCount := tailCount + 1;
      END_IF;
      IF seenTail THEN
        dtTailMs := ageTailMs;
      END_IF;
      ageTailMs := 0;
      seenTail := TRUE;
    END_IF;
  ELSE
    ageDriveMs := 0;
    ageTailMs  := 0;
    dtDriveMs  := 0;
    dtTailMs   := 0;
    seenDrive  := FALSE;
    seenTail   := FALSE;
  END_IF;

  (* ---- 10. Assemble telemetry bitmasks & clamped slip permille ---- *)
  IF estopLatch.Q1       THEN fm0 := 1;  ELSE fm0 := 0; END_IF;
  IF driftLeftLatch.Q1   THEN fm1 := 2;  ELSE fm1 := 0; END_IF;
  IF driftRightLatch.Q1  THEN fm2 := 4;  ELSE fm2 := 0; END_IF;
  IF overloadLatch.Q1    THEN fm3 := 8;  ELSE fm3 := 0; END_IF;
  IF slipMon.SlipAlarm   THEN fm4 := 16; ELSE fm4 := 0; END_IF;
  IF slipMon.SensorAlarm THEN fm5 := 32; ELSE fm5 := 0; END_IF;
  faultMask := fm0 + fm1 + fm2 + fm3 + fm4 + fm5;

  IF runCmd                                                          THEN if0 := 1;   ELSE if0 := 0; END_IF;
  IF estopLatch.Q1                                                   THEN if1 := 2;   ELSE if1 := 0; END_IF;
  IF driftLeftLatch.Q1 OR driftRightLatch.Q1                         THEN if2 := 4;   ELSE if2 := 0; END_IF;
  IF overloadLatch.Q1 OR slipMon.SlipAlarm OR slipMon.SensorAlarm    THEN if3 := 8;   ELSE if3 := 0; END_IF;
  IF state = ST_PRESTART                                             THEN if4 := 16;  ELSE if4 := 0; END_IF;
  IF estop_in3                                                       THEN if5 := 32;  ELSE if5 := 0; END_IF;
  IF overload_in6                                                    THEN if6 := 64;  ELSE if6 := 0; END_IF;
  IF drift_left_in4 AND drift_right_in5                              THEN if7 := 128; ELSE if7 := 0; END_IF;
  ioFlags := if0 + if1 + if2 + if3 + if4 + if5 + if6 + if7;

  IF motorActive THEN
    slipPermille := REAL_TO_INT(slipMon.SlipPct * 10.0);
    IF slipPermille > 1000 THEN
      slipPermille := 1000;
    ELSIF slipPermille < -1000 THEN
      slipPermille := -1000;
    END_IF;
  ELSE
    slipPermille := 0;
  END_IF;

  IF hbCounter >= 65535 THEN
    hbCounter := 0;
  ELSE
    hbCounter := hbCounter + 1;
  END_IF;

  (* ---- 11. Unidirectional READ-ONLY Modbus register publication (Zone A -> Zone B) ---- *)
  mb_heartbeat         := hbCounter;
  mb_fsm_state         := state;
  mb_fault_bitmask     := faultMask;
  mb_first_out_fault   := firstOut;
  mb_drive_pulse_count := driveCount;
  mb_tail_pulse_count  := tailCount;
  mb_dt_drive_ms       := dtDriveMs;
  mb_dt_tail_ms        := dtTailMs;
  mb_slip_permille     := slipPermille;
  mb_io_flags          := ioFlags;
  mb_scan_ms           := SCAN_MS;
  mb_protocol_version  := PROTO_VER;

  firstScan := FALSE;

END_PROGRAM
