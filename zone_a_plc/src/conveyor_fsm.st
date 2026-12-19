(*
  conveyor_fsm.st - Zone A Hard Real-Time Safety PLC Controller
  -------------------------------------------------------------
  Target: Arduino Opta WiFi (AFX00002), Task Fast = 10 ms.
  Grounded strictly on the 8 real physical bench inputs (I1..I8) + USER button
  from the verified Opta bench program (zero unmapped/virtual mode switches):

    Terminal | Variable         | Rest  | Active / Fault  | Role
    ---------|------------------|-------|-----------------|---------------------------
    I1       | start_in1        | FALSE | TRUE  (NO)      | Start pushbutton
    I2       | stop_in2         | FALSE | TRUE  (NO)      | Normal Stop pushbutton
    I3       | estop_in3        | TRUE  | FALSE (NC)      | Emergency rope / safety relay
    I4       | drift_left_in4   | TRUE  | FALSE (NC)      | Left belt-drift optocoupler
    I5       | drift_right_in5  | TRUE  | FALSE (NC)      | Right belt-drift optocoupler
    I6       | overload_in6     | TRUE  | FALSE (NC)      | Omron D4MC-5040 overload switch
    I7       | hall_drive_in7   | TRUE  | FALSE (A1101)   | Drive drum Grove Hall (F_TRIG)
    I8       | hall_tail_in8    | TRUE  | FALSE (A1101)   | Tail drum Grove Hall (F_TRIG)
    USER     | reset_btn        | FALSE | TRUE  (NO)      | Reset latched faults
    Q1..Q4   | out1..out4       | FALSE | TRUE            | REL0->REL1, REL2, REL3, REL4

  Deterministic 4-state FSM:
    0 = IDLE      (safe stopped, healthy)
    1 = PRESTART  (5 s audible/visual warning via REL0 before motor runs)
    2 = RUNNING   (steady operation, REL1 energized, slip & Hall timing active)
    3 = FAULT     (latched fault, motor off; requires healthy inputs + fresh RESET)

  Freedom From Interference (FFI) invariant (enforced by check_ffi_boundary.py):
    All 12 Modbus telemetry registers with the mb_ prefix are STRICTLY
    WRITE-ONLY from this program (unidirectional Zone A -> Zone B dataflow).
    Zero mb_ globals are ever read back into PLC control logic.
*)

CONFIGURATION Opta
  RESOURCE OptaCPU ON PLC
    VAR_GLOBAL
      (* ---- Physical digital inputs I1..I8 (bench verified) ---- *)
      start_in1             : BOOL;          (* I1 - Start pushbutton, NO *)
      stop_in2              : BOOL;          (* I2 - Stop pushbutton, NO *)
      estop_in3             : BOOL := TRUE;  (* I3 - Emergency rope / safety relay, NC *)
      drift_left_in4        : BOOL := TRUE;  (* I4 - Left drift optocoupler, NC *)
      drift_right_in5       : BOOL := TRUE;  (* I5 - Right drift optocoupler, NC *)
      overload_in6          : BOOL := TRUE;  (* I6 - Overload switch D4MC-5040, NC *)
      hall_drive_in7        : BOOL := TRUE;  (* I7 - Grove Hall A1101 drive drum, active-low *)
      hall_tail_in8         : BOOL := TRUE;  (* I8 - Grove Hall A1101 tail drum, active-low *)

      (* ---- Local operator button (NOT network writable) ---- *)
      reset_btn             : BOOL;          (* Opta USER button, NO *)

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
      mb_fsm_state          : UINT;          (* Reg 1: FSM state enum 0..3 *)
      mb_fault_bitmask      : UINT;          (* Reg 2: active/latched fault bits *)
      mb_first_out_fault    : UINT;          (* Reg 3: first-out fault code 0..6 *)
      mb_drive_pulse_count  : UINT;          (* Reg 4: wrapping I7 pulse count *)
      mb_tail_pulse_count   : UINT;          (* Reg 5: wrapping I8 pulse count *)
      mb_dt_drive_ms        : UINT;          (* Reg 6: last I7 inter-pulse period [ms] *)
      mb_dt_tail_ms         : UINT;          (* Reg 7: last I8 inter-pulse period [ms] *)
      mb_slip_permille      : INT;           (* Reg 8: signed slip [0.1% units] *)
      mb_io_flags           : UINT;          (* Reg 9: coherent output/input-health bits *)
      mb_scan_ms            : UINT := 10;    (* Reg 10: nominal scan interval [ms] *)
      mb_protocol_version   : UINT := 1;     (* Reg 11: contract schema version *)
    END_VAR

    TASK Fast (INTERVAL := T#10ms, PRIORITY := 0);
    PROGRAM ctrl0 WITH Fast : conveyor_fsm;
  END_RESOURCE
END_CONFIGURATION


PROGRAM conveyor_fsm
  VAR_EXTERNAL
    start_in1, stop_in2, estop_in3, drift_left_in4, drift_right_in5,
    overload_in6, hall_drive_in7, hall_tail_in8, reset_btn : BOOL;
    out1, out2, out3, out4 : BOOL;
    led1, led2, led3, led4 : BOOL;
    mb_heartbeat, mb_fsm_state, mb_fault_bitmask, mb_first_out_fault : UINT;
    mb_drive_pulse_count, mb_tail_pulse_count : UINT;
    mb_dt_drive_ms, mb_dt_tail_ms : UINT;
    mb_slip_permille : INT;
    mb_io_flags, mb_scan_ms, mb_protocol_version : UINT;
  END_VAR

  VAR CONSTANT
    SCAN_MS         : UINT := 10;     (* Task Fast nominal period [ms] *)
    PROTO_VER       : UINT := 1;      (* contracts/modbus_registers.json version *)
    T_PRESTART      : TIME := T#5s;   (* REL0 pre-start warning delay [s] *)
    SLIP_TRIP_MAX   : REAL := 0.15;   (* Hard PLC slip trip threshold (15%) *)
    T_SLIP_START    : TIME := T#5s;   (* Slip monitor acceleration blanking [s] *)
    T_SLIP_WINDOW   : TIME := T#10s;  (* Slip monitor counting window [s] *)
    N_MIN_DRIVE     : INT  := 10;     (* Minimum drive pulses per window *)
    BAD_WIN_TRIP    : INT  := 2;      (* Consecutive bad windows to trip *)
    K_CAL_DEFAULT   : REAL := 1.0;    (* Placeholder; calibrate K = sum(N8)/sum(N7) in Gate 0 *)
    ST_IDLE         : UINT := 0;
    ST_PRESTART     : UINT := 1;
    ST_RUNNING      : UINT := 2;
    ST_FAULT        : UINT := 3;
    FO_NONE         : UINT := 0;
    FO_ESTOP        : UINT := 1;
    FO_DRIFT_LEFT   : UINT := 2;
    FO_DRIFT_RIGHT  : UINT := 3;
    FO_OVERLOAD     : UINT := 4;
    FO_SLIP         : UINT := 5;
    FO_HALL_SENSOR  : UINT := 6;
    U16_MAX         : UINT := 65535;
    U16_SAFE_ADD    : UINT := 65525;
    PERMILLE_SCALE  : REAL := 10.0;
    PERMILLE_CLAMP  : INT  := 1000;
  END_VAR

  VAR
    (* Edge detectors: R_TRIG for NO buttons, F_TRIG for active-low Grove A1101 *)
    startEdge       : R_TRIG;
    resetEdge       : R_TRIG;
    edgeDrive       : F_TRIG;
    edgeTail        : F_TRIG;

    (* Fault latches & timers *)
    rs_estop        : RS;
    rs_drift_left   : RS;
    rs_drift_right  : RS;
    rs_overload     : RS;
    tPrestart       : TON;
    slipMon         : FB_SlipMonitor;

    (* Internal FSM & Watch diagnostics *)
    firstScan       : BOOL := TRUE;
    state           : UINT := 0;
    firstOut        : UINT := 0;
    ready           : BOOL;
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

    (* On-PLC telemetry & inter-pulse period accumulators *)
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

  (* ---- 1. Edge detection (power-up stuck-Start guard + active-low Hall F_TRIG) ---- *)
  startEdge(CLK := start_in1 OR firstScan);
  resetEdge(CLK := reset_btn);
  edgeDrive(CLK := hall_drive_in7);
  edgeTail(CLK := hall_tail_in8);

  (* ---- 2. Safety faults (evaluated BEFORE Start/Stop for same-scan shutdown) ---- *)
  faultEstop    := NOT estop_in3;
  faultDriftL   := NOT drift_left_in4;
  faultDriftR   := NOT drift_right_in5;
  faultOverload := NOT overload_in6;

  slipMon(
    Run        := (state = ST_RUNNING),
    HallDrive  := hall_drive_in7,
    HallTail   := hall_tail_in8,
    Reset      := reset_btn,
    K_Ratio    := K_CAL_DEFAULT,
    SlipMax    := SLIP_TRIP_MAX,
    T_Start    := T_SLIP_START,
    T_Window   := T_SLIP_WINDOW,
    N_MinDrive := N_MIN_DRIVE,
    BadWindows := BAD_WIN_TRIP
  );

  rs_estop(S := faultEstop, R1 := resetEdge.Q AND NOT faultEstop);
  rs_drift_left(S := faultDriftL, R1 := resetEdge.Q AND NOT faultDriftL);
  rs_drift_right(S := faultDriftR, R1 := resetEdge.Q AND NOT faultDriftR);
  rs_overload(S := faultOverload, R1 := resetEdge.Q AND NOT faultOverload);

  anyFaultLatched := rs_estop.Q1 OR rs_drift_left.Q1 OR rs_drift_right.Q1
                     OR rs_overload.Q1 OR slipMon.SlipAlarm OR slipMon.SensorAlarm;

  (* First-out root-cause fault capture *)
  IF firstOut = FO_NONE THEN
    IF rs_estop.Q1 THEN
      firstOut := FO_ESTOP;
    ELSIF rs_drift_left.Q1 THEN
      firstOut := FO_DRIFT_LEFT;
    ELSIF rs_drift_right.Q1 THEN
      firstOut := FO_DRIFT_RIGHT;
    ELSIF rs_overload.Q1 THEN
      firstOut := FO_OVERLOAD;
    ELSIF slipMon.SlipAlarm THEN
      firstOut := FO_SLIP;
    ELSIF slipMon.SensorAlarm THEN
      firstOut := FO_HALL_SENSOR;
    END_IF;
  ELSIF NOT anyFaultLatched THEN
    firstOut := FO_NONE;
  END_IF;

  (* ---- 3. Pre-start warning timer & 4-state deterministic FSM ---- *)
  tPrestart(IN := (state = ST_PRESTART) AND NOT anyFaultLatched AND NOT stop_in2,
            PT := T_PRESTART);

  ready := NOT stop_in2 AND NOT anyFaultLatched;

  IF anyFaultLatched THEN
    state := ST_FAULT;
  ELSIF state = ST_FAULT THEN
    (* All fault latches cleared via rising RESET -> return safely to IDLE *)
    state := ST_IDLE;
  ELSIF state = ST_IDLE THEN
    IF NOT firstScan AND startEdge.Q AND ready THEN
      state := ST_PRESTART;
    END_IF;
  ELSIF state = ST_PRESTART THEN
    IF stop_in2 THEN
      state := ST_IDLE;
    ELSIF tPrestart.Q THEN
      state := ST_RUNNING;
    END_IF;
  ELSIF state = ST_RUNNING THEN
    IF stop_in2 THEN
      state := ST_IDLE;
    END_IF;
  END_IF;

  (* ---- 4. Physical relay & LED outputs (single unconditional write per coil) ---- *)
  runCmd := (state = ST_PRESTART) OR (state = ST_RUNNING);
  motorActive := (state = ST_RUNNING);

  out1 := runCmd;
  led1 := runCmd;
  out2 := rs_estop.Q1;
  led2 := rs_estop.Q1;
  out3 := rs_drift_left.Q1 OR rs_drift_right.Q1;
  led3 := rs_drift_left.Q1 OR rs_drift_right.Q1;
  out4 := rs_overload.Q1 OR slipMon.SlipAlarm OR slipMon.SensorAlarm;
  led4 := rs_overload.Q1 OR slipMon.SlipAlarm OR slipMon.SensorAlarm;

  (* ---- 5. On-PLC Hall pulse counting & network-jitter-free inter-pulse periods ---- *)
  IF runCmd THEN
    IF ageDriveMs <= U16_SAFE_ADD THEN
      ageDriveMs := ageDriveMs + SCAN_MS;
    ELSE
      ageDriveMs := U16_MAX;
    END_IF;
    IF ageTailMs <= U16_SAFE_ADD THEN
      ageTailMs := ageTailMs + SCAN_MS;
    ELSE
      ageTailMs := U16_MAX;
    END_IF;

    IF edgeDrive.Q THEN
      IF driveCount >= U16_MAX THEN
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
      IF tailCount >= U16_MAX THEN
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

  (* ---- 6. Telemetry bitmasks, clamped slip permille & heartbeat ---- *)
  IF rs_estop.Q1         THEN fm0 := 1;  ELSE fm0 := 0; END_IF;
  IF rs_drift_left.Q1    THEN fm1 := 2;  ELSE fm1 := 0; END_IF;
  IF rs_drift_right.Q1   THEN fm2 := 4;  ELSE fm2 := 0; END_IF;
  IF rs_overload.Q1      THEN fm3 := 8;  ELSE fm3 := 0; END_IF;
  IF slipMon.SlipAlarm   THEN fm4 := 16; ELSE fm4 := 0; END_IF;
  IF slipMon.SensorAlarm THEN fm5 := 32; ELSE fm5 := 0; END_IF;
  faultMask := fm0 + fm1 + fm2 + fm3 + fm4 + fm5;

  IF runCmd                                                          THEN if0 := 1;   ELSE if0 := 0; END_IF;
  IF rs_estop.Q1                                                     THEN if1 := 2;   ELSE if1 := 0; END_IF;
  IF rs_drift_left.Q1 OR rs_drift_right.Q1                           THEN if2 := 4;   ELSE if2 := 0; END_IF;
  IF rs_overload.Q1 OR slipMon.SlipAlarm OR slipMon.SensorAlarm      THEN if3 := 8;   ELSE if3 := 0; END_IF;
  IF state = ST_PRESTART                                             THEN if4 := 16;  ELSE if4 := 0; END_IF;
  IF estop_in3                                                       THEN if5 := 32;  ELSE if5 := 0; END_IF;
  IF overload_in6                                                    THEN if6 := 64;  ELSE if6 := 0; END_IF;
  IF drift_left_in4 AND drift_right_in5                              THEN if7 := 128; ELSE if7 := 0; END_IF;
  ioFlags := if0 + if1 + if2 + if3 + if4 + if5 + if6 + if7;

  IF motorActive THEN
    slipPermille := REAL_TO_INT(slipMon.SlipPct * PERMILLE_SCALE);
    IF slipPermille > PERMILLE_CLAMP THEN
      slipPermille := PERMILLE_CLAMP;
    ELSIF slipPermille < -PERMILLE_CLAMP THEN
      slipPermille := -PERMILLE_CLAMP;
    END_IF;
  ELSE
    slipPermille := 0;
  END_IF;

  IF hbCounter >= U16_MAX THEN
    hbCounter := 0;
  ELSE
    hbCounter := hbCounter + 1;
  END_IF;

  (* ---- 7. Unidirectional READ-ONLY Modbus publication (Zone A -> Zone B) ---- *)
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
