(*
  control.st - Fail-safe PLC control program for OpenPLC conveyor simulation
  --------------------------------------------------------------------------
  Mirrors the Zone A fail-safe NC interlock logic (rising-edge Start/Reset,
  stuck-Start power-up guard, fault-priority latches, no auto-restart).
*)

PROGRAM control
  VAR_EXTERNAL
    start_in1, stop_in2, estop_in3, drift_left_in4, drift_right_in5,
    overload_in6, hall_drive_in7, hall_tail_in8, reset_btn : BOOL;
    out1, out2, out3, out4 : BOOL;
    led1, led2, led3, led4 : BOOL;
  END_VAR
  VAR CONSTANT
    STOP_NONE     : INT := 0;    (* no active stop cause *)
    STOP_ESTOP    : INT := 1;    (* I3 emergency rope pull *)
    STOP_DRIFT    : INT := 2;    (* I4/I5 belt lateral drift *)
    STOP_OVERLOAD : INT := 3;    (* I6 overload limit switch *)
    STOP_BUTTON   : INT := 4;    (* I2 normal stop button *)
  END_VAR
  VAR
    startEdge        : R_TRIG;
    resetEdge        : R_TRIG;
    firstScan        : BOOL := TRUE;
    rs_estop         : RS;
    rs_drift         : RS;
    rs_overload      : RS;
    faultEstop       : BOOL;
    faultDrift       : BOOL;
    faultOverload    : BOOL;
    edge_hall_drive  : F_TRIG;   (* active-low Grove A1101 falling edge *)
    edge_hall_tail   : F_TRIG;   (* active-low Grove A1101 falling edge *)
    ready            : BOOL;     (* Watch: no latched fault, safe to start *)
    stop_reason      : INT;      (* Watch: first-out stop/fault code *)
    hall_drive_count : DINT;     (* Watch: cumulative I7 pulse count *)
    hall_tail_count  : DINT;     (* Watch: cumulative I8 pulse count *)
  END_VAR

  startEdge(CLK := start_in1 OR firstScan);
  resetEdge(CLK := reset_btn);

  (* 1. Safety faults evaluated first (fault priority) *)
  faultEstop := NOT estop_in3;
  rs_estop(S := faultEstop, R1 := resetEdge.Q AND NOT faultEstop);
  out2 := rs_estop.Q1;
  led2 := rs_estop.Q1;

  faultDrift := (NOT drift_left_in4) OR (NOT drift_right_in5);
  rs_drift(S := faultDrift, R1 := resetEdge.Q AND NOT faultDrift);
  out3 := rs_drift.Q1;
  led3 := rs_drift.Q1;

  faultOverload := NOT overload_in6;
  rs_overload(S := faultOverload, R1 := resetEdge.Q AND NOT faultOverload);
  out4 := rs_overload.Q1;
  led4 := rs_overload.Q1;

  (* 2. Start / Stop with SR seal-in behaviour *)
  ready := NOT stop_in2 AND NOT out2 AND NOT out3 AND NOT out4;
  IF startEdge.Q AND NOT firstScan AND ready THEN
    out1 := TRUE;
    led1 := TRUE;
    stop_reason := STOP_NONE;
  END_IF;

  IF stop_in2 OR out2 OR out3 OR out4 THEN
    IF stop_reason = STOP_NONE THEN
      IF out2 THEN
        stop_reason := STOP_ESTOP;
      ELSIF out3 THEN
        stop_reason := STOP_DRIFT;
      ELSIF out4 THEN
        stop_reason := STOP_OVERLOAD;
      ELSE
        stop_reason := STOP_BUTTON;
      END_IF;
    END_IF;
    out1 := FALSE;
    led1 := FALSE;
  END_IF;

  (* 3. Active-low Grove Hall pulse counters (I7, I8) *)
  edge_hall_drive(CLK := hall_drive_in7);
  IF edge_hall_drive.Q THEN
    hall_drive_count := hall_drive_count + 1;
  END_IF;

  edge_hall_tail(CLK := hall_tail_in8);
  IF edge_hall_tail.Q THEN
    hall_tail_count := hall_tail_count + 1;
  END_IF;

  firstScan := FALSE;

END_PROGRAM
