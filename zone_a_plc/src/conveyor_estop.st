(*
  conveyor_estop.st - Minimal fail-safe E-stop reference PLC program
  ------------------------------------------------------------------
  Target: Arduino Opta WiFi (AFX00002), post hardware E-stop rewiring
  (Level 1 NC power-circuit contact or Level 2 dual-channel safety relay;
  see safety/iso13849_estop.md).

  Grounded on the verified bench polarities:
    * I3 (E-stop diagnostic), I4/I5 (belt drift), I6 (overload D4MC-5040): NC
      (TRUE = healthy, FALSE = tripped or broken wire).
    * I7/I8 (Seeed Grove Hall A1101): active-low (TRUE at rest, short FALSE
      pulse on south pole -> counted with F_TRIG).
    * Start (I1) and Reset (USER): rising-edge only (R_TRIG) with firstScan guard.
*)

CONFIGURATION Opta
  RESOURCE OptaCPU ON PLC
    VAR_GLOBAL
      start_in1       : BOOL;          (* I1 - Start pushbutton, NO *)
      stop_in2        : BOOL;          (* I2 - Stop pushbutton, NO *)
      estop_in3       : BOOL := TRUE;  (* I3 - E-stop diagnostic contact, NC *)
      drift_left_in4  : BOOL := TRUE;  (* I4 - Left drift optical sensor, NC *)
      drift_right_in5 : BOOL := TRUE;  (* I5 - Right drift optical sensor, NC *)
      overload_in6    : BOOL := TRUE;  (* I6 - Overload limit switch D4MC-5040, NC *)
      hall_drive_in7  : BOOL := TRUE;  (* I7 - Drive drum Grove Hall A1101, active-low *)
      hall_tail_in8   : BOOL := TRUE;  (* I8 - Tail drum Grove Hall A1101, active-low *)
      reset_btn       : BOOL;          (* Opta USER button *)

      out1            : BOOL;          (* Q1 -> REL0 (5 s) -> REL1 motor run *)
      out2            : BOOL;          (* Q2 -> REL2 E-stop alarm *)
      out3            : BOOL;          (* Q3 -> REL3 belt-drift alarm *)
      out4            : BOOL;          (* Q4 -> REL4 overload alarm *)

      led1            : BOOL;
      led2            : BOOL;
      led3            : BOOL;
      led4            : BOOL;

      led_hall_drive  : BOOL;
      led_hall_tail   : BOOL;
    END_VAR

    TASK Fast (INTERVAL := T#10ms, PRIORITY := 0);
    PROGRAM estop_ctrl WITH Fast : conveyor_estop;
  END_RESOURCE
END_CONFIGURATION


PROGRAM conveyor_estop
  VAR_EXTERNAL
    start_in1, stop_in2, estop_in3, drift_left_in4, drift_right_in5,
    overload_in6, hall_drive_in7, hall_tail_in8, reset_btn : BOOL;
    out1, out2, out3, out4 : BOOL;
    led1, led2, led3, led4, led_hall_drive, led_hall_tail : BOOL;
  END_VAR

  VAR CONSTANT
    STOP_NONE     : INT := 0;
    STOP_ESTOP    : INT := 1;
    STOP_DRIFT    : INT := 2;
    STOP_OVERLOAD : INT := 3;
    STOP_BUTTON   : INT := 4;
  END_VAR

  VAR
    startEdge      : R_TRIG;
    resetEdge      : R_TRIG;
    firstScan      : BOOL := TRUE;
    rs_estop       : RS;
    rs_drift       : RS;
    rs_overload    : RS;
    ft_hall_drive  : F_TRIG;
    ft_hall_tail   : F_TRIG;
    faultEstop     : BOOL;
    faultDrift     : BOOL;
    faultOverload  : BOOL;
    ready          : BOOL;
    stop_reason    : INT := 0;
    pulses_i7      : DINT := 0;
    pulses_i8      : DINT := 0;
  END_VAR

  startEdge(CLK := start_in1 OR firstScan);
  resetEdge(CLK := reset_btn);

  (* 1. Safety faults (evaluated before Start/Stop for same-scan shutdown) *)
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

  (* 2. Start / Stop (SR seal-in with Stop & fault priority) *)
  ready := NOT stop_in2 AND NOT out2 AND NOT out3 AND NOT out4;

  IF startEdge.Q AND NOT firstScan AND ready THEN
    out1 := TRUE;
    led1 := TRUE;
  END_IF;

  IF stop_in2 OR out2 OR out3 OR out4 THEN
    out1 := FALSE;
    led1 := FALSE;
  END_IF;

  IF stop_reason = STOP_NONE OR stop_reason = STOP_BUTTON THEN
    IF out2 THEN
      stop_reason := STOP_ESTOP;
    ELSIF out3 THEN
      stop_reason := STOP_DRIFT;
    ELSIF out4 THEN
      stop_reason := STOP_OVERLOAD;
    ELSIF stop_in2 THEN
      stop_reason := STOP_BUTTON;
    END_IF;
  END_IF;
  IF NOT out2 AND NOT out3 AND NOT out4 THEN
    IF out1 OR (resetEdge.Q AND NOT stop_in2) THEN
      stop_reason := STOP_NONE;
    END_IF;
  END_IF;

  (* 3. Active-low Grove Hall indicators & Watch pulse counters *)
  led_hall_drive := hall_drive_in7;
  led_hall_tail  := hall_tail_in8;
  ft_hall_drive(CLK := hall_drive_in7);
  ft_hall_tail(CLK := hall_tail_in8);
  IF ft_hall_drive.Q THEN pulses_i7 := pulses_i7 + 1; END_IF;
  IF ft_hall_tail.Q  THEN pulses_i8 := pulses_i8 + 1; END_IF;

  firstScan := FALSE;

END_PROGRAM
