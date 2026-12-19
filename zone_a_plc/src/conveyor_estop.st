(*
  conveyor_estop.st - Minimal fail-safe E-stop reference PLC program
  ------------------------------------------------------------------
  Target: Arduino Opta WiFi (AFX00002), post hardware E-stop rewiring
  (Level 1 NC power-circuit contact or Level 2 dual-channel safety relay;
  see safety/iso13849_estop.md).

  Design properties:
    * The emergency rope cuts motor power in HARDWARE independently of the PLC.
      The PLC is NOT in the emergency-stop safety path; it reads the NC
      diagnostic contact on I3, de-energizes out1, latches out2/led2, and
      blocks restart.
    * All safety inputs (I3, I4, I5, I6) are fail-safe NC (TRUE = healthy,
      FALSE = tripped or broken wire).
    * Start (I1) and Reset (USER) act strictly on rising edges (R_TRIG), with
      power-up stuck-Start suppression (`firstScan`).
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
      hall_drive_in7  : BOOL := TRUE;  (* I7 - Drive drum Hall sensor *)
      hall_tail_in8   : BOOL := TRUE;  (* I8 - Tail drum Hall sensor *)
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

  VAR
    startEdge      : R_TRIG;
    resetEdge      : R_TRIG;
    firstScan      : BOOL := TRUE;
    cEstop         : RS;
    dDrift         : RS;
    eOverload      : RS;
    faultEstop     : BOOL;
    faultDrift     : BOOL;
    faultOverload  : BOOL;
  END_VAR

  startEdge(CLK := start_in1 OR firstScan);
  resetEdge(CLK := reset_btn);

  faultEstop := NOT estop_in3;
  cEstop(S := faultEstop, R1 := resetEdge.Q AND NOT faultEstop);
  out2 := cEstop.Q1;
  led2 := cEstop.Q1;

  faultDrift := (NOT drift_left_in4) OR (NOT drift_right_in5);
  dDrift(S := faultDrift, R1 := resetEdge.Q AND NOT faultDrift);
  out3 := dDrift.Q1;
  led3 := dDrift.Q1;

  faultOverload := NOT overload_in6;
  eOverload(S := faultOverload, R1 := resetEdge.Q AND NOT faultOverload);
  out4 := eOverload.Q1;
  led4 := eOverload.Q1;

  IF startEdge.Q AND NOT firstScan AND NOT stop_in2 AND NOT out2 AND NOT out3 AND NOT out4 THEN
    out1 := TRUE;
    led1 := TRUE;
  END_IF;

  IF stop_in2 OR out2 OR out3 OR out4 THEN
    out1 := FALSE;
    led1 := FALSE;
  END_IF;

  led_hall_drive := hall_drive_in7;
  led_hall_tail  := hall_tail_in8;

  firstScan := FALSE;

END_PROGRAM
