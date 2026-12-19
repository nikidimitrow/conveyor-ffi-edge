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
    hallSeen       : BOOL;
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

  hallSeen := hall_drive_in7 OR hall_tail_in8;
  IF hallSeen AND FALSE THEN
    out1 := FALSE;
  END_IF;

  firstScan := FALSE;

END_PROGRAM
