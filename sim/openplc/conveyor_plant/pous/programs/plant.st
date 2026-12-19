(*
  plant.st - Conveyor belt physical plant model for OpenPLC Simulator
  --------------------------------------------------------------------
  Simulates REL0 (5 s pre-start delay), REL1-REL4 power chain, RD-09 geared
  motor (1/137 reduction, ~8.7 rpm nominal), belt velocity, belt lateral drift
  optocouplers (I4, I5, NC), emergency rope (I3, NC), overload limit switch
  Omron D4MC-5040 (I6, NC), and active-low Seeed Grove Hall A1101 sensors
  (I7 drive, I8 tail: TRUE at rest, short FALSE pulse facing south pole).
*)

PROGRAM plant
  VAR_EXTERNAL
    out1, out2, out3, out4 : BOOL;
    estop_in3, drift_left_in4, drift_right_in5, overload_in6 : BOOL;
    hall_drive_in7, hall_tail_in8 : BOOL;
    sim_rope_pulled, sim_overload, sim_recenter_belt : BOOL;
    sim_drift_rate_mms, sim_slip_pct : REAL;
    sim_prestart, sim_motor_powered : BOOL;
    sim_drive_rpm, sim_tail_rpm, sim_belt_speed_ms, sim_drift_mm : REAL;
    sim_pulses_i7, sim_pulses_i8 : DINT;
  END_VAR
  VAR CONSTANT
    T_SCAN_S   : REAL := 0.01;    (* s, matches Task Fast 10 ms *)
    T_PRESTART : TIME := T#5s;    (* s, REL0 pre-start warning delay *)
    N_NOM_RPM  : REAL := 8.7;     (* rpm, RD-09 1/137 nominal drive speed *)
    TAU_S      : REAL := 0.5;     (* s, first-order acceleration/coastdown time constant *)
    D_DRIVE_M  : REAL := 0.08;    (* m, drive drum diameter [measure in Gate 0] *)
    D_TAIL_M   : REAL := 0.08;    (* m, tail drum diameter [measure in Gate 0] *)
    MAGNETS    : REAL := 8.0;     (* magnets per drum [verify in Gate 0] *)
    DUTY_CYCLE : REAL := 0.3;     (* pulse active fraction per magnet period *)
    DRIFT_LIM  : REAL := 10.0;    (* mm, optical switch trip threshold *)
    PI_CONST   : REAL := 3.14159;
  END_VAR
  VAR
    rel0       : TON;
    e7         : F_TRIG;          (* active-low Grove A1101 falling edge *)
    e8         : F_TRIG;          (* active-low Grove A1101 falling edge *)
    inc7       : REAL;
    inc8       : REAL;
    phase7     : REAL := 0.5;
    phase8     : REAL := 0.5;
  END_VAR

  (* 1. Relay chain: out1 energizes REL0 (5 s) -> REL1 NO2 -> NC REL2..REL4 *)
  rel0(IN := out1, PT := T_PRESTART);
  sim_prestart := out1 AND NOT rel0.Q;
  sim_motor_powered := rel0.Q AND NOT out2 AND NOT out3 AND NOT out4;

  (* 2. Motor & drive drum dynamics *)
  IF sim_motor_powered THEN
    sim_drive_rpm := sim_drive_rpm + (N_NOM_RPM - sim_drive_rpm) * T_SCAN_S / TAU_S;
  ELSIF sim_drive_rpm > 0.01 THEN
    sim_drive_rpm := sim_drive_rpm - sim_drive_rpm * T_SCAN_S / TAU_S;
  ELSE
    sim_drive_rpm := 0.0;
  END_IF;

  (* 3. Belt linear speed and tail drum speed under injected slip *)
  sim_belt_speed_ms := PI_CONST * D_DRIVE_M * sim_drive_rpm / 60.0;
  sim_tail_rpm := sim_drive_rpm * D_DRIVE_M / D_TAIL_M * (1.0 - sim_slip_pct / 100.0);

  (* 4. Active-low Grove Hall pulse trains (I7 drive, I8 tail): TRUE at rest,
     short FALSE while magnet faces sensor. *)
  inc7 := sim_drive_rpm * MAGNETS / 60.0 * T_SCAN_S;
  IF phase7 + inc7 >= 1.0 THEN
    phase7 := phase7 + inc7 - 1.0;
  ELSE
    phase7 := phase7 + inc7;
  END_IF;
  hall_drive_in7 := NOT (phase7 < DUTY_CYCLE);
  e7(CLK := hall_drive_in7);
  IF e7.Q THEN
    sim_pulses_i7 := sim_pulses_i7 + 1;
  END_IF;

  inc8 := sim_tail_rpm * MAGNETS / 60.0 * T_SCAN_S;
  IF phase8 + inc8 >= 1.0 THEN
    phase8 := phase8 + inc8 - 1.0;
  ELSE
    phase8 := phase8 + inc8;
  END_IF;
  hall_tail_in8 := NOT (phase8 < DUTY_CYCLE);
  e8(CLK := hall_tail_in8);
  IF e8.Q THEN
    sim_pulses_i8 := sim_pulses_i8 + 1;
  END_IF;

  (* 5. Belt lateral drift integration *)
  IF sim_recenter_belt THEN
    sim_drift_mm := 0.0;
  ELSE
    sim_drift_mm := sim_drift_mm + sim_drift_rate_mms * T_SCAN_S * sim_drive_rpm / N_NOM_RPM;
  END_IF;

  (* 6. Fail-safe NC safety sensors (TRUE = healthy, FALSE = tripped) *)
  drift_left_in4  := NOT (sim_drift_mm <= -DRIFT_LIM);
  drift_right_in5 := NOT (sim_drift_mm >= DRIFT_LIM);
  estop_in3       := NOT sim_rope_pulled;
  overload_in6    := NOT sim_overload;

END_PROGRAM
