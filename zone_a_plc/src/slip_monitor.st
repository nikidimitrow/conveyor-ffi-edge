(*
  FB_SlipMonitor - deterministic belt slip & Hall sensor monitor (I7, I8)
  ------------------------------------------------------------------------
  Zone A (Hard Real-Time Safety, Arduino Opta IEC 61131-3 ST).

  Algorithm (one call per PLC scan):
    * Rising edges of HallDrive (I7) and HallTail (I8) are counted.
      (Counting one edge per revolution segment gives identical pulse counts
      for both active-high and active-low Hall sensors.)
    * Monitoring activates only when Run is TRUE and T_Start has elapsed
      so start-up acceleration does not trigger false trips.
    * Every T_Window the counts are compared:
        slip = 1.0 - (N_tail / N_drive) / K_Ratio
    * If N_drive < N_MinDrive -> SensorAlarm latches (fail-safe broken wire /
      stalled drive detection).
    * If slip > SlipMax for BadWindows consecutive windows -> SlipAlarm latches.
    * Both alarms latch; only a fresh rising edge on Reset while Run is FALSE
      clears them (a held/stuck Reset button cannot auto-clear a trip).
*)

FUNCTION_BLOCK FB_SlipMonitor
  VAR_INPUT
    Run          : BOOL;               (* Belt commanded to run *)
    HallDrive    : BOOL;               (* I7: drive drum / reducer shaft *)
    HallTail     : BOOL;               (* I8: tail (return) drum *)
    Reset        : BOOL;               (* Rising edge clears alarms while stopped *)
    K_Ratio      : REAL := 1.0;        (* Calibrated n_tail / n_drive without slip *)
    SlipMax      : REAL := 0.15;       (* Hard PLC trip threshold: 15% *)
    T_Start      : TIME := T#5s;       (* Start-up acceleration blanking *)
    T_Window     : TIME := T#10s;      (* Counting window *)
    N_MinDrive   : INT  := 10;         (* Fewer drive pulses = sensor fault *)
    BadWindows   : INT  := 2;          (* Consecutive bad windows to trip *)
  END_VAR
  VAR_OUTPUT
    SlipAlarm    : BOOL;
    SensorAlarm  : BOOL;
    SlipPct      : REAL;               (* Last measured slip in % *)
    N_DriveLast  : INT;
    N_TailLast   : INT;
  END_VAR
  VAR
    edgeDrive    : R_TRIG;
    edgeTail     : R_TRIG;
    edgeReset    : R_TRIG;
    tStart       : TON;
    tWindow      : TON;
    nDrive       : INT;
    nTail        : INT;
    bad          : INT;
    slip         : REAL;
  END_VAR

  edgeDrive(CLK := HallDrive);
  edgeTail(CLK := HallTail);
  edgeReset(CLK := Reset);

  tStart(IN := Run, PT := T_Start);
  (* Single call per PLC scan cycle: self-resets when tWindow.Q pulses TRUE
     or when Run / tStart.Q drops FALSE. *)
  tWindow(IN := Run AND tStart.Q AND NOT tWindow.Q, PT := T_Window);

  IF NOT Run THEN
    nDrive := 0;
    nTail  := 0;
    bad    := 0;
    IF edgeReset.Q THEN
      SlipAlarm   := FALSE;
      SensorAlarm := FALSE;
    END_IF;
  ELSIF tStart.Q THEN
    IF edgeDrive.Q THEN nDrive := nDrive + 1; END_IF;
    IF edgeTail.Q  THEN nTail  := nTail  + 1; END_IF;

    IF tWindow.Q THEN
      N_DriveLast := nDrive;
      N_TailLast  := nTail;
      IF nDrive < N_MinDrive THEN
        SensorAlarm := TRUE;
        SlipPct := 0.0;
      ELSE
        slip := 1.0 - (INT_TO_REAL(nTail) / INT_TO_REAL(nDrive)) / K_Ratio;
        SlipPct := slip * 100.0;
        IF slip > SlipMax THEN
          bad := bad + 1;
        ELSE
          bad := 0;
        END_IF;
        IF bad >= BadWindows THEN
          SlipAlarm := TRUE;
        END_IF;
      END_IF;
      nDrive := 0;
      nTail  := 0;
    END_IF;
  END_IF;
END_FUNCTION_BLOCK
