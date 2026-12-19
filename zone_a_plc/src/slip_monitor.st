(*
  FB_SlipMonitor - deterministic belt slip & Hall sensor monitor (I7, I8)
  ------------------------------------------------------------------------
  Zone A (Hard Real-Time Safety, Arduino Opta IEC 61131-3 ST).

  Mounted sensors (bench verified): Seeed Grove Hall (Allegro A1101),
  active-low output (TRUE at rest, short FALSE pulse when a south magnet pole
  passes the sensor). Pulses are therefore counted on falling edges (F_TRIG,
  TRUE -> FALSE).

  Algorithm (one call per PLC scan):
    * Monitoring activates when Run is TRUE and T_Start has elapsed.
    * Every T_Window the falling-edge counts are compared:
        slip = 1.0 - (N_tail / N_drive) / K_Ratio
    * N_drive < N_MinDrive -> SensorAlarm latches (fail-safe broken wire /
      stalled drive detection).
    * slip > SlipMax for BadWindows consecutive windows -> SlipAlarm latches.
    * Both alarms latch; only a fresh rising edge on Reset while Run is FALSE
      clears them.

  Timing notes:
    * P10 aliasing rule: pulse width and gap must exceed >= 3 PLC scans
      (>= 30 ms at 10 ms Task Fast).
    * R-10 TON self-reset offset: calling tWindow once per scan uses 1 scan
      with IN=FALSE after Q pulses, making subsequent windows T_Window + 2 scans
      (10,020 ms instead of 10,000 ms at 10 ms scan). For ML velocity features,
      use on-PLC inter-pulse periods (mb_dt_drive_ms, mb_dt_tail_ms).
*)

FUNCTION_BLOCK FB_SlipMonitor
  VAR_INPUT
    Run          : BOOL;               (* Belt commanded to run *)
    HallDrive    : BOOL;               (* I7: drive drum Hall sensor, active-low *)
    HallTail     : BOOL;               (* I8: tail drum Hall sensor, active-low *)
    Reset        : BOOL;               (* Rising edge clears alarms while stopped *)
    K_Ratio      : REAL := 1.0;        (* Calibrated sum(N8)/sum(N7) without slip *)
    SlipMax      : REAL := 0.15;       (* Hard PLC trip threshold: 15% *)
    T_Start      : TIME := T#5s;       (* Start-up acceleration blanking *)
    T_Window     : TIME := T#10s;      (* Counting window *)
    N_MinDrive   : INT  := 10;         (* Fewer drive pulses = sensor fault *)
    BadWindows   : INT  := 2;          (* Consecutive bad windows to trip *)
  END_VAR
  VAR_OUTPUT
    SlipAlarm    : BOOL;
    SensorAlarm  : BOOL;
    SlipPct      : REAL;               (* Last measured slip [%] *)
    N_DriveLast  : INT;
    N_TailLast   : INT;
  END_VAR
  VAR CONSTANT
    ONE_REAL     : REAL := 1.0;
    ZERO_REAL    : REAL := 0.0;
    PCT_SCALE    : REAL := 100.0;
  END_VAR
  VAR
    edgeDrive    : F_TRIG;             (* Active-low Grove A1101 falling edge *)
    edgeTail     : F_TRIG;             (* Active-low Grove A1101 falling edge *)
    edgeReset    : R_TRIG;             (* NO Reset button rising edge *)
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
        SlipPct := ZERO_REAL;
      ELSE
        slip := ONE_REAL - (INT_TO_REAL(nTail) / INT_TO_REAL(nDrive)) / K_Ratio;
        SlipPct := slip * PCT_SCALE;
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
