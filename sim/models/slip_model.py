#!/usr/bin/env python3
"""
slip_model.py - discrete scan-by-scan reference model of FB_SlipMonitor.

Mirrors zone_a_plc/src/slip_monitor.st statement by statement so Hall-sensor
counting limits, start-up blanking, slip thresholds, and latching reset logic
can be tested independently of the ST parser.

Only the Python standard library is used.
"""


class RTrig:
    """IEC 61131-3 R_TRIG (MATIEC reference: M starts FALSE)."""

    def __init__(self):
        self.m = False
        self.q = False

    def __call__(self, clk):
        self.q = clk and not self.m
        self.m = clk
        return self.q


class FTrig:
    """IEC 61131-3 F_TRIG for active-low Seeed Grove Hall (Allegro A1101)."""

    def __init__(self):
        self.m = False
        self.q = False

    def __call__(self, clk):
        self.q = (not clk) and (not self.m)
        self.m = not clk
        return self.q


class SlipMonitor:
    def __init__(self, k_ratio=1.0, slip_max=0.15, t_start_ms=5000,
                 t_window_ms=10000, n_min_drive=10, bad_windows_trip=2):
        self.k_ratio = k_ratio
        self.slip_max = slip_max
        self.t_start_ms = t_start_ms
        self.t_window_ms = t_window_ms
        self.n_min_drive = n_min_drive
        self.bad_windows_trip = bad_windows_trip
        self.slip_alarm = False
        self.sensor_alarm = False
        self.slip_pct = 0.0
        self.n_drive_last = 0
        self.n_tail_last = 0
        self._edge_drive = FTrig()
        self._edge_tail = FTrig()
        self._edge_reset = RTrig()
        self._run_ms = 0
        self._win_ms = 0
        self._n_drive = 0
        self._n_tail = 0
        self._bad = 0

    def scan(self, run, hall_drive, hall_tail, reset, dt_ms=10):
        e_drive = self._edge_drive(hall_drive)
        e_tail = self._edge_tail(hall_tail)
        e_reset = self._edge_reset(reset)

        if not run:
            self._run_ms = 0
            self._win_ms = 0
            self._n_drive = 0
            self._n_tail = 0
            self._bad = 0
            if e_reset:
                self.slip_alarm = False
                self.sensor_alarm = False
            return

        if self._run_ms < self.t_start_ms:
            self._run_ms += dt_ms
            return

        if e_drive:
            self._n_drive += 1
        if e_tail:
            self._n_tail += 1
        self._win_ms += dt_ms

        if self._win_ms >= self.t_window_ms:
            self.n_drive_last = self._n_drive
            self.n_tail_last = self._n_tail
            if self._n_drive < self.n_min_drive:
                self.sensor_alarm = True
                self.slip_pct = 0.0
            else:
                ratio = self._n_tail / self._n_drive
                slip = 1.0 - ratio / self.k_ratio
                self.slip_pct = slip * 100.0
                if slip > self.slip_max:
                    self._bad += 1
                else:
                    self._bad = 0
                if self._bad >= self.bad_windows_trip:
                    self.slip_alarm = True
            self._win_ms = 0
            self._n_drive = 0
            self._n_tail = 0

    @property
    def stop_request(self):
        """TRUE = Zone A main controller must de-energize out1."""
        return self.slip_alarm or self.sensor_alarm
