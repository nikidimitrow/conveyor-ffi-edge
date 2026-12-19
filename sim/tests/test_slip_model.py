#!/usr/bin/env python3
"""
Tests for sim/models/slip_model.py and parity with zone_a_plc/src/slip_monitor.st.
"""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "sim", "models"))
sys.path.insert(0, os.path.join(ROOT, "tools"))

from slip_model import SlipMonitor  # noqa: E402
import st_check  # noqa: E402

SLIP_ST = os.path.join(ROOT, "zone_a_plc", "src", "slip_monitor.st")


def run_pulses(mon, duration_ms, f_drive_hz, f_tail_hz, dt_ms=10, run=True, reset=False):
    for t in range(0, duration_ms, dt_ms):
        hd = not ((t % int(round(1000.0 / f_drive_hz))) < int(round(300.0 / f_drive_hz))) if f_drive_hz > 0 else True
        ht = not ((t % int(round(1000.0 / f_tail_hz))) < int(round(300.0 / f_tail_hz))) if f_tail_hz > 0 else True
        mon.scan(run=run, hall_drive=hd, hall_tail=ht, reset=reset, dt_ms=dt_ms)


class TestSlipModel(unittest.TestCase):

    def test_no_slip_and_small_slip_tolerated(self):
        m = SlipMonitor(k_ratio=1.0, slip_max=0.15, t_start_ms=2000, t_window_ms=5000, n_min_drive=5)
        run_pulses(m, 18000, f_drive_hz=2.0, f_tail_hz=1.85)  # ~7.5% slip < 15%
        self.assertFalse(m.slip_alarm)
        self.assertFalse(m.sensor_alarm)

    def test_30_percent_slip_trips_after_two_windows(self):
        m = SlipMonitor(k_ratio=1.0, slip_max=0.15, t_start_ms=2000, t_window_ms=5000, n_min_drive=5)
        run_pulses(m, 14000, f_drive_hz=2.0, f_tail_hz=1.4)
        self.assertTrue(m.slip_alarm)
        self.assertTrue(m.stop_request)
        # Held reset across stop cannot auto-clear
        m.scan(run=True, hall_drive=True, hall_tail=True, reset=True)
        m.scan(run=False, hall_drive=True, hall_tail=True, reset=True)
        self.assertTrue(m.slip_alarm)
        # Fresh rising edge while stopped clears
        m.scan(run=False, hall_drive=True, hall_tail=True, reset=False)
        m.scan(run=False, hall_drive=True, hall_tail=True, reset=True)
        self.assertFalse(m.slip_alarm)

    def test_dead_drive_sensor_triggers_sensor_alarm(self):
        m = SlipMonitor(k_ratio=1.0, slip_max=0.15, t_start_ms=1000, t_window_ms=4000, n_min_drive=5)
        run_pulses(m, 6000, f_drive_hz=0.0, f_tail_hz=0.0)
        self.assertTrue(m.sensor_alarm)

    def test_st_fb_matches_python_model_on_slip(self):
        ast = st_check.load(SLIP_ST)
        sim = st_check.Simulator(ast, program="FB_SlipMonitor")
        sim.vars["T_Start"] = 2000
        sim.vars["T_Window"] = 5000
        sim.vars["N_MinDrive"] = 5
        for step in range(1400):
            t = step * 10
            hd = not ((t % 500) < 150)
            ht = not ((t % 750) < 200)  # ~33% slip, active-low
            sim.scan(dt_ms=10, Run=True, HallDrive=hd, HallTail=ht, Reset=False)
        self.assertTrue(sim["SlipAlarm"])
        self.assertFalse(sim["SensorAlarm"])


if __name__ == "__main__":
    unittest.main()
