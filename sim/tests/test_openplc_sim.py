#!/usr/bin/env python3
"""
Tests for the OpenPLC plant simulation (sim/openplc/conveyor_plant).
"""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import openplc_project  # noqa: E402
import st_check  # noqa: E402

PROJECT = os.path.join(ROOT, "sim", "openplc", "conveyor_plant")


def press(p, name, ms=100):
    p.run_for(ms, **{name: True})
    p.run_for(50, **{name: False})
    return p


def started():
    p = openplc_project.Plant(PROJECT)
    p.run_for(200)
    press(p, "start_in1")
    p.run_for(8000)
    return p


class TestOpenPlcConveyorPlant(unittest.TestCase):

    def test_project_lints_cleanly(self):
        rep = st_check.lint(
            openplc_project.load(PROJECT),
            ("reset_btn",),
            openplc_project.PLANT_PROGRAMS,
        )
        self.assertEqual(rep.count("ERROR") + rep.count("WARNING"), 0, rep.text())

    def test_start_prestart_then_nominal_speed(self):
        p = openplc_project.Plant(PROJECT).run_for(200)
        press(p, "start_in1")
        self.assertTrue(p["out1"])
        self.assertTrue(p["sim_prestart"])
        p.run_for(4700)
        self.assertFalse(p["sim_motor_powered"])
        p.run_for(400)
        self.assertTrue(p["sim_motor_powered"])
        p.run_for(5000)
        self.assertAlmostEqual(p["sim_drive_rpm"], 8.7, places=2)

    def test_hall_pulses_and_slip_injection(self):
        p_idle = openplc_project.Plant(PROJECT).run_for(200)
        self.assertTrue(p_idle["hall_drive_in7"])
        self.assertTrue(p_idle["hall_tail_in8"])
        p = started()
        p.run_for(5000, sim_slip_pct=20.0)
        i7_0, i8_0 = p["sim_pulses_i7"], p["sim_pulses_i8"]
        p.run_for(60000)
        n7, n8 = p["sim_pulses_i7"] - i7_0, p["sim_pulses_i8"] - i8_0
        self.assertIn(n7, (69, 70))
        self.assertAlmostEqual(n8 / n7, 0.8, delta=0.03)

    def test_rope_stop_reset_no_auto_restart(self):
        p = started()
        p.run_for(50, sim_rope_pulled=True)
        self.assertTrue(p["out2"])
        self.assertFalse(p["out1"])
        self.assertFalse(p["sim_motor_powered"])
        press(p, "reset_btn")
        self.assertTrue(p["out2"])
        p.run_for(50, sim_rope_pulled=False)
        press(p, "reset_btn")
        self.assertFalse(p["out2"])
        p.run_for(6000)
        self.assertFalse(p["sim_motor_powered"])

    def test_belt_drift_and_overload_trip(self):
        p = started()
        p.run_for(10, sim_drift_rate_mms=2.0)
        t = 0
        while not p["out3"] and t < 15000:
            p.run_for(10)
            t += 10
        self.assertAlmostEqual(t, 5000, delta=60)
        self.assertFalse(p["out1"])

        p2 = started()
        p2.run_for(20, sim_overload=True)
        self.assertTrue(p2["out4"])
        self.assertFalse(p2["out1"])


if __name__ == "__main__":
    unittest.main()
