#!/usr/bin/env python3
"""
Single-fault safety tests for sim/models/power_circuit_model.py.
"""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "sim", "models"))

from power_circuit_model import FAULTS, PowerCircuit  # noqa: E402


class TestPowerCircuitSafety(unittest.TestCase):

    def test_sw_only_fails_when_plc_hung(self):
        c = PowerCircuit("sw_only", fault="plc_hung")
        motor, _ = c.scan(rope_pulled=True, out1=True, out2=True)
        self.assertTrue(motor, "Baseline SW-only rope cannot stop motor when PLC hangs")

    def test_level1_stops_motor_when_plc_hung_or_rel2_open(self):
        for fault in ("plc_hung", "opta_out2_stuck_off", "rel2_coil_open", "rel1_no2_welded", "rope_cable_cut"):
            c = PowerCircuit("level1_nc", fault=fault)
            motor, _ = c.scan(rope_pulled=True, out1=True, out2=False)
            self.assertFalse(motor, f"Level 1 failed to stop motor under {fault}")

    def test_level2_stops_motor_under_every_single_fault(self):
        for fault in FAULTS:
            c = PowerCircuit("level2_sr", fault=fault)
            # Arm safety relay cleanly (rising + falling edge on safety_reset)
            c.scan(rope_pulled=False, out1=False, out2=False, safety_reset=False)
            c.scan(rope_pulled=False, out1=False, out2=False, safety_reset=True)
            c.scan(rope_pulled=False, out1=False, out2=False, safety_reset=False)
            # Pull rope -> motor MUST be de-energized for every single fault!
            motor, i3 = c.scan(rope_pulled=True, out1=True, out2=False)
            self.assertFalse(motor, f"Level 2 failed to stop motor under fault={fault}")
            self.assertFalse(i3, f"Level 2 I3 diagnostic stayed TRUE under fault={fault}")

    def test_level2_detects_shorted_channel_and_locks_out_restart(self):
        c = PowerCircuit("level2_sr", fault="short_ch1")
        c.scan(False, False, False, safety_reset=False)
        c.scan(False, False, False, safety_reset=True)
        c.scan(False, False, False, safety_reset=False)
        # Pull rope -> ch2 opens while ch1 is shorted -> discrepancy locks relay
        motor, _ = c.scan(True, True, False)
        self.assertFalse(motor)
        # Release rope and try to reset -> stays locked out!
        c.scan(False, False, False, safety_reset=True)
        motor, _ = c.scan(False, True, False, safety_reset=False)
        self.assertFalse(motor)


if __name__ == "__main__":
    unittest.main()
