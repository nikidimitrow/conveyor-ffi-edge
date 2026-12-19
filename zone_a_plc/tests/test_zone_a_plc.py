#!/usr/bin/env python3
"""
Scenario & safety-invariant tests for Zone A IEC 61131-3 ST programs:
  * zone_a_plc/src/conveyor_fsm.st (+ slip_monitor.st)
  * zone_a_plc/src/conveyor_estop.st
"""

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import st_check  # noqa: E402

SLIP_ST = os.path.join(ROOT, "zone_a_plc", "src", "slip_monitor.st")
FSM_ST = os.path.join(ROOT, "zone_a_plc", "src", "conveyor_fsm.st")
ESTOP_ST = os.path.join(ROOT, "zone_a_plc", "src", "conveyor_estop.st")


def make_fsm():
    ast = st_check.load([SLIP_ST, FSM_ST])
    return st_check.Simulator(ast, program="conveyor_fsm")


def pulse_input(sim, name, ms=40):
    sim.run_for(ms, **{name: True})
    sim.run_for(20, **{name: False})
    return sim


class TestZoneAFsm(unittest.TestCase):

    def test_strict_lint_zero_warnings(self):
        ast = st_check.load([SLIP_ST, FSM_ST])
        rep = st_check.lint(ast, ("reset_btn", "manual_mode", "maint_mode"))
        self.assertEqual(rep.count("ERROR") + rep.count("WARNING"), 0, rep.text())

    def test_power_up_idle_and_stuck_start_rejected(self):
        sim = make_fsm()
        sim.run_for(200, start_in1=True)
        self.assertEqual(sim["mb_fsm_state"], 0)  # IDLE
        self.assertFalse(sim["out1"])
        self.assertEqual(sim["mb_protocol_version"], 1)
        self.assertEqual(sim["mb_scan_ms"], 10)
        self.assertEqual(sim["mb_heartbeat"], 20)

    def test_prestart_5s_then_running_and_stop(self):
        sim = make_fsm()
        sim.run_for(50)
        pulse_input(sim, "start_in1")
        self.assertEqual(sim["mb_fsm_state"], 1)  # PRESTART
        self.assertTrue(sim["out1"])
        self.assertTrue(bool(sim["mb_io_flags"] & 16))  # PRESTART_ACTIVE

        sim.run_for(4800)
        self.assertEqual(sim["mb_fsm_state"], 1)
        sim.run_for(300)
        self.assertEqual(sim["mb_fsm_state"], 2)  # RUNNING
        self.assertFalse(bool(sim["mb_io_flags"] & 16))

        pulse_input(sim, "stop_in2")
        self.assertEqual(sim["mb_fsm_state"], 0)  # IDLE
        self.assertFalse(sim["out1"])

    def test_first_out_fault_capture_and_no_auto_restart(self):
        sim = make_fsm()
        sim.run_for(50)
        pulse_input(sim, "start_in1")
        sim.run_for(5200)
        self.assertEqual(sim["mb_fsm_state"], 2)

        # Overload trips first (first_out = 4)
        sim.scan(overload_in6=False)
        self.assertEqual(sim["mb_fsm_state"], 4)  # FAULT
        self.assertFalse(sim["out1"])
        self.assertTrue(sim["out4"])
        self.assertEqual(sim["mb_first_out_fault"], 4)
        self.assertEqual(sim["mb_fault_bitmask"], 8)

        # Cascading E-stop occurs afterwards: bit 0 sets, but first_out stays 4!
        sim.scan(estop_in3=False)
        self.assertEqual(sim["mb_first_out_fault"], 4)
        self.assertEqual(sim["mb_fault_bitmask"], 9)

        # Holding RESET while faults active cannot clear latches
        sim.run_for(50, reset_btn=True)
        self.assertEqual(sim["mb_fsm_state"], 4)

        # Clear inputs while RESET is still held -> must NOT clear without fresh rising edge
        sim.run_for(50, overload_in6=True, estop_in3=True, reset_btn=True)
        self.assertEqual(sim["mb_fsm_state"], 4)

        # Release and press RESET freshly -> returns to IDLE, never auto-starts
        sim.scan(reset_btn=False)
        sim.scan(reset_btn=True)
        sim.scan(reset_btn=False)
        self.assertEqual(sim["mb_fsm_state"], 0)
        self.assertEqual(sim["mb_first_out_fault"], 0)
        self.assertEqual(sim["mb_fault_bitmask"], 0)
        self.assertFalse(sim["out1"])

    def test_manual_jog_and_maintenance_lockout(self):
        sim = make_fsm()
        sim.run_for(50)
        # Maintenance locks out start
        sim.run_for(50, maint_mode=True, start_in1=True)
        self.assertEqual(sim["mb_fsm_state"], 5)  # MAINTENANCE
        self.assertFalse(sim["out1"])
        sim.run_for(30, maint_mode=False, start_in1=False)
        self.assertEqual(sim["mb_fsm_state"], 0)

        # Manual jog runs only while start_in1 is held
        sim.run_for(40, manual_mode=True, start_in1=True)
        self.assertEqual(sim["mb_fsm_state"], 3)  # MANUAL
        self.assertTrue(sim["out1"])
        sim.run_for(20, manual_mode=True, start_in1=False)
        self.assertEqual(sim["mb_fsm_state"], 0)
        self.assertFalse(sim["out1"])

    def test_on_plc_hall_pulse_period_measurement(self):
        sim = make_fsm()
        sim.run_for(50)
        pulse_input(sim, "start_in1")
        sim.run_for(5100)
        self.assertEqual(sim["mb_fsm_state"], 2)

        # Feed 500 ms period on I7 (drive) and 600 ms period on I8 (tail)
        for step in range(250):  # 2.5 s at 10 ms/scan
            h7 = (step % 50) < 15
            h8 = (step % 60) < 15
            sim.scan(hall_drive_in7=h7, hall_tail_in8=h8)

        self.assertGreaterEqual(sim["mb_drive_pulse_count"], 4)
        self.assertGreaterEqual(sim["mb_tail_pulse_count"], 3)
        self.assertEqual(sim["mb_dt_drive_ms"], 500)
        self.assertEqual(sim["mb_dt_tail_ms"], 600)

        # Stopping clears inter-pulse dt registers to 0
        pulse_input(sim, "stop_in2")
        self.assertEqual(sim["mb_dt_drive_ms"], 0)
        self.assertEqual(sim["mb_dt_tail_ms"], 0)


class TestZoneAEstop(unittest.TestCase):

    def test_estop_strict_lint_and_nc_broken_wire(self):
        ast = st_check.load(ESTOP_ST)
        rep = st_check.lint(ast, ("reset_btn",))
        self.assertEqual(rep.count("ERROR") + rep.count("WARNING"), 0, rep.text())

        sim = st_check.Simulator(ast, program="conveyor_estop")
        sim.run_for(50)
        pulse_input(sim, "start_in1")
        self.assertTrue(sim["out1"])

        # Broken wire on I3 (NC drops FALSE) immediately trips out2 and kills out1
        sim.scan(estop_in3=False)
        self.assertFalse(sim["out1"])
        self.assertTrue(sim["out2"])


if __name__ == "__main__":
    unittest.main()
