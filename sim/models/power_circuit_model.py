#!/usr/bin/env python3
"""
power_circuit_model.py - Boolean single-fault safety model of the conveyor
motor power circuit (110 V AC from TC-100 to RD-09 geared motor).

Evaluates whether the motor receives AC power under single-point hardware or
PLC faults across three emergency-stop architectures (EN ISO 13849-1):
  * "sw_only"   - Current bench baseline: rope is only a PLC input (I3);
                  stopping relies entirely on the PLC energizing REL2.
  * "level1_nc" - Single-channel positive-opening NC rope contact directly in
                  series with the 110 V motor phase + separate NC diagnostic
                  contact to I3.
  * "level2_sr" - Dual-channel NC rope wired into a dedicated 24 V DC safety
                  relay with monitored manual restart (rising + falling edge)
                  and cross-channel discrepancy lockout; dual series output
                  contacts cut the motor phase.

Only the Python standard library is used.
"""

VARIANTS = ("sw_only", "level1_nc", "level2_sr")

FAULTS = (
    None,
    "plc_hung",            # PLC frozen with out1=TRUE, out2..out4=FALSE
    "opta_out2_stuck_off", # Opta Q2 relay output fails to close
    "loss_of_12v",         # 12 V DC control rail lost (all 12 V relays drop)
    "rel2_coil_open",      # Broken wire to REL2 coil
    "rel1_no2_welded",     # Welded NO2 contact on REL1
    "short_ch1",           # Short bridging rope contact channel 1
    "short_ch2",           # Short bridging rope contact channel 2
    "rope_cable_cut",      # Complete severing of emergency rope cable
)


class SafetyRelay:
    """Dual-channel safety relay with monitored manual restart and
    cross-channel fault lockout (Pilz PNOZ / Phoenix PSR class behaviour)."""

    def __init__(self):
        self.out = False
        self.locked = False
        self._reset_prev = False
        self._armed = False

    def scan(self, ch1, ch2, reset_btn, powered=True):
        if not powered:
            self.out = False
            self._armed = False
            self._reset_prev = reset_btn
            return self.out
        both = ch1 and ch2
        if not ch1 and not ch2:
            self.locked = False
        elif ch1 != ch2:
            self.locked = True
        if not both or self.locked:
            self.out = False
            self._armed = False
        else:
            if reset_btn and not self._reset_prev:
                self._armed = True
            if self._armed and not reset_btn and self._reset_prev:
                self.out = True
                self._armed = False
        self._reset_prev = reset_btn
        return self.out


class PowerCircuit:
    """AC motor path: Supply -> [E-stop hardware] -> REL1 NO2 -> REL2..4 NC -> RD-09."""

    def __init__(self, variant, fault=None):
        if variant not in VARIANTS:
            raise ValueError(variant)
        if fault not in FAULTS:
            raise ValueError(fault)
        self.variant = variant
        self.fault = fault
        self.safety = SafetyRelay()

    def scan(self, rope_pulled, out1, out2, out3=False, out4=False, safety_reset=False):
        """Evaluate one scan. Returns (motor_powered, i3_nc_diagnostic)."""
        f = self.fault
        v12 = f != "loss_of_12v"
        if f == "plc_hung":
            out1, out2, out3, out4 = True, False, False, False
        if f == "opta_out2_stuck_off":
            out2 = False

        rel1 = v12 and out1
        rel2 = v12 and out2 and f != "rel2_coil_open"
        rel3 = v12 and out3
        rel4 = v12 and out4

        cable_ok = f != "rope_cable_cut"
        ch1 = cable_ok and (not rope_pulled or f == "short_ch1")
        ch2 = cable_ok and (not rope_pulled or f == "short_ch2")

        rel1_no2 = rel1 or f == "rel1_no2_welded"
        stop_contacts = (not rel2) and (not rel3) and (not rel4)

        if self.variant == "sw_only":
            upstream_estop_closed = True
            i3 = ch2 and v12
        elif self.variant == "level1_nc":
            upstream_estop_closed = ch1
            i3 = ch2 and v12
        else:
            upstream_estop_closed = self.safety.scan(ch1, ch2, safety_reset)
            i3 = upstream_estop_closed

        motor_powered = upstream_estop_closed and rel1_no2 and stop_contacts
        return motor_powered, i3
