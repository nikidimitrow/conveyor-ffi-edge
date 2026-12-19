#!/usr/bin/env python3
"""
Cross-language parity test: verifies that Python reference f64 physics math
(pipeline/features.py) and the compiled Safe Rust binary
(zone_b_edge/target/debug/conveyor-edge-daemon replay) produce identical
classifications, Lead Time, and numerical feature summaries within 1e-6.
"""

import json
import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "pipeline"))

import features  # noqa: E402

CSV_HEADER = (
    "host_ts_ms,session_seq,missed_frames,heartbeat,fsm_state,fault_bitmask,"
    "first_out_fault,drive_pulse_count,tail_pulse_count,dt_drive_ms,"
    "dt_tail_ms,slip_permille,io_flags,scan_ms,protocol_version\n"
)


def write_synthetic_session(path):
    """Write a deterministic scenario testing: normal -> creeping slip ->
    OOD skipped-magnet spike -> hard PLC slip trip (verifies Lead Time > 0)."""
    rows = []
    ts = 1000
    hb = 10
    seq = 0

    def add(fsm_state, fault_mask, first_out, dt_d, dt_t, slip_pm):
        nonlocal ts, hb, seq
        rows.append(
            f"{ts},{seq},0,{hb},{fsm_state},{fault_mask},{first_out},"
            f"{seq},{seq},{dt_d},{dt_t},{slip_pm},225,10,1\n"
        )
        ts += 50  # 20 Hz polling
        hb = (hb + 5) % 65536
        seq += 1

    # 1. Healthy steady run (10 samples)
    for _ in range(10):
        add(2, 0, 0, 860, 860, 0)
    # 2. Gradual creeping mechanical micro-slip ~4.4% (10 samples) -> early advisory!
    for _ in range(10):
        add(2, 0, 0, 860, 900, 44)
    # 3. Single skipped-magnet OOD glitch (dt_tail doubles) -> OOD_HIGH_JITTER!
    add(2, 0, 0, 860, 1720, 500)
    # 4. Hard PLC slip fault trips later (ST_FAULT = 3)
    add(3, 16, 5, 0, 0, 180)

    with open(path, "w", encoding="utf-8") as f:
        f.write(CSV_HEADER)
        f.writelines(rows)


class TestPythonRustParity(unittest.TestCase):

    def test_python_and_rust_replay_match_exactly(self):
        with tempfile.TemporaryDirectory() as td:
            csv_path = os.path.join(td, "parity_session.csv")
            write_synthetic_session(csv_path)

            py_out = features.replay_csv(
                csv_path, k_cal=1.0, window_size=4,
                early_slip_threshold=0.03, ood_jitter_cv_threshold=0.12,
            )

            cmd = [
                "cargo", "run", "--quiet",
                "--manifest-path", os.path.join(ROOT, "zone_b_edge", "Cargo.toml"),
                "--bin", "conveyor-edge-daemon", "--",
                "replay", "--csv", csv_path,
                "--k-cal", "1.0", "--window", "4",
                "--slip-thresh", "0.03", "--ood-cv", "0.12",
            ]
            proc = subprocess.run(cmd, capture_output=True, text=True, check=True)
            rs_out = json.loads(proc.stdout.strip())

            for key in ("records", "early_slip_count", "ood_jitter_count",
                        "ood_dropout_count", "plc_fault_count", "lead_time_ms"):
                self.assertEqual(py_out[key], rs_out[key], f"mismatch on {key}: py={py_out} rs={rs_out}")

            self.assertAlmostEqual(py_out["max_mean_slip"], rs_out["max_mean_slip"], delta=1e-6)
            self.assertAlmostEqual(py_out["max_dt_tail_cv"], rs_out["max_dt_tail_cv"], delta=1e-6)
            self.assertGreater(py_out["early_slip_count"], 0)
            self.assertGreater(py_out["ood_jitter_count"], 0)
            self.assertGreater(py_out["lead_time_ms"], 0)


if __name__ == "__main__":
    unittest.main()
