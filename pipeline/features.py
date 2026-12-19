#!/usr/bin/env python3
"""
features.py - reference f64 physics feature extraction and advisory window
evaluation mirroring zone_b_edge/crates/anomaly-core.

Used for:
  1. Cross-language f64 <-> Rust numerical parity tests in CI
     (pipeline/tests/test_features_parity.py);
  2. Post-Gate-0 Leave-One-Day-Out (LODO) evaluation and Lead-Time analysis
     once real physical sessions are captured on the conveyor bench.

Only the Python standard library is used.
"""

from collections import deque
import csv
import math


def instantaneous_slip(dt_drive_ms, dt_tail_ms, k_cal=1.0):
    """Micro-slip s(t) = 1 - dt_drive_ms / (k_cal * dt_tail_ms)."""
    if dt_drive_ms <= 0 or dt_tail_ms <= 0 or k_cal <= 0.0:
        return None
    return 1.0 - (float(dt_drive_ms) / (float(k_cal) * float(dt_tail_ms)))


def coeff_of_variation(values):
    """Population std / |mean|."""
    if not values:
        return 0.0
    n = float(len(values))
    mean = sum(values) / n
    if abs(mean) < 1e-12:
        return 0.0
    var = sum((v - mean) ** 2 for v in values) / n
    return math.sqrt(var) / abs(mean)


def replay_csv(csv_path, k_cal=1.0, window_size=16, early_slip_threshold=0.03,
               ood_jitter_cv_threshold=0.12):
    """Replay a Zone B telemetry CSV and compute summary metrics + Lead Time."""
    slips = deque(maxlen=max(2, window_size))
    dt_drives = deque(maxlen=max(2, window_size))
    dt_tails = deque(maxlen=max(2, window_size))
    seen_running = False

    counts = {
        "records": 0,
        "early_slip_count": 0,
        "ood_jitter_count": 0,
        "ood_dropout_count": 0,
        "plc_fault_count": 0,
    }
    first_advisory_ts = None
    first_plc_fault_ts = None
    max_mean_slip = 0.0
    max_dt_tail_cv = 0.0

    with open(csv_path, encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            counts["records"] += 1
            ts = int(row["host_ts_ms"])
            fsm_state = int(row["fsm_state"])
            fault_mask = int(row["fault_bitmask"])
            dt_drive = int(row["dt_drive_ms"])
            dt_tail = int(row["dt_tail_ms"])
            slip_permille = int(row["slip_permille"])

            if fsm_state == 3 or fault_mask != 0:
                slips.clear()
                dt_drives.clear()
                dt_tails.clear()
                seen_running = False
                counts["plc_fault_count"] += 1
                if first_plc_fault_ts is None:
                    first_plc_fault_ts = ts
                if slip_permille / 1000.0 > max_mean_slip:
                    max_mean_slip = slip_permille / 1000.0
                continue

            if fsm_state != 2:
                slips.clear()
                dt_drives.clear()
                dt_tails.clear()
                seen_running = False
                continue

            s = instantaneous_slip(dt_drive, dt_tail, k_cal)
            if s is None:
                if seen_running:
                    counts["ood_dropout_count"] += 1
                continue

            seen_running = True
            slips.append(s)
            dt_drives.append(float(dt_drive))
            dt_tails.append(float(dt_tail))
            if len(slips) < max(2, window_size):
                if s > max_mean_slip:
                    max_mean_slip = s
                continue

            mean_slip = sum(slips) / float(len(slips))
            cv_d = coeff_of_variation(list(dt_drives))
            cv_t = coeff_of_variation(list(dt_tails))
            if mean_slip > max_mean_slip:
                max_mean_slip = mean_slip
            if cv_t > max_dt_tail_cv:
                max_dt_tail_cv = cv_t

            if cv_d > ood_jitter_cv_threshold or cv_t > ood_jitter_cv_threshold:
                counts["ood_jitter_count"] += 1
            elif mean_slip >= early_slip_threshold:
                counts["early_slip_count"] += 1
                if first_advisory_ts is None:
                    first_advisory_ts = ts

    lead_time_ms = (
        first_plc_fault_ts - first_advisory_ts
        if first_advisory_ts is not None and first_plc_fault_ts is not None
        else -1
    )
    return {
        **counts,
        "lead_time_ms": lead_time_ms,
        "max_mean_slip": max_mean_slip,
        "max_dt_tail_cv": max_dt_tail_cv,
    }
