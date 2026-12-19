#![forbid(unsafe_code)]

//! Physics-grounded, deterministic, zero-dependency advisory anomaly & OOD
//! detector for Zone B (`<1 ms` per frame, `f64`/`f32` parity verified in CI).
//!
//! Strictly ADVISORY: outputs early warnings for operators and dashboards;
//! never commands or overrides Zone A PLC safety interlocks.
//!
//! Physical equations (from on-PLC Hall inter-pulse periods `dt_drive_ms`, `dt_tail_ms`):
//!   * Angular speed ratio: `omega_tail / omega_drive = dt_drive_ms / dt_tail_ms`
//!   * Instantaneous micro-slip: `s(t) = 1.0 - (dt_drive_ms / (k_cal * dt_tail_ms))`
//!   * Inter-pulse jitter: coefficient of variation `std(dt) / mean(dt)` over rolling window `W`.
//!
//! Separating mechanical degradation from sensor OOD:
//!   * Gradual tension loss / creeping load raises `mean_slip` (e.g. 3–8%) while
//!     `dt` jitter stays low -> `EarlySlipDrift` (advisory lead time before 15% PLC trip).
//!   * Loose magnet, missed Hall pulse, or wiring glitch causes `dt == 0` or spikes
//!     in `dt` coefficient of variation -> `SensorDropoutOod` / `HighJitterOod`.

use modbus_ro_client::TelemetryFrame;
use std::collections::VecDeque;

/// Advisory-only detector classification (never drives actuators).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdvisoryStatus {
    Idle,
    Warmup,
    Normal,
    EarlySlipDrift,
    HighJitterOod,
    SensorDropoutOod,
    PlcFaultActive,
}

impl AdvisoryStatus {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "IDLE",
            Self::Warmup => "WARMUP",
            Self::Normal => "NORMAL",
            Self::EarlySlipDrift => "ADVISORY_EARLY_SLIP_DRIFT",
            Self::HighJitterOod => "OOD_HIGH_JITTER",
            Self::SensorDropoutOod => "OOD_SENSOR_DROPOUT",
            Self::PlcFaultActive => "PLC_FAULT_ACTIVE",
        }
    }
}

/// Detector thresholds.
///
/// NOTE (`v0.1` pre-Gate-0): `Default::default()` values are **uncalibrated
/// placeholders** for offline feature/parity testing only. Real `k_cal` and
/// thresholds MUST be fitted via Leave-One-Day-Out validation on physical
/// bench recordings after Gate 0 (`v0.2`).
#[derive(Debug, Clone, Copy)]
pub struct DetectorConfig {
    /// Calibrated drum ratio `k_cal = sum(N8) / sum(N7)` at zero slip.
    pub k_cal: f64,
    /// Rolling window size in telemetry samples.
    pub window_size: usize,
    /// Advisory micro-slip threshold (placeholder 0.03 = 3%; tune in v0.2).
    pub early_slip_threshold: f64,
    /// Inter-pulse jitter CV threshold distinguishing OOD sensor glitches from smooth slip.
    pub ood_jitter_cv_threshold: f64,
}

impl Default for DetectorConfig {
    fn default() -> Self {
        Self {
            k_cal: 1.0,
            window_size: 16,
            early_slip_threshold: 0.03,
            ood_jitter_cv_threshold: 0.12,
        }
    }
}

/// Extracted physics features + advisory classification for one telemetry frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdvisoryAssessment {
    pub status: AdvisoryStatus,
    pub mean_slip: f64,
    pub dt_drive_cv: f64,
    pub dt_tail_cv: f64,
}

/// Reference `f64` micro-slip from on-PLC inter-pulse periods (`dt_drive_ms`, `dt_tail_ms`).
pub fn instantaneous_slip_f64(dt_drive_ms: u16, dt_tail_ms: u16, k_cal: f64) -> Option<f64> {
    if dt_drive_ms == 0 || dt_tail_ms == 0 || k_cal <= 0.0 {
        return None;
    }
    Some(1.0 - (f64::from(dt_drive_ms) / (k_cal * f64::from(dt_tail_ms))))
}

/// Fast-path `f32` micro-slip (checked in CI for parity with `f64`).
pub fn instantaneous_slip_f32(dt_drive_ms: u16, dt_tail_ms: u16, k_cal: f32) -> Option<f32> {
    if dt_drive_ms == 0 || dt_tail_ms == 0 || k_cal <= 0.0 {
        return None;
    }
    Some(1.0_f32 - (f32::from(dt_drive_ms) / (k_cal * f32::from(dt_tail_ms))))
}

/// Population coefficient of variation `std / mean` in `f64`.
pub fn cv_f64(values: &[f64]) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    let n = values.len() as f64;
    let mean = values.iter().sum::<f64>() / n;
    if mean.abs() < 1e-12 {
        return 0.0;
    }
    let var = values.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / n;
    var.sqrt() / mean.abs()
}

/// Population coefficient of variation `std / mean` in `f32`.
pub fn cv_f32(values: &[f32]) -> f32 {
    if values.is_empty() {
        return 0.0;
    }
    let n = values.len() as f32;
    let mean = values.iter().sum::<f32>() / n;
    if mean.abs() < 1e-7 {
        return 0.0;
    }
    let var = values.iter().map(|v| (v - mean) * (v - mean)).sum::<f32>() / n;
    var.sqrt() / mean.abs()
}

/// Stateful streaming advisory detector over consecutive `TelemetryFrame`s.
pub struct WindowDetector {
    cfg: DetectorConfig,
    slips: VecDeque<f64>,
    dt_drives: VecDeque<f64>,
    dt_tails: VecDeque<f64>,
    seen_running_pulses: bool,
}

impl WindowDetector {
    pub fn new(cfg: DetectorConfig) -> Self {
        let w = cfg.window_size.max(2);
        Self {
            cfg: DetectorConfig {
                window_size: w,
                ..cfg
            },
            slips: VecDeque::with_capacity(w),
            dt_drives: VecDeque::with_capacity(w),
            dt_tails: VecDeque::with_capacity(w),
            seen_running_pulses: false,
        }
    }

    pub fn reset(&mut self) {
        self.slips.clear();
        self.dt_drives.clear();
        self.dt_tails.clear();
        self.seen_running_pulses = false;
    }

    pub fn update(&mut self, frame: &TelemetryFrame) -> AdvisoryAssessment {
        // FSM state 3 = FAULT (0=IDLE, 1=PRESTART, 2=RUNNING, 3=FAULT), or any fault bit
        if frame.fsm_state == 3 || frame.fault_bitmask != 0 {
            self.reset();
            return AdvisoryAssessment {
                status: AdvisoryStatus::PlcFaultActive,
                mean_slip: f64::from(frame.slip_permille) / 1000.0,
                dt_drive_cv: 0.0,
                dt_tail_cv: 0.0,
            };
        }

        // Only evaluate physics while FSM is in steady RUNNING (state == 2)
        if frame.fsm_state != 2 {
            self.reset();
            return AdvisoryAssessment {
                status: AdvisoryStatus::Idle,
                mean_slip: 0.0,
                dt_drive_cv: 0.0,
                dt_tail_cv: 0.0,
            };
        }

        let Some(slip) =
            instantaneous_slip_f64(frame.dt_drive_ms, frame.dt_tail_ms, self.cfg.k_cal)
        else {
            let status = if self.seen_running_pulses {
                AdvisoryStatus::SensorDropoutOod
            } else {
                AdvisoryStatus::Warmup
            };
            return AdvisoryAssessment {
                status,
                mean_slip: 0.0,
                dt_drive_cv: 0.0,
                dt_tail_cv: 0.0,
            };
        };

        self.seen_running_pulses = true;
        if self.slips.len() == self.cfg.window_size {
            self.slips.pop_front();
            self.dt_drives.pop_front();
            self.dt_tails.pop_front();
        }
        self.slips.push_back(slip);
        self.dt_drives.push_back(f64::from(frame.dt_drive_ms));
        self.dt_tails.push_back(f64::from(frame.dt_tail_ms));

        if self.slips.len() < self.cfg.window_size {
            return AdvisoryAssessment {
                status: AdvisoryStatus::Warmup,
                mean_slip: slip,
                dt_drive_cv: 0.0,
                dt_tail_cv: 0.0,
            };
        }

        let mean_slip = self.slips.iter().sum::<f64>() / (self.slips.len() as f64);
        let d_slice: Vec<f64> = self.dt_drives.iter().copied().collect();
        let t_slice: Vec<f64> = self.dt_tails.iter().copied().collect();
        let dt_drive_cv = cv_f64(&d_slice);
        let dt_tail_cv = cv_f64(&t_slice);

        let status = if dt_drive_cv > self.cfg.ood_jitter_cv_threshold
            || dt_tail_cv > self.cfg.ood_jitter_cv_threshold
        {
            AdvisoryStatus::HighJitterOod
        } else if mean_slip >= self.cfg.early_slip_threshold {
            AdvisoryStatus::EarlySlipDrift
        } else {
            AdvisoryStatus::Normal
        };

        AdvisoryAssessment {
            status,
            mean_slip,
            dt_drive_cv,
            dt_tail_cv,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn running_frame(dt_drive_ms: u16, dt_tail_ms: u16) -> TelemetryFrame {
        TelemetryFrame {
            fsm_state: 2,
            dt_drive_ms,
            dt_tail_ms,
            scan_ms: 10,
            protocol_version: 1,
            ..TelemetryFrame::default()
        }
    }

    #[test]
    fn f64_and_f32_slip_and_cv_parity() {
        let pairs = [(860u16, 860u16), (860, 900), (500, 580), (420, 400)];
        for (d, t) in pairs {
            let s64 = instantaneous_slip_f64(d, t, 1.0).unwrap();
            let s32 = instantaneous_slip_f32(d, t, 1.0_f32).unwrap();
            assert!((s64 - f64::from(s32)).abs() < 1e-6);
        }
        let d64 = [860.0_f64, 862.0, 858.0, 861.0, 859.0];
        let d32 = [860.0_f32, 862.0, 858.0, 861.0, 859.0];
        assert!((cv_f64(&d64) - f64::from(cv_f32(&d32))).abs() < 1e-5);
    }

    #[test]
    fn detects_early_micro_slip_before_hard_plc_trip() {
        let mut det = WindowDetector::new(DetectorConfig {
            window_size: 4,
            early_slip_threshold: 0.03,
            ..DetectorConfig::default()
        });
        // Normal zero slip
        for _ in 0..4 {
            det.update(&running_frame(860, 860));
        }
        assert_eq!(
            det.update(&running_frame(860, 860)).status,
            AdvisoryStatus::Normal
        );

        // Gradual 4.4% mechanical micro-slip (well below 15% hard PLC alarm!)
        let mut last = det.update(&running_frame(860, 900));
        for _ in 0..4 {
            last = det.update(&running_frame(860, 900));
        }
        assert_eq!(last.status, AdvisoryStatus::EarlySlipDrift);
        assert!(last.mean_slip > 0.04 && last.mean_slip < 0.05);
    }

    #[test]
    fn separates_missed_magnet_ood_from_mechanical_slip() {
        let mut det = WindowDetector::new(DetectorConfig {
            window_size: 4,
            ood_jitter_cv_threshold: 0.12,
            ..DetectorConfig::default()
        });
        // Normal periods followed by a doubled inter-pulse period (skipped magnet pulse)
        det.update(&running_frame(860, 860));
        det.update(&running_frame(860, 860));
        det.update(&running_frame(860, 860));
        let out = det.update(&running_frame(860, 1720));
        assert_eq!(out.status, AdvisoryStatus::HighJitterOod);
        assert!(out.dt_tail_cv > 0.12);
    }

    #[test]
    fn detects_sensor_dropout_ood_after_running() {
        let mut det = WindowDetector::new(DetectorConfig {
            window_size: 4,
            ..DetectorConfig::default()
        });
        det.update(&running_frame(860, 860));
        let out = det.update(&running_frame(860, 0));
        assert_eq!(out.status, AdvisoryStatus::SensorDropoutOod);
    }
}
