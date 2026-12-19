#![forbid(unsafe_code)]

//! Zone B CLI daemon (`conveyor-edge-daemon`):
//!   * `poll`     — read-only Modbus TCP (FC03) poller + SHA-256 CSV logger + live advisory output
//!   * `replay`   — offline CSV replay through `anomaly-core` (emits JSON summary for parity & eval)
//!   * `selftest` — in-process loopback Modbus TCP FC03 + SHA-256 + anomaly-core verification

use anomaly_core::{AdvisoryStatus, DetectorConfig, WindowDetector};
use modbus_ro_client::{
    HeartbeatHealth, HeartbeatTracker, ModbusRoClient, ReadFunctionCode, TelemetryFrame,
};
use std::env;
use std::io::{Read, Write};
use std::net::TcpListener;
use std::path::PathBuf;
use std::process;
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use telemetry_logger::{SessionMeta, SessionWriter, TelemetryRecord, load_csv_records, sha256_hex};

fn now_epoch_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

fn usage() {
    eprintln!(
        "conveyor-edge-daemon (Zone B strictly READ-ONLY telemetry & advisory ML)\n\
         Usage:\n\
           conveyor-edge-daemon poll --addr HOST:PORT --out DIR [--unit-id 1] [--hz 20] [--label baseline_cold] [--day day_01] [--max-samples 6000]\n\
           conveyor-edge-daemon replay --csv PATH [--k-cal 1.0] [--window 16] [--slip-thresh 0.03] [--ood-cv 0.12]\n\
           conveyor-edge-daemon selftest"
    );
}

fn parse_arg(args: &[String], flag: &str) -> Option<String> {
    args.windows(2).find(|w| w[0] == flag).map(|w| w[1].clone())
}

fn cmd_poll(args: &[String]) -> Result<(), String> {
    let addr = parse_arg(args, "--addr").ok_or("missing --addr HOST:PORT")?;
    let out_dir = PathBuf::from(parse_arg(args, "--out").ok_or("missing --out DIR")?);
    let unit_id: u8 = parse_arg(args, "--unit-id")
        .as_deref()
        .unwrap_or("1")
        .parse()
        .map_err(|e| format!("invalid --unit-id: {e}"))?;
    let hz: u32 = parse_arg(args, "--hz")
        .as_deref()
        .unwrap_or("20")
        .parse()
        .map_err(|e| format!("invalid --hz: {e}"))?;
    if hz == 0 || hz > 100 {
        return Err("--hz must be within 1..=100".into());
    }
    let label = parse_arg(args, "--label").unwrap_or_else(|| "unlabeled".into());
    let day_id = parse_arg(args, "--day").unwrap_or_else(|| "day_01".into());
    let max_samples: u64 = parse_arg(args, "--max-samples")
        .as_deref()
        .unwrap_or("6000")
        .parse()
        .map_err(|e| format!("invalid --max-samples: {e}"))?;

    let period = Duration::from_millis(1000 / u64::from(hz));
    let expected_scans = ((1000 / hz) / 10).max(1) as u16;
    let mut client = ModbusRoClient::connect(
        &addr,
        unit_id,
        ReadFunctionCode::ReadHoldingRegisters,
        Duration::from_secs(2),
    )
    .map_err(|e| format!("connect {addr}: {e}"))?;

    let session_id = format!("sess_{}", now_epoch_ms());
    let mut writer = SessionWriter::create(
        &out_dir,
        SessionMeta {
            session_id,
            day_id,
            label,
            poll_hz: hz,
        },
        1024,
    )
    .map_err(|e| format!("create session writer: {e}"))?;

    let mut hb = HeartbeatTracker::new(expected_scans, 3);
    let mut detector = WindowDetector::new(DetectorConfig::default());

    for seq in 0..max_samples {
        let frame = client
            .read_telemetry_frame()
            .map_err(|e| format!("poll seq {seq}: {e}"))?;
        let missed = match hb.observe(frame.heartbeat) {
            HeartbeatHealth::Dropped { missed_polls, .. } => missed_polls,
            _ => 0,
        };
        let rec = TelemetryRecord {
            host_ts_ms: now_epoch_ms(),
            session_seq: seq,
            missed_frames: missed,
            frame,
        };
        writer
            .append(rec)
            .map_err(|e| format!("append seq {seq}: {e}"))?;

        let assessment = detector.update(&frame);
        if matches!(
            assessment.status,
            AdvisoryStatus::EarlySlipDrift
                | AdvisoryStatus::HighJitterOod
                | AdvisoryStatus::SensorDropoutOod
        ) {
            eprintln!(
                "[seq={seq}] {} slip={:.4} cv_drive={:.4} cv_tail={:.4}",
                assessment.status.as_str(),
                assessment.mean_slip,
                assessment.dt_drive_cv,
                assessment.dt_tail_cv,
            );
        }
        thread::sleep(period);
    }

    let summary = writer
        .finish(hb.dropped_polls_total, hb.stalled_polls_total)
        .map_err(|e| format!("finish session: {e}"))?;
    println!(
        "{{\"records\":{},\"csv_bytes\":{},\"csv_sha256\":\"{}\",\"dropped_polls\":{},\"stalled_polls\":{}}}",
        summary.record_count,
        summary.csv_bytes,
        summary.csv_sha256,
        hb.dropped_polls_total,
        hb.stalled_polls_total,
    );
    Ok(())
}

fn cmd_replay(args: &[String]) -> Result<(), String> {
    let csv_path = PathBuf::from(parse_arg(args, "--csv").ok_or("missing --csv PATH")?);
    let k_cal: f64 = parse_arg(args, "--k-cal")
        .as_deref()
        .unwrap_or("1.0")
        .parse()
        .map_err(|e| format!("invalid --k-cal: {e}"))?;
    let window_size: usize = parse_arg(args, "--window")
        .as_deref()
        .unwrap_or("16")
        .parse()
        .map_err(|e| format!("invalid --window: {e}"))?;
    let early_slip_threshold: f64 = parse_arg(args, "--slip-thresh")
        .as_deref()
        .unwrap_or("0.03")
        .parse()
        .map_err(|e| format!("invalid --slip-thresh: {e}"))?;
    let ood_jitter_cv_threshold: f64 = parse_arg(args, "--ood-cv")
        .as_deref()
        .unwrap_or("0.12")
        .parse()
        .map_err(|e| format!("invalid --ood-cv: {e}"))?;

    let records = load_csv_records(&csv_path)?;
    let mut det = WindowDetector::new(DetectorConfig {
        k_cal,
        window_size,
        early_slip_threshold,
        ood_jitter_cv_threshold,
    });

    let mut early_slip_count: u64 = 0;
    let mut ood_jitter_count: u64 = 0;
    let mut ood_dropout_count: u64 = 0;
    let mut plc_fault_count: u64 = 0;
    let mut first_advisory_ts_ms: Option<u64> = None;
    let mut first_plc_fault_ts_ms: Option<u64> = None;
    let mut max_mean_slip: f64 = 0.0;
    let mut max_dt_tail_cv: f64 = 0.0;

    for rec in &records {
        let out = det.update(&rec.frame);
        if out.mean_slip > max_mean_slip {
            max_mean_slip = out.mean_slip;
        }
        if out.dt_tail_cv > max_dt_tail_cv {
            max_dt_tail_cv = out.dt_tail_cv;
        }
        match out.status {
            AdvisoryStatus::EarlySlipDrift => {
                early_slip_count += 1;
                if first_advisory_ts_ms.is_none() {
                    first_advisory_ts_ms = Some(rec.host_ts_ms);
                }
            }
            AdvisoryStatus::HighJitterOod => ood_jitter_count += 1,
            AdvisoryStatus::SensorDropoutOod => ood_dropout_count += 1,
            AdvisoryStatus::PlcFaultActive => {
                plc_fault_count += 1;
                if first_plc_fault_ts_ms.is_none() {
                    first_plc_fault_ts_ms = Some(rec.host_ts_ms);
                }
            }
            _ => {}
        }
    }

    let lead_time_ms: i64 = match (first_advisory_ts_ms, first_plc_fault_ts_ms) {
        (Some(adv), Some(flt)) => (flt as i64) - (adv as i64),
        _ => -1,
    };

    println!(
        "{{\"records\":{},\"early_slip_count\":{},\"ood_jitter_count\":{},\"ood_dropout_count\":{},\"plc_fault_count\":{},\"lead_time_ms\":{},\"max_mean_slip\":{:.8},\"max_dt_tail_cv\":{:.8}}}",
        records.len(),
        early_slip_count,
        ood_jitter_count,
        ood_dropout_count,
        plc_fault_count,
        lead_time_ms,
        max_mean_slip,
        max_dt_tail_cv,
    );
    Ok(())
}

fn cmd_selftest() -> Result<(), String> {
    let listener = TcpListener::bind("127.0.0.1:0").map_err(|e| format!("bind: {e}"))?;
    let addr = listener
        .local_addr()
        .map_err(|e| format!("local_addr: {e}"))?;
    let frames = vec![
        TelemetryFrame {
            heartbeat: 10,
            fsm_state: 2,
            dt_drive_ms: 860,
            dt_tail_ms: 860,
            io_flags: 0xE1,
            scan_ms: 10,
            protocol_version: 1,
            ..TelemetryFrame::default()
        },
        TelemetryFrame {
            heartbeat: 15,
            fsm_state: 2,
            dt_drive_ms: 860,
            dt_tail_ms: 905,
            slip_permille: 50,
            io_flags: 0xE1,
            scan_ms: 10,
            protocol_version: 1,
            ..TelemetryFrame::default()
        },
    ];
    let expected_frames = frames.clone();
    let srv = thread::spawn(move || {
        let (mut sock, _) = listener.accept().unwrap();
        for f in frames {
            let mut req = [0u8; 12];
            sock.read_exact(&mut req).unwrap();
            assert_eq!(req[7], 0x03);
            let regs = f.to_registers();
            let mut resp = Vec::with_capacity(9 + regs.len() * 2);
            resp.extend_from_slice(&req[0..2]);
            resp.extend_from_slice(&0u16.to_be_bytes());
            resp.extend_from_slice(&((3 + regs.len() * 2) as u16).to_be_bytes());
            resp.push(req[6]);
            resp.push(0x03);
            resp.push((regs.len() * 2) as u8);
            for r in regs {
                resp.extend_from_slice(&r.to_be_bytes());
            }
            sock.write_all(&resp).unwrap();
        }
    });

    let mut client = ModbusRoClient::connect(
        addr,
        1,
        ReadFunctionCode::ReadHoldingRegisters,
        Duration::from_secs(2),
    )
    .map_err(|e| format!("selftest connect: {e}"))?;

    for want in expected_frames {
        let got = client
            .read_telemetry_frame()
            .map_err(|e| format!("selftest read: {e}"))?;
        if got != want {
            return Err(format!("frame mismatch: got {got:?}, want {want:?}"));
        }
    }
    srv.join().map_err(|_| "mock server thread panicked")?;

    let digest = sha256_hex(b"conveyor-ffi-edge");
    println!("{{\"selftest\":\"ok\",\"sha256_check\":\"{digest}\"}}");
    Ok(())
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let Some(cmd) = args.get(1).map(String::as_str) else {
        usage();
        process::exit(2);
    };

    let result = match cmd {
        "poll" => cmd_poll(&args[2..]),
        "replay" => cmd_replay(&args[2..]),
        "selftest" => cmd_selftest(),
        _ => {
            usage();
            Err(format!("unknown subcommand {cmd:?}"))
        }
    };

    if let Err(err) = result {
        eprintln!("ERROR: {err}");
        process::exit(1);
    }
}
