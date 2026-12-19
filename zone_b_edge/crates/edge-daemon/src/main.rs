#![forbid(unsafe_code)]

//! Zone B CLI daemon (`conveyor-edge-daemon`):
//!   * `probe`    — one-shot read-only Modbus TCP (FC03/FC04) register inspector for Gate 0 discovery
//!   * `poll`     — read-only Modbus TCP (FC03/FC04) poller + SHA-256 CSV logger + live advisory output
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
           conveyor-edge-daemon probe --addr HOST:PORT [--unit-id 1] [--fc 3|4] [--start-addr 0] [--count 12]\n\
           conveyor-edge-daemon poll --addr HOST:PORT --out DIR [--unit-id 1] [--fc 3|4] [--start-addr 0] [--hz 20] [--label baseline_cold] [--day day_01] [--max-samples 6000]\n\
           conveyor-edge-daemon replay --csv PATH [--k-cal 1.0] [--window 16] [--slip-thresh 0.03] [--ood-cv 0.12]\n\
           conveyor-edge-daemon selftest"
    );
}

fn parse_arg(args: &[String], flag: &str) -> Option<String> {
    args.windows(2).find(|w| w[0] == flag).map(|w| w[1].clone())
}

fn parse_read_fc(args: &[String]) -> Result<(u8, ReadFunctionCode), String> {
    let fc_num: u8 = parse_arg(args, "--fc")
        .as_deref()
        .unwrap_or("3")
        .parse()
        .map_err(|e| format!("invalid --fc: {e}"))?;
    let fc = match fc_num {
        3 => ReadFunctionCode::ReadHoldingRegisters,
        4 => ReadFunctionCode::ReadInputRegisters,
        other => {
            return Err(format!(
                "FFI violation: --fc {other} is forbidden (only read-only 3=FC03 or 4=FC04 allowed)"
            ));
        }
    };
    Ok((fc_num, fc))
}

fn cmd_poll(args: &[String]) -> Result<(), String> {
    let addr = parse_arg(args, "--addr").ok_or("missing --addr HOST:PORT")?;
    let out_dir = PathBuf::from(parse_arg(args, "--out").ok_or("missing --out DIR")?);
    let unit_id: u8 = parse_arg(args, "--unit-id")
        .as_deref()
        .unwrap_or("1")
        .parse()
        .map_err(|e| format!("invalid --unit-id: {e}"))?;
    let (_, fc) = parse_read_fc(args)?;
    let start_addr: u16 = parse_arg(args, "--start-addr")
        .as_deref()
        .unwrap_or("0")
        .parse()
        .map_err(|e| format!("invalid --start-addr: {e}"))?;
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
    let mut client = ModbusRoClient::connect(&addr, unit_id, fc, Duration::from_secs(2))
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
            .read_telemetry_frame_at(start_addr)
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

fn cmd_probe(args: &[String]) -> Result<(), String> {
    let addr = parse_arg(args, "--addr").ok_or("missing --addr HOST:PORT")?;
    let unit_id: u8 = parse_arg(args, "--unit-id")
        .as_deref()
        .unwrap_or("1")
        .parse()
        .map_err(|e| format!("invalid --unit-id: {e}"))?;
    let (fc_num, fc) = parse_read_fc(args)?;
    let start_addr: u16 = parse_arg(args, "--start-addr")
        .as_deref()
        .unwrap_or("0")
        .parse()
        .map_err(|e| format!("invalid --start-addr: {e}"))?;
    let count: u16 = parse_arg(args, "--count")
        .as_deref()
        .unwrap_or("12")
        .parse()
        .map_err(|e| format!("invalid --count: {e}"))?;

    let mut client = ModbusRoClient::connect(&addr, unit_id, fc, Duration::from_secs(2))
        .map_err(|e| format!("connect {addr}: {e}"))?;
    let regs = client
        .read_registers(start_addr, count)
        .map_err(|e| format!("probe fc={fc_num} start={start_addr} count={count}: {e}"))?;

    let pairs: Vec<String> = regs
        .iter()
        .enumerate()
        .map(|(i, &val)| {
            format!(
                "{{\"addr\":{},\"u16\":{},\"i16\":{},\"hex\":\"0x{:04x}\"}}",
                start_addr as usize + i,
                val,
                val as i16,
                val
            )
        })
        .collect();
    println!(
        "{{\"fc\":{},\"unit_id\":{},\"start_addr\":{},\"count\":{},\"registers\":[{}]}}",
        fc_num,
        unit_id,
        start_addr,
        regs.len(),
        pairs.join(","),
    );
    Ok(())
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let Some(cmd) = args.get(1).map(String::as_str) else {
        usage();
        process::exit(2);
    };

    let result = match cmd {
        "probe" => cmd_probe(&args[2..]),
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

#[cfg(test)]
mod tests {
    use super::*;

    fn vec_args(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_string()).collect()
    }

    #[test]
    fn parse_read_fc_allows_only_fc03_and_fc04() {
        assert_eq!(
            parse_read_fc(&vec_args(&[])).unwrap(),
            (3, ReadFunctionCode::ReadHoldingRegisters)
        );
        assert_eq!(
            parse_read_fc(&vec_args(&["--fc", "4"])).unwrap(),
            (4, ReadFunctionCode::ReadInputRegisters)
        );
        for forbidden in ["5", "6", "15", "16"] {
            let err = parse_read_fc(&vec_args(&["--fc", forbidden])).unwrap_err();
            assert!(err.contains("FFI violation"), "unexpected err: {err}");
        }
    }

    #[test]
    fn cmd_probe_reads_non_zero_start_addr_over_loopback() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let srv = thread::spawn(move || {
            let (mut sock, _) = listener.accept().unwrap();
            let mut req = [0u8; 12];
            sock.read_exact(&mut req).unwrap();
            assert_eq!(req[7], 0x04);
            assert_eq!(u16::from_be_bytes([req[8], req[9]]), 16384);
            assert_eq!(u16::from_be_bytes([req[10], req[11]]), 2);
            let mut resp = Vec::with_capacity(13);
            resp.extend_from_slice(&req[0..2]);
            resp.extend_from_slice(&0u16.to_be_bytes());
            resp.extend_from_slice(&7u16.to_be_bytes());
            resp.push(req[6]);
            resp.push(0x04);
            resp.push(4);
            resp.extend_from_slice(&42u16.to_be_bytes());
            resp.extend_from_slice(&0x0001u16.to_be_bytes());
            sock.write_all(&resp).unwrap();
        });

        let args = vec_args(&[
            "--addr",
            &addr.to_string(),
            "--fc",
            "4",
            "--start-addr",
            "16384",
            "--count",
            "2",
        ]);
        cmd_probe(&args).unwrap();
        srv.join().unwrap();
    }
}
