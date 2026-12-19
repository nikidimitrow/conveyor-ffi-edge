#![forbid(unsafe_code)]

//! Bounded ring-buffer CSV telemetry logger with zero-dependency FIPS 180-4
//! SHA-256 session manifests matching `contracts/telemetry_schema.json`.

use modbus_ro_client::TelemetryFrame;
use std::collections::VecDeque;
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};

/// Exact CSV header required by `contracts/telemetry_schema.json`.
pub const CSV_HEADER: &str = "host_ts_ms,session_seq,missed_frames,heartbeat,fsm_state,fault_bitmask,first_out_fault,drive_pulse_count,tail_pulse_count,dt_drive_ms,dt_tail_ms,slip_permille,io_flags,scan_ms,protocol_version";

/// Single logged telemetry record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TelemetryRecord {
    pub host_ts_ms: u64,
    pub session_seq: u64,
    pub missed_frames: u32,
    pub frame: TelemetryFrame,
}

impl TelemetryRecord {
    pub fn to_csv_line(&self) -> String {
        let f = &self.frame;
        format!(
            "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
            self.host_ts_ms,
            self.session_seq,
            self.missed_frames,
            f.heartbeat,
            f.fsm_state,
            f.fault_bitmask,
            f.first_out_fault,
            f.drive_pulse_count,
            f.tail_pulse_count,
            f.dt_drive_ms,
            f.dt_tail_ms,
            f.slip_permille,
            f.io_flags,
            f.scan_ms,
            f.protocol_version,
        )
    }

    pub fn from_csv_line(line: &str) -> Result<Self, String> {
        let parts: Vec<&str> = line.trim().split(',').collect();
        if parts.len() != 15 {
            return Err(format!("expected 15 CSV columns, got {}", parts.len()));
        }
        let parse_u64 = |i: usize| parts[i].parse::<u64>().map_err(|e| format!("col {i}: {e}"));
        let parse_u32 = |i: usize| parts[i].parse::<u32>().map_err(|e| format!("col {i}: {e}"));
        let parse_u16 = |i: usize| parts[i].parse::<u16>().map_err(|e| format!("col {i}: {e}"));
        let parse_i16 = |i: usize| parts[i].parse::<i16>().map_err(|e| format!("col {i}: {e}"));

        Ok(Self {
            host_ts_ms: parse_u64(0)?,
            session_seq: parse_u64(1)?,
            missed_frames: parse_u32(2)?,
            frame: TelemetryFrame {
                heartbeat: parse_u16(3)?,
                fsm_state: parse_u16(4)?,
                fault_bitmask: parse_u16(5)?,
                first_out_fault: parse_u16(6)?,
                drive_pulse_count: parse_u16(7)?,
                tail_pulse_count: parse_u16(8)?,
                dt_drive_ms: parse_u16(9)?,
                dt_tail_ms: parse_u16(10)?,
                slip_permille: parse_i16(11)?,
                io_flags: parse_u16(12)?,
                scan_ms: parse_u16(13)?,
                protocol_version: parse_u16(14)?,
            },
        })
    }
}

/// Fixed-capacity FIFO ring buffer guaranteeing bounded edge RAM usage.
#[derive(Debug, Clone)]
pub struct RingBuffer<T> {
    cap: usize,
    buf: VecDeque<T>,
    overwritten: u64,
}

impl<T> RingBuffer<T> {
    pub fn new(capacity: usize) -> Self {
        let cap = capacity.max(1);
        Self {
            cap,
            buf: VecDeque::with_capacity(cap),
            overwritten: 0,
        }
    }

    pub fn push(&mut self, item: T) {
        if self.buf.len() == self.cap {
            self.buf.pop_front();
            self.overwritten += 1;
        }
        self.buf.push_back(item);
    }

    pub fn len(&self) -> usize {
        self.buf.len()
    }

    pub fn is_empty(&self) -> bool {
        self.buf.is_empty()
    }

    pub fn overwritten(&self) -> u64 {
        self.overwritten
    }

    pub fn iter(&self) -> std::collections::vec_deque::Iter<'_, T> {
        self.buf.iter()
    }
}

/// Pure-Rust FIPS 180-4 SHA-256 incremental hasher (zero external dependencies).
#[derive(Clone)]
pub struct Sha256 {
    state: [u32; 8],
    block: [u8; 64],
    block_len: usize,
    total_bytes: u64,
}

impl Default for Sha256 {
    fn default() -> Self {
        Self::new()
    }
}

impl Sha256 {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];

    pub fn new() -> Self {
        Self {
            state: [
                0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
                0x5be0cd19,
            ],
            block: [0u8; 64],
            block_len: 0,
            total_bytes: 0,
        }
    }

    pub fn update(&mut self, mut data: &[u8]) {
        self.total_bytes = self.total_bytes.wrapping_add(data.len() as u64);
        if self.block_len > 0 {
            let need = 64 - self.block_len;
            if data.len() < need {
                self.block[self.block_len..self.block_len + data.len()].copy_from_slice(data);
                self.block_len += data.len();
                return;
            }
            self.block[self.block_len..64].copy_from_slice(&data[..need]);
            let blk = self.block;
            self.compress(&blk);
            self.block_len = 0;
            data = &data[need..];
        }
        while data.len() >= 64 {
            let mut blk = [0u8; 64];
            blk.copy_from_slice(&data[..64]);
            self.compress(&blk);
            data = &data[64..];
        }
        if !data.is_empty() {
            self.block[..data.len()].copy_from_slice(data);
            self.block_len = data.len();
        }
    }

    pub fn finalize_hex(mut self) -> String {
        let bit_len = self.total_bytes.wrapping_mul(8);
        self.block[self.block_len] = 0x80;
        self.block_len += 1;
        if self.block_len > 56 {
            self.block[self.block_len..64].fill(0);
            let blk = self.block;
            self.compress(&blk);
            self.block.fill(0);
        } else {
            self.block[self.block_len..56].fill(0);
        }
        self.block[56..64].copy_from_slice(&bit_len.to_be_bytes());
        let blk = self.block;
        self.compress(&blk);

        let mut out = String::with_capacity(64);
        for word in self.state {
            out.push_str(&format!("{word:08x}"));
        }
        out
    }

    fn compress(&mut self, blk: &[u8; 64]) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([blk[4 * i], blk[4 * i + 1], blk[4 * i + 2], blk[4 * i + 3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }

        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = self.state;
        for (&k_i, &w_i) in Self::K.iter().zip(w.iter()) {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let temp1 = h
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(k_i)
                .wrapping_add(w_i);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let temp2 = s0.wrapping_add(maj);

            h = g;
            g = f;
            f = e;
            e = d.wrapping_add(temp1);
            d = c;
            c = b;
            b = a;
            a = temp1.wrapping_add(temp2);
        }
        let add = [a, b, c, d, e, f, g, h];
        for (slot, val) in self.state.iter_mut().zip(add) {
            *slot = slot.wrapping_add(val);
        }
    }
}

pub fn sha256_hex(bytes: &[u8]) -> String {
    let mut h = Sha256::new();
    h.update(bytes);
    h.finalize_hex()
}

/// Session metadata written alongside `telemetry.csv` in `manifest.json`.
#[derive(Debug, Clone)]
pub struct SessionMeta {
    pub session_id: String,
    pub day_id: String,
    pub label: String,
    pub poll_hz: u32,
}

/// Finalized session artifact summary.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SessionSummary {
    pub csv_path: PathBuf,
    pub manifest_path: PathBuf,
    pub record_count: u64,
    pub csv_bytes: u64,
    pub csv_sha256: String,
}

/// Streaming CSV writer that simultaneously tracks SHA-256 integrity and emits `manifest.json`.
pub struct SessionWriter {
    dir: PathBuf,
    csv_path: PathBuf,
    writer: BufWriter<File>,
    hasher: Sha256,
    meta: SessionMeta,
    record_count: u64,
    csv_bytes: u64,
    ring: RingBuffer<TelemetryRecord>,
}

impl SessionWriter {
    pub fn create(dir: &Path, meta: SessionMeta, ring_capacity: usize) -> io::Result<Self> {
        fs::create_dir_all(dir)?;
        let csv_path = dir.join("telemetry.csv");
        let file = File::create(&csv_path)?;
        let mut writer = BufWriter::new(file);
        let mut hasher = Sha256::new();
        let header_line = format!("{CSV_HEADER}\n");
        writer.write_all(header_line.as_bytes())?;
        hasher.update(header_line.as_bytes());
        Ok(Self {
            dir: dir.to_path_buf(),
            csv_path,
            writer,
            hasher,
            meta,
            record_count: 0,
            csv_bytes: header_line.len() as u64,
            ring: RingBuffer::new(ring_capacity),
        })
    }

    pub fn append(&mut self, record: TelemetryRecord) -> io::Result<()> {
        let mut line = record.to_csv_line();
        line.push('\n');
        self.writer.write_all(line.as_bytes())?;
        self.hasher.update(line.as_bytes());
        self.csv_bytes += line.len() as u64;
        self.record_count += 1;
        self.ring.push(record);
        Ok(())
    }

    pub fn ring(&self) -> &RingBuffer<TelemetryRecord> {
        &self.ring
    }

    pub fn finish(mut self, dropped_polls: u64, stalled_polls: u64) -> io::Result<SessionSummary> {
        self.writer.flush()?;
        let csv_sha256 = self.hasher.finalize_hex();
        let manifest_path = self.dir.join("manifest.json");
        let manifest = format!(
            "{{\n  \"schema_version\": 1,\n  \"session_id\": \"{}\",\n  \"day_id\": \"{}\",\n  \"label\": \"{}\",\n  \"poll_hz\": {},\n  \"record_count\": {},\n  \"dropped_polls\": {},\n  \"stalled_polls\": {},\n  \"csv_filename\": \"telemetry.csv\",\n  \"csv_bytes\": {},\n  \"csv_sha256\": \"{}\"\n}}\n",
            escape_json(&self.meta.session_id),
            escape_json(&self.meta.day_id),
            escape_json(&self.meta.label),
            self.meta.poll_hz,
            self.record_count,
            dropped_polls,
            stalled_polls,
            self.csv_bytes,
            csv_sha256,
        );
        fs::write(&manifest_path, manifest)?;
        Ok(SessionSummary {
            csv_path: self.csv_path,
            manifest_path,
            record_count: self.record_count,
            csv_bytes: self.csv_bytes,
            csv_sha256,
        })
    }
}

fn escape_json(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c => out.push(c),
        }
    }
    out
}

/// Read a CSV telemetry file back into typed `TelemetryRecord`s, validating the schema header.
pub fn load_csv_records(path: &Path) -> Result<Vec<TelemetryRecord>, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let mut lines = text.lines();
    let header = lines.next().ok_or_else(|| "empty CSV file".to_string())?;
    if header.trim() != CSV_HEADER {
        return Err(format!("CSV header mismatch: got {header:?}"));
    }
    let mut records = Vec::new();
    for (idx, line) in lines.enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        let rec =
            TelemetryRecord::from_csv_line(line).map_err(|e| format!("line {}: {e}", idx + 2))?;
        records.push(rec);
    }
    Ok(records)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sha256_matches_nist_fips_180_4_vectors() {
        assert_eq!(
            sha256_hex(b""),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
        );
        assert_eq!(
            sha256_hex(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        assert_eq!(
            sha256_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"
        );
    }

    #[test]
    fn ring_buffer_bounds_memory() {
        let mut rb = RingBuffer::new(3);
        for i in 0..5 {
            rb.push(i);
        }
        assert_eq!(rb.len(), 3);
        assert_eq!(rb.overwritten(), 2);
        let vals: Vec<i32> = rb.iter().copied().collect();
        assert_eq!(vals, vec![2, 3, 4]);
    }

    #[test]
    fn session_writer_emits_verified_csv_and_sha256_manifest() {
        let dir = std::env::temp_dir().join(format!("conveyor_ffi_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        let meta = SessionMeta {
            session_id: "sess_01".into(),
            day_id: "day_01".into(),
            label: "baseline_cold".into(),
            poll_hz: 20,
        };
        let mut writer = SessionWriter::create(&dir, meta, 8).unwrap();
        let rec = TelemetryRecord {
            host_ts_ms: 1000,
            session_seq: 0,
            missed_frames: 0,
            frame: TelemetryFrame {
                heartbeat: 10,
                fsm_state: 2,
                dt_drive_ms: 860,
                dt_tail_ms: 870,
                slip_permille: 11,
                io_flags: 0xE1,
                scan_ms: 10,
                protocol_version: 1,
                ..TelemetryFrame::default()
            },
        };
        writer.append(rec).unwrap();
        let summary = writer.finish(0, 0).unwrap();
        let raw = fs::read(&summary.csv_path).unwrap();
        assert_eq!(sha256_hex(&raw), summary.csv_sha256);
        let reloaded = load_csv_records(&summary.csv_path).unwrap();
        assert_eq!(reloaded, vec![rec]);
        let _ = fs::remove_dir_all(&dir);
    }
}
