#![forbid(unsafe_code)]

//! Strictly READ-ONLY Modbus TCP client (FC03 / FC04 only) implementing the
//! Zone A -> Zone B telemetry contract (`contracts/modbus_registers.json`).
//!
//! Freedom From Interference (FFI) guarantee:
//!   This crate intentionally implements ONLY `ReadHoldingRegisters` (0x03)
//!   and `ReadInputRegisters` (0x04). No Modbus write function codes exist in
//!   the type system or encoder, so Zone B cannot send Start, Stop, Reset, or
//!   any actuator command to Zone A.

use std::fmt;
use std::io::{self, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

/// Expected register map version (`contracts/modbus_registers.json`).
pub const EXPECTED_PROTOCOL_VERSION: u16 = 1;
/// Contiguous atomic register block starting address.
pub const ATOMIC_BLOCK_START: u16 = 0;
/// Number of 16-bit registers in one coherent PLC snapshot.
pub const ATOMIC_BLOCK_COUNT: u16 = 12;

/// Permitted READ-ONLY Modbus function codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ReadFunctionCode {
    /// FC03: Read Holding Registers.
    ReadHoldingRegisters = 0x03,
    /// FC04: Read Input Registers.
    ReadInputRegisters = 0x04,
}

/// Coherent 12-register telemetry snapshot published by Zone A (`conveyor_fsm.st`).
/// Field names, types, and order MUST match `contracts/modbus_registers.json` 1:1
/// (enforced in CI by `tools/check_ffi_boundary.py`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TelemetryFrame {
    pub heartbeat: u16,
    pub fsm_state: u16,
    pub fault_bitmask: u16,
    pub first_out_fault: u16,
    pub drive_pulse_count: u16,
    pub tail_pulse_count: u16,
    pub dt_drive_ms: u16,
    pub dt_tail_ms: u16,
    pub slip_permille: i16,
    pub io_flags: u16,
    pub scan_ms: u16,
    pub protocol_version: u16,
}

impl TelemetryFrame {
    /// Decode 12 contiguous big-endian 16-bit registers into a typed frame.
    pub fn from_registers(regs: &[u16]) -> Result<Self, ModbusError> {
        if regs.len() != ATOMIC_BLOCK_COUNT as usize {
            return Err(ModbusError::UnexpectedRegisterCount {
                expected: ATOMIC_BLOCK_COUNT,
                actual: regs.len(),
            });
        }
        let frame = Self {
            heartbeat: regs[0],
            fsm_state: regs[1],
            fault_bitmask: regs[2],
            first_out_fault: regs[3],
            drive_pulse_count: regs[4],
            tail_pulse_count: regs[5],
            dt_drive_ms: regs[6],
            dt_tail_ms: regs[7],
            slip_permille: regs[8] as i16,
            io_flags: regs[9],
            scan_ms: regs[10],
            protocol_version: regs[11],
        };
        if frame.protocol_version != EXPECTED_PROTOCOL_VERSION {
            return Err(ModbusError::ProtocolVersionMismatch {
                expected: EXPECTED_PROTOCOL_VERSION,
                actual: frame.protocol_version,
            });
        }
        Ok(frame)
    }

    /// Encode this frame into 12 big-endian 16-bit words (useful for offline replay & tests).
    pub fn to_registers(&self) -> [u16; ATOMIC_BLOCK_COUNT as usize] {
        [
            self.heartbeat,
            self.fsm_state,
            self.fault_bitmask,
            self.first_out_fault,
            self.drive_pulse_count,
            self.tail_pulse_count,
            self.dt_drive_ms,
            self.dt_tail_ms,
            self.slip_permille as u16,
            self.io_flags,
            self.scan_ms,
            self.protocol_version,
        ]
    }
}

/// Errors returned by the read-only Modbus TCP client.
#[derive(Debug)]
pub enum ModbusError {
    Io(io::Error),
    InvalidQuantity(u16),
    TransactionIdMismatch {
        expected: u16,
        actual: u16,
    },
    InvalidProtocolId(u16),
    UnitIdMismatch {
        expected: u8,
        actual: u8,
    },
    ModbusException {
        function_code: u8,
        exception_code: u8,
    },
    UnexpectedFunctionCode {
        expected: u8,
        actual: u8,
    },
    MalformedPayload(String),
    UnexpectedRegisterCount {
        expected: u16,
        actual: usize,
    },
    ProtocolVersionMismatch {
        expected: u16,
        actual: u16,
    },
}

impl fmt::Display for ModbusError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(e) => write!(f, "Modbus TCP I/O error: {e}"),
            Self::InvalidQuantity(q) => {
                write!(f, "invalid register quantity {q} (must be 1..=125)")
            }
            Self::TransactionIdMismatch { expected, actual } => {
                write!(
                    f,
                    "MBAP transaction ID mismatch: expected {expected}, got {actual}"
                )
            }
            Self::InvalidProtocolId(pid) => write!(f, "invalid MBAP protocol ID: {pid:#06x}"),
            Self::UnitIdMismatch { expected, actual } => {
                write!(f, "unit ID mismatch: expected {expected}, got {actual}")
            }
            Self::ModbusException {
                function_code,
                exception_code,
            } => write!(
                f,
                "Modbus exception on FC{function_code:#04x}: code {exception_code:#04x}"
            ),
            Self::UnexpectedFunctionCode { expected, actual } => {
                write!(
                    f,
                    "unexpected function code: expected {expected:#04x}, got {actual:#04x}"
                )
            }
            Self::MalformedPayload(msg) => write!(f, "malformed Modbus response: {msg}"),
            Self::UnexpectedRegisterCount { expected, actual } => {
                write!(f, "expected {expected} registers, got {actual}")
            }
            Self::ProtocolVersionMismatch { expected, actual } => {
                write!(
                    f,
                    "protocol version mismatch: expected {expected}, got {actual}"
                )
            }
        }
    }
}

impl std::error::Error for ModbusError {}

impl From<io::Error> for ModbusError {
    fn from(value: io::Error) -> Self {
        Self::Io(value)
    }
}

/// Build a 12-byte Modbus TCP read-only request ADU (7-byte MBAP + 5-byte PDU).
pub fn encode_read_request(
    tx_id: u16,
    unit_id: u8,
    fc: ReadFunctionCode,
    start_addr: u16,
    quantity: u16,
) -> Result<[u8; 12], ModbusError> {
    if quantity == 0 || quantity > 125 {
        return Err(ModbusError::InvalidQuantity(quantity));
    }
    let mut adu = [0u8; 12];
    adu[0..2].copy_from_slice(&tx_id.to_be_bytes());
    adu[2..4].copy_from_slice(&0u16.to_be_bytes()); // Modbus TCP protocol ID = 0
    adu[4..6].copy_from_slice(&6u16.to_be_bytes()); // Remaining bytes: unit_id (1) + PDU (5)
    adu[6] = unit_id;
    adu[7] = fc as u8;
    adu[8..10].copy_from_slice(&start_addr.to_be_bytes());
    adu[10..12].copy_from_slice(&quantity.to_be_bytes());
    Ok(adu)
}

/// Decode a Modbus TCP response body after reading the 7-byte MBAP header.
pub fn decode_read_response(
    expected_tx_id: u16,
    expected_unit_id: u8,
    expected_fc: ReadFunctionCode,
    expected_quantity: u16,
    mbap: &[u8; 7],
    pdu: &[u8],
) -> Result<Vec<u16>, ModbusError> {
    let tx_id = u16::from_be_bytes([mbap[0], mbap[1]]);
    if tx_id != expected_tx_id {
        return Err(ModbusError::TransactionIdMismatch {
            expected: expected_tx_id,
            actual: tx_id,
        });
    }
    let protocol_id = u16::from_be_bytes([mbap[2], mbap[3]]);
    if protocol_id != 0 {
        return Err(ModbusError::InvalidProtocolId(protocol_id));
    }
    let unit_id = mbap[6];
    if unit_id != expected_unit_id {
        return Err(ModbusError::UnitIdMismatch {
            expected: expected_unit_id,
            actual: unit_id,
        });
    }
    if pdu.is_empty() {
        return Err(ModbusError::MalformedPayload("empty PDU".into()));
    }
    let fc_byte = pdu[0];
    let want_fc = expected_fc as u8;
    if fc_byte == (want_fc | 0x80) {
        let code = *pdu.get(1).unwrap_or(&0);
        return Err(ModbusError::ModbusException {
            function_code: want_fc,
            exception_code: code,
        });
    }
    if fc_byte != want_fc {
        return Err(ModbusError::UnexpectedFunctionCode {
            expected: want_fc,
            actual: fc_byte,
        });
    }
    if pdu.len() < 2 {
        return Err(ModbusError::MalformedPayload("missing byte count".into()));
    }
    let byte_count = pdu[1] as usize;
    let expected_bytes = (expected_quantity as usize) * 2;
    if byte_count != expected_bytes || pdu.len() != 2 + byte_count {
        return Err(ModbusError::MalformedPayload(format!(
            "byte_count={byte_count}, pdu_len={}, expected_bytes={expected_bytes}",
            pdu.len()
        )));
    }
    let mut regs = Vec::with_capacity(expected_quantity as usize);
    let (pairs, _) = pdu[2..].as_chunks::<2>();
    for chunk in pairs {
        regs.push(u16::from_be_bytes(*chunk));
    }
    Ok(regs)
}

/// Strictly read-only Modbus TCP client over `std::net::TcpStream`.
pub struct ModbusRoClient {
    stream: TcpStream,
    unit_id: u8,
    fc: ReadFunctionCode,
    next_tx_id: u16,
}

impl ModbusRoClient {
    /// Connect to a Modbus TCP server with explicit connect and I/O timeouts.
    pub fn connect<A: ToSocketAddrs>(
        addr: A,
        unit_id: u8,
        fc: ReadFunctionCode,
        timeout: Duration,
    ) -> Result<Self, ModbusError> {
        let sock_addr = addr.to_socket_addrs()?.next().ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidInput, "no resolved socket address")
        })?;
        let stream = TcpStream::connect_timeout(&sock_addr, timeout)?;
        stream.set_read_timeout(Some(timeout))?;
        stream.set_write_timeout(Some(timeout))?;
        stream.set_nodelay(true)?;
        Ok(Self {
            stream,
            unit_id,
            fc,
            next_tx_id: 1,
        })
    }

    /// Issue a single atomic read-only request for `quantity` contiguous registers.
    pub fn read_registers(
        &mut self,
        start_addr: u16,
        quantity: u16,
    ) -> Result<Vec<u16>, ModbusError> {
        let tx_id = self.next_tx_id;
        self.next_tx_id = self.next_tx_id.wrapping_add(1).max(1);

        let req = encode_read_request(tx_id, self.unit_id, self.fc, start_addr, quantity)?;
        self.stream.write_all(&req)?;

        let mut mbap = [0u8; 7];
        self.stream.read_exact(&mut mbap)?;
        let mbap_len = u16::from_be_bytes([mbap[4], mbap[5]]) as usize;
        if !(2..=254).contains(&mbap_len) {
            return Err(ModbusError::MalformedPayload(format!(
                "invalid MBAP length {mbap_len}"
            )));
        }
        let pdu_len = mbap_len - 1;
        let mut pdu = vec![0u8; pdu_len];
        self.stream.read_exact(&mut pdu)?;

        decode_read_response(tx_id, self.unit_id, self.fc, quantity, &mbap, &pdu)
    }

    /// Atomically read all 12 contract telemetry registers starting at `start_addr`.
    pub fn read_telemetry_frame_at(
        &mut self,
        start_addr: u16,
    ) -> Result<TelemetryFrame, ModbusError> {
        let regs = self.read_registers(start_addr, ATOMIC_BLOCK_COUNT)?;
        TelemetryFrame::from_registers(&regs)
    }

    /// Atomically read all 12 contract telemetry registers (default base address `ATOMIC_BLOCK_START`).
    pub fn read_telemetry_frame(&mut self) -> Result<TelemetryFrame, ModbusError> {
        self.read_telemetry_frame_at(ATOMIC_BLOCK_START)
    }
}

/// Outcome of inspecting consecutive PLC scan heartbeats.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeartbeatHealth {
    /// First sample observed; no delta yet.
    Initial,
    /// Heartbeat advanced within expected polling jitter bounds.
    Normal { delta_scans: u16 },
    /// Heartbeat did not advance at all (duplicate snapshot or stalled PLC).
    Stalled,
    /// Heartbeat jumped further than expected (missed polls or network pause).
    Dropped { delta_scans: u16, missed_polls: u32 },
}

/// Detects dropped polls and stalled PLC heartbeats from wrapping `u16` scan counters.
#[derive(Debug, Clone)]
pub struct HeartbeatTracker {
    last_hb: Option<u16>,
    expected_scans_per_poll: u16,
    jitter_tolerance_scans: u16,
    pub dropped_polls_total: u64,
    pub stalled_polls_total: u64,
}

impl HeartbeatTracker {
    pub fn new(expected_scans_per_poll: u16, jitter_tolerance_scans: u16) -> Self {
        Self {
            last_hb: None,
            expected_scans_per_poll: expected_scans_per_poll.max(1),
            jitter_tolerance_scans,
            dropped_polls_total: 0,
            stalled_polls_total: 0,
        }
    }

    pub fn observe(&mut self, heartbeat: u16) -> HeartbeatHealth {
        let Some(prev) = self.last_hb else {
            self.last_hb = Some(heartbeat);
            return HeartbeatHealth::Initial;
        };
        self.last_hb = Some(heartbeat);

        let delta = heartbeat.wrapping_sub(prev);
        if delta == 0 {
            self.stalled_polls_total += 1;
            return HeartbeatHealth::Stalled;
        }
        let max_normal = self
            .expected_scans_per_poll
            .saturating_add(self.jitter_tolerance_scans);
        if delta > max_normal {
            let missed = u32::from(delta / self.expected_scans_per_poll)
                .saturating_sub(1)
                .max(1);
            self.dropped_polls_total += u64::from(missed);
            return HeartbeatHealth::Dropped {
                delta_scans: delta,
                missed_polls: missed,
            };
        }
        HeartbeatHealth::Normal { delta_scans: delta }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;
    use std::thread;

    #[test]
    fn encode_and_decode_fc03_roundtrip() {
        let req =
            encode_read_request(42, 1, ReadFunctionCode::ReadHoldingRegisters, 0, 12).unwrap();
        assert_eq!(req[7], 0x03);
        assert_eq!(u16::from_be_bytes([req[0], req[1]]), 42);

        let sample = TelemetryFrame {
            heartbeat: 100,
            fsm_state: 2,
            fault_bitmask: 0,
            first_out_fault: 0,
            drive_pulse_count: 15,
            tail_pulse_count: 14,
            dt_drive_ms: 860,
            dt_tail_ms: 910,
            slip_permille: 55,
            io_flags: 0xE1,
            scan_ms: 10,
            protocol_version: 1,
        };
        let regs = sample.to_registers();
        let mut pdu = vec![0x03u8, (regs.len() * 2) as u8];
        for r in regs {
            pdu.extend_from_slice(&r.to_be_bytes());
        }
        let mut mbap = [0u8; 7];
        mbap[0..2].copy_from_slice(&42u16.to_be_bytes());
        mbap[4..6].copy_from_slice(&((pdu.len() + 1) as u16).to_be_bytes());
        mbap[6] = 1;

        let decoded = decode_read_response(
            42,
            1,
            ReadFunctionCode::ReadHoldingRegisters,
            12,
            &mbap,
            &pdu,
        )
        .unwrap();
        assert_eq!(TelemetryFrame::from_registers(&decoded).unwrap(), sample);
    }

    #[test]
    fn heartbeat_tracker_handles_wrap_stall_and_drop() {
        let mut tr = HeartbeatTracker::new(5, 2); // 20 Hz polling on 10 ms PLC scan
        assert_eq!(tr.observe(65533), HeartbeatHealth::Initial);
        assert_eq!(tr.observe(2), HeartbeatHealth::Normal { delta_scans: 5 });
        assert_eq!(tr.observe(2), HeartbeatHealth::Stalled);
        assert_eq!(tr.stalled_polls_total, 1);
        assert_eq!(
            tr.observe(22),
            HeartbeatHealth::Dropped {
                delta_scans: 20,
                missed_polls: 3,
            }
        );
        assert_eq!(tr.dropped_polls_total, 3);
    }

    #[test]
    fn live_loopback_tcp_read_telemetry() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let expected = TelemetryFrame {
            heartbeat: 77,
            fsm_state: 2,
            fault_bitmask: 0,
            first_out_fault: 0,
            drive_pulse_count: 100,
            tail_pulse_count: 98,
            dt_drive_ms: 860,
            dt_tail_ms: 880,
            slip_permille: 22,
            io_flags: 0xE1,
            scan_ms: 10,
            protocol_version: 1,
        };

        let server = thread::spawn(move || {
            let (mut sock, _) = listener.accept().unwrap();
            let mut req = [0u8; 12];
            sock.read_exact(&mut req).unwrap();
            assert_eq!(req[7], 0x03); // Strictly FC03
            let regs = expected.to_registers();
            let mut resp = Vec::with_capacity(9 + regs.len() * 2);
            resp.extend_from_slice(&req[0..2]); // tx_id
            resp.extend_from_slice(&0u16.to_be_bytes()); // protocol
            resp.extend_from_slice(&((3 + regs.len() * 2) as u16).to_be_bytes());
            resp.push(req[6]); // unit_id
            resp.push(0x03); // FC03
            resp.push((regs.len() * 2) as u8);
            for r in regs {
                resp.extend_from_slice(&r.to_be_bytes());
            }
            sock.write_all(&resp).unwrap();
        });

        let mut client = ModbusRoClient::connect(
            addr,
            1,
            ReadFunctionCode::ReadHoldingRegisters,
            Duration::from_secs(2),
        )
        .unwrap();
        let got = client.read_telemetry_frame().unwrap();
        assert_eq!(got, expected);
        server.join().unwrap();
    }
}
