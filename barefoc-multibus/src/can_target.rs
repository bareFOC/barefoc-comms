//! # CAN / CAN-FD MultiBus target framing adapter
//!
//! Carries the servo-protocol byte stream (Dynamixel v1 / v2, see
//! [`crate::servo_protocol`]) over Classic CAN (8-byte payload) or CAN-FD
//! (64-byte payload), reusing the Katapult-compatible stream semantics from
//! `bareboot-framing`:
//!
//! - **RX**: incoming packets on `0x100 + (node_id << 1)` are concatenated
//!   into one byte stream with no per-packet header (Katapult `CanStream`);
//!   [`StreamingServoParser`] extracts complete, checksummed frames.
//! - **TX**: response frames are chopped into `tx_chunk`-byte packets on
//!   `0x100 + (node_id << 1) + 1` (Katapult `CanSegmenter` chunking).
//!
//! This module is platform independent: the chip glue in
//! `barefoc-hal/{barefoc-stm32,barefoc-ch32}` implements [`CanHw`] over FDCAN /
//! bxCAN and wraps this target. Dispatch applies `PING`, `READ`, `WRITE`,
//! `SYNC_WRITE`, `ACTION`, `REBOOT` to an inner [`TargetTransport`]
//! (typically a [`RegServer`](crate::transport::RegServer)), so the register
//! map is shared with the I2C / I3C / SPI targets.
//!
//! Upstream Reference: `bareBoot/crates/bareboot-framing/src/lib.rs`
//! (`CanStream`, `CanSegmenter`, `can_admin`); `ref/Miniata/firmware/src/comm_i2c.cpp`.

use crate::servo_protocol::{
    calc_dxl2_crc, ServoPacket, ServoProtocolKind, StreamingServoParser, INST_ACTION, INST_PING,
    INST_READ, INST_REBOOT, INST_SYNC_WRITE, INST_WRITE,
};
use crate::table::Error;
use crate::transport::TargetTransport;

/// Base 11-bit CAN id for a node's data channel: `0x100 + (node_id << 1)`.
pub const DATA_ID_BASE: u32 = 0x100;
/// Offset added to [`DATA_ID_BASE`] for the node's transmit channel.
pub const TX_OFFSET: u32 = 1;
/// Broadcast servo id (all nodes).
pub const BROADCAST_ID: u8 = 0xFE;
/// Dynamixel status instruction.
pub const INST_STATUS: u8 = 0x55;

/// Minimal synchronous CAN hardware interface (Classic or FD).
///
/// Mirrors `bareboot_framing::CanHw`: implementors move one CAN packet per
/// call. `try_recv` returns `Err(())` when no frame is available
/// (non-blocking); `send` returns `Err(())` on TX failure.
pub trait CanHw {
    /// Transmit one CAN frame with `id` and `data` (<= 8 bytes Classic,
    /// <= 64 bytes FD).
    fn send(&mut self, id: u32, data: &[u8]) -> Result<(), ()>;
    /// Non-blocking receive: `Ok(n)` = `n` bytes read into `data` (id in `id`),
    /// `Err(())` = no frame available.
    fn try_recv(&mut self, id: &mut u32, data: &mut [u8]) -> Result<usize, ()>;
}

/// Outcome of one [`CanMultibusTarget::poll_service`] pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CanServiceOutcome {
    /// No complete frame for this node.
    Idle,
    /// A frame for another node / a bad instruction was dropped.
    Ignored {
        /// Number of payload bytes in the dropped frame.
        bytes: usize,
    },
    /// `PING` handled (`replied` = a status packet was transmitted).
    Ping {
        /// Whether a status packet was sent back.
        replied: bool,
    },
    /// `WRITE` applied to the register map.
    RegisterWrite {
        /// Number of written bytes after the address.
        bytes: usize,
        /// Result of the register-map write.
        applied: Result<(), Error>,
    },
    /// `READ` served from the register map.
    RegisterRead {
        /// Bytes requested by the host.
        requested: usize,
        /// Bytes actually delivered.
        delivered: usize,
    },
    /// `SYNC_WRITE` applied for `nodes` matching entries.
    SyncWrite {
        /// Number of node entries applied (own id + broadcast).
        nodes: usize,
    },
    /// `ACTION` handled.
    Action,
    /// A reboot instruction requested bootloader entry.
    RebootRequested,
}

/// CAN / CAN-FD target: reassembles the servo-protocol stream from CAN
/// packets and dispatches it into a [`TargetTransport`].
pub struct CanMultibusTarget<H: CanHw, T: TargetTransport, const MAX_PARAMS: usize = 128> {
    hw: H,
    transport: T,
    node_id: u8,
    rx_id: u32,
    tx_id: u32,
    tx_chunk: usize,
    parser: StreamingServoParser<MAX_PARAMS>,
}

impl<H: CanHw, T: TargetTransport, const MAX_PARAMS: usize> CanMultibusTarget<H, T, MAX_PARAMS> {
    /// Wrap `hw` and `transport` as node `node_id` (Classic 8-byte packets).
    pub fn new(hw: H, transport: T, node_id: u8) -> Self {
        let base = DATA_ID_BASE + ((node_id as u32) << 1);
        Self {
            hw,
            transport,
            node_id,
            rx_id: base,
            tx_id: base + TX_OFFSET,
            tx_chunk: 8,
            parser: StreamingServoParser::new(),
        }
    }

    /// Select 64-byte CAN-FD packets instead of 8-byte Classic packets.
    pub fn set_fd(&mut self, enabled: bool) {
        self.tx_chunk = if enabled { 64 } else { 8 };
    }

    /// Current node id.
    pub fn node_id(&self) -> u8 {
        self.node_id
    }

    /// Re-assign the node id (CAN filter ids follow).
    pub fn set_node_id(&mut self, node_id: u8) {
        self.node_id = node_id;
        let base = DATA_ID_BASE + ((node_id as u32) << 1);
        self.rx_id = base;
        self.tx_id = base + TX_OFFSET;
    }

    /// Receive CAN id for this node (`0x100 + (node << 1)`).
    pub fn rx_id(&self) -> u32 {
        self.rx_id
    }

    /// Transmit CAN id for this node (`0x100 + (node << 1) + 1`).
    pub fn tx_id(&self) -> u32 {
        self.tx_id
    }

    /// Borrow the register transport.
    pub fn transport(&self) -> &T {
        &self.transport
    }

    /// Mutably borrow the register transport (telemetry publishing).
    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    /// Borrow the CAN hardware.
    pub fn hw(&self) -> &H {
        &self.hw
    }

    /// Mutably borrow the CAN hardware.
    pub fn hw_mut(&mut self) -> &mut H {
        &mut self.hw
    }

    /// Reset the stream parser (e.g. after a bus error or node-id change).
    pub fn reset(&mut self) {
        self.parser.reset();
    }

    /// Poll the CAN hardware once, feeding every available packet into the
    /// stream parser. Returns the first completed frame's outcome, or
    /// [`CanServiceOutcome::Idle`].
    pub fn poll_service(&mut self) -> CanServiceOutcome {
        for _ in 0..32 {
            let mut id = 0u32;
            let mut data = [0u8; 64];
            let n = match self.hw.try_recv(&mut id, &mut data) {
                Ok(n) => n,
                Err(()) => return CanServiceOutcome::Idle,
            };
            if id != self.rx_id {
                continue;
            }
            for &byte in &data[..n] {
                if let Some(packet) = self.parser.parse_byte(byte) {
                    return self.dispatch(&packet);
                }
            }
        }
        CanServiceOutcome::Idle
    }

    fn dispatch(&mut self, packet: &ServoPacket<MAX_PARAMS>) -> CanServiceOutcome {
        let addressed = packet.id == self.node_id || packet.id == BROADCAST_ID;
        if !addressed {
            return CanServiceOutcome::Ignored {
                bytes: packet.params_len,
            };
        }
        match packet.instruction {
            INST_PING => {
                let replied = self.reply(packet, 0, &[]);
                CanServiceOutcome::Ping { replied }
            }
            INST_READ => {
                let Some((addr, len)) = decode_addr_len(packet) else {
                    return CanServiceOutcome::Ignored {
                        bytes: packet.params_len,
                    };
                };
                let ptr = addr.to_be_bytes();
                if self.transport.on_write(&ptr).is_err() {
                    let _ = self.reply(packet, 0x04, &[]);
                    return CanServiceOutcome::RegisterRead {
                        requested: len,
                        delivered: 0,
                    };
                }
                let mut out = [0u8; 128];
                let want = len.min(out.len());
                let delivered = match self.transport.on_read(want, &mut out[..want]) {
                    Ok(n) => n,
                    Err(_) => 0,
                };
                let _ = self.reply(packet, 0, &out[..delivered]);
                CanServiceOutcome::RegisterRead {
                    requested: len,
                    delivered,
                }
            }
            INST_WRITE => {
                let Some((addr, data)) = decode_write(packet) else {
                    return CanServiceOutcome::Ignored {
                        bytes: packet.params_len,
                    };
                };
                let applied = self.write_at(addr, data);
                let _ = self.reply(packet, if applied.is_ok() { 0 } else { 0x04 }, &[]);
                CanServiceOutcome::RegisterWrite {
                    bytes: data.len(),
                    applied,
                }
            }
            INST_SYNC_WRITE => CanServiceOutcome::SyncWrite {
                nodes: self.apply_sync_write(packet),
            },
            INST_ACTION => CanServiceOutcome::Action,
            INST_REBOOT => CanServiceOutcome::RebootRequested,
            _ => CanServiceOutcome::Ignored {
                bytes: packet.params_len,
            },
        }
    }

    /// Write `data` at the 16-bit register address using the pointer idiom
    /// (`[ptr_hi, ptr_lo, data..]`).
    fn write_at(&mut self, addr: u16, data: &[u8]) -> Result<(), Error> {
        let [hi, lo] = addr.to_be_bytes();
        let mut frame = [0u8; 130];
        frame[0] = hi;
        frame[1] = lo;
        let n = data.len().min(frame.len() - 2);
        frame[2..2 + n].copy_from_slice(&data[..n]);
        self.transport.on_write(&frame[..2 + n])
    }

    fn apply_sync_write(&mut self, packet: &ServoPacket<MAX_PARAMS>) -> usize {
        let params = packet.params();
        let (addr, data_len, offset) = match packet.protocol {
            ServoProtocolKind::V2 => {
                if params.len() < 4 {
                    return 0;
                }
                (
                    u16::from_le_bytes([params[0], params[1]]) as usize,
                    u16::from_le_bytes([params[2], params[3]]) as usize,
                    4,
                )
            }
            ServoProtocolKind::V1 => {
                if params.len() < 2 {
                    return 0;
                }
                (params[0] as usize, params[1] as usize, 2)
            }
        };
        if data_len == 0 {
            return 0;
        }
        // Broadcast entries first, then node-specific ones, so an explicit
        // entry for this node wins when both target the same register.
        let mut applied = 0;
        for want in [BROADCAST_ID, self.node_id] {
            let mut i = offset;
            while i + 1 + data_len <= params.len() {
                if params[i] == want {
                    let _ = self.write_at(addr as u16, &params[i + 1..i + 1 + data_len]);
                    applied += 1;
                }
                i += 1 + data_len;
            }
        }
        applied
    }

    /// Build and transmit a status packet in the request's protocol flavour.
    fn reply(&mut self, request: &ServoPacket<MAX_PARAMS>, error: u8, data: &[u8]) -> bool {
        let mut frame = [0u8; 200];
        let n = match request.protocol {
            ServoProtocolKind::V2 => encode_status_v2(self.node_id, error, data, &mut frame),
            ServoProtocolKind::V1 => encode_status_v1(self.node_id, error, data, &mut frame),
        };
        let Some(n) = n else {
            return false;
        };
        let mut sent = true;
        for chunk in frame[..n].chunks(self.tx_chunk) {
            if self.hw.send(self.tx_id, chunk).is_err() {
                sent = false;
                break;
            }
        }
        sent
    }
}

/// Decode a `READ` request's `(address, length)` parameter pair.
fn decode_addr_len<const P: usize>(packet: &ServoPacket<P>) -> Option<(u16, usize)> {
    let params = packet.params();
    match packet.protocol {
        ServoProtocolKind::V2 => {
            if params.len() < 4 {
                return None;
            }
            Some((
                u16::from_le_bytes([params[0], params[1]]),
                u16::from_le_bytes([params[2], params[3]]) as usize,
            ))
        }
        ServoProtocolKind::V1 => {
            if params.len() < 2 {
                return None;
            }
            Some((params[0] as u16, params[1] as usize))
        }
    }
}

/// Decode a `WRITE` request's `(address, data)` pair.
fn decode_write<const P: usize>(packet: &ServoPacket<P>) -> Option<(u16, &[u8])> {
    let params = packet.params();
    match packet.protocol {
        ServoProtocolKind::V2 => {
            if params.len() < 2 {
                return None;
            }
            Some((u16::from_le_bytes([params[0], params[1]]), &params[2..]))
        }
        ServoProtocolKind::V1 => {
            if params.is_empty() {
                return None;
            }
            Some((params[0] as u16, &params[1..]))
        }
    }
}

/// Encode a Dynamixel v2 status packet (`0x55`), returning the used bytes.
fn encode_status_v2(id: u8, error: u8, data: &[u8], out: &mut [u8]) -> Option<usize> {
    let total = 4 + 2 + 1 + 1 + data.len() + 2; // header + id + len + inst + err + data + crc
    if out.len() < total {
        return None;
    }
    out[..4].copy_from_slice(&[0xFF, 0xFF, 0xFD, 0x00]);
    out[4] = id;
    let len = (data.len() + 4) as u16; // inst + err + data + crc
    out[5..7].copy_from_slice(&len.to_le_bytes());
    out[7] = INST_STATUS;
    out[8] = error;
    out[9..9 + data.len()].copy_from_slice(data);
    let crc = calc_dxl2_crc(&out[..9 + data.len()]);
    out[9 + data.len()..11 + data.len()].copy_from_slice(&crc.to_le_bytes());
    Some(total)
}

/// Encode a Dynamixel v1 status packet (`0x55`), returning the used bytes.
fn encode_status_v1(id: u8, error: u8, data: &[u8], out: &mut [u8]) -> Option<usize> {
    let total = 2 + 1 + 1 + 1 + 1 + data.len() + 1; // header + id + len + inst + err + data + sum
    if out.len() < total {
        return None;
    }
    out[0] = 0xFF;
    out[1] = 0xFF;
    out[2] = id;
    out[3] = (data.len() + 2) as u8; // inst + err + data
    out[4] = INST_STATUS;
    out[5] = error;
    out[6..6 + data.len()].copy_from_slice(data);
    let mut sum = 0u8;
    for &b in &out[2..6 + data.len()] {
        sum = sum.wrapping_add(b);
    }
    out[6 + data.len()] = !sum;
    Some(total)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::table::{RegEntry, RegMap};
    use crate::transport::RegServer;
    use std::vec::Vec;

    /// CAN loopback mock: queued RX packets, recorded TX frames.
    struct MockCan {
        rx: Vec<(u32, Vec<u8>)>,
        tx: Vec<(u32, Vec<u8>)>,
        fail_tx: bool,
    }

    impl MockCan {
        fn new() -> Self {
            Self {
                rx: Vec::new(),
                tx: Vec::new(),
                fail_tx: false,
            }
        }

        fn queue(&mut self, id: u32, data: &[u8]) {
            self.rx.push((id, data.to_vec()));
        }
    }

    impl CanHw for MockCan {
        fn send(&mut self, id: u32, data: &[u8]) -> Result<(), ()> {
            if self.fail_tx {
                return Err(());
            }
            self.tx.push((id, data.to_vec()));
            Ok(())
        }

        fn try_recv(&mut self, id: &mut u32, data: &mut [u8]) -> Result<usize, ()> {
            if self.rx.is_empty() {
                return Err(());
            }
            let (fid, payload) = self.rx.remove(0);
            let n = payload.len().min(data.len());
            *id = fid;
            data[..n].copy_from_slice(&payload[..n]);
            Ok(n)
        }
    }

    type Server = RegServer<(), 64, 8>;

    fn server() -> Server {
        RegServer::new(
            RegMap::<(), 64, 8>::new(())
                .register(RegEntry::rw(0x08, 4))
                .unwrap()
                .register(RegEntry::ro(0x20, 4))
                .unwrap(),
        )
    }

    fn target() -> CanMultibusTarget<MockCan, Server> {
        CanMultibusTarget::new(MockCan::new(), server(), 0x40)
    }

    /// Feed a complete DXL2 frame split into 8-byte CAN packets.
    fn feed(target: &mut CanMultibusTarget<MockCan, Server>, frame: &[u8]) -> Vec<CanServiceOutcome> {
        let id = target.rx_id();
        for chunk in frame.chunks(8) {
            target.hw_mut().queue(id, chunk);
        }
        let mut outcomes = Vec::new();
        loop {
            let outcome = target.poll_service();
            if outcome == CanServiceOutcome::Idle {
                break;
            }
            outcomes.push(outcome);
        }
        outcomes
    }

    /// Build a DXL2 request packet with CRC.
    fn dxl2(id: u8, instruction: u8, params: &[u8]) -> Vec<u8> {
        let mut frame = Vec::new();
        frame.extend_from_slice(&[0xFF, 0xFF, 0xFD, 0x00, id]);
        let len = (params.len() + 3) as u16;
        frame.extend_from_slice(&len.to_le_bytes());
        frame.push(instruction);
        frame.extend_from_slice(params);
        let crc = calc_dxl2_crc(&frame);
        frame.extend_from_slice(&crc.to_le_bytes());
        frame
    }

    #[test]
    fn write_then_read_over_can() {
        let mut t = target();
        let outcomes = feed(&mut t, &dxl2(0x40, INST_WRITE, &[0x08, 0x00, 1, 2, 3, 4]));
        assert!(matches!(
            outcomes[0],
            CanServiceOutcome::RegisterWrite { bytes: 4, applied: Ok(()) }
        ));
        // A status packet was sent on the TX id.
        assert_eq!(t.hw().tx[0].0, 0x100 + (0x40 << 1) + 1);

        let outcomes = feed(&mut t, &dxl2(0x40, INST_READ, &[0x08, 0x00, 0x04, 0x00]));
        assert_eq!(
            outcomes[0],
            CanServiceOutcome::RegisterRead {
                requested: 4,
                delivered: 4
            }
        );
        // The status packet's second chunk starts with the error byte, then
        // the 4 read bytes.
        let last = t.hw().tx.last().unwrap();
        assert_eq!(&last.1[1..5], &[1, 2, 3, 4]);
    }

    #[test]
    fn broadcast_sync_write_hits_own_registers() {
        let mut t = target();
        let mut params = Vec::new();
        params.extend_from_slice(&0x08u16.to_le_bytes());
        params.extend_from_slice(&2u16.to_le_bytes());
        params.extend_from_slice(&[0x40, 0xAA, 0xBB]);
        params.extend_from_slice(&[0x41, 0xCC, 0xDD]);
        params.extend_from_slice(&[0xFE, 0xEE, 0xFF]);
        let outcomes = feed(&mut t, &dxl2(BROADCAST_ID, INST_SYNC_WRITE, &params));
        assert_eq!(outcomes[0], CanServiceOutcome::SyncWrite { nodes: 2 });
        // Re-latch the pointer, then read the two bytes.
        t.transport_mut().on_write(&[0x00, 0x08]).unwrap();
        let mut out = [0u8; 2];
        t.transport_mut().on_read(2, &mut out).unwrap();
        // The node-specific entry is applied after the broadcast one.
        assert_eq!(out, [0xAA, 0xBB]);
    }

    #[test]
    fn ping_replies_and_reboot_is_reported() {
        let mut t = target();
        let outcomes = feed(&mut t, &dxl2(0x40, INST_PING, &[]));
        assert_eq!(outcomes[0], CanServiceOutcome::Ping { replied: true });
        let outcomes = feed(&mut t, &dxl2(0x40, INST_REBOOT, &[]));
        assert_eq!(outcomes[0], CanServiceOutcome::RebootRequested);
    }

    #[test]
    fn frame_for_other_node_is_ignored() {
        let mut t = target();
        let outcomes = feed(&mut t, &dxl2(0x41, INST_PING, &[]));
        assert_eq!(outcomes[0], CanServiceOutcome::Ignored { bytes: 0 });
        assert!(t.hw().tx.is_empty());
    }

    #[test]
    fn fd_mode_uses_64_byte_tx_packets() {
        let server = RegServer::new(
            RegMap::<(), 128, 8>::new(())
                .register(RegEntry::ro(0x00, 64))
                .unwrap(),
        );
        let mut t = CanMultibusTarget::<_, _, 128>::new(MockCan::new(), server, 0x40);
        t.set_fd(true);
        // Read the whole 64-byte register: the status reply is > 64 bytes, so
        // it must be split into 64-byte FD packets.
        let frame = dxl2(0x40, INST_READ, &[0x00, 0x00, 0x40, 0x00]);
        let id = t.rx_id();
        for chunk in frame.chunks(64) {
            t.hw_mut().queue(id, chunk);
        }
        let outcome = t.poll_service();
        assert_eq!(
            outcome,
            CanServiceOutcome::RegisterRead {
                requested: 64,
                delivered: 64
            }
        );
        assert!(t.hw().tx.iter().all(|(_, d)| d.len() <= 64));
        assert!(t.hw().tx.iter().any(|(_, d)| d.len() == 64));
    }

    #[test]
    fn tx_failure_is_reported_not_panicked() {
        let mut t = target();
        t.hw_mut().fail_tx = true;
        let outcomes = feed(&mut t, &dxl2(0x40, INST_PING, &[]));
        assert_eq!(outcomes[0], CanServiceOutcome::Ping { replied: false });
    }
}
