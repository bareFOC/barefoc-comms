//! # hooks — portable `#![no_std]` MultiBus write-hook decoders & seeding helpers
//!
//! Extracted from `bareFOC/src/runners/comms.rs` so register decoding, name
//! sanitization, slot-offset arithmetic, and chunked telemetry packing live in
//! `barefoc-multibus` with host `cargo test` coverage.

use barefoc_core::control_table::{
    ControlTable, REG_SCAN_SENSOR0, REG_SCAN_SENSOR1, REG_SCAN_SENSOR2, REG_SCAN_SENSOR3,
    REG_SCAN_SENSOR_COUNT, REG_SENSOR0_BUS_ADDR, REG_SENSOR0_TYPE, SCAN_SENSOR_RECORD_SIZE,
    SCAN_SENSOR_SLOTS,
};
use barefoc_drivers::comms::registers::RegisterId;
use barefoc_drivers::comms::RegisterBridge;

use crate::profile::{
    sync_rw_from_bridge_multi, MultiMotorState, REG_BOARD_NAME, REG_COUPLING_MASK_OFFSET,
    REG_I2C_PROXY_ADDR, REG_I2C_PROXY_CMD, REG_I2C_PROXY_DATA, REG_I2C_PROXY_LEN,
    REG_I2C_PROXY_REG, REG_I2C_PROXY_STATUS, REG_JOINT0_NAME, REG_JOINT1_NAME, REG_JOINT2_NAME,
    REG_JOINT3_NAME, REG_MAG_SLOT0, REG_MAG_SLOT1, REG_MAG_SLOT2, REG_MAG_SLOT3, REG_MOTOR_SELECT,
    REG_RAW_ANGLE, REG_REBOOT_APP, REG_SENSOR_ANGLE_PLANES, REG_SENSOR_LUT_CTRL,
    REG_SENSOR_LUT_FLAGS, REG_SENSOR_LUT_INDEX, REG_SENSOR_LUT_LEN, REG_SENSOR_LUT_MECH,
    REG_SENSOR_LUT_RAW, REG_SENSOR_MAP,
};
use crate::sensor_lut_bridge::SensorLutStaging;
use crate::table::RegMap;

/// Parse a null-terminated UTF-8 register write into a `&str` using `tmp` as
/// scratch storage, and apply it to `table` according to `offset`.
pub fn apply_name_write(offset: u16, bytes: &[u8], table: &mut ControlTable) {
    let mut tmp = [0u8; 16];
    let n = bytes.len().min(tmp.len());
    tmp[..n].copy_from_slice(&bytes[..n]);
    let s = core::str::from_utf8(tmp.split(|&b| b == 0).next().unwrap_or(&[])).unwrap_or("");
    match offset {
        REG_BOARD_NAME => table.set_board_name(s),
        REG_JOINT0_NAME => table.set_joint_name(0, s),
        REG_JOINT1_NAME => table.set_joint_name(1, s),
        REG_JOINT2_NAME => table.set_joint_name(2, s),
        REG_JOINT3_NAME => table.set_joint_name(3, s),
        _ => {}
    }
}

/// Apply a MultiBus write to `REG_SENSOR_ANGLE_PLANES`, clamping each plane to
/// `0..=2` and returning the bitmask of updated sensor slots (`bit 0..3`).
pub fn apply_angle_planes_write(offset: u16, bytes: &[u8], table: &mut ControlTable) -> u8 {
    let start_slot = offset.saturating_sub(REG_SENSOR_ANGLE_PLANES) as usize;
    let mut dirty = 0u8;
    for (i, &raw) in bytes.iter().enumerate() {
        let slot = start_slot + i;
        if slot < 4 {
            let plane = if raw <= 2 { raw } else { 0 };
            table.set_sensor_angle_plane(slot, plane);
            dirty |= 1u8 << slot;
        }
    }
    dirty
}

/// Map a MultiBus `Sensor{0..3}{Type,BusAddr}` write offset to its canonical
/// [`ControlTable`] byte offset.
pub const fn sensor_slot_control_table_offset(offset: u16) -> Option<usize> {
    const OFF_T0: u16 = RegisterId::Sensor0Type.aligned_offset();
    const OFF_A0: u16 = RegisterId::Sensor0BusAddr.aligned_offset();
    if offset >= OFF_T0 && offset < OFF_T0 + 16 {
        Some(REG_SENSOR0_TYPE + ((offset - OFF_T0) as usize / 4) * 0x20)
    } else if offset >= OFF_A0 && offset < OFF_A0 + 16 {
        Some(REG_SENSOR0_BUS_ADDR + ((offset - OFF_A0) as usize / 4))
    } else {
        None
    }
}

/// Validate a raw coupling-mask write byte. Returns `None` if reserved bits
/// (`!0x3F`) are set (caller should self-clear/reject).
#[inline]
pub const fn validate_coupling_mask_write(bytes: &[u8]) -> Option<u8> {
    if !bytes.is_empty() && (bytes[0] & !0x3F) == 0 {
        Some(bytes[0])
    } else {
        None
    }
}

/// Extract a 4-byte sensor map from a MultiBus write payload.
#[inline]
pub const fn decode_sensor_map_write(bytes: &[u8]) -> Option<[u8; 4]> {
    if bytes.len() >= 4 {
        Some([bytes[0], bytes[1], bytes[2], bytes[3]])
    } else {
        None
    }
}

/// Parse an STM32 pin label like `"PB6"` or `"PA_12"` into `('B', 6)` without
/// heap allocation.
pub fn parse_pin_label(name: &str) -> (char, u8) {
    let mut bytes = name.trim().bytes();
    let mut port = bytes.next().unwrap_or(b'A').to_ascii_uppercase();
    if port == b'P' {
        port = bytes.next().unwrap_or(b'A').to_ascii_uppercase();
    }
    let mut pin: u8 = 0;
    for b in bytes {
        if b == b'_' {
            continue;
        }
        if b.is_ascii_digit() {
            pin = pin.saturating_mul(10).saturating_add(b - b'0');
        } else {
            break;
        }
    }
    (port as char, pin)
}

/// Seed the initial values of `REG_REBOOT_APP`, `REG_I2C_PROXY_*`,
/// `REG_SENSOR_LUT_*`, `REG_SENSOR0..3_{TYPE,BUS_ADDR}`,
/// `REG_SENSOR_ANGLE_PLANES`, `REG_BOARD_NAME`, and `REG_JOINT0..3_NAME` into
/// `map` in place.
#[inline(never)]
pub fn seed_extended_profile_registers<
    const N: usize,
    B: RegisterBridge,
    const CAP: usize,
    const MAX_ENTRIES: usize,
>(
    map: &mut RegMap<MultiMotorState<N, B>, CAP, MAX_ENTRIES>,
    lut_staging: &SensorLutStaging,
    table: &ControlTable,
) {
    const OFF_T0: u16 = RegisterId::Sensor0Type.aligned_offset();
    const OFF_A0: u16 = RegisterId::Sensor0BusAddr.aligned_offset();

    let _ = map.set(REG_REBOOT_APP, &[0]);
    let _ = map.set(REG_I2C_PROXY_CMD, &[0]);
    let _ = map.set(REG_I2C_PROXY_STATUS, &[0]);
    let _ = map.set(REG_I2C_PROXY_ADDR, &[0]);
    let _ = map.set(REG_I2C_PROXY_LEN, &[0]);
    let _ = map.set(REG_I2C_PROXY_REG, &[0]);
    let _ = map.set(REG_I2C_PROXY_DATA, &[0u8; 8]);

    let lut0 = &lut_staging.luts[0];
    let _ = map.set(REG_SENSOR_LUT_CTRL, &[0]);
    let _ = map.set(REG_SENSOR_LUT_FLAGS, &[lut0.flags_byte()]);
    let _ = map.set(REG_SENSOR_LUT_LEN, &[lut0.len]);
    let _ = map.set(REG_SENSOR_LUT_INDEX, &[lut_staging.staged_index]);
    let _ = map.set(REG_SENSOR_LUT_RAW, &lut_staging.staged_raw.to_le_bytes());
    let _ = map.set(REG_SENSOR_LUT_MECH, &lut_staging.staged_mech.to_le_bytes());
    let _ = map.set(REG_RAW_ANGLE, &lut_staging.raw_angles[0].to_le_bytes());

    for i in 0..4usize {
        let ot = OFF_T0 + (i as u16) * 4;
        let oa = OFF_A0 + (i as u16) * 4;
        let _ = map.set(ot, &[table.read_u8(REG_SENSOR0_TYPE + i * 0x20)]);
        let _ = map.set(oa, &[table.read_u8(REG_SENSOR0_BUS_ADDR + i)]);
    }
    let planes = [
        table.sensor_angle_plane(0),
        table.sensor_angle_plane(1),
        table.sensor_angle_plane(2),
        table.sensor_angle_plane(3),
    ];
    let _ = map.set(REG_SENSOR_ANGLE_PLANES, &planes);

    let mut bname_buf = [0u8; 16];
    let bname = table.board_name();
    let bn_len = bname.len().min(15);
    bname_buf[..bn_len].copy_from_slice(&bname.as_bytes()[..bn_len]);
    let _ = map.set(REG_BOARD_NAME, &bname_buf);

    for (j_idx, &j_off) in [
        REG_JOINT0_NAME,
        REG_JOINT1_NAME,
        REG_JOINT2_NAME,
        REG_JOINT3_NAME,
    ]
    .iter()
    .enumerate()
    {
        let mut jbuf = [0u8; 12];
        let jname = table.joint_name(j_idx);
        let jn_len = jname.len().min(11);
        jbuf[..jn_len].copy_from_slice(&jname.as_bytes()[..jn_len]);
        let _ = map.set(j_off, &jbuf);
    }
}

/// Snapshot of read-only HIL & sensor telemetry pushed incrementally to `RegMap`.
#[derive(Clone, Copy, Debug, Default)]
pub struct HilTelemetrySnapshot {
    pub sample_ts_us: u32,
    pub sample_loop_us: u16,
    pub raw_sensor_angle: f32,
    pub phase_current_a: f32,
    pub phase_current_b: f32,
    pub phase_current_c: f32,
}

/// Write the HIL timing/raw-angle/phase-current registers one small write per
/// `with_map` call so high-priority I2C/I3C interrupts are never starved.
pub fn sync_hil_telemetry_chunked<
    const N: usize,
    B: RegisterBridge,
    const CAP: usize,
    const MAX_ENTRIES: usize,
>(
    hil: &HilTelemetrySnapshot,
    mut with_map: impl FnMut(&mut dyn FnMut(&mut RegMap<MultiMotorState<N, B>, CAP, MAX_ENTRIES>)),
) {
    const OFF_SAMPLE_TS: u16 = RegisterId::SampleTimestampUs.aligned_offset();
    const OFF_SAMPLE_LOOP: u16 = RegisterId::SampleLoopTimeUs.aligned_offset();
    const OFF_RAW_ANGLE: u16 = RegisterId::RawSensorAngle.aligned_offset();
    const OFF_PHASE_CUR_A: u16 = RegisterId::PhaseCurrentA.aligned_offset();
    const OFF_PHASE_CUR_B: u16 = RegisterId::PhaseCurrentB.aligned_offset();
    const OFF_PHASE_CUR_C: u16 = RegisterId::PhaseCurrentC.aligned_offset();

    for (off, bytes) in [
        (OFF_SAMPLE_TS, &hil.sample_ts_us.to_le_bytes()[..]),
        (OFF_SAMPLE_LOOP, &hil.sample_loop_us.to_le_bytes()[..]),
        (OFF_RAW_ANGLE, &hil.raw_sensor_angle.to_le_bytes()[..]),
        (OFF_PHASE_CUR_A, &hil.phase_current_a.to_le_bytes()[..]),
        (OFF_PHASE_CUR_B, &hil.phase_current_b.to_le_bytes()[..]),
        (OFF_PHASE_CUR_C, &hil.phase_current_c.to_le_bytes()[..]),
    ] {
        with_map(&mut |map| {
            let _ = map.set(off, bytes);
        });
    }
}

/// Write the four 16-byte magnetic flux slots (`REG_MAG_SLOT0..3`) in chunks.
pub fn sync_mag_slots_chunked<
    const N: usize,
    B: RegisterBridge,
    const CAP: usize,
    const MAX_ENTRIES: usize,
>(
    mags: &[[f32; 4]],
    mut with_map: impl FnMut(&mut dyn FnMut(&mut RegMap<MultiMotorState<N, B>, CAP, MAX_ENTRIES>)),
) {
    for (idx, &slot_off) in [REG_MAG_SLOT0, REG_MAG_SLOT1, REG_MAG_SLOT2, REG_MAG_SLOT3]
        .iter()
        .enumerate()
    {
        let mut buf = [0u8; 16];
        if let Some(m) = mags.get(idx) {
            buf[0..4].copy_from_slice(&m[0].to_le_bytes());
            buf[4..8].copy_from_slice(&m[1].to_le_bytes());
            buf[8..12].copy_from_slice(&m[2].to_le_bytes());
            buf[12..16].copy_from_slice(&m[3].to_le_bytes());
        }
        with_map(&mut |map| {
            let _ = map.set(slot_off, &buf);
        });
    }
}

/// Push RW bridge registers, coupling mask, sensor map, and active `CalibCommand`.
pub fn sync_rw_block<
    const N: usize,
    B: RegisterBridge,
    const CAP: usize,
    const MAX_ENTRIES: usize,
>(
    map: &mut RegMap<MultiMotorState<N, B>, CAP, MAX_ENTRIES>,
    dc_coupling: u8,
    dc_smap: &[u8; 4],
    calib_cmd_for_selected: Option<u8>,
) {
    const OFF_CALIB_CMD: u16 = RegisterId::CalibCommand.aligned_offset();
    sync_rw_from_bridge_multi(map);
    let _ = map.set(REG_COUPLING_MASK_OFFSET, &[dc_coupling]);
    let _ = map.set(REG_SENSOR_MAP, dc_smap);
    if let Some(cmd) = calib_cmd_for_selected {
        let _ = map.set(OFF_CALIB_CMD, &[cmd]);
    }
}

/// Push sensor scan result records into `RegMap`.
pub fn sync_scan_results<
    const N: usize,
    B: RegisterBridge,
    const CAP: usize,
    const MAX_ENTRIES: usize,
>(
    map: &mut RegMap<MultiMotorState<N, B>, CAP, MAX_ENTRIES>,
    count: u8,
    records: &[[u8; 4]; SCAN_SENSOR_SLOTS],
) {
    const OFF_COUNT: u16 = RegisterId::ScanSensorCount.aligned_offset();
    const OFF_S0: u16 = RegisterId::ScanSensor0.aligned_offset();
    let _ = map.set(OFF_COUNT, &[count]);
    for (slot, rec) in records.iter().enumerate() {
        let _ = map.set(OFF_S0 + (slot as u16) * 4, rec);
    }
}

/// Push sensor proxy response bytes and status into both canonical and compact windows.
pub fn sync_proxy_results<
    const N: usize,
    B: RegisterBridge,
    const CAP: usize,
    const MAX_ENTRIES: usize,
>(
    map: &mut RegMap<MultiMotorState<N, B>, CAP, MAX_ENTRIES>,
    data: &[u8],
    status: u8,
) {
    const OFF_SENSOR_PROXY_DATA: u16 = RegisterId::SensorProxyData.aligned_offset();
    const OFF_SENSOR_PROXY_STATUS: u16 = RegisterId::SensorProxyStatus.aligned_offset();
    let _ = map.set(OFF_SENSOR_PROXY_DATA, data);
    let _ = map.set(OFF_SENSOR_PROXY_STATUS, &[status]);
    if data.len() >= 8 {
        let _ = map.set(REG_I2C_PROXY_DATA, &data[..8]);
    }
    let _ = map.set(REG_I2C_PROXY_STATUS, &[status]);
}

/// Push staged LUT metadata + raw shaft angle for the currently selected motor.
pub fn sync_lut_metadata<
    const N: usize,
    B: RegisterBridge,
    const CAP: usize,
    const MAX_ENTRIES: usize,
>(
    map: &mut RegMap<MultiMotorState<N, B>, CAP, MAX_ENTRIES>,
    lut_flags: u8,
    lut_len: u8,
    raw_angle_sel: f32,
    staged: Option<(u8, f32, f32)>,
) {
    let _ = map.set(REG_SENSOR_LUT_FLAGS, &[lut_flags]);
    let _ = map.set(REG_SENSOR_LUT_LEN, &[lut_len]);
    let _ = map.set(REG_RAW_ANGLE, &raw_angle_sel.to_le_bytes());
    if let Some((idx, raw, mech)) = staged {
        let _ = map.set(REG_SENSOR_LUT_INDEX, &[idx]);
        let _ = map.set(REG_SENSOR_LUT_RAW, &raw.to_le_bytes());
        let _ = map.set(REG_SENSOR_LUT_MECH, &mech.to_le_bytes());
    }
}

/// Refresh every read-only `RegisterId` outside `REG_MOTOR_SELECT` one register
/// at a time via `write_ro`, formatting values outside the critical section.
pub fn sync_read_only_registers_chunked(
    read_value: impl Fn(RegisterId) -> Option<([u8; 16], usize)>,
    mut write_ro: impl FnMut(u16, &[u8]),
) {
    for id in RegisterId::ALL {
        let offset = id.aligned_offset();
        if id.is_read_only() && offset != REG_MOTOR_SELECT {
            let width = id.expected_size();
            if let Some((buf, n)) = read_value(id) {
                let len = width.min(n);
                write_ro(offset, &buf[..len]);
            }
        }
    }
}

/// Extract the sensor-scan count and all 4 compact scan records from `table`.
pub fn extract_scan_records(table: &ControlTable) -> (u8, [[u8; 4]; SCAN_SENSOR_SLOTS]) {
    let count = table.read_u8(REG_SCAN_SENSOR_COUNT);
    let mut recs = [[0u8; 4]; SCAN_SENSOR_SLOTS];
    for (slot, &off) in [
        REG_SCAN_SENSOR0,
        REG_SCAN_SENSOR1,
        REG_SCAN_SENSOR2,
        REG_SCAN_SENSOR3,
    ]
    .iter()
    .enumerate()
    {
        for b in 0..SCAN_SENSOR_RECORD_SIZE {
            recs[slot][b] = table.read_u8(off + b);
        }
    }
    (count, recs)
}

/// Returns `true` when staged LUT fields should be pushed into `RegMap`.
#[inline]
pub const fn should_sync_lut_staged(
    lut_dirty: bool,
    handler_rw_dirty: bool,
    write_pending: bool,
) -> bool {
    (lut_dirty || handler_rw_dirty) && !write_pending
}

/// Read and encode a single register value from either the selected motor
/// (`id <= 0x6C`) or motor 0 (board-global registers).
pub fn read_ro_register_bytes(
    id: RegisterId,
    selected_motor: &impl RegisterBridge,
    motor0: &impl RegisterBridge,
) -> Option<([u8; 16], usize)> {
    let res = if (id as u8) <= 0x6C {
        selected_motor.read_reg(id)
    } else {
        motor0.read_reg(id)
    };
    let val = res.ok()?;
    let mut buf = [0u8; 16];
    let n = val.to_bytes(&mut buf).ok()?;
    Some((buf, n))
}

/// Read the 4 per-slot sensor supported-mask words from `table`.
pub fn seed_slot_supported_masks_from_table(table: &ControlTable) -> [u16; 4] {
    core::array::from_fn(|i| table.sensor_supported_mask(i))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_pin_labels_without_alloc() {
        assert_eq!(parse_pin_label("PB6"), ('B', 6));
        assert_eq!(parse_pin_label("pa_12"), ('A', 12));
        assert_eq!(parse_pin_label("  PC15 "), ('C', 15));
    }

    #[test]
    fn validates_coupling_mask_and_sensor_map() {
        assert_eq!(validate_coupling_mask_write(&[0x01]), Some(0x01));
        assert_eq!(validate_coupling_mask_write(&[0x40]), None);
        assert_eq!(validate_coupling_mask_write(&[]), None);
        assert_eq!(decode_sensor_map_write(&[1, 2, 3]), None);
        assert_eq!(decode_sensor_map_write(&[1, 2, 3, 4]), Some([1, 2, 3, 4]));
    }

    #[test]
    fn applies_names_and_angle_planes() {
        let mut table = ControlTable::new();
        apply_name_write(REG_BOARD_NAME, b"fishy\0junk", &mut table);
        assert_eq!(table.board_name(), "fishy");

        let dirty = apply_angle_planes_write(REG_SENSOR_ANGLE_PLANES, &[1, 9, 2], &mut table);
        assert_eq!(dirty, 0b0111);
        assert_eq!(table.sensor_angle_plane(0), 1);
        assert_eq!(table.sensor_angle_plane(1), 0); // clamped out-of-range
        assert_eq!(table.sensor_angle_plane(2), 2);
    }

    #[test]
    fn maps_sensor_slot_offsets() {
        const OFF_T1: u16 = RegisterId::Sensor0Type.aligned_offset() + 4;
        const OFF_A2: u16 = RegisterId::Sensor0BusAddr.aligned_offset() + 8;
        assert_eq!(sensor_slot_control_table_offset(OFF_T1), Some(REG_SENSOR0_TYPE + 0x20));
        assert_eq!(sensor_slot_control_table_offset(OFF_A2), Some(REG_SENSOR0_BUS_ADDR + 2));
        assert_eq!(sensor_slot_control_table_offset(0), None);
    }

    #[test]
    fn extracts_scan_records_and_gates_lut_sync() {
        let mut table = ControlTable::new();
        table.write_u8(REG_SCAN_SENSOR_COUNT, 2);
        table.write_u8(REG_SCAN_SENSOR0, 0x01);
        table.write_u8(REG_SCAN_SENSOR0 + 1, 0x22);
        table.write_u8(REG_SCAN_SENSOR3 + 2, 0xAB);
        let (count, recs) = extract_scan_records(&table);
        assert_eq!(count, 2);
        assert_eq!(recs[0][0], 0x01);
        assert_eq!(recs[0][1], 0x22);
        assert_eq!(recs[3][2], 0xAB);

        assert!(should_sync_lut_staged(true, false, false));
        assert!(should_sync_lut_staged(false, true, false));
        assert!(!should_sync_lut_staged(true, true, true));
        assert!(!should_sync_lut_staged(false, false, false));

        let masks = seed_slot_supported_masks_from_table(&table);
        assert_eq!(masks.len(), 4);
    }

    #[test]
    fn read_ro_register_bytes_routes_motor_vs_global() {
        use barefoc_drivers::comms::registers::{RegisterError, RegisterValue};
        struct FakeBridge(u8);
        impl RegisterBridge for FakeBridge {
            fn read_reg(&self, _id: RegisterId) -> Result<RegisterValue, RegisterError> {
                Ok(RegisterValue::U8(self.0))
            }
            fn write_reg(
                &mut self,
                _id: RegisterId,
                _value: RegisterValue,
            ) -> Result<(), RegisterError> {
                Ok(())
            }
        }
        let sel = FakeBridge(7);
        let m0 = FakeBridge(42);
        let (b_sel, n_sel) = read_ro_register_bytes(RegisterId::Enable, &sel, &m0).unwrap();
        assert_eq!(&b_sel[..n_sel], &[7]);
        let (b_glob, n_glob) =
            read_ro_register_bytes(RegisterId::ScanSensorCount, &sel, &m0).unwrap();
        assert_eq!(&b_glob[..n_glob], &[42]);
    }
}
