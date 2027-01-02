//! # hooks — portable `#![no_std]` MultiBus write-hook decoders & seeding helpers
//!
//! Extracted from `bareFOC/src/runners/comms.rs` so register decoding, name
//! sanitization, slot-offset arithmetic, and chunked telemetry packing live in
//! `barefoc-multibus` with host `cargo test` coverage.

use barefoc_core::control_table::{
    encode_slot_supported_mask, ControlTable, REG_SCAN_SENSOR0, REG_SCAN_SENSOR1, REG_SCAN_SENSOR2,
    REG_SCAN_SENSOR3, REG_SCAN_SENSOR_COUNT, REG_SENSOR0_BUS_ADDR, REG_SENSOR0_TYPE,
    SCAN_SENSOR_RECORD_SIZE, SCAN_SENSOR_SLOTS, SENSOR_MASK_LOCKED_BIT,
};
use barefoc_core::SENSOR_PROXY_MAX_LEN;
use barefoc_drivers::comms::registers::RegisterId;
use barefoc_drivers::comms::RegisterBridge;

use crate::profile::{
    sync_rw_from_bridge_multi, MultiMotorState, REG_BOARD_NAME, REG_COUPLING_MASK_OFFSET,
    REG_DISABLE_MODES, REG_I2C_PROXY_ADDR, REG_I2C_PROXY_CMD, REG_I2C_PROXY_DATA,
    REG_I2C_PROXY_LEN, REG_I2C_PROXY_REG, REG_I2C_PROXY_STATUS, REG_I2C1_DIAG, REG_JOINT0_NAME,
    REG_JOINT1_NAME, REG_JOINT2_NAME, REG_JOINT3_NAME, REG_MAG_SLOT0, REG_MAG_SLOT1, REG_MAG_SLOT2,
    REG_MAG_SLOT3, REG_MOTOR_SELECT, REG_RAW_ANGLE, REG_REBOOT_APP, REG_SENSOR_ANGLE_PLANES,
    REG_SENSOR_FAULT_CAUSE, REG_SENSOR_LUT_CTRL, REG_SENSOR_LUT_FLAGS, REG_SENSOR_LUT_INDEX,
    REG_SENSOR_LUT_LEN, REG_SENSOR_LUT_MECH, REG_SENSOR_LUT_RAW, REG_SENSOR_MAG_RANGES,
    REG_SENSOR_MAP, REG_SET_ZERO_CMD,
};
use crate::sensor_lut_bridge::SensorLutStaging;
use crate::table::{RegMap, WriteHookFn};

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

/// Apply a MultiBus write to `REG_SENSOR_MAG_RANGES`, masking each byte with
/// `0x03` (`bit 0` = `Z_RANGE`, `bit 1` = `X_Y_RANGE`) and returning the bitmask
/// of updated sensor slots (`bit 0..3`).
pub fn apply_mag_ranges_write(offset: u16, bytes: &[u8], table: &mut ControlTable) -> u8 {
    let start_slot = offset.saturating_sub(REG_SENSOR_MAG_RANGES) as usize;
    let mut dirty = 0u8;
    for (i, &raw) in bytes.iter().enumerate() {
        let slot = start_slot + i;
        if slot < 4 {
            table.set_sensor_mag_range(slot, raw & 0x03);
            dirty |= 1u8 << slot;
        }
    }
    dirty
}

/// Apply a MultiBus write to `REG_DISABLE_MODES`, clamping values other than `1`
/// (`Brake`) to `0` (`Coast`), and returning the bitmask of updated motor slots
/// (`bit 0..3`).
pub fn apply_disable_modes_write(offset: u16, bytes: &[u8], table: &mut ControlTable) -> u8 {
    let start_slot = offset.saturating_sub(REG_DISABLE_MODES) as usize;
    let mut dirty = 0u8;
    for (i, &raw) in bytes.iter().enumerate() {
        let slot = start_slot + i;
        if slot < 4 {
            let mode = if raw == 1 { 1 } else { 0 };
            table.set_disable_mode(slot, mode);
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

/// If `offset` addresses `Sensor{0..3}BusAddr`, return the 0-based slot index.
pub const fn sensor_slot_bus_addr_index(offset: u16) -> Option<usize> {
    const OFF_A0: u16 = RegisterId::Sensor0BusAddr.aligned_offset();
    if offset >= OFF_A0 && offset < OFF_A0 + 16 {
        Some((offset - OFF_A0) as usize / 4)
    } else {
        None
    }
}

/// Validate a 7-bit I2C sensor bus address write.
///
/// Allows `0x00` (unassigned), standard 7-bit addresses `0x08..=0x77`, and
/// `0x78` (used by MagnTek/TI TMAG5273-C hardware variants). Rejects reserved
/// low addresses `0x01..=0x07` (such as a stray `SensorType::Tmag5273 = 0x02`)
/// and out-of-range values `0x79..=0xFF`.
#[inline]
pub const fn is_valid_i2c_sensor_addr(addr: u8) -> bool {
    addr == 0 || (addr >= 0x08 && addr <= 0x78)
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
    let _ = map.set(REG_SET_ZERO_CMD, &[0]);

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

    let ranges = [
        table.sensor_mag_range(0),
        table.sensor_mag_range(1),
        table.sensor_mag_range(2),
        table.sensor_mag_range(3),
    ];
    let _ = map.set(REG_SENSOR_MAG_RANGES, &ranges);

    let disable_modes = [
        table.disable_mode(0),
        table.disable_mode(1),
        table.disable_mode(2),
        table.disable_mode(3),
    ];
    let _ = map.set(REG_DISABLE_MODES, &disable_modes);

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

/// Encode per-slot `(supported_mask, runtime_configurable)` descriptors into
/// the 4-slot supported-mask array, returning `fallback` when `slots` is empty.
///
/// Unused slots above `slots.len()` default to [`SENSOR_MASK_LOCKED_BIT`].
pub fn compute_slot_supported_masks(slots: &[(u16, bool)], fallback: [u16; 4]) -> [u16; 4] {
    if slots.is_empty() {
        return fallback;
    }
    let mut out = [SENSOR_MASK_LOCKED_BIT; 4];
    for (dst, &(supported_mask, runtime_configurable)) in out.iter_mut().zip(slots.iter()) {
        *dst = encode_slot_supported_mask(supported_mask, runtime_configurable);
    }
    out
}

/// Write-hook bundle for the extended MultiBus profile surface wired by
/// [`register_extended_profile_hooks`].
pub struct ExtendedProfileHooks<const N: usize, B: RegisterBridge> {
    pub cmd_scan_sensors: WriteHookFn<MultiMotorState<N, B>>,
    pub sensor_proxy_cmd: WriteHookFn<MultiMotorState<N, B>>,
    pub sensor_lut_ctrl: WriteHookFn<MultiMotorState<N, B>>,
    pub sensor_lut_index: WriteHookFn<MultiMotorState<N, B>>,
    pub sensor_lut_raw: WriteHookFn<MultiMotorState<N, B>>,
    pub sensor_lut_mech: WriteHookFn<MultiMotorState<N, B>>,
    pub reboot_app: WriteHookFn<MultiMotorState<N, B>>,
    pub i2c_proxy_cmd: WriteHookFn<MultiMotorState<N, B>>,
    pub i2c_proxy_addr: WriteHookFn<MultiMotorState<N, B>>,
    pub i2c_proxy_len: WriteHookFn<MultiMotorState<N, B>>,
    pub i2c_proxy_reg: WriteHookFn<MultiMotorState<N, B>>,
    pub i2c_proxy_data: WriteHookFn<MultiMotorState<N, B>>,
    pub sensor_slot_config: WriteHookFn<MultiMotorState<N, B>>,
    pub sensor_angle_planes: WriteHookFn<MultiMotorState<N, B>>,
    pub sensor_mag_ranges: WriteHookFn<MultiMotorState<N, B>>,
    pub disable_modes: WriteHookFn<MultiMotorState<N, B>>,
    pub name_write: WriteHookFn<MultiMotorState<N, B>>,
    pub set_zero_cmd: WriteHookFn<MultiMotorState<N, B>>,
}

/// Attach all extended profile write hooks (scan, proxy, LUT, reboot-app,
/// sensor slot config, angle planes, and board/joint names) onto `map` in place.
///
/// Marked `#[inline(never)]` to keep the caller's STM32H5 cold-boot stack frame
/// bounded.
#[inline(never)]
pub fn register_extended_profile_hooks<
    const N: usize,
    B: RegisterBridge,
    const CAP: usize,
    const MAX_ENTRIES: usize,
>(
    map: &mut RegMap<MultiMotorState<N, B>, CAP, MAX_ENTRIES>,
    hooks: &ExtendedProfileHooks<N, B>,
) {
    const OFF_CMD_SCAN: u16 = RegisterId::CmdScanSensors.aligned_offset();
    const OFF_PROXY_CMD: u16 = RegisterId::SensorProxyCmd.aligned_offset();
    const OFF_T0: u16 = RegisterId::Sensor0Type.aligned_offset();
    const OFF_A0: u16 = RegisterId::Sensor0BusAddr.aligned_offset();

    let _ = map.set_write_hook(OFF_CMD_SCAN, hooks.cmd_scan_sensors);
    let _ = map.set_write_hook(OFF_PROXY_CMD, hooks.sensor_proxy_cmd);
    let _ = map.set_write_hook(REG_SENSOR_LUT_CTRL, hooks.sensor_lut_ctrl);
    let _ = map.set_write_hook(REG_SENSOR_LUT_INDEX, hooks.sensor_lut_index);
    let _ = map.set_write_hook(REG_SENSOR_LUT_RAW, hooks.sensor_lut_raw);
    let _ = map.set_write_hook(REG_SENSOR_LUT_MECH, hooks.sensor_lut_mech);
    let _ = map.set_write_hook(REG_REBOOT_APP, hooks.reboot_app);
    let _ = map.set_write_hook(REG_I2C_PROXY_CMD, hooks.i2c_proxy_cmd);
    let _ = map.set_write_hook(REG_I2C_PROXY_ADDR, hooks.i2c_proxy_addr);
    let _ = map.set_write_hook(REG_I2C_PROXY_LEN, hooks.i2c_proxy_len);
    let _ = map.set_write_hook(REG_I2C_PROXY_REG, hooks.i2c_proxy_reg);
    let _ = map.set_write_hook(REG_I2C_PROXY_DATA, hooks.i2c_proxy_data);
    let _ = map.set_write_hook(REG_SET_ZERO_CMD, hooks.set_zero_cmd);
    for i in 0..4usize {
        let _ = map.set_write_hook(OFF_T0 + (i as u16) * 4, hooks.sensor_slot_config);
        let _ = map.set_write_hook(OFF_A0 + (i as u16) * 4, hooks.sensor_slot_config);
    }
    let _ = map.set_write_hook(REG_SENSOR_ANGLE_PLANES, hooks.sensor_angle_planes);
    let _ = map.set_write_hook(REG_SENSOR_MAG_RANGES, hooks.sensor_mag_ranges);
    let _ = map.set_write_hook(REG_DISABLE_MODES, hooks.disable_modes);
    let _ = map.set_write_hook(REG_BOARD_NAME, hooks.name_write);
    for &j_off in &[
        REG_JOINT0_NAME,
        REG_JOINT1_NAME,
        REG_JOINT2_NAME,
        REG_JOINT3_NAME,
    ] {
        let _ = map.set_write_hook(j_off, hooks.name_write);
    }
}

/// Pending synchronization flags consumed at the start of a telemetry sync pass.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SyncDirtyFlags {
    pub rw_dirty: bool,
    pub scan_dirty: bool,
    pub proxy_dirty: bool,
    pub write_pending: bool,
}

/// Snapshot of staged `SensorLut1D` metadata and unlinearized raw angle for the
/// currently selected motor.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LutMetadataSnapshot {
    pub flags: u8,
    pub len: u8,
    pub staged_index: u8,
    pub staged_raw: f32,
    pub staged_mech: f32,
    pub staged_dirty: bool,
    pub raw_angle: f32,
}

/// Narrow `#![no_std]` host abstraction supplying snapshots and field-level
/// motor sync to [`sync_telemetry_all_chunked`] without exposing platform locks
/// (`BASEPRI=0x10`), Embassy types, or concrete servo-state wrappers.
pub trait TargetSyncHost<B: RegisterBridge> {
    /// Take and clear `rw_dirty`, `scan_dirty`, and `proxy_dirty`, and read the
    /// current `write_pending` state.
    fn take_dirty_flags(&mut self) -> SyncDirtyFlags;

    /// Re-mark the RW block as dirty when an RW sync is deferred because a host
    /// write frame is still pending.
    fn remark_rw_dirty(&mut self);

    /// Read the current coupling mask and 4-byte sensor map.
    fn coupling_and_sensor_map(&self) -> (u8, [u8; 4]);

    /// Snapshot the current HIL timing, raw angle, and phase current telemetry.
    fn hil_telemetry(&self) -> HilTelemetrySnapshot;

    /// Copy motor `idx` (`0..N`) into `dst`. When `copy_rw` is `true`, copy all
    /// RW and RO fields; otherwise copy RO fields only so pending host writes
    /// are preserved.
    fn copy_motor_into(&self, idx: usize, dst: &mut B, copy_rw: bool);

    /// Return the `CalibCommand` byte for motor `idx` (`0..N`).
    fn calib_cmd_for_motor(&self, idx: usize) -> u8;

    /// Return the four `[Bx, By, Bz, |B|]` magnetic flux slots.
    fn mag_slots(&self) -> [[f32; 4]; 4];

    /// Read sensor scan results `(count, records)` when `scan_dirty` is set.
    fn read_scan_results(&self) -> (u8, [[u8; 4]; SCAN_SENSOR_SLOTS]);

    /// Read sensor proxy response `(data, status)` when `proxy_dirty` is set.
    fn read_proxy_results(&self) -> ([u8; SENSOR_PROXY_MAX_LEN], u8);

    /// Read and clear `staged_dirty` for the LUT metadata of selected motor `sel`.
    fn take_lut_metadata(&mut self, sel: usize) -> LutMetadataSnapshot;

    /// Read and encode a single read-only `RegisterId` for selected motor `sel`
    /// (board-global registers route to motor 0).
    fn read_ro_register(&self, id: RegisterId, sel: usize) -> Option<([u8; 16], usize)>;

    /// Return the per-motor `SENSOR_FAULT` sub-cause diagnostic bytes (`0..=3`).
    fn sensor_fault_causes(&self) -> [u8; 4] {
        [0; 4]
    }

    /// Return the 4-byte `I2C1` runtime error diagnostic snapshot (`0x03EC..=0x03EF`).
    fn i2c1_diag(&self) -> [u8; 4] {
        [0; 4]
    }
}

/// Orchestrate a full chunked telemetry sync into `RegMap` in order:
/// 1. Read dirty flags, coupling/sensor-map, and HIL telemetry snapshots.
/// 2. Read `(live_selected, handler_rw_dirty)` from `map`.
/// 3. Copy each motor slot `0..N` (full copy when `rw_dirty && !write_pending`,
///    otherwise RO-only copy).
/// 4. If `(rw_dirty || handler_rw_dirty) && !write_pending`, run
///    [`sync_rw_block`]; else if `rw_dirty && write_pending`, call
///    [`TargetSyncHost::remark_rw_dirty`].
/// 5. Run [`sync_hil_telemetry_chunked`].
/// 6. Run [`sync_mag_slots_chunked`].
/// 7. If `scan_dirty`, run [`sync_scan_results`].
/// 8. If `proxy_dirty`, run [`sync_proxy_results`].
/// 9. Take LUT metadata for selected motor and run [`sync_lut_metadata`]
///    (gated by [`should_sync_lut_staged`]).
/// 10. Run [`sync_read_only_registers_chunked`] through `with_map(true, ...)`
///     so hosts can skip RO writes when a bus address match is pending.
///
/// Each chunk yields between separate `with_map` calls so high-priority bus
/// interrupts are never starved.
pub fn sync_telemetry_all_chunked<
    const N: usize,
    B: RegisterBridge,
    const CAP: usize,
    const MAX_ENTRIES: usize,
    H: TargetSyncHost<B>,
>(
    host: &mut H,
    mut with_map: impl FnMut(
        bool,
        &mut dyn FnMut(&mut RegMap<MultiMotorState<N, B>, CAP, MAX_ENTRIES>),
    ),
) {
    let flags = host.take_dirty_flags();
    let (dc_coupling, dc_smap) = host.coupling_and_sensor_map();
    let hil = host.hil_telemetry();

    let mut live_selected = 0u8;
    let mut handler_rw_dirty = false;
    with_map(false, &mut |map| {
        live_selected = map.handler().selected();
        handler_rw_dirty = map.handler().rw_dirty;
    });

    let copy_rw = flags.rw_dirty && !flags.write_pending;
    for i in 0..N {
        with_map(false, &mut |map| {
            let dst = &mut map.handler().motors[i];
            host.copy_motor_into(i, dst, copy_rw);
        });
    }

    let mut aborted = false;
    if (flags.rw_dirty || handler_rw_dirty) && !flags.write_pending {
        with_map(false, &mut |map| {
            if map.handler().selected() != live_selected {
                aborted = true;
                return;
            }
            let calib_cmd = if flags.rw_dirty {
                let sel = (live_selected as usize).min(N.saturating_sub(1));
                Some(host.calib_cmd_for_motor(sel))
            } else {
                None
            };
            sync_rw_block(map, dc_coupling, &dc_smap, calib_cmd);
        });
    } else if flags.rw_dirty && flags.write_pending {
        host.remark_rw_dirty();
    }
    if aborted {
        if flags.rw_dirty {
            host.remark_rw_dirty();
        }
        return;
    }

    sync_hil_telemetry_chunked(&hil, |f| with_map(false, f));

    let mags = host.mag_slots();
    sync_mag_slots_chunked(&mags, |f| with_map(false, f));

    if flags.scan_dirty {
        let (count, records) = host.read_scan_results();
        with_map(false, &mut |map| {
            sync_scan_results(map, count, &records);
        });
    }

    if flags.proxy_dirty {
        let (data, status) = host.read_proxy_results();
        with_map(false, &mut |map| {
            sync_proxy_results(map, &data, status);
        });
    }

    let sel = (live_selected as usize).min(N.saturating_sub(1));
    let lut = host.take_lut_metadata(sel);
    let staged = if should_sync_lut_staged(lut.staged_dirty, handler_rw_dirty, flags.write_pending)
    {
        Some((lut.staged_index, lut.staged_raw, lut.staged_mech))
    } else {
        None
    };
    with_map(false, &mut |map| {
        if map.handler().selected() != live_selected {
            aborted = true;
            return;
        }
        sync_lut_metadata(map, lut.flags, lut.len, lut.raw_angle, staged);
    });
    if aborted {
        return;
    }

    let fault_causes = host.sensor_fault_causes();
    let i2c1_diag = host.i2c1_diag();
    with_map(true, &mut |map| {
        let _ = map.set(REG_SENSOR_FAULT_CAUSE, &fault_causes);
        let _ = map.set(REG_I2C1_DIAG, &i2c1_diag);
    });

    let aborted = core::cell::Cell::new(false);
    sync_read_only_registers_chunked(
        |id| {
            if aborted.get() {
                None
            } else {
                host.read_ro_register(id, sel)
            }
        },
        |offset, bytes| {
            if aborted.get() {
                return;
            }
            with_map(true, &mut |map| {
                if map.handler().selected() != live_selected {
                    aborted.set(true);
                    return;
                }
                let _ = map.set(offset, bytes);
            });
        },
    );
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
    fn applies_mag_ranges() {
        let mut table = ControlTable::new();
        let dirty = apply_mag_ranges_write(REG_SENSOR_MAG_RANGES, &[0x00, 0xFF, 0x02, 0x01], &mut table);
        assert_eq!(dirty, 0b1111);
        assert_eq!(table.sensor_mag_range(0), 0x00);
        assert_eq!(table.sensor_mag_range(1), 0x03); // masked & 0x03
        assert_eq!(table.sensor_mag_range(2), 0x02);
        assert_eq!(table.sensor_mag_range(3), 0x01);

        let dirty2 = apply_mag_ranges_write(REG_SENSOR_MAG_RANGES + 2, &[0x00], &mut table);
        assert_eq!(dirty2, 0b0100);
        assert_eq!(table.sensor_mag_range(2), 0x00);
        assert_eq!(table.sensor_mag_range(0), 0x00);
        assert_eq!(table.sensor_mag_range(1), 0x03);
        assert_eq!(table.sensor_mag_range(3), 0x01);
    }

    #[test]
    fn applies_disable_modes() {
        let mut table = ControlTable::new();
        let dirty = apply_disable_modes_write(REG_DISABLE_MODES, &[1, 0, 2, 0xFF], &mut table);
        assert_eq!(dirty, 0b1111);
        assert_eq!(table.disable_mode(0), 1);
        assert_eq!(table.disable_mode(1), 0);
        assert_eq!(table.disable_mode(2), 0); // clamped
        assert_eq!(table.disable_mode(3), 0); // erased/unknown clamped to Coast

        let dirty2 = apply_disable_modes_write(REG_DISABLE_MODES + 2, &[1], &mut table);
        assert_eq!(dirty2, 0b0100);
        assert_eq!(table.disable_mode(0), 1);
        assert_eq!(table.disable_mode(1), 0);
        assert_eq!(table.disable_mode(2), 1);
        assert_eq!(table.disable_mode(3), 0);
    }

    #[test]
    fn maps_sensor_slot_offsets() {
        const OFF_T1: u16 = RegisterId::Sensor0Type.aligned_offset() + 4;
        const OFF_A2: u16 = RegisterId::Sensor0BusAddr.aligned_offset() + 8;
        assert_eq!(sensor_slot_control_table_offset(OFF_T1), Some(REG_SENSOR0_TYPE + 0x20));
        assert_eq!(sensor_slot_control_table_offset(OFF_A2), Some(REG_SENSOR0_BUS_ADDR + 2));
        assert_eq!(sensor_slot_control_table_offset(0), None);
        assert_eq!(sensor_slot_bus_addr_index(OFF_A2), Some(2));
        assert_eq!(sensor_slot_bus_addr_index(OFF_T1), None);
    }

    #[test]
    fn validates_i2c_sensor_addresses() {
        assert!(is_valid_i2c_sensor_addr(0x00)); // unassigned
        assert!(is_valid_i2c_sensor_addr(0x22)); // TMAG5273-B
        assert!(is_valid_i2c_sensor_addr(0x35)); // TMAG5273-A
        assert!(is_valid_i2c_sensor_addr(0x78)); // TMAG5273-C
        assert!(!is_valid_i2c_sensor_addr(0x01));
        assert!(!is_valid_i2c_sensor_addr(0x02)); // stray SensorType::Tmag5273
        assert!(!is_valid_i2c_sensor_addr(0x07));
        assert!(!is_valid_i2c_sensor_addr(0x79));
        assert!(!is_valid_i2c_sensor_addr(0xFF));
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

    #[test]
    fn compute_slot_supported_masks_handles_empty_and_partial() {
        let fallback = [1, 2, 3, 4];
        assert_eq!(compute_slot_supported_masks(&[], fallback), fallback);

        let masks = compute_slot_supported_masks(&[(0x0003, true), (0x0005, false)], fallback);
        assert_eq!(masks[0], encode_slot_supported_mask(0x0003, true));
        assert_eq!(masks[1], encode_slot_supported_mask(0x0005, false));
        assert_eq!(masks[2], SENSOR_MASK_LOCKED_BIT);
        assert_eq!(masks[3], SENSOR_MASK_LOCKED_BIT);
    }

    mod sync_all_tests {
        use super::*;
        use crate::profile::multi_motor_profile_into;
        use barefoc_drivers::comms::registers::{RegisterError, RegisterValue};
        use std::cell::RefCell;
        use std::vec::Vec;

        #[derive(Clone, Copy, Default)]
        struct TestBridge {
            rw_val: u8,
            ro_val: u8,
        }

        impl RegisterBridge for TestBridge {
            fn read_reg(&self, id: RegisterId) -> Result<RegisterValue, RegisterError> {
                match id {
                    RegisterId::Enable => Ok(RegisterValue::U8(self.rw_val)),
                    other if other.is_read_only() && other.expected_size() == 1 => {
                        Ok(RegisterValue::U8(self.ro_val))
                    }
                    other => Err(RegisterError::UnknownRegister(other as u8)),
                }
            }
            fn write_reg(
                &mut self,
                id: RegisterId,
                value: RegisterValue,
            ) -> Result<(), RegisterError> {
                if id == RegisterId::Enable {
                    if let RegisterValue::U8(v) = value {
                        self.rw_val = v;
                    }
                }
                Ok(())
            }
        }

        struct FakeSyncHost<'a> {
            flags: SyncDirtyFlags,
            remarked_rw_dirty: bool,
            coupling: u8,
            smap: [u8; 4],
            hil: HilTelemetrySnapshot,
            motors: [TestBridge; 2],
            calib_cmds: [u8; 2],
            mags: [[f32; 4]; 4],
            scan_count: u8,
            scan_records: [[u8; 4]; SCAN_SENSOR_SLOTS],
            proxy_data: [u8; SENSOR_PROXY_MAX_LEN],
            proxy_status: u8,
            lut: LutMetadataSnapshot,
            copy_rw_calls: &'a RefCell<Vec<(usize, bool)>>,
            events: &'a RefCell<Vec<&'static str>>,
            scan_called: &'a RefCell<bool>,
            proxy_called: &'a RefCell<bool>,
        }

        impl TargetSyncHost<TestBridge> for FakeSyncHost<'_> {
            fn take_dirty_flags(&mut self) -> SyncDirtyFlags {
                self.events.borrow_mut().push("take_dirty_flags");
                let out = self.flags;
                self.flags.rw_dirty = false;
                self.flags.scan_dirty = false;
                self.flags.proxy_dirty = false;
                out
            }

            fn remark_rw_dirty(&mut self) {
                self.events.borrow_mut().push("remark_rw_dirty");
                self.remarked_rw_dirty = true;
                self.flags.rw_dirty = true;
            }

            fn coupling_and_sensor_map(&self) -> (u8, [u8; 4]) {
                self.events.borrow_mut().push("coupling_and_sensor_map");
                (self.coupling, self.smap)
            }

            fn hil_telemetry(&self) -> HilTelemetrySnapshot {
                self.events.borrow_mut().push("hil_telemetry");
                self.hil
            }

            fn copy_motor_into(&self, idx: usize, dst: &mut TestBridge, copy_rw: bool) {
                self.copy_rw_calls.borrow_mut().push((idx, copy_rw));
                self.events.borrow_mut().push("copy_motor_into");
                dst.ro_val = self.motors[idx].ro_val;
                if copy_rw {
                    dst.rw_val = self.motors[idx].rw_val;
                }
            }

            fn calib_cmd_for_motor(&self, idx: usize) -> u8 {
                self.events.borrow_mut().push("calib_cmd_for_motor");
                self.calib_cmds[idx]
            }

            fn mag_slots(&self) -> [[f32; 4]; 4] {
                self.events.borrow_mut().push("mag_slots");
                self.mags
            }

            fn read_scan_results(&self) -> (u8, [[u8; 4]; SCAN_SENSOR_SLOTS]) {
                *self.scan_called.borrow_mut() = true;
                self.events.borrow_mut().push("read_scan_results");
                (self.scan_count, self.scan_records)
            }

            fn read_proxy_results(&self) -> ([u8; SENSOR_PROXY_MAX_LEN], u8) {
                *self.proxy_called.borrow_mut() = true;
                self.events.borrow_mut().push("read_proxy_results");
                (self.proxy_data, self.proxy_status)
            }

            fn take_lut_metadata(&mut self, _sel: usize) -> LutMetadataSnapshot {
                self.events.borrow_mut().push("take_lut_metadata");
                let out = self.lut;
                self.lut.staged_dirty = false;
                out
            }

            fn read_ro_register(&self, id: RegisterId, sel: usize) -> Option<([u8; 16], usize)> {
                read_ro_register_bytes(id, &self.motors[sel], &self.motors[0])
            }
        }

        fn make_test_map() -> RegMap<MultiMotorState<2, TestBridge>, 1024, 228> {
            let mut map = RegMap::new(MultiMotorState::new([
                TestBridge { rw_val: 9, ro_val: 0 },
                TestBridge { rw_val: 8, ro_val: 0 },
            ]));
            multi_motor_profile_into(
                &mut map,
                [
                    TestBridge { rw_val: 9, ro_val: 0 },
                    TestBridge { rw_val: 8, ro_val: 0 },
                ],
            );
            let _ = map.set(REG_COUPLING_MASK_OFFSET, &[0x11]);
            let _ = map.set(REG_SENSOR_MAP, &[9, 9, 9, 9]);
            let _ = map.set(RegisterId::CalibCommand.aligned_offset(), &[0x55]);
            let _ = map.set(REG_SENSOR_LUT_INDEX, &[0x03]);
            let _ = map.set(REG_SENSOR_LUT_RAW, &1.25f32.to_le_bytes());
            let _ = map.set(REG_SENSOR_LUT_MECH, &2.5f32.to_le_bytes());
            let _ = map.set(REG_I2C_PROXY_STATUS, &[0xEE]);
            let _ = map.set(RegisterId::ScanSensorCount.aligned_offset(), &[0x07]);
            map
        }

        #[test]
        fn rw_sync_defers_and_remarks_dirty_when_write_pending() {
            let mut map = make_test_map();
            let copy_rw_calls = RefCell::new(Vec::new());
            let events = RefCell::new(Vec::new());
            let scan_called = RefCell::new(false);
            let proxy_called = RefCell::new(false);
            let mut host = FakeSyncHost {
                flags: SyncDirtyFlags {
                    rw_dirty: true,
                    scan_dirty: false,
                    proxy_dirty: false,
                    write_pending: true,
                },
                remarked_rw_dirty: false,
                coupling: 0x05,
                smap: [1, 2, 3, 4],
                hil: HilTelemetrySnapshot::default(),
                motors: [
                    TestBridge { rw_val: 1, ro_val: 11 },
                    TestBridge { rw_val: 2, ro_val: 22 },
                ],
                calib_cmds: [0xAA, 0xBB],
                mags: [[0.0; 4]; 4],
                scan_count: 1,
                scan_records: [[0; 4]; SCAN_SENSOR_SLOTS],
                proxy_data: [0; SENSOR_PROXY_MAX_LEN],
                proxy_status: 2,
                lut: LutMetadataSnapshot {
                    flags: 0x01,
                    len: 4,
                    staged_index: 9,
                    staged_raw: 7.0,
                    staged_mech: 8.0,
                    staged_dirty: true,
                    raw_angle: 3.14,
                },
                copy_rw_calls: &copy_rw_calls,
                events: &events,
                scan_called: &scan_called,
                proxy_called: &proxy_called,
            };

            sync_telemetry_all_chunked(&mut host, |_is_ro, f| f(&mut map));

            assert!(host.remarked_rw_dirty);
            assert!(host.flags.rw_dirty);
            assert_eq!(*copy_rw_calls.borrow(), vec![(0, false), (1, false)]);
            assert_eq!(map.handler().motors[0].rw_val, 9);
            assert_eq!(map.handler().motors[0].ro_val, 11);
            assert_eq!(map.handler().motors[1].rw_val, 8);
            assert_eq!(map.handler().motors[1].ro_val, 22);

            let mut buf = [0u8; 4];
            map.get(REG_COUPLING_MASK_OFFSET, &mut buf[..1]).unwrap();
            assert_eq!(buf[0], 0x11);
            map.get(REG_SENSOR_MAP, &mut buf).unwrap();
            assert_eq!(buf, [9, 9, 9, 9]);
            map.get(RegisterId::CalibCommand.aligned_offset(), &mut buf[..1]).unwrap();
            assert_eq!(buf[0], 0x55);
            // Staged LUT fields remain untouched while write_pending is true.
            map.get(REG_SENSOR_LUT_INDEX, &mut buf[..1]).unwrap();
            assert_eq!(buf[0], 0x03);
            map.get(REG_SENSOR_LUT_FLAGS, &mut buf[..1]).unwrap();
            assert_eq!(buf[0], 0x01);
            assert!(!*scan_called.borrow());
            assert!(!*proxy_called.borrow());
        }

        #[test]
        fn full_chunked_sync_order_and_dirty_gating() {
            let mut map = make_test_map();
            let copy_rw_calls = RefCell::new(Vec::new());
            let events = RefCell::new(Vec::new());
            let scan_called = RefCell::new(false);
            let proxy_called = RefCell::new(false);
            let map_yields = RefCell::new(0usize);
            let ro_yields = RefCell::new(0usize);
            let mut proxy_data = [0u8; SENSOR_PROXY_MAX_LEN];
            proxy_data[..8].copy_from_slice(&[10, 11, 12, 13, 14, 15, 16, 17]);

            let mut host = FakeSyncHost {
                flags: SyncDirtyFlags {
                    rw_dirty: true,
                    scan_dirty: true,
                    proxy_dirty: true,
                    write_pending: false,
                },
                remarked_rw_dirty: false,
                coupling: 0x03,
                smap: [0, 1, 2, 3],
                hil: HilTelemetrySnapshot {
                    sample_ts_us: 12345,
                    sample_loop_us: 67,
                    raw_sensor_angle: 1.5,
                    phase_current_a: 0.1,
                    phase_current_b: 0.2,
                    phase_current_c: -0.3,
                },
                motors: [
                    TestBridge { rw_val: 1, ro_val: 33 },
                    TestBridge { rw_val: 2, ro_val: 44 },
                ],
                calib_cmds: [0x0C, 0x0D],
                mags: [[1.0, 2.0, 3.0, 3.74]; 4],
                scan_count: 2,
                scan_records: [[1, 2, 3, 4], [5, 6, 7, 8], [0; 4], [0; 4]],
                proxy_data,
                proxy_status: 0,
                lut: LutMetadataSnapshot {
                    flags: 0x03,
                    len: 5,
                    staged_index: 2,
                    staged_raw: 0.5,
                    staged_mech: 0.75,
                    staged_dirty: true,
                    raw_angle: 2.25,
                },
                copy_rw_calls: &copy_rw_calls,
                events: &events,
                scan_called: &scan_called,
                proxy_called: &proxy_called,
            };

            sync_telemetry_all_chunked(&mut host, |is_ro, f| {
                if is_ro {
                    *ro_yields.borrow_mut() += 1;
                } else {
                    *map_yields.borrow_mut() += 1;
                }
                f(&mut map);
            });

            assert!(!host.remarked_rw_dirty);
            assert!(*scan_called.borrow());
            assert!(*proxy_called.borrow());
            assert_eq!(*copy_rw_calls.borrow(), vec![(0, true), (1, true)]);
            assert_eq!(
                *events.borrow(),
                vec![
                    "take_dirty_flags",
                    "coupling_and_sensor_map",
                    "hil_telemetry",
                    "copy_motor_into",
                    "copy_motor_into",
                    "calib_cmd_for_motor",
                    "mag_slots",
                    "read_scan_results",
                    "read_proxy_results",
                    "take_lut_metadata",
                ]
            );
            // 1 live_sel + 2 motor copies + 1 rw_block + 6 hil + 4 mags + 1 scan + 1 proxy + 1 lut = 17
            assert_eq!(*map_yields.borrow(), 17);
            assert!(*ro_yields.borrow() > 0);

            let mut buf = [0u8; 8];
            map.get(REG_COUPLING_MASK_OFFSET, &mut buf[..1]).unwrap();
            assert_eq!(buf[0], 0x03);
            map.get(REG_SENSOR_MAP, &mut buf[..4]).unwrap();
            assert_eq!(&buf[..4], &[0, 1, 2, 3]);
            map.get(RegisterId::CalibCommand.aligned_offset(), &mut buf[..1]).unwrap();
            assert_eq!(buf[0], 0x0C);
            map.get(RegisterId::ScanSensor0.aligned_offset(), &mut buf[..4]).unwrap();
            assert_eq!(&buf[..4], &[1, 2, 3, 4]);
            map.get(RegisterId::ScanSensorCount.aligned_offset(), &mut buf[..1]).unwrap();
            // Step 10 (sync_read_only_registers_chunked) refreshes 1-byte RO registers from motor 0.
            assert_eq!(buf[0], 33);
            map.get(REG_I2C_PROXY_STATUS, &mut buf[..1]).unwrap();
            assert_eq!(buf[0], 0);
            map.get(REG_I2C_PROXY_DATA, &mut buf).unwrap();
            assert_eq!(buf, [10, 11, 12, 13, 14, 15, 16, 17]);
            map.get(REG_SENSOR_LUT_INDEX, &mut buf[..1]).unwrap();
            assert_eq!(buf[0], 2);
            map.get(REG_SENSOR_LUT_LEN, &mut buf[..1]).unwrap();
            assert_eq!(buf[0], 5);
        }

        #[test]
        fn sync_telemetry_all_chunked_aborts_on_mid_pass_motor_select() {
            let mut map = make_test_map();
            let copy_rw_calls = RefCell::new(Vec::new());
            let events = RefCell::new(Vec::new());
            let scan_called = RefCell::new(false);
            let proxy_called = RefCell::new(false);
            let ro_calls = RefCell::new(0usize);

            let mut host = FakeSyncHost {
                flags: SyncDirtyFlags {
                    rw_dirty: true,
                    scan_dirty: false,
                    proxy_dirty: false,
                    write_pending: false,
                },
                remarked_rw_dirty: false,
                coupling: 0x00,
                smap: [0, 1, 2, 3],
                hil: HilTelemetrySnapshot::default(),
                motors: [
                    TestBridge { rw_val: 1, ro_val: 0xAA },
                    TestBridge { rw_val: 2, ro_val: 0xBB },
                ],
                calib_cmds: [0x0C, 0x0D],
                mags: [[0.0; 4]; 4],
                scan_count: 0,
                scan_records: [[0; 4]; SCAN_SENSOR_SLOTS],
                proxy_data: [0; SENSOR_PROXY_MAX_LEN],
                proxy_status: 0,
                lut: LutMetadataSnapshot {
                    flags: 0x03,
                    len: 7,
                    staged_index: 1,
                    staged_raw: 0.5,
                    staged_mech: 0.75,
                    staged_dirty: true,
                    raw_angle: 3.14,
                },
                copy_rw_calls: &copy_rw_calls,
                events: &events,
                scan_called: &scan_called,
                proxy_called: &proxy_called,
            };

            // Simulate an I2C write ISR firing motor_select_hook to switch from
            // motor 0 -> motor 1 right before the LUT / REG_RAW_ANGLE chunk.
            let mut chunk_idx = 0usize;
            sync_telemetry_all_chunked(&mut host, |is_ro, f| {
                chunk_idx += 1;
                if !is_ro && chunk_idx == 15 {
                    map.handler().set_selected(1);
                }
                if is_ro {
                    *ro_calls.borrow_mut() += 1;
                }
                f(&mut map);
            });

            // Must have aborted before writing motor 0's LUT / raw_angle or any RO registers.
            assert_eq!(*ro_calls.borrow(), 0);
            let mut buf = [0u8; 4];
            map.get(REG_SENSOR_LUT_LEN, &mut buf[..1]).unwrap();
            assert_eq!(buf[0], 0);
            map.get(REG_RAW_ANGLE, &mut buf).unwrap();
            assert_eq!(f32::from_le_bytes(buf), 0.0);
        }

        #[test]
        fn sync_telemetry_all_chunked_writes_sensor_fault_cause_without_byte0_corruption() {
            let mut map = make_test_map();
            let copy_rw_calls = RefCell::new(Vec::new());
            let events = RefCell::new(Vec::new());
            let scan_called = RefCell::new(false);
            let proxy_called = RefCell::new(false);
            let mut host = FakeSyncHost {
                flags: SyncDirtyFlags::default(),
                remarked_rw_dirty: false,
                coupling: 0,
                smap: [0, 1, 2, 3],
                hil: HilTelemetrySnapshot::default(),
                motors: [
                    TestBridge { rw_val: 0, ro_val: 0 },
                    TestBridge { rw_val: 0, ro_val: 0 },
                ],
                calib_cmds: [0; 2],
                mags: [[0.0; 4]; 4],
                scan_count: 0,
                scan_records: [[0; 4]; SCAN_SENSOR_SLOTS],
                proxy_data: [0; SENSOR_PROXY_MAX_LEN],
                proxy_status: 0,
                lut: LutMetadataSnapshot::default(),
                copy_rw_calls: &copy_rw_calls,
                events: &events,
                scan_called: &scan_called,
                proxy_called: &proxy_called,
            };

            sync_telemetry_all_chunked(&mut host, |_is_ro, f| f(&mut map));

            // Default sensor_fault_causes() and i2c1_diag() return [0, 0, 0, 0]; verify wire reads.
            let off = REG_SENSOR_FAULT_CAUSE.to_be_bytes();
            map.write_phase(&[off[0], off[1]]).unwrap();
            let mut wire = [0xAAu8; 4];
            assert_eq!(map.read_phase(4, &mut wire).unwrap(), 4);
            assert_eq!(wire, [0, 0, 0, 0]);

            let diag_off = REG_I2C1_DIAG.to_be_bytes();
            map.write_phase(&[diag_off[0], diag_off[1]]).unwrap();
            let mut diag_wire = [0xAAu8; 4];
            assert_eq!(map.read_phase(4, &mut diag_wire).unwrap(), 4);
            assert_eq!(diag_wire, [0, 0, 0, 0]);
        }
    }
}
