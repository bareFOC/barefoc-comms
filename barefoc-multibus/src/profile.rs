//! # Generic SimpleFOC register profile
//!
//! Auto-generates a [`RegMap`] descriptor set from any type implementing
//! [`barefoc_drivers::comms::RegisterBridge`], exposing the full SimpleFOC
//! runtime-configurable register surface (motor params, PID gains, limits,
//! driver params, current-sense gains/offsets, sensor params, and kinematics
//! extensions) over any address-based bus without hand-written descriptors.

use barefoc_drivers::comms::registers::{RegisterId, RegisterValue};
use barefoc_drivers::comms::RegisterBridge;

use crate::table::{HookResult, RegEntry, RegMap};

/// Universal register offset for the multi-motor selector (`MotorSelect`, 4-byte aligned).
pub const REG_MOTOR_SELECT: u16 = RegisterId::MotorSelect.aligned_offset();

/// Universal register offset for `CalibCommand` (4-byte aligned).
pub const REG_CALIB_CMD: u16 = RegisterId::CalibCommand.aligned_offset();

/// Pinned ASCII human-readable node/board name (15 chars + NUL, mirrors `REG_BOARD_NAME`).
pub const REG_BOARD_NAME: u16 = 0x0328;
/// Pinned ASCII human-readable joint names (11 chars + NUL each, mirrors `REG_JOINT0..3_NAME`).
pub const REG_JOINT0_NAME: u16 = 0x0338;
pub const REG_JOINT1_NAME: u16 = 0x0344;
pub const REG_JOINT2_NAME: u16 = 0x0350;
pub const REG_JOINT3_NAME: u16 = 0x035C;

/// Pinned 4-byte per-slot TMAG5273 CORDIC angle plane selector (`[S0, S1, S2, S3]`: `0=XY`, `1=YZ`, `2=XZ`).
pub const REG_SENSOR_ANGLE_PLANES: u16 = 0x0368;

/// Pinned 4-byte per-slot TMAG5273 magnetic measurement range (`[S0, S1, S2, S3]`:
/// bit 0 = `Z_RANGE`, bit 1 = `X_Y_RANGE`; `0`=Low high-sensitivity, `1`=High wide-range; default `0x03`).
pub const REG_SENSOR_MAG_RANGES: u16 = 0x036C;

/// Universal register offset for SaveConfig command trigger (pinned, 4-byte aligned).
///
/// Pinned at `0x0370` (top of the 896-byte MultiBus bank) so adding entries to
/// [`RegisterId::ALL`] never silently shifts `REG_SAVE_CONFIG` or adjacent extension slots.
pub const REG_SAVE_CONFIG: u16 = 0x0370;

/// Logical control-table address of the 1-DOF/2-DOF coupling bitmask (`0xE3`).
///
/// Upstream: `barefoc-registers/src/lib.rs` (`REG_COUPLING_MASK`). Control-table
/// clients address the bitmask here; the generic MultiBus profile below uses
/// byte offsets instead (see [`REG_COUPLING_MASK_OFFSET`]).
pub const REG_COUPLING_MASK: u16 = 0xE3;

/// Byte offset of the coupling bitmask in the generic MultiBus register profile (pinned).
pub const REG_COUPLING_MASK_OFFSET: u16 = 0x0374;

/// Universal register offset for 4-channel SensorMap `[u8; 4]` (pinned, 4-byte aligned).
pub const REG_SENSOR_MAP: u16 = 0x0378;

/// Read-only `u32` register offset exposing [`SCHEMA_HASH`] for host script verification.
pub const REG_SCHEMA_HASH: u16 = 0x037C;

/// Pinned read-only 16-byte `[Bx, By, Bz, |B|]` (`f32` LE, mT) slots for up to 4 3D Hall sensors.
pub const REG_MAG_X: u16 = 0x0380;
pub const REG_MAG_Y: u16 = 0x0384;
pub const REG_MAG_Z: u16 = 0x0388;
pub const REG_MAG_NORM: u16 = 0x038C;
pub const REG_MAG_SLOT0: u16 = 0x0380;
pub const REG_MAG_SLOT1: u16 = 0x0390;
pub const REG_MAG_SLOT2: u16 = 0x03A0;
pub const REG_MAG_SLOT3: u16 = 0x03B0;

/// Pinned SensorLut1D<16> control & telemetry registers (4-byte aligned, per `REG_MOTOR_SELECT`).
///
/// - `REG_SENSOR_LUT_CTRL` (`u8` RW): `0x01` clear+disable, `0x02` commit staged `(INDEX, RAW, MECH)`,
///   `0x03` enable (if len >= 2), `0x04` disable (keeps knots), `0x05` `wrap_2pi=true`,
///   `0x06` `wrap_2pi=false`. Self-clears to `0` after processing.
/// - `REG_SENSOR_LUT_FLAGS` (`u8` RO): bit0 = `enabled`, bit1 = `wrap_2pi`.
/// - `REG_SENSOR_LUT_LEN` (`u8` RO): valid knot count (`0..=16`).
/// - `REG_SENSOR_LUT_INDEX` (`u8` RW): knot index selector (`0..=15`).
/// - `REG_SENSOR_LUT_RAW` (`f32` RW): raw sensor angle (rad) for knot `INDEX`.
/// - `REG_SENSOR_LUT_MECH` (`f32` RW): true mechanical angle (rad) for knot `INDEX`.
/// - `REG_RAW_ANGLE` (`f32` RO): unlinearized raw shaft angle (rad) before `SensorLut1D` & `zero_offset`.
pub const REG_SENSOR_LUT_CTRL: u16 = 0x03C0;
pub const REG_SENSOR_LUT_FLAGS: u16 = 0x03C1;
pub const REG_SENSOR_LUT_LEN: u16 = 0x03C2;
pub const REG_SENSOR_LUT_INDEX: u16 = 0x03C3;
pub const REG_SENSOR_LUT_RAW: u16 = 0x03C4;
pub const REG_SENSOR_LUT_MECH: u16 = 0x03C8;
pub const REG_RAW_ANGLE: u16 = 0x03CC;

/// Pinned `u8` RW command register to soft-reset straight back into the application.
///
/// Write [`CMD_REBOOT_APP`] (`0xA5`) to disarm all motors, clear any BareBoot
/// bootloader request mailbox, and trigger `SCB::sys_reset()` straight back into
/// the app (NOT bootloader). Self-clears to `0`.
pub const REG_REBOOT_APP: u16 = 0x03D0;
/// Magic value written to [`REG_REBOOT_APP`] (`0x03D0`) to trigger an app soft-reset.
pub const CMD_REBOOT_APP: u8 = 0xA5;

/// Pinned downstream I2C sensor passthrough proxy registers (`0x03D4..=0x03E3`).
///
/// Exposes `barefoc_core::execute_sensor_proxy` over MultiBus on
/// `SENSOR_PROXY_BUS_I2C` (`0`) without reconfiguring sensor slots:
/// - [`REG_I2C_PROXY_CMD`] (`u8` RW): command (`0`=none, `1`=transfer/`write_read`,
///   `2`=write, `3`=read — matches `barefoc_core::SENSOR_PROXY_CMD_*`). Self-clears to `0`.
/// - [`REG_I2C_PROXY_STATUS`] (`u8` RO): status (`0`=OK, `1`=busy, `2`=bus_err/NACK,
///   `3`=unsupported_bus, `4`=motors_armed — matches `barefoc_core::SENSOR_PROXY_STATUS_*`).
/// - [`REG_I2C_PROXY_ADDR`] (`u8` RW): 7-bit downstream I2C address (`0x08..=0x7F`).
/// - [`REG_I2C_PROXY_LEN`] (`u8` RW): payload length (`0..=8`).
/// - [`REG_I2C_PROXY_REG`] (`u8` RW): sensor register byte (for `write_read` / register writes).
/// - [`REG_I2C_PROXY_DATA`] (`[u8; 8]` RW, `0x03DC..=0x03E3`): TX bytes on write; RX bytes after read.
pub const REG_I2C_PROXY_CMD: u16 = 0x03D4;
pub const REG_I2C_PROXY_STATUS: u16 = 0x03D5;
pub const REG_I2C_PROXY_ADDR: u16 = 0x03D6;
pub const REG_I2C_PROXY_LEN: u16 = 0x03D7;
pub const REG_I2C_PROXY_REG: u16 = 0x03D8;
pub const REG_I2C_PROXY_DATA: u16 = 0x03DC;

/// Pinned `u8` RW self-clearing command register to zero the selected motor (`REG_MOTOR_SELECT`).
///
/// - `0` (`CMD_SET_ZERO_NONE`): idle / no-op.
/// - `1` (`CMD_SET_ZERO_MANUAL`): manual zero ("Set Zero Here") — captures current linearized
///   angle (after `SensorLut1D`, before `zero_offset`) into `zero_offset`, shifting valid soft
///   limits by `old_zero - new_zero`.
/// - `2` (`CMD_SET_ZERO_MIDPOINT`): midpoint zero ("Center Between Limits") — advances
///   `zero_offset` by `(min + max) * 0.5` and re-centers valid soft limits to `[-half, +half]`.
pub const REG_SET_ZERO_CMD: u16 = 0x03E4;

/// Read-only `SENSOR_FAULT` (`0x1000`) sub-cause diagnostic bytes (`[u8; 4]`,
/// `0x03E8..=0x03EB`), one byte per motor slot (`0..=3`):
/// `0=None, 1=Disconnected, 2=CrcError, 3=MagFieldFault, 4=NonFinite, 5=AngleJump, 6=FrozenSample`.
pub const REG_SENSOR_FAULT_CAUSE: u16 = 0x03E8;

/// Read-only 4-byte `I2C1` runtime error diagnostic register (`0x03EC..=0x03EF`):
/// - `byte 0`: wrapping count of non-timeout `I2C1` bus errors (NACK / Bus / Arbitration / Overrun)
/// - `byte 1`: wrapping count of `read_sensor_async` timeout errors
/// - `byte 2`: wrapping count of runtime `i2c1_bus.recover_bus()` calls
/// - `byte 3`: last error tag (`bits [1:0]` = slot `0..=3`, `bits [3:2]` = kind `0=None, 1=Timeout, 2=BusErr, 3=Invalid`)
pub const REG_I2C1_DIAG: u16 = 0x03EC;

/// Pinned 4-byte per-motor disable mode (`[M0, M1, M2, M3]`, `0x03F0..=0x03F3`):
/// `0` = Coast / Hi-Z (default), `1` = Brake / slow-decay short-brake.
/// Unknown values / erased `0xFF` are clamped to `0` (`Coast`).
/// Safety fault disarms always force Coast (Hi-Z).
pub const REG_DISABLE_MODES: u16 = 0x03F0;

/// Compile-time FNV-1a hash of the MultiBus register layout (`RegisterId::ALL` offsets/sizes
/// plus pinned extension offsets). Host scripts check [`REG_SCHEMA_HASH`] at startup.
pub const SCHEMA_HASH: u32 = {
    let mut h: u32 = 0x811C_9DC5;
    let mut i = 0usize;
    while i < RegisterId::ALL.len() {
        let id = RegisterId::ALL[i];
        let off = RegisterId::ALIGNED_OFFSETS[i];
        let bytes = [id as u8, (off & 0xFF) as u8, (off >> 8) as u8, id.expected_size() as u8];
        let mut j = 0usize;
        while j < 4 {
            h ^= bytes[j] as u32;
            h = h.wrapping_mul(0x0100_0193);
            j += 1;
        }
        i += 1;
    }
    let ext = [
        (REG_SAVE_CONFIG & 0xFF) as u8,
        (REG_SAVE_CONFIG >> 8) as u8,
        (REG_COUPLING_MASK_OFFSET & 0xFF) as u8,
        (REG_COUPLING_MASK_OFFSET >> 8) as u8,
        (REG_SENSOR_MAP & 0xFF) as u8,
        (REG_SENSOR_MAP >> 8) as u8,
        (REG_SCHEMA_HASH & 0xFF) as u8,
        (REG_SCHEMA_HASH >> 8) as u8,
    ];
    let mut k = 0usize;
    while k < ext.len() {
        h ^= ext[k] as u32;
        h = h.wrapping_mul(0x0100_0193);
        k += 1;
    }
    h
};

const _: () = assert!(RegisterId::ALIGNED_SPAN <= REG_SAVE_CONFIG);

/// Return the 4-byte-aligned, non-overlapping byte offset for `id`.
#[inline]
pub const fn reg_offset(id: RegisterId) -> u16 {
    id.aligned_offset()
}

/// Generic write hook for a SimpleFOC register. Deserializes the bank bytes into a
/// [`RegisterValue`], calls [`RegisterBridge::write_reg`], and returns
/// [`HookResult::Applied`]. On any deserialization or bridge error the write is
/// silently skipped (the bank still holds the bytes so read-back returns what the
/// host sent).
fn sf_hook<B: RegisterBridge>(ctx: &mut B, offset: u16, bytes: &[u8]) -> HookResult {
    let id = match RegisterId::from_aligned_offset(offset) {
        Some(id) => id,
        None => return HookResult::Applied,
    };
    let value = match RegisterValue::from_bytes(id, bytes) {
        Ok(v) => v,
        Err(_) => return HookResult::Applied,
    };
    let _ = ctx.write_reg(id, value);
    HookResult::Applied
}

/// Generic write hook for `REG_SAVE_CONFIG`.
pub fn save_config_hook<B: RegisterBridge>(
    _ctx: &mut B,
    _offset: u16,
    _bytes: &[u8],
) -> HookResult {
    HookResult::Applied
}

/// Auto-generate a [`RegMap`] from a [`RegisterBridge`] implementation.
///
/// All registers are placed on strict 4-byte-aligned, non-overlapping boundaries.
/// Panics if any register fails registration.
pub fn simplefoc_profile<B: RegisterBridge>(
    bridge: B,
) -> RegMap<B, 1024, 228> {
    let mut map = RegMap::new(bridge);
    for id in RegisterId::ALL {
        if id == RegisterId::Position {
            continue;
        }
        let offset = id.aligned_offset();
        let width = id.expected_size() as u8;
        if id.is_read_only() {
            map.add_register(RegEntry::ro(offset, width))
                .expect("simplefoc_profile RO register overlap or capacity exceeded");
        } else {
            let hook: crate::table::WriteHookFn<B> = sf_hook::<B>;
            map.add_register(RegEntry::rw_hooked(offset, width, hook))
                .expect("simplefoc_profile RW register overlap or capacity exceeded");
        }
    }
    let hook: crate::table::WriteHookFn<B> = save_config_hook::<B>;
    map.add_register(RegEntry::rw_hooked(REG_SAVE_CONFIG, 1, hook))
        .expect("simplefoc_profile REG_SAVE_CONFIG registration failed");
    map.add_register(RegEntry::ro(REG_SCHEMA_HASH, 4))
        .expect("simplefoc_profile REG_SCHEMA_HASH registration failed");
    let _ = map.set(REG_SCHEMA_HASH, &SCHEMA_HASH.to_le_bytes());
    sync_rw_from_bridge(&mut map);
    map
}

/// Multi-motor context holding an array of `N` motor register bridges and a `selected` index.
pub struct MultiMotorState<const N: usize, B: RegisterBridge> {
    /// Array of motor bridges.
    pub motors: [B; N],
    /// Currently selected motor index.
    pub selected: u8,
    /// Set when `selected` changes so the next `refresh_telemetry_multi` re-seeds R/W slots.
    pub rw_dirty: bool,
}

impl<const N: usize, B: RegisterBridge> MultiMotorState<N, B> {
    /// Create a new multi-motor state with `selected` defaulting to 0.
    pub const fn new(motors: [B; N]) -> Self {
        Self {
            motors,
            selected: 0,
            rw_dirty: false,
        }
    }

    /// Return the currently selected motor index.
    pub const fn selected(&self) -> u8 {
        self.selected
    }

    /// Attempt to select a motor by index.
    ///
    /// Returns `true` if `(index as usize) < N` and sets `selected`, or `false`
    /// if `(index as usize) >= N` leaving `selected` unchanged.
    pub fn set_selected(&mut self, index: u8) -> bool {
        if (index as usize) < N {
            if self.selected != index {
                self.selected = index;
                self.rw_dirty = true;
            }
            true
        } else {
            false
        }
    }

    /// Borrow the currently selected motor bridge.
    pub fn selected_motor(&self) -> &B {
        &self.motors[self.selected as usize]
    }

    /// Mutably borrow the currently selected motor bridge.
    pub fn selected_motor_mut(&mut self) -> &mut B {
        &mut self.motors[self.selected as usize]
    }
}

/// Write hook for motor window registers (`RegisterId <= 0x6C`).
/// Dispatches `write_reg` to `ctx.motors[ctx.selected]`, except
/// `RegisterId::EnableAll`, which broadcasts to all motors `0..N`.
fn multi_motor_sf_hook<const N: usize, B: RegisterBridge>(
    ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    let id = match RegisterId::from_aligned_offset(offset) {
        Some(id) => id,
        None => return HookResult::Applied,
    };
    let value = match RegisterValue::from_bytes(id, bytes) {
        Ok(v) => v,
        Err(_) => return HookResult::Applied,
    };
    if id == RegisterId::EnableAll {
        for m in ctx.motors.iter_mut() {
            let _ = m.write_reg(id, value.clone());
        }
        return HookResult::Applied;
    }
    let sel = ctx.selected as usize;
    if sel < N {
        let _ = ctx.motors[sel].write_reg(id, value);
    }
    HookResult::Applied
}

/// Write hook for `MotorSelect` (`REG_MOTOR_SELECT`).
/// Updates `ctx.selected` if index < N; otherwise self-clears to 0.
fn motor_select_hook<const N: usize, B: RegisterBridge>(
    ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if bytes.is_empty() {
        return HookResult::SelfClear;
    }
    if ctx.set_selected(bytes[0]) {
        HookResult::Applied
    } else {
        HookResult::SelfClear
    }
}

/// Write hook for board and kinematics registers (`RegisterId > 0x6C`).
/// Dispatches `write_reg` to global state (`ctx.motors[0]`).
fn multi_global_sf_hook<const N: usize, B: RegisterBridge>(
    ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    let id = match RegisterId::from_aligned_offset(offset) {
        Some(id) => id,
        None => return HookResult::Applied,
    };
    let value = match RegisterValue::from_bytes(id, bytes) {
        Ok(v) => v,
        Err(_) => return HookResult::Applied,
    };
    if N > 0 {
        let _ = ctx.motors[0].write_reg(id, value);
        if matches!(id, RegisterId::BoundaryRayIndex | RegisterId::LutPointIndex) {
            ctx.rw_dirty = true;
        }
    }
    HookResult::Applied
}

/// Write hook for `REG_SAVE_CONFIG` (0x64) in multi-motor profiles.
pub fn multi_motor_save_config_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    _bytes: &[u8],
) -> HookResult {
    HookResult::Applied
}

/// Clamp a host-supplied coupling bitmask to non-overlapping 1-DOF/2-DOF combinations.
///
/// Supports all 6 unordered 4-motor pairs: `0x01` `(0,1)`, `0x02` `(2,3)`,
/// `0x04` `(1,2)`, `0x08` `(0,2)`, `0x10` `(0,3)`, and `0x20` `(1,3)`.
/// Overlapping pairs are cleared in priority order; bits above `0x3F` are ignored.
pub const fn clamp_coupling_mask(mask: u8) -> u8 {
    const PAIRS: [(u8, u8, u8); 6] = [
        (0x01, 0, 1),
        (0x02, 2, 3),
        (0x04, 1, 2),
        (0x08, 0, 2),
        (0x10, 0, 3),
        (0x20, 1, 3),
    ];
    let mut out = 0u8;
    let mut used = 0u8;
    let mut i = 0;
    while i < PAIRS.len() {
        let (bit, a, b) = PAIRS[i];
        if (mask & bit) != 0 {
            let pair_motors = (1u8 << a) | (1u8 << b);
            if (used & pair_motors) == 0 {
                out |= bit;
                used |= pair_motors;
            }
        }
        i += 1;
    }
    out
}

/// Write hook for `REG_COUPLING_MASK_OFFSET` in multi-motor profiles.
///
/// Values containing unsupported bits or the conflicting `0x04` combination are
/// rejected by self-clearing the register; valid masks are stored as written.
pub fn coupling_mask_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    let mask = bytes.first().copied().unwrap_or(0);
    if clamp_coupling_mask(mask) != mask {
        return HookResult::SelfClear;
    }
    HookResult::Applied
}

/// Write hook for `REG_SENSOR_MAP` in multi-motor profiles.
pub fn sensor_map_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    _bytes: &[u8],
) -> HookResult {
    HookResult::Applied
}

/// Default write hook for [`REG_SET_ZERO_CMD`] (`0x03E4`) in multi-motor profiles.
///
/// Self-clears non-zero command bytes; board runners override this via
/// `ExtendedProfileHooks::set_zero_cmd` to queue the command for the motor loop.
pub fn set_zero_cmd_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if bytes.first().copied().unwrap_or(0) != 0 {
        HookResult::SelfClear
    } else {
        HookResult::Applied
    }
}

/// Register a custom save configuration hook on `REG_SAVE_CONFIG`.
pub fn register_save_config_hook<CTX, const CAP: usize, const MAX: usize>(
    map: &mut RegMap<CTX, CAP, MAX>,
    hook: crate::table::WriteHookFn<CTX>,
) -> Result<(), crate::table::Error> {
    map.set_write_hook(REG_SAVE_CONFIG, hook)
}

/// Register a custom coupling-mask hook on [`REG_COUPLING_MASK_OFFSET`].
///
/// Applications override the default [`coupling_mask_hook`] to forward validated
/// masks to `ActuatorAssembly::set_coupling_mask`.
pub fn register_coupling_mask_hook<CTX, const CAP: usize, const MAX: usize>(
    map: &mut RegMap<CTX, CAP, MAX>,
    hook: crate::table::WriteHookFn<CTX>,
) -> Result<(), crate::table::Error> {
    map.set_write_hook(REG_COUPLING_MASK_OFFSET, hook)
}

/// Register a custom sensor map hook on `REG_SENSOR_MAP`.
pub fn register_sensor_map_hook<CTX, const CAP: usize, const MAX: usize>(
    map: &mut RegMap<CTX, CAP, MAX>,
    hook: crate::table::WriteHookFn<CTX>,
) -> Result<(), crate::table::Error> {
    map.set_write_hook(REG_SENSOR_MAP, hook)
}

/// Auto-generate a [`RegMap`] for an N-motor system from an array of [`RegisterBridge`] instances.
///
/// Registers are placed on strict 4-byte-aligned, non-overlapping boundaries.
/// Panics if any register fails registration (zero silent drops).
pub fn multi_motor_profile<const N: usize, B: RegisterBridge>(
    motors: [B; N],
) -> RegMap<MultiMotorState<N, B>, 1024, 228> {
    let mut map = RegMap::new(MultiMotorState::new(motors));
    fill_multi_motor_profile(&mut map);
    map
}

/// In-place variant of [`multi_motor_profile`]: fills `map` (typically a
/// static placement) without ever materializing a by-value `RegMap`
/// temporary on the caller's stack. On stack-constrained targets the
/// by-value return of [`multi_motor_profile`] (several KiB) can overflow
/// the thread stack into adjacent statics — use this form there.
pub fn multi_motor_profile_into<const N: usize, B: RegisterBridge>(
    map: &mut RegMap<MultiMotorState<N, B>, 1024, 228>,
    motors: [B; N],
) {
    *map = RegMap::new(MultiMotorState::new(motors));
    fill_multi_motor_profile(map);
}

/// Register-descriptor filling shared by [`multi_motor_profile`] and
/// [`multi_motor_profile_into`]; `map` must already hold the final
/// handler context (`RegMap::new(ctx)`).
fn fill_multi_motor_profile<const N: usize, B: RegisterBridge>(
    map: &mut RegMap<MultiMotorState<N, B>, 1024, 228>,
) {
    #[inline(never)]
    fn add<const N: usize, B: RegisterBridge>(
        map: &mut RegMap<MultiMotorState<N, B>, 1024, 228>,
        entry: RegEntry<MultiMotorState<N, B>>,
    ) {
        map.add_register(entry).expect("reg_map");
    }
    for id in RegisterId::ALL {
        if id == RegisterId::Position {
            continue;
        }
        let offset = id.aligned_offset();
        let width = id.expected_size() as u8;
        if offset == REG_MOTOR_SELECT {
            let hook: crate::table::WriteHookFn<MultiMotorState<N, B>> = motor_select_hook::<N, B>;
            add(map, RegEntry::rw_hooked(offset, 1, hook));
        } else if (id as u8) <= 0x6C {
            if id.is_read_only() {
                add(map, RegEntry::ro(offset, width));
            } else {
                let hook: crate::table::WriteHookFn<MultiMotorState<N, B>> = multi_motor_sf_hook::<N, B>;
                add(map, RegEntry::rw_hooked(offset, width, hook));
            }
        } else if id.is_read_only() {
            add(map, RegEntry::ro(offset, width));
        } else {
            let hook: crate::table::WriteHookFn<MultiMotorState<N, B>> = multi_global_sf_hook::<N, B>;
            add(map, RegEntry::rw_hooked(offset, width, hook));
        }
    }
    for &(off, width, hook) in &[
        (REG_SAVE_CONFIG, 1u8, multi_motor_save_config_hook::<N, B> as crate::table::WriteHookFn<MultiMotorState<N, B>>),
        (REG_COUPLING_MASK_OFFSET, 1, coupling_mask_hook::<N, B>),
        (REG_SENSOR_MAP, 4, sensor_map_hook::<N, B>),
        (REG_SET_ZERO_CMD, 1, set_zero_cmd_hook::<N, B>),
    ] {
        add(map, RegEntry::rw_hooked(off, width, hook));
    }
    for &(off, width) in &[
        (REG_SENSOR_ANGLE_PLANES, 4u8),
        (REG_SENSOR_MAG_RANGES, 4u8),
        (REG_DISABLE_MODES, 4u8),
        (REG_BOARD_NAME, 16),
        (REG_JOINT0_NAME, 12),
        (REG_JOINT1_NAME, 12),
        (REG_JOINT2_NAME, 12),
        (REG_JOINT3_NAME, 12),
        (REG_SENSOR_LUT_CTRL, 1),
        (REG_SENSOR_LUT_INDEX, 1),
        (REG_SENSOR_LUT_RAW, 4),
        (REG_SENSOR_LUT_MECH, 4),
        (REG_REBOOT_APP, 1),
        (REG_I2C_PROXY_CMD, 1),
        (REG_I2C_PROXY_ADDR, 1),
        (REG_I2C_PROXY_LEN, 1),
        (REG_I2C_PROXY_REG, 1),
        (REG_I2C_PROXY_DATA, 8),
    ] {
        add(map, RegEntry::rw(off, width));
    }
    for &(off, width) in &[
        (REG_SCHEMA_HASH, 4u8),
        (REG_MAG_SLOT0, 16),
        (REG_MAG_SLOT1, 16),
        (REG_MAG_SLOT2, 16),
        (REG_MAG_SLOT3, 16),
        (REG_SENSOR_LUT_FLAGS, 1),
        (REG_SENSOR_LUT_LEN, 1),
        (REG_RAW_ANGLE, 4),
        (REG_I2C_PROXY_STATUS, 1),
        (REG_SENSOR_FAULT_CAUSE, 4),
        (REG_I2C1_DIAG, 4),
    ] {
        add(map, RegEntry::ro(off, width));
    }
    let _ = map.set(REG_SCHEMA_HASH, &SCHEMA_HASH.to_le_bytes());
    sync_rw_from_bridge_multi(map);
}

/// Seed the `Sensor0SupportedMask..Sensor3SupportedMask`, `REG_COUPLING_MASK_OFFSET`,
/// and `REG_SENSOR_MAP` entries on an initialized [`RegMap`].
pub fn seed_kinematics_boot_state<CTX, const CAP: usize, const MAX: usize>(
    map: &mut RegMap<CTX, CAP, MAX>,
    coupling_mask: u8,
    sensor_map: &[u8; 4],
    encoded_slot_masks: &[u16; 4],
) {
    let _ = map.set(REG_COUPLING_MASK_OFFSET, &[coupling_mask]);
    let _ = map.set(REG_SENSOR_MAP, sensor_map);
    const MASK_IDS: [RegisterId; 4] = [
        RegisterId::Sensor0SupportedMask,
        RegisterId::Sensor1SupportedMask,
        RegisterId::Sensor2SupportedMask,
        RegisterId::Sensor3SupportedMask,
    ];
    for (id, encoded) in MASK_IDS.iter().zip(encoded_slot_masks.iter()) {
        let _ = map.set(reg_offset(*id), &encoded.to_le_bytes());
    }
}

/// Seed all R/W register bytes in `map` from [`RegisterBridge::read_reg`].
pub fn sync_rw_from_bridge<B: RegisterBridge, const CAP: usize, const MAX: usize>(
    map: &mut RegMap<B, CAP, MAX>,
) {
    for id in RegisterId::ALL {
        if id == RegisterId::Position
            || id.is_read_only()
            || id == RegisterId::MotorSelect
            || id == RegisterId::CalibCommand
        {
            continue;
        }
        let offset = id.aligned_offset();
        let width = id.expected_size();
        if let Ok(val) = map.handler().read_reg(id) {
            let mut buf = [0u8; 16];
            if let Ok(n) = val.to_bytes(&mut buf) {
                let _ = map.set(offset, &buf[..width.min(n)]);
            }
        }
    }
}

/// Seed all R/W register bytes in `map` from the currently selected motor's [`RegisterBridge::read_reg`].
pub fn sync_rw_from_bridge_multi<
    const N: usize,
    B: RegisterBridge,
    const CAP: usize,
    const MAX: usize,
>(
    map: &mut RegMap<MultiMotorState<N, B>, CAP, MAX>,
) {
    let selected = map.handler().selected as usize;
    if selected >= N {
        return;
    }
    for id in RegisterId::ALL {
        if id == RegisterId::Position
            || id.is_read_only()
            || id == RegisterId::MotorSelect
            || id == RegisterId::CalibCommand
        {
            continue;
        }
        let offset = id.aligned_offset();
        let width = id.expected_size();
        let res = if (id as u8) <= 0x6C {
            map.handler().motors[selected].read_reg(id)
        } else {
            map.handler().motors[0].read_reg(id)
        };
        if let Ok(val) = res {
            let mut buf = [0u8; 16];
            if let Ok(n) = val.to_bytes(&mut buf) {
                let _ = map.set(offset, &buf[..width.min(n)]);
            }
        }
    }
    map.handler().rw_dirty = false;
}

/// Refresh all read-only register bytes in the bank from the bridge.
pub fn refresh_telemetry<B: RegisterBridge, const CAP: usize, const MAX: usize>(
    map: &mut RegMap<B, CAP, MAX>,
) {
    for id in RegisterId::ALL {
        if id.is_read_only() {
            let offset = id.aligned_offset();
            let width = id.expected_size();
            if let Ok(val) = map.handler().read_reg(id) {
                let mut buf = [0u8; 16];
                if let Ok(n) = val.to_bytes(&mut buf) {
                    let _ = map.set(offset, &buf[..width.min(n)]);
                }
            }
        }
    }
}

/// Refresh all read-only register bytes in the bank from the currently selected motor.
///
/// Motor-window read-only registers are queried from `motors[selected]`.
/// Board and kinematics read-only registers (`RegisterId > 0x6C`) are queried from global state (`motors[0]`).
pub fn refresh_telemetry_multi<const N: usize, B: RegisterBridge, const CAP: usize, const MAX: usize>(
    map: &mut RegMap<MultiMotorState<N, B>, CAP, MAX>,
) {
    if map.handler().rw_dirty {
        sync_rw_from_bridge_multi(map);
    }
    let selected = map.handler().selected as usize;
    if selected >= N {
        return;
    }
    for id in RegisterId::ALL {
        let offset = id.aligned_offset();
        if id.is_read_only() && offset != REG_MOTOR_SELECT {
            let width = id.expected_size();
            let res = if (id as u8) <= 0x6C {
                map.handler().motors[selected].read_reg(id)
            } else {
                map.handler().motors[0].read_reg(id)
            };
            if let Ok(val) = res {
                let mut buf = [0u8; 16];
                if let Ok(n) = val.to_bytes(&mut buf) {
                    let _ = map.set(offset, &buf[..width.min(n)]);
                }
            }
        }
    }
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;
    use barefoc_core::motor::base::MotorConfig;
    use barefoc_core::motor::base::NullClock;
    use crate::client::RegClientI2c;
    use crate::table::Error as MapError;
    use crate::transport::{RegServer, TargetTransport};
    use embedded_hal::i2c as eh_i2c;
    use embedded_hal::i2c::I2c;
    use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTx};

    const DEV: u8 = 0x30;

    struct FakeI2cBus<'a, C, const CAP: usize, const MAX: usize> {
        server: &'a mut RegServer<C, CAP, MAX>,
    }

    impl<'a, C, const CAP: usize, const MAX: usize> eh_i2c::ErrorType for FakeI2cBus<'a, C, CAP, MAX> {
        type Error = eh_i2c::ErrorKind;
    }

    impl<'a, C, const CAP: usize, const MAX: usize> I2c for FakeI2cBus<'a, C, CAP, MAX> {
        fn write(&mut self, _address: u8, bytes: &[u8]) -> Result<(), Self::Error> {
            self.server
                .on_write(bytes)
                .map_err(|_| eh_i2c::ErrorKind::NoAcknowledge(eh_i2c::NoAcknowledgeSource::Address))
        }

        fn read(&mut self, _address: u8, buf: &mut [u8]) -> Result<(), Self::Error> {
            match self.server.on_read(buf.len(), buf) {
                Ok(_) => Ok(()),
                Err(MapError::BufferTooSmall) => Err(eh_i2c::ErrorKind::Overrun),
                Err(_) => Err(eh_i2c::ErrorKind::NoAcknowledge(eh_i2c::NoAcknowledgeSource::Address)),
            }
        }

        fn write_read(
            &mut self,
            address: u8,
            initial: &[u8],
            buffer: &mut [u8],
        ) -> Result<(), Self::Error> {
            self.write(address, initial)?;
            self.read(address, buffer)
        }

        fn transaction(
            &mut self,
            address: u8,
            operations: &mut [eh_i2c::Operation<'_>],
        ) -> Result<(), Self::Error> {
            for op in operations.iter_mut() {
                match op {
                    eh_i2c::Operation::Write(b) => self.write(address, b)?,
                    eh_i2c::Operation::Read(b) => self.read(address, b)?,
                }
            }
            Ok(())
        }
    }

    #[test]
    fn simplefoc_profile_entry_count() {
        let clock = NullClock;
        let config = MotorConfig::new(&clock);
        let map = simplefoc_profile(config);
        assert!(map.extent() >= 0x6C);
    }

    #[test]
    fn simplefoc_profile_ro_rejection() {
        let clock = NullClock;
        let config = MotorConfig::new(&clock);
        let mut map = simplefoc_profile(config);
        // Pointer 0x0000 with a one-byte payload at a read-only register.
        let res = map.write_phase(&[0x00, 0x00, 0x01]);
        assert!(res.is_err());
    }

    #[test]
    fn simplefoc_profile_rw_roundtrip() {
        let clock = NullClock;
        let config = MotorConfig::new(&clock);
        let mut map = simplefoc_profile(config);

        let val: f32 = 12.5;
        let bytes = val.to_le_bytes();
        let off = reg_offset(RegisterId::VoltageLimit).to_be_bytes();
        let mut phase = [0u8; 6];
        phase[0] = off[0]; phase[1] = off[1];
        phase[2..].copy_from_slice(&bytes);
        map.write_phase(&phase).unwrap();

        map.write_phase(&off).unwrap();
        let mut out = [0u8; 4];
        let n = map.read_phase(4, &mut out).unwrap();
        assert_eq!(n, 4);
        assert_eq!(f32::from_le_bytes(out), 12.5);
    }

    #[test]
    fn multi_motor_state_bounds_and_selector() {
        let clock = NullClock;
        let config0 = MotorConfig::new(&clock);
        let config1 = MotorConfig::new(&clock);
        let mut state = MultiMotorState::<2, _>::new([config0, config1]);

        assert_eq!(state.selected(), 0);
        assert!(state.set_selected(1));
        assert_eq!(state.selected(), 1);
        assert!(!state.set_selected(2));
        assert_eq!(state.selected(), 1);
        assert!(!state.set_selected(99));
        assert_eq!(state.selected(), 1);
        assert!(state.set_selected(0));
        assert_eq!(state.selected(), 0);
    }

    #[test]
    fn multi_motor_target_and_gain_separation() {
        let clock = NullClock;
        let config0 = MotorConfig::new(&clock);
        let config1 = MotorConfig::new(&clock);
        let mut map = multi_motor_profile([config0, config1]);

        // Default selected is 0: write target and gain to motor 0
        let target0 = 5.0f32;
        let target_off = reg_offset(RegisterId::Target).to_be_bytes();
        let mut phase = [0u8; 6];
        phase[0] = target_off[0]; phase[1] = target_off[1];
        phase[2..].copy_from_slice(&target0.to_le_bytes());
        map.write_phase(&phase).unwrap();

        let gain0 = 1.25f32;
        let vel_p_off = reg_offset(RegisterId::VelPidP).to_be_bytes();
        let mut phase_gain = [0u8; 6];
        phase_gain[0] = vel_p_off[0]; phase_gain[1] = vel_p_off[1];
        phase_gain[2..].copy_from_slice(&gain0.to_le_bytes());
        map.write_phase(&phase_gain).unwrap();

        // Select motor 1: write 1 to MotorSelect
        let sel_off = REG_MOTOR_SELECT.to_be_bytes();
        map.write_phase(&[sel_off[0], sel_off[1], 0x01]).unwrap();
        assert_eq!(map.handler().selected(), 1);

        // Write target and gain to motor 1
        let target1 = 10.0f32;
        phase[0] = target_off[0]; phase[1] = target_off[1];
        phase[2..].copy_from_slice(&target1.to_le_bytes());
        map.write_phase(&phase).unwrap();

        let gain1 = 3.5f32;
        phase_gain[0] = vel_p_off[0]; phase_gain[1] = vel_p_off[1];
        phase_gain[2..].copy_from_slice(&gain1.to_le_bytes());
        map.write_phase(&phase_gain).unwrap();

        // Verify motor 0 has target0 and gain0; motor 1 has target1 and gain1
        assert_eq!(map.handler().motors[0].target, 5.0);
        assert_eq!(map.handler().motors[0].PID_velocity.p(), 1.25);
        assert_eq!(map.handler().motors[1].target, 10.0);
        assert_eq!(map.handler().motors[1].PID_velocity.p(), 3.5);
    }

    #[test]
    fn multi_motor_selector_bounds_rejection() {
        let clock = NullClock;
        let config0 = MotorConfig::new(&clock);
        let config1 = MotorConfig::new(&clock);
        let mut map = multi_motor_profile([config0, config1]);

        let sel_off = REG_MOTOR_SELECT.to_be_bytes();
        // Select motor 1 (valid)
        map.write_phase(&[sel_off[0], sel_off[1], 0x01]).unwrap();
        assert_eq!(map.handler().selected(), 1);

        // Write out-of-range selector (2 for N=2)
        map.write_phase(&[sel_off[0], sel_off[1], 0x02]).unwrap();
        // State remains 1 (no state change to selected)
        assert_eq!(map.handler().selected(), 1);

        // Bank at REG_MOTOR_SELECT self-cleared
        let mut sel_byte = [0u8; 1];
        let _ = map.get(REG_MOTOR_SELECT, &mut sel_byte);
        assert_eq!(sel_byte[0], 0);
    }

    #[test]
    fn multi_motor_telemetry_refresh() {
        let clock = NullClock;
        let mut config0 = MotorConfig::new(&clock);
        let mut config1 = MotorConfig::new(&clock);
        config0.shaft_angle = 1.5;
        config0.shaft_velocity = 2.5;
        config1.shaft_angle = 3.5;
        config1.shaft_velocity = 4.5;

        let mut map = multi_motor_profile([config0, config1]);
        let angle_off = reg_offset(RegisterId::Angle).to_be_bytes();
        let vel_off = reg_offset(RegisterId::Velocity).to_be_bytes();
        let sel_off = REG_MOTOR_SELECT.to_be_bytes();

        // Default selected is 0
        refresh_telemetry_multi(&mut map);

        map.write_phase(&angle_off).unwrap();
        let mut angle_bytes = [0u8; 4];
        map.read_phase(4, &mut angle_bytes).unwrap();
        assert_eq!(f32::from_le_bytes(angle_bytes), 1.5);

        map.write_phase(&vel_off).unwrap();
        let mut vel_bytes = [0u8; 4];
        map.read_phase(4, &mut vel_bytes).unwrap();
        assert_eq!(f32::from_le_bytes(vel_bytes), 2.5);

        // Switch to motor 1
        map.write_phase(&[sel_off[0], sel_off[1], 0x01]).unwrap();
        refresh_telemetry_multi(&mut map);

        map.write_phase(&angle_off).unwrap();
        map.read_phase(4, &mut angle_bytes).unwrap();
        assert_eq!(f32::from_le_bytes(angle_bytes), 3.5);

        map.write_phase(&vel_off).unwrap();
        map.read_phase(4, &mut vel_bytes).unwrap();
        assert_eq!(f32::from_le_bytes(vel_bytes), 4.5);
    }

    #[test]
    fn multi_motor_mock_i2c_client() {
        let clock = NullClock;
        let mut config0 = MotorConfig::new(&clock);
        let mut config1 = MotorConfig::new(&clock);
        config0.shaft_angle = 1.23;
        config0.shaft_velocity = 4.56;
        config1.shaft_angle = 7.89;
        config1.shaft_velocity = 0.12;

        let map = multi_motor_profile([config0, config1]);
        let mut server = RegServer::new(map);
        let angle_off = reg_offset(RegisterId::Angle);
        let vel_off = reg_offset(RegisterId::Velocity);

        {
            let mut bus = FakeI2cBus {
                server: &mut server,
            };
            let mut client = RegClientI2c::<_, 8>::new(&mut bus);

            // 1. Read motor 0 telemetry over I2C
            client.write_register(DEV, REG_MOTOR_SELECT, &[0]).unwrap();
        }
        refresh_telemetry_multi(server.map_mut());
        {
            let mut bus = FakeI2cBus {
                server: &mut server,
            };
            let mut client = RegClientI2c::<_, 8>::new(&mut bus);
            let mut angle_buf = [0u8; 4];
            let mut vel_buf = [0u8; 4];
            client
                .read_register(DEV, angle_off, 4, &mut angle_buf)
                .unwrap();
            client
                .read_register(DEV, vel_off, 4, &mut vel_buf)
                .unwrap();
            assert_eq!(f32::from_le_bytes(angle_buf), 1.23);
            assert_eq!(f32::from_le_bytes(vel_buf), 4.56);

            // 2. Select motor 1 over I2C
            client.write_register(DEV, REG_MOTOR_SELECT, &[1]).unwrap();
        }
        refresh_telemetry_multi(server.map_mut());
        {
            let mut bus = FakeI2cBus {
                server: &mut server,
            };
            let mut client = RegClientI2c::<_, 8>::new(&mut bus);
            let mut angle_buf = [0u8; 4];
            let mut vel_buf = [0u8; 4];
            client
                .read_register(DEV, angle_off, 4, &mut angle_buf)
                .unwrap();
            client
                .read_register(DEV, vel_off, 4, &mut vel_buf)
                .unwrap();
            assert_eq!(f32::from_le_bytes(angle_buf), 7.89);
            assert_eq!(f32::from_le_bytes(vel_buf), 0.12);
        }
    }

    #[test]
    fn multi_motor_scripted_mock_i2c_wire_transactions() {
        let angle0 = 1.23f32.to_le_bytes();
        let angle1 = 7.89f32.to_le_bytes();
        let sel_be = REG_MOTOR_SELECT.to_be_bytes();
        let angle_be = reg_offset(RegisterId::Angle).to_be_bytes();

        let expectations = [
            // Select motor 0
            I2cTx::write(DEV, vec![sel_be[0], sel_be[1], 0]),
            // Combined write_read Angle (4 bytes angle0)
            I2cTx::write_read(DEV, vec![angle_be[0], angle_be[1]], angle0.to_vec()),
            // Select motor 1
            I2cTx::write(DEV, vec![sel_be[0], sel_be[1], 1]),
            // Combined write_read Angle (4 bytes angle1)
            I2cTx::write_read(DEV, vec![angle_be[0], angle_be[1]], angle1.to_vec()),
        ];

        let mut mock_bus = I2cMock::new(&expectations);
        {
            let mut client = RegClientI2c::<_, 8>::new(&mut mock_bus);
            let mut buf = [0u8; 4];

            client.write_register(DEV, REG_MOTOR_SELECT, &[0]).unwrap();
            client.read_register(DEV, reg_offset(RegisterId::Angle), 4, &mut buf).unwrap();
            assert_eq!(f32::from_le_bytes(buf), 1.23);

            client.write_register(DEV, REG_MOTOR_SELECT, &[1]).unwrap();
            client.read_register(DEV, reg_offset(RegisterId::Angle), 4, &mut buf).unwrap();
            assert_eq!(f32::from_le_bytes(buf), 7.89);
        }
        mock_bus.done();
    }

    #[test]
    fn test_save_config_and_coupling_mask_registers() {
        let clock = NullClock;
        let motor0 = MotorConfig::new(&clock);
        let motor1 = MotorConfig::new(&clock);
        let mut server = RegServer::new(multi_motor_profile([motor0, motor1]));

        let mut bus = FakeI2cBus {
            server: &mut server,
        };
        let mut client = RegClientI2c::<_, 8>::new(&mut bus);

        // Write 0x55 (Save Config command) to 0x64
        client.write_register(DEV, REG_SAVE_CONFIG, &[0x55]).unwrap();
        let mut save_val = [0u8; 1];
        client.read_register(DEV, REG_SAVE_CONFIG, 1, &mut save_val).unwrap();
        assert_eq!(save_val[0], 0x55);

        // Write a valid two-pair coupling mask (0x03).
        client.write_register(DEV, REG_COUPLING_MASK_OFFSET, &[0x03]).unwrap();
        let mut mask_val = [0u8; 1];
        client.read_register(DEV, REG_COUPLING_MASK_OFFSET, 1, &mut mask_val).unwrap();
        assert_eq!(mask_val[0], 0x03);

        // Conflicting 0x05 (bit 2 with bit 0) is rejected and self-clears.
        client.write_register(DEV, REG_COUPLING_MASK_OFFSET, &[0x05]).unwrap();
        client.read_register(DEV, REG_COUPLING_MASK_OFFSET, 1, &mut mask_val).unwrap();
        assert_eq!(mask_val[0], 0x00);

        // Reserved high bits are rejected too.
        client.write_register(DEV, REG_COUPLING_MASK_OFFSET, &[0xF2]).unwrap();
        client.read_register(DEV, REG_COUPLING_MASK_OFFSET, 1, &mut mask_val).unwrap();
        assert_eq!(mask_val[0], 0x00);

        // Write a valid non-adjacent coupling mask: (0, 2) = 0x08 and (0, 2) + (1, 3) = 0x28.
        client.write_register(DEV, REG_COUPLING_MASK_OFFSET, &[0x08]).unwrap();
        client.read_register(DEV, REG_COUPLING_MASK_OFFSET, 1, &mut mask_val).unwrap();
        assert_eq!(mask_val[0], 0x08);
        client.write_register(DEV, REG_COUPLING_MASK_OFFSET, &[0x28]).unwrap();
        client.read_register(DEV, REG_COUPLING_MASK_OFFSET, 1, &mut mask_val).unwrap();
        assert_eq!(mask_val[0], 0x28);

        assert_eq!(REG_COUPLING_MASK, 0xE3);
        assert_eq!(clamp_coupling_mask(0x05), 0x01);
        assert_eq!(clamp_coupling_mask(0x07), 0x03);
        assert_eq!(clamp_coupling_mask(0x08), 0x08);
        assert_eq!(clamp_coupling_mask(0x28), 0x28);
        assert_eq!(clamp_coupling_mask(0x09), 0x01);
    }

    #[test]
    fn test_aligned_layout_and_safety_tuning_roundtrip() {
        // Verify every RegisterId has a 4-byte aligned offset and zero overlaps.
        for id in RegisterId::ALL {
            let off = reg_offset(id);
            assert_eq!(off % 4, 0, "Register {id:?} offset {off:#x} is not 4-byte aligned");
            assert_eq!(RegisterId::from_aligned_offset(off), Some(id));
        }

        #[derive(Default)]
        struct SafetyMockBridge {
            voltage_limit: f32,
            current_limit: f32,
            vel_p: f32,
            control_mode: u8,
            min_pos: f32,
            max_pos: f32,
            stall_timeout_ms: u32,
            calib_cmd: u8,
            hw_err: u16,
            bus_v: f32,
            temp_c: f32,
        }

        impl RegisterBridge for SafetyMockBridge {
            fn read_reg(&self, id: RegisterId) -> Result<RegisterValue, barefoc_drivers::comms::registers::RegisterError> {
                match id {
                    RegisterId::VoltageLimit => Ok(RegisterValue::Float(self.voltage_limit)),
                    RegisterId::CurrentLimit => Ok(RegisterValue::Float(self.current_limit)),
                    RegisterId::VelPidP => Ok(RegisterValue::Float(self.vel_p)),
                    RegisterId::ControlMode => Ok(RegisterValue::U8(self.control_mode)),
                    RegisterId::MinPositionLimit => Ok(RegisterValue::Float(self.min_pos)),
                    RegisterId::MaxPositionLimit => Ok(RegisterValue::Float(self.max_pos)),
                    RegisterId::StallTimeoutMs => Ok(RegisterValue::U32(self.stall_timeout_ms)),
                    RegisterId::CalibCommand => Ok(RegisterValue::U8(self.calib_cmd)),
                    RegisterId::HardwareErrorStatus => Ok(RegisterValue::U16(self.hw_err)),
                    RegisterId::PresentBusVoltage => Ok(RegisterValue::Float(self.bus_v)),
                    RegisterId::PresentTemperature => Ok(RegisterValue::Float(self.temp_c)),
                    _ => Err(barefoc_drivers::comms::registers::RegisterError::UnknownRegister(id as u8)),
                }
            }

            fn write_reg(&mut self, id: RegisterId, value: RegisterValue) -> Result<(), barefoc_drivers::comms::registers::RegisterError> {
                match (id, value) {
                    (RegisterId::VoltageLimit, RegisterValue::Float(v)) => self.voltage_limit = v,
                    (RegisterId::CurrentLimit, RegisterValue::Float(v)) => self.current_limit = v,
                    (RegisterId::VelPidP, RegisterValue::Float(v)) => self.vel_p = v,
                    (RegisterId::ControlMode, RegisterValue::U8(v)) => self.control_mode = v,
                    (RegisterId::MinPositionLimit, RegisterValue::Float(v)) => self.min_pos = v,
                    (RegisterId::MaxPositionLimit, RegisterValue::Float(v)) => self.max_pos = v,
                    (RegisterId::StallTimeoutMs, RegisterValue::U32(v)) => self.stall_timeout_ms = v,
                    (RegisterId::CalibCommand, RegisterValue::U8(v)) => self.calib_cmd = v,
                    _ => return Err(barefoc_drivers::comms::registers::RegisterError::UnknownRegister(id as u8)),
                }
                Ok(())
            }
        }

        let b0 = SafetyMockBridge {
            hw_err: 0x0804,
            bus_v: 11.8,
            temp_c: 42.5,
            ..Default::default()
        };
        let b1 = SafetyMockBridge::default();

        let mut server = RegServer::new(multi_motor_profile([b0, b1]));
        refresh_telemetry_multi(server.map_mut());

        let mut bus = FakeI2cBus {
            server: &mut server,
        };
        let mut client = RegClientI2c::<_, 16>::new(&mut bus);

        // Write R/W safety & tuning registers over I2C
        client.write_register(DEV, reg_offset(RegisterId::VoltageLimit), &9.5f32.to_le_bytes()).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::CurrentLimit), &1.8f32.to_le_bytes()).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::VelPidP), &0.45f32.to_le_bytes()).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::ControlMode), &[2]).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::MinPositionLimit), &(-1.25f32).to_le_bytes()).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::MaxPositionLimit), &1.75f32.to_le_bytes()).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::StallTimeoutMs), &250u32.to_le_bytes()).unwrap();
        client.write_register(DEV, REG_CALIB_CMD, &[1]).unwrap();

        // Read back all written values
        let mut buf4 = [0u8; 4];
        let mut buf2 = [0u8; 2];
        let mut buf1 = [0u8; 1];

        client.read_register(DEV, reg_offset(RegisterId::VoltageLimit), 4, &mut buf4).unwrap();
        assert_eq!(f32::from_le_bytes(buf4), 9.5);
        client.read_register(DEV, reg_offset(RegisterId::CurrentLimit), 4, &mut buf4).unwrap();
        assert_eq!(f32::from_le_bytes(buf4), 1.8);
        client.read_register(DEV, reg_offset(RegisterId::VelPidP), 4, &mut buf4).unwrap();
        assert_eq!(f32::from_le_bytes(buf4), 0.45);
        client.read_register(DEV, reg_offset(RegisterId::ControlMode), 1, &mut buf1).unwrap();
        assert_eq!(buf1[0], 2);
        client.read_register(DEV, reg_offset(RegisterId::MinPositionLimit), 4, &mut buf4).unwrap();
        assert_eq!(f32::from_le_bytes(buf4), -1.25);
        client.read_register(DEV, reg_offset(RegisterId::MaxPositionLimit), 4, &mut buf4).unwrap();
        assert_eq!(f32::from_le_bytes(buf4), 1.75);
        client.read_register(DEV, reg_offset(RegisterId::StallTimeoutMs), 4, &mut buf4).unwrap();
        assert_eq!(u32::from_le_bytes(buf4), 250);
        client.read_register(DEV, REG_CALIB_CMD, 1, &mut buf1).unwrap();
        assert_eq!(buf1[0], 1);

        // Read RO telemetry registers
        client.read_register(DEV, reg_offset(RegisterId::HardwareErrorStatus), 2, &mut buf2).unwrap();
        assert_eq!(u16::from_le_bytes(buf2), 0x0804);
        client.read_register(DEV, reg_offset(RegisterId::PresentBusVoltage), 4, &mut buf4).unwrap();
        assert_eq!(f32::from_le_bytes(buf4), 11.8);
        client.read_register(DEV, reg_offset(RegisterId::PresentTemperature), 4, &mut buf4).unwrap();
        assert_eq!(f32::from_le_bytes(buf4), 42.5);

        // Runtime sensor & bus configuration registers (R/W) and SensorFaultStatus (RO)
        client.write_register(DEV, reg_offset(RegisterId::SensorBusFreqHz), &400_000u32.to_le_bytes()).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::SensorRange), &[0]).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::SensorAveraging), &[3]).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::SensorCrcEnable), &[1]).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::SensorTempco), &[1]).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::SensorReadMode), &[1]).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::SensorGainChannel), &[2]).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::SensorGain), &[0x80]).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::SensorOffset1), &[0xFB]).unwrap();
        client.write_register(DEV, reg_offset(RegisterId::SensorOffset2), &[0x05]).unwrap();

        client.read_register(DEV, reg_offset(RegisterId::SensorBusFreqHz), 4, &mut buf4).unwrap();
        assert_eq!(u32::from_le_bytes(buf4), 400_000);
        client.read_register(DEV, reg_offset(RegisterId::SensorRange), 1, &mut buf1).unwrap();
        assert_eq!(buf1[0], 0);
        client.read_register(DEV, reg_offset(RegisterId::SensorAveraging), 1, &mut buf1).unwrap();
        assert_eq!(buf1[0], 3);
        client.read_register(DEV, reg_offset(RegisterId::SensorCrcEnable), 1, &mut buf1).unwrap();
        assert_eq!(buf1[0], 1);
        client.read_register(DEV, reg_offset(RegisterId::SensorTempco), 1, &mut buf1).unwrap();
        assert_eq!(buf1[0], 1);
        client.read_register(DEV, reg_offset(RegisterId::SensorReadMode), 1, &mut buf1).unwrap();
        assert_eq!(buf1[0], 1);
        client.read_register(DEV, reg_offset(RegisterId::SensorGainChannel), 1, &mut buf1).unwrap();
        assert_eq!(buf1[0], 2);
        client.read_register(DEV, reg_offset(RegisterId::SensorGain), 1, &mut buf1).unwrap();
        assert_eq!(buf1[0], 0x80);
        client.read_register(DEV, reg_offset(RegisterId::SensorOffset1), 1, &mut buf1).unwrap();
        assert_eq!(buf1[0] as i8, -5);
        client.read_register(DEV, reg_offset(RegisterId::SensorOffset2), 1, &mut buf1).unwrap();
        assert_eq!(buf1[0] as i8, 5);

        assert!(client.write_register(DEV, reg_offset(RegisterId::SensorFaultStatus), &[1]).is_err());
    }

    #[test]
    fn simplefoc_profile_seeds_rw_registers_from_bridge() {
        let clock = NullClock;
        let mut config = MotorConfig::new(&clock);
        config.target = 2.75;
        config.voltage_limit = 7.5;
        config.current_limit = 1.25;
        let map = simplefoc_profile(config);

        let mut buf = [0u8; 4];
        map.get(reg_offset(RegisterId::Target), &mut buf).unwrap();
        assert_eq!(f32::from_le_bytes(buf), 2.75);
        map.get(reg_offset(RegisterId::VoltageLimit), &mut buf).unwrap();
        assert_eq!(f32::from_le_bytes(buf), 7.5);
        map.get(reg_offset(RegisterId::CurrentLimit), &mut buf).unwrap();
        assert_eq!(f32::from_le_bytes(buf), 1.25);
    }

    #[test]
    fn multi_motor_profile_seeds_rw_on_init_and_motor_select() {
        let clock = NullClock;
        let mut c0 = MotorConfig::new(&clock);
        c0.target = 1.125;
        c0.voltage_limit = 6.0;
        c0.current_limit = 1.5;

        let mut c1 = MotorConfig::new(&clock);
        c1.target = -2.5;
        c1.voltage_limit = 9.0;
        c1.current_limit = 2.25;

        let mut map = multi_motor_profile([c0, c1]);

        let mut buf = [0u8; 4];
        map.get(reg_offset(RegisterId::Target), &mut buf).unwrap();
        assert_eq!(f32::from_le_bytes(buf), 1.125);
        map.get(reg_offset(RegisterId::VoltageLimit), &mut buf).unwrap();
        assert_eq!(f32::from_le_bytes(buf), 6.0);
        map.get(reg_offset(RegisterId::CurrentLimit), &mut buf).unwrap();
        assert_eq!(f32::from_le_bytes(buf), 1.5);

        // Switch to motor 1 via MotorSelect and refresh
        let sel_off = REG_MOTOR_SELECT.to_be_bytes();
        map.write_phase(&[sel_off[0], sel_off[1], 0x01]).unwrap();
        refresh_telemetry_multi(&mut map);

        map.get(reg_offset(RegisterId::Target), &mut buf).unwrap();
        assert_eq!(f32::from_le_bytes(buf), -2.5);
        map.get(reg_offset(RegisterId::VoltageLimit), &mut buf).unwrap();
        assert_eq!(f32::from_le_bytes(buf), 9.0);
        map.get(reg_offset(RegisterId::CurrentLimit), &mut buf).unwrap();
        assert_eq!(f32::from_le_bytes(buf), 2.25);
    }

    #[test]
    fn test_kinematics_register_bridge_roundtrip() {
        #[derive(Default)]
        struct KinBridge {
            tx_type: u8,
            gear_ratio: f32,
            diff_t11: f32,
            diff_t22: f32,
            l1: f32,
            l2_l4: [f32; 3],
            joint_offset_alpha: f32,
        }
        impl RegisterBridge for KinBridge {
            fn read_reg(&self, id: RegisterId) -> Result<RegisterValue, barefoc_drivers::comms::registers::RegisterError> {
                match id {
                    RegisterId::TransmissionType => Ok(RegisterValue::U8(self.tx_type)),
                    RegisterId::GearRatio => Ok(RegisterValue::Float(self.gear_ratio)),
                    RegisterId::DiffMatrix_T11 => Ok(RegisterValue::Float(self.diff_t11)),
                    RegisterId::DiffMatrix_T22 => Ok(RegisterValue::Float(self.diff_t22)),
                    RegisterId::LinkageL1 => Ok(RegisterValue::Float(self.l1)),
                    RegisterId::LinkageL2_L4 => Ok(RegisterValue::Float3(self.l2_l4)),
                    RegisterId::JointOffsetAlpha => Ok(RegisterValue::Float(self.joint_offset_alpha)),
                    _ => Err(barefoc_drivers::comms::registers::RegisterError::InvalidPayload),
                }
            }
            fn write_reg(&mut self, id: RegisterId, value: RegisterValue) -> Result<(), barefoc_drivers::comms::registers::RegisterError> {
                match (id, value) {
                    (RegisterId::TransmissionType, RegisterValue::U8(v)) => self.tx_type = v,
                    (RegisterId::GearRatio, RegisterValue::Float(v)) => self.gear_ratio = v,
                    (RegisterId::DiffMatrix_T11, RegisterValue::Float(v)) => self.diff_t11 = v,
                    (RegisterId::DiffMatrix_T22, RegisterValue::Float(v)) => self.diff_t22 = v,
                    (RegisterId::LinkageL1, RegisterValue::Float(v)) => self.l1 = v,
                    (RegisterId::LinkageL2_L4, RegisterValue::Float3(v)) => self.l2_l4 = v,
                    (RegisterId::JointOffsetAlpha, RegisterValue::Float(v)) => self.joint_offset_alpha = v,
                    _ => {}
                }
                Ok(())
            }
        }

        let mut map = multi_motor_profile([KinBridge::default(), KinBridge::default()]);
        let smap_off = REG_SENSOR_MAP.to_be_bytes();
        map.write_phase(&[smap_off[0], smap_off[1], 3, 2, 1, 0]).unwrap();
        let mut smap_buf = [0u8; 4];
        map.get(REG_SENSOR_MAP, &mut smap_buf).unwrap();
        assert_eq!(smap_buf, [3, 2, 1, 0]);

        let tx_off = reg_offset(RegisterId::TransmissionType).to_be_bytes();
        map.write_phase(&[tx_off[0], tx_off[1], 1]).unwrap();
        let gr_off = reg_offset(RegisterId::GearRatio).to_be_bytes();
        let mut gr_frame = [0u8; 6];
        gr_frame[0..2].copy_from_slice(&gr_off);
        gr_frame[2..6].copy_from_slice(&2.5f32.to_le_bytes());
        map.write_phase(&gr_frame).unwrap();

        let t11_off = reg_offset(RegisterId::DiffMatrix_T11).to_be_bytes();
        let mut t11_frame = [0u8; 6];
        t11_frame[0..2].copy_from_slice(&t11_off);
        t11_frame[2..6].copy_from_slice(&0.5f32.to_le_bytes());
        map.write_phase(&t11_frame).unwrap();

        let l24_off = reg_offset(RegisterId::LinkageL2_L4).to_be_bytes();
        let mut l24_frame = [0u8; 14];
        l24_frame[0..2].copy_from_slice(&l24_off);
        l24_frame[2..6].copy_from_slice(&30.0f32.to_le_bytes());
        l24_frame[6..10].copy_from_slice(&90.0f32.to_le_bytes());
        l24_frame[10..14].copy_from_slice(&40.0f32.to_le_bytes());
        map.write_phase(&l24_frame).unwrap();

        assert_eq!(map.handler().motors[0].tx_type, 1);
        assert_eq!(map.handler().motors[0].gear_ratio, 2.5);
        assert_eq!(map.handler().motors[0].diff_t11, 0.5);
        assert_eq!(map.handler().motors[0].l2_l4, [30.0, 90.0, 40.0]);
    }

    #[test]
    fn seed_kinematics_boot_state_populates_masks_and_map() {
        let clock = NullClock;
        let mut map = multi_motor_profile([MotorConfig::new(&clock), MotorConfig::new(&clock)]);
        let masks = [0x0015u16, 0x8003, 0x8000, 0x8000];
        seed_kinematics_boot_state(&mut map, 0x05, &[1, 0, 2, 3], &masks);

        let mut cmask = [0u8; 1];
        map.get(REG_COUPLING_MASK_OFFSET, &mut cmask).unwrap();
        assert_eq!(cmask[0], 0x05);

        let mut smap = [0u8; 4];
        map.get(REG_SENSOR_MAP, &mut smap).unwrap();
        assert_eq!(smap, [1, 0, 2, 3]);

        let mut m0 = [0u8; 2];
        map.get(reg_offset(RegisterId::Sensor0SupportedMask), &mut m0)
            .unwrap();
        assert_eq!(u16::from_le_bytes(m0), 0x0015);
    }

    #[test]
    fn enable_all_broadcasts_to_all_motors() {
        let clock = NullClock;
        let mut m0 = MotorConfig::new(&clock);
        let mut m1 = MotorConfig::new(&clock);
        m0.enabled = 1;
        m1.enabled = 1;
        let mut map = multi_motor_profile([m0, m1]);

        // Select motor 1 and write EnableAll = 0; both motors must be disabled.
        let sel_off = REG_MOTOR_SELECT.to_be_bytes();
        map.write_phase(&[sel_off[0], sel_off[1], 0x01]).unwrap();
        let en_all_off = reg_offset(RegisterId::EnableAll).to_be_bytes();
        map.write_phase(&[en_all_off[0], en_all_off[1], 0x00])
            .unwrap();
        assert_eq!(map.handler().motors[0].enabled, 0);
        assert_eq!(map.handler().motors[1].enabled, 0);

        // Write EnableAll = 1; both motors must be enabled.
        map.write_phase(&[en_all_off[0], en_all_off[1], 0x01])
            .unwrap();
        assert_eq!(map.handler().motors[0].enabled, 1);
        assert_eq!(map.handler().motors[1].enabled, 1);
    }

    #[test]
    fn reboot_app_register_is_mapped_at_0x03d0() {
        assert_eq!(REG_REBOOT_APP, 0x03D0);
        assert_eq!(CMD_REBOOT_APP, 0xA5);
        let clock = NullClock;
        let mut map = multi_motor_profile([MotorConfig::new(&clock), MotorConfig::new(&clock)]);
        let off = REG_REBOOT_APP.to_be_bytes();
        map.write_phase(&[off[0], off[1], CMD_REBOOT_APP]).unwrap();
        let mut buf = [0u8; 1];
        map.get(REG_REBOOT_APP, &mut buf).unwrap();
        assert_eq!(buf[0], CMD_REBOOT_APP);
    }

    #[test]
    fn i2c_proxy_registers_are_mapped_at_0x03d4() {
        assert_eq!(REG_I2C_PROXY_CMD, 0x03D4);
        assert_eq!(REG_I2C_PROXY_STATUS, 0x03D5);
        assert_eq!(REG_I2C_PROXY_ADDR, 0x03D6);
        assert_eq!(REG_I2C_PROXY_LEN, 0x03D7);
        assert_eq!(REG_I2C_PROXY_REG, 0x03D8);
        assert_eq!(REG_I2C_PROXY_DATA, 0x03DC);
        let clock = NullClock;
        let mut map = multi_motor_profile([MotorConfig::new(&clock), MotorConfig::new(&clock)]);

        // Write RW fields
        for (reg, val) in [
            (REG_I2C_PROXY_ADDR, 0x35u8),
            (REG_I2C_PROXY_LEN, 2u8),
            (REG_I2C_PROXY_REG, 0x0Eu8),
            (REG_I2C_PROXY_CMD, 1u8),
        ] {
            let off = reg.to_be_bytes();
            map.write_phase(&[off[0], off[1], val]).unwrap();
            let mut b = [0u8; 1];
            map.get(reg, &mut b).unwrap();
            assert_eq!(b[0], val);
        }

        // DATA is 8 bytes RW at 0x03DC..=0x03E3
        let doff = REG_I2C_PROXY_DATA.to_be_bytes();
        let payload = [0x11u8, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
        let mut frame = [0u8; 10];
        frame[0..2].copy_from_slice(&doff);
        frame[2..10].copy_from_slice(&payload);
        map.write_phase(&frame).unwrap();
        let mut rb = [0u8; 8];
        map.get(REG_I2C_PROXY_DATA, &mut rb).unwrap();
        assert_eq!(rb, payload);

        // STATUS is RO (host write rejected, firmware set succeeds)
        let soff = REG_I2C_PROXY_STATUS.to_be_bytes();
        assert!(map.write_phase(&[soff[0], soff[1], 0x04]).is_err());
        map.set(REG_I2C_PROXY_STATUS, &[0x04]).unwrap();
        let mut sb = [0u8; 1];
        map.get(REG_I2C_PROXY_STATUS, &mut sb).unwrap();
        assert_eq!(sb[0], 0x04);
    }

    #[test]
    fn set_zero_cmd_register_is_mapped_and_self_clears() {
        assert_eq!(REG_SET_ZERO_CMD, 0x03E4);
        assert_eq!(REG_SET_ZERO_CMD % 4, 0);

        let clock = NullClock;
        let mut map = multi_motor_profile([MotorConfig::new(&clock), MotorConfig::new(&clock)]);

        let off = REG_SET_ZERO_CMD.to_be_bytes();
        map.write_phase(&[off[0], off[1], 1]).unwrap();
        let mut b = [0xFFu8; 1];
        map.get(REG_SET_ZERO_CMD, &mut b).unwrap();
        assert_eq!(b[0], 0, "REG_SET_ZERO_CMD must self-clear after non-zero write");

        map.write_phase(&[off[0], off[1], 2]).unwrap();
        map.get(REG_SET_ZERO_CMD, &mut b).unwrap();
        assert_eq!(b[0], 0, "REG_SET_ZERO_CMD must self-clear for midpoint command");
    }

    #[test]
    fn sensor_fault_cause_register_is_mapped_ro_at_0x03e8() {
        const STM32H5_REGMAP_CAP: usize = 1024;
        assert_eq!(REG_SENSOR_FAULT_CAUSE, 0x03E8);
        assert_eq!(REG_SENSOR_FAULT_CAUSE % 4, 0);
        assert!(REG_SENSOR_FAULT_CAUSE > REG_SET_ZERO_CMD);
        assert!(
            usize::from(REG_SENSOR_FAULT_CAUSE) + 4 <= STM32H5_REGMAP_CAP,
            "REG_SENSOR_FAULT_CAUSE (0x03E8..=0x03EB) must fit inside RegMap CAP={STM32H5_REGMAP_CAP}"
        );

        let clock = NullClock;
        let mut map: RegMap<MultiMotorState<2, MotorConfig<NullClock>>, STM32H5_REGMAP_CAP, 228> =
            RegMap::new(MultiMotorState::new([MotorConfig::new(&clock), MotorConfig::new(&clock)]));
        multi_motor_profile_into(&mut map, [MotorConfig::new(&clock), MotorConfig::new(&clock)]);

        // Host write must be rejected (read-only diagnostic register)
        let off = REG_SENSOR_FAULT_CAUSE.to_be_bytes();
        assert!(map.write_phase(&[off[0], off[1], 1, 2, 3, 4]).is_err());

        // Firmware set succeeds and reads back cleanly within valid enum range 0..=6
        for cause in 0u8..=6u8 {
            let causes = [cause, (cause + 1) % 7, (cause + 2) % 7, (cause + 3) % 7];
            map.set(REG_SENSOR_FAULT_CAUSE, &causes).unwrap();
            let mut rb = [0u8; 4];
            map.get(REG_SENSOR_FAULT_CAUSE, &mut rb).unwrap();
            assert_eq!(rb, causes);
            assert!(rb.iter().all(|&c| c <= 6));
        }

        // Verify wire read from latched pointer 0x03E8 returns the exact 4 bytes
        let causes = [0u8, 1, 2, 6];
        map.set(REG_SENSOR_FAULT_CAUSE, &causes).unwrap();
        map.write_phase(&[off[0], off[1]]).unwrap();
        let mut wire = [0u8; 4];
        let n = map.read_phase(4, &mut wire).unwrap();
        assert_eq!(n, 4);
        assert_eq!(wire, causes);
    }

    #[test]
    fn i2c1_diag_register_is_mapped_ro_at_0x03ec() {
        const STM32H5_REGMAP_CAP: usize = 1024;
        assert_eq!(REG_I2C1_DIAG, 0x03EC);
        assert_eq!(REG_I2C1_DIAG % 4, 0);
        assert!(usize::from(REG_I2C1_DIAG) + 4 <= STM32H5_REGMAP_CAP);

        let clock = NullClock;
        let mut map: RegMap<MultiMotorState<2, MotorConfig<NullClock>>, STM32H5_REGMAP_CAP, 228> =
            RegMap::new(MultiMotorState::new([MotorConfig::new(&clock), MotorConfig::new(&clock)]));
        multi_motor_profile_into(&mut map, [MotorConfig::new(&clock), MotorConfig::new(&clock)]);

        // Host write must be rejected (read-only diagnostic register)
        let off = REG_I2C1_DIAG.to_be_bytes();
        assert!(map.write_phase(&[off[0], off[1], 1, 2, 3, 4]).is_err());

        // Firmware set succeeds and wire read from latched pointer 0x03EC returns exact 4 bytes
        let diag = [5u8, 2, 1, 0x09];
        map.set(REG_I2C1_DIAG, &diag).unwrap();
        map.write_phase(&[off[0], off[1]]).unwrap();
        let mut wire = [0u8; 4];
        let n = map.read_phase(4, &mut wire).unwrap();
        assert_eq!(n, 4);
        assert_eq!(wire, diag);
    }

    #[test]
    fn disable_modes_register_is_mapped_rw_at_0x03f0() {
        const STM32H5_REGMAP_CAP: usize = 1024;
        assert_eq!(REG_DISABLE_MODES, 0x03F0);
        assert_eq!(REG_DISABLE_MODES % 4, 0);
        assert!(usize::from(REG_DISABLE_MODES) + 4 <= STM32H5_REGMAP_CAP);

        let clock = NullClock;
        let mut map: RegMap<MultiMotorState<2, MotorConfig<NullClock>>, STM32H5_REGMAP_CAP, 228> =
            RegMap::new(MultiMotorState::new([MotorConfig::new(&clock), MotorConfig::new(&clock)]));
        multi_motor_profile_into(&mut map, [MotorConfig::new(&clock), MotorConfig::new(&clock)]);

        let off = REG_DISABLE_MODES.to_be_bytes();
        // Default is 0 (Coast) for all 4 slots.
        map.write_phase(&[off[0], off[1]]).unwrap();
        let mut wire = [0xAAu8; 4];
        let n = map.read_phase(4, &mut wire).unwrap();
        assert_eq!(n, 4);
        assert_eq!(wire, [0, 0, 0, 0]);

        // Host RW write succeeds and reads back.
        map.write_phase(&[off[0], off[1], 1, 0, 1, 0]).unwrap();
        map.write_phase(&[off[0], off[1]]).unwrap();
        let n = map.read_phase(4, &mut wire).unwrap();
        assert_eq!(n, 4);
        assert_eq!(wire, [1, 0, 1, 0]);
    }
}
