//! Hardware-agnostic MultiBus staging state for per-motor 1-D sensor LUTs.
//!
//! Extracted from `bareFOC/src/runners/comms.rs` so the knot-staging,
//! finite-value validation, index clamping, and command-application logic live
//! in a `#![no_std]` library module with host `cargo test` coverage.

use barefoc_core::sensors::lut::SensorLut1D;

/// Number of sensor LUT slots managed by the bridge.
pub const LUT_SLOT_COUNT: usize = 4;
/// Maximum number of knots per 1-D LUT (`SensorLut1D<16>`).
pub const LUT_MAX_KNOTS: usize = 16;

/// Staging buffer shared between MultiBus write hooks and the 1 kHz motor loop.
///
/// The runner wraps this in whatever mutex matches its interrupt architecture
/// (e.g., `Basepri1RawMutex` on STM32H5 I2C2) and forwards hook writes directly
/// to the methods below.
#[derive(Clone, Copy, Debug)]
pub struct SensorLutStaging {
    /// Per-motor 1-D sensor linearization tables.
    pub luts: [SensorLut1D<LUT_MAX_KNOTS>; LUT_SLOT_COUNT],
    /// Most recent unlinearized shaft angles (before LUT & zero offset).
    pub raw_angles: [f32; LUT_SLOT_COUNT],
    /// Currently selected knot index (`0..16`).
    pub staged_index: u8,
    /// Staged raw-angle knot value (radians).
    pub staged_raw: f32,
    /// Staged mechanical-angle knot value (radians).
    pub staged_mech: f32,
    /// Set whenever staged registers or LUT metadata need syncing to `RegMap`.
    pub staged_dirty: bool,
    /// Pending `REG_SENSOR_LUT_CTRL` command byte (`0` = none).
    pub pending_ctrl: u8,
    /// Motor index targeted by `pending_ctrl`.
    pub pending_motor: u8,
}

impl Default for SensorLutStaging {
    fn default() -> Self {
        Self::new()
    }
}

impl SensorLutStaging {
    /// Create a zeroed staging buffer with all LUTs disabled.
    pub const fn new() -> Self {
        Self {
            luts: [SensorLut1D::disabled(); LUT_SLOT_COUNT],
            raw_angles: [0.0; LUT_SLOT_COUNT],
            staged_index: 0,
            staged_raw: 0.0,
            staged_mech: 0.0,
            staged_dirty: false,
            pending_ctrl: 0,
            pending_motor: 0,
        }
    }

    /// Seed boot-loaded LUTs and mark the staged MultiBus view dirty.
    pub fn set_boot_luts(&mut self, luts: [SensorLut1D<LUT_MAX_KNOTS>; LUT_SLOT_COUNT]) {
        self.luts = luts;
        self.staged_dirty = true;
    }

    /// Publish unlinearized raw shaft angles for up to [`LUT_SLOT_COUNT`] motors.
    pub fn publish_raw_angles(&mut self, angles: &[f32]) {
        for (i, &ang) in angles.iter().take(LUT_SLOT_COUNT).enumerate() {
            self.raw_angles[i] = ang;
        }
    }

    /// Queue a `REG_SENSOR_LUT_CTRL` command for `selected_motor`.
    /// Returns `true` if a non-zero command was queued (hook should self-clear).
    pub fn queue_ctrl(&mut self, selected_motor: u8, cmd: u8) -> bool {
        if cmd == 0 {
            return false;
        }
        self.pending_motor = selected_motor;
        self.pending_ctrl = cmd;
        true
    }

    /// Select a knot index (`0..15`), populating `staged_raw`/`staged_mech` if
    /// that knot already exists on `selected_motor`.
    pub fn select_index(&mut self, selected_motor: u8, raw_idx: u8) {
        let idx = raw_idx.min((LUT_MAX_KNOTS - 1) as u8);
        let sel = (selected_motor as usize).min(LUT_SLOT_COUNT - 1);
        self.staged_index = idx;
        let k = idx as usize;
        if k < self.luts[sel].len as usize {
            self.staged_raw = self.luts[sel].raw_rad[k];
            self.staged_mech = self.luts[sel].mech_rad[k];
        }
        self.staged_dirty = true;
    }

    /// Stage a raw knot angle from little-endian `f32` bytes (ignoring NaN/Inf).
    pub fn stage_raw_bytes(&mut self, bytes: &[u8]) {
        if bytes.len() >= 4 {
            let val = f32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
            if val.is_finite() {
                self.staged_raw = val;
            }
        }
    }

    /// Stage a mechanical knot angle from little-endian `f32` bytes (ignoring NaN/Inf).
    pub fn stage_mech_bytes(&mut self, bytes: &[u8]) {
        if bytes.len() >= 4 {
            let val = f32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
            if val.is_finite() {
                self.staged_mech = val;
            }
        }
    }

    /// Apply any pending `REG_SENSOR_LUT_CTRL` command to `luts` and mirror the
    /// result back into this staging buffer. Returns `true` if a command ran.
    pub fn apply_pending_cmd(
        &mut self,
        luts: &mut [SensorLut1D<LUT_MAX_KNOTS>; LUT_SLOT_COUNT],
    ) -> bool {
        let cmd = self.pending_ctrl;
        if cmd == 0 {
            return false;
        }
        self.pending_ctrl = 0;
        let idx = (self.pending_motor as usize).min(LUT_SLOT_COUNT - 1);
        let lut = &mut luts[idx];
        match cmd {
            0x01 => lut.clear(),
            0x02 => {
                let knot_idx = (self.staged_index as usize).min(LUT_MAX_KNOTS - 1);
                let _ = lut.set_knot(knot_idx, self.staged_raw, self.staged_mech);
            }
            0x03 => {
                let _ = lut.set_enabled(true);
            }
            0x04 => {
                let _ = lut.set_enabled(false);
            }
            0x05 => {
                lut.wrap_2pi = true;
            }
            0x06 => {
                lut.wrap_2pi = false;
            }
            _ => {}
        }
        self.luts[idx] = *lut;
        let k = (self.staged_index as usize).min(LUT_MAX_KNOTS - 1);
        if k < lut.len as usize {
            self.staged_raw = lut.raw_rad[k];
            self.staged_mech = lut.mech_rad[k];
        } else if cmd == 0x01 {
            self.staged_raw = 0.0;
            self.staged_mech = 0.0;
        }
        self.staged_dirty = true;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage_set_enable_wrap_and_clear() {
        let mut st = SensorLutStaging::new();
        let mut luts = [SensorLut1D::disabled(); LUT_SLOT_COUNT];

        st.select_index(1, 0);
        st.stage_raw_bytes(&1.25f32.to_le_bytes());
        st.stage_mech_bytes(&1.50f32.to_le_bytes());
        // Non-finite writes are ignored.
        st.stage_raw_bytes(&f32::NAN.to_le_bytes());
        assert_eq!(st.staged_raw, 1.25);

        assert!(st.queue_ctrl(1, 0x02));
        assert!(st.apply_pending_cmd(&mut luts));
        assert_eq!(luts[1].len, 1);
        assert_eq!(luts[1].raw_rad[0], 1.25);
        assert_eq!(luts[1].mech_rad[0], 1.50);

        st.select_index(1, 1);
        st.stage_raw_bytes(&2.25f32.to_le_bytes());
        st.stage_mech_bytes(&2.50f32.to_le_bytes());
        assert!(st.queue_ctrl(1, 0x02));
        assert!(st.apply_pending_cmd(&mut luts));
        assert_eq!(luts[1].len, 2);

        assert!(st.queue_ctrl(1, 0x03));
        assert!(st.apply_pending_cmd(&mut luts));
        assert!(luts[1].enabled);

        assert!(st.queue_ctrl(1, 0x05));
        assert!(st.apply_pending_cmd(&mut luts));
        assert!(luts[1].wrap_2pi);

        assert!(st.queue_ctrl(1, 0x06));
        assert!(st.apply_pending_cmd(&mut luts));
        assert!(!luts[1].wrap_2pi);

        assert!(st.queue_ctrl(1, 0x04));
        assert!(st.apply_pending_cmd(&mut luts));
        assert!(!luts[1].enabled);

        assert!(st.queue_ctrl(1, 0x01));
        assert!(st.apply_pending_cmd(&mut luts));
        assert_eq!(luts[1].len, 0);
        assert_eq!(st.staged_raw, 0.0);
        assert_eq!(st.staged_mech, 0.0);
    }

    #[test]
    fn clamps_motor_and_knot_indices() {
        let mut st = SensorLutStaging::new();
        st.select_index(99, 99);
        assert_eq!(st.staged_index, 15);
        assert!(!st.queue_ctrl(0, 0));
    }
}
