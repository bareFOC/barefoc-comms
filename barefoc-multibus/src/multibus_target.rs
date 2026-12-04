//! # Hardware-agnostic MultiBus target abstraction
//!
//! Defines [`MultiBusTarget`] and the canonical [`BusServiceOutcome`] so that
//! `bareFOC` comms runners can poll an I2C, I3C, or SPI target transport through
//! one trait without importing chip-specific `barefoc-stm32` types.
//!
//! The concrete STM32 targets (`Stm32I2cTarget`, `Stm32I3cTarget`,
//! `Stm32SpiTarget`) expose differing service APIs and outcome enums; this
//! module erases those differences behind one portable surface. Other HALs
//! (RP2350, ESP32, PY32, CH32) can implement the same trait to reuse the exact
//! same runner logic.
//!
//! Contract source: `openspec/changes/hal-portability-traits/specs/.../spec.md`
//! (Requirement: Hardware-Agnostic `MultiBusTarget` Trait) and
//! `reports/hal_portability_audit.md` §2.2 / §3.2.
//!
//! Gated by the `control-table` feature because it references
//! [`barefoc_core::ControlTable`] and [`barefoc_core::boot::BootTarget`].

use barefoc_core::boot::BootTarget;
use barefoc_core::ControlTable;

/// Canonical result of servicing one host-bus event.
///
/// I2C, I3C, and SPI target implementations map their native service outcomes
/// onto these variants so runners handle every bus identically.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BusServiceOutcome {
    /// No bus event was pending; nothing to do.
    Idle,
    /// A write phase was received with `bytes` payload bytes applied to the table.
    WritePhase {
        /// Number of payload bytes written after the register-pointer latch.
        bytes: usize,
    },
    /// A read phase was served.
    ReadPhase {
        /// Number of bytes requested by the host.
        requested: usize,
        /// Number of bytes actually delivered.
        delivered: usize,
    },
    /// A write frame was rejected (unmapped register, read-only, width mismatch).
    WriteRejected {
        /// Number of bytes in the rejected frame.
        bytes: usize,
    },
    /// The bus driver reported an error.
    Error,
}

/// Hardware-agnostic host-bus target servicing a shared [`ControlTable`].
///
/// Implementations own a register server and a bus peripheral. They are
/// polled from the runner's communications loop and apply host writes into
/// `table` (which the control loop reads) while serving host reads from it.
pub trait MultiBusTarget {
    /// Poll the bus target once, applying any pending host transaction to
    /// `table` and returning how the transaction was handled.
    ///
    /// Must be non-blocking: `Idle` is returned when no event is pending.
    fn poll_service(&mut self, table: &mut ControlTable) -> BusServiceOutcome;

    /// Arm the bootloader strobe hook so a host "enter bootloader" trigger
    /// hands off to BareBoot using `target` on the next reset.
    ///
    /// Implementations without bootloader support may leave this as a no-op.
    fn enable_bootloader(&mut self, _target: BootTarget) {}

    /// Disable the bootloader strobe hook. Default is a no-op.
    fn disable_bootloader(&mut self) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct FakeTarget {
        last_write: usize,
    }

    impl MultiBusTarget for FakeTarget {
        fn poll_service(&mut self, table: &mut ControlTable) -> BusServiceOutcome {
            // Mirror a one-byte write into the table's node-id register as a
            // stand-in for real bus glue.
            if self.last_write == 0 {
                self.last_write = 1;
                table.write_u8(0x01, 0x2A);
                BusServiceOutcome::WritePhase { bytes: 1 }
            } else {
                BusServiceOutcome::Idle
            }
        }
    }

    #[test]
    fn fake_target_services_write_then_idles() {
        let mut target = FakeTarget::default();
        let mut table = ControlTable::new();
        assert_eq!(
            target.poll_service(&mut table),
            BusServiceOutcome::WritePhase { bytes: 1 }
        );
        assert_eq!(target.poll_service(&mut table), BusServiceOutcome::Idle);
    }

    #[test]
    fn outcome_variants_are_comparable() {
        assert_eq!(BusServiceOutcome::Idle, BusServiceOutcome::Idle);
        assert_ne!(
            BusServiceOutcome::ReadPhase {
                requested: 4,
                delivered: 4
            },
            BusServiceOutcome::ReadPhase {
                requested: 4,
                delivered: 2
            }
        );
    }
}
