//! # `barefoc-passthrough` — compatibility re-exports
//!
//! The passthrough codec, safety FSM, [`BusAccess`] seam and server now live in
//! the neutral, `bareFOC`-independent `bareboot-passthrough` crate. This crate
//! is retained only as a thin compatibility layer so existing firmware that
//! depends on `barefoc-passthrough` keeps building unchanged; new code should
//! depend on `bareboot-passthrough` directly.
//!
//! `#![no_std]` and allocation-free behaviour are inherited from the upstream
//! crate.

#![no_std]

pub use bareboot_passthrough::{
    BusAccess, LocalControlTable, Mode, PassthroughServer, ServerError, DEFAULT_WATCHDOG_MS,
};
