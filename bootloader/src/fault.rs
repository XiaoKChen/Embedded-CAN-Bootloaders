//! Fault recovery: reset the chip on a `HardFault` or an unhandled exception in release builds.
//!
//! cortex-m-rt's default `HardFault` and `DefaultHandler` loop forever, and the option bytes keep
//! both watchdogs off (`ofs.rs`), so without this module a fault parks the board until a power
//! cycle. In the `defmt` flavor that includes every panic: `panic-probe` logs it and ends in
//! `udf`, which raises a `HardFault`. The handlers here reset instead, and the reset re-runs the
//! boot decision. `probe-rs run` halts the core at `HardFault` entry and prints the backtrace
//! before these handlers run, so to see the reset on the bench, detach the probe or pass
//! `--no-catch-hardfault`. Debug builds keep the default loops for a debugger that attaches
//! later.
//!
//! Owns:        the `HardFault` and `DefaultHandler` exception handlers (release builds only).
//! Not here:    the lean flavor's panic handler, which resets directly (`main.rs`). Keeping the
//!              panic message: `panic-probe` writes it over defmt-RTT, but only a probe that is
//!              reading sees it, and the reset wipes the buffer. Lockup (a fault inside these
//!              handlers, or a stack overflow with no room left for the exception frame) never
//!              reaches these handlers, and no watchdog backs them up. Bounding a reset loop: a
//!              fault that repeats on every boot resets forever.
//! Invariants:  the gate is `debug_assertions`, so a release profile with
//!              `debug-assertions = true` gets the default loops back.
//! See also:    `main.rs` (panic handlers); rules/embassy.md § Power & Robustness.

/// Resets the chip on a `HardFault`, which is also where a `defmt`-flavor panic ends up.
///
/// # Safety
/// Called only by the hardware as the non-returning `HardFault` exception handler.
#[cfg(not(debug_assertions))]
#[cortex_m_rt::exception(trampoline = false)]
unsafe fn HardFault() -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}

/// Resets the chip on an exception or interrupt that has no handler of its own.
///
/// # Safety
/// Called only by the hardware, through cortex-m-rt's vector table.
#[cfg(not(debug_assertions))]
#[cortex_m_rt::exception]
unsafe fn DefaultHandler(_irqn: i16) -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}
