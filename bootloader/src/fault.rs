//! Fault recovery: reset the chip on a `HardFault` or an unhandled exception in release builds.
//!
//! cortex-m-rt's default `HardFault` and `DefaultHandler` loop forever, and the option bytes keep
//! both watchdogs off (`ofs.rs`), so without this module a fault parks the board until a power
//! cycle. In the `defmt` flavor that includes every panic: `panic-probe` logs it and ends in
//! `udf`, which raises a `HardFault`. The handler here resets instead, and the reset re-runs the
//! boot decision. `probe-rs run` halts the core at `HardFault` entry and prints the backtrace
//! before the handler runs, so to see the reset on the bench, detach the probe or pass
//! `--no-catch-hardfault`. Debug builds keep the default loops for a debugger that attaches
//! later.
//!
//! Owns:        the `HardFault` and `DefaultHandler` vectors (release builds only): one
//!              assembly routine behind both symbols.
//! Not here:    the lean flavor's panic handler, which resets directly (`main.rs`). Keeping the
//!              panic message: `panic-probe` writes it over defmt-RTT, but only a probe that is
//!              reading sees it, and the reset wipes the buffer. Hangs that are not faults: no
//!              watchdog backs the handler up. Bounding a reset loop: a fault that repeats on
//!              every boot resets forever.
//! Invariants:  the handler uses no stack and reads no memory: four immediate moves, one store
//!              to `SCB->AIRCR`, then a spin until the reset takes effect. So it also resets
//!              from a fault taken with an invalid MSP (a stack overflow): the core enters
//!              `HardFault` even when it could not stack the exception frame, and a handler
//!              that pushed there would fault at priority −1, which locks the core up until a
//!              power cycle. The gate is `debug_assertions`, so a release profile with
//!              `debug-assertions = true` gets the default loops back.
//! See also:    `main.rs` (panic handlers); rules/embassy.md § Power & Robustness; ARMv7-M
//!              Architecture Reference Manual, "Unrecoverable exception cases" and AIRCR.

// `SCB->AIRCR` (0xE000_ED0C) = VECTKEY (0x05FA) | SYSRESETREQ (bit 2), the
// request `SCB::sys_reset` makes. The write also zeroes PRIGROUP, as the reset
// itself does. Assembly, because a Rust handler opens with a `push`. The
// section is the one cortex-m-rt's `link.x` keeps for a user `HardFault`; its
// vector table takes both handlers by these symbol names, so defining them
// here stands in for the `#[exception]` attribute.
#[cfg(not(debug_assertions))]
core::arch::global_asm!(
    ".syntax unified",
    ".section .HardFault.user,\"ax\",%progbits",
    ".p2align 1",
    ".global HardFault, DefaultHandler",
    ".type HardFault,%function",
    ".type DefaultHandler,%function",
    ".thumb_func",
    "HardFault:",
    ".thumb_func",
    "DefaultHandler:",
    "    movw  r0, #0xED0C",
    "    movt  r0, #0xE000",
    "    movw  r1, #0x0004",
    "    movt  r1, #0x05FA",
    "    str   r1, [r0]",
    "    dsb",
    "1:  b     1b",
    ".size HardFault, . - HardFault",
    ".size DefaultHandler, . - DefaultHandler",
);
