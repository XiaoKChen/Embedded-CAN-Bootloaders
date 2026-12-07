//! PRC1-unlocked VBTBKR (backup register) read and write (SPEC §1.4).
//!
//! `VBTBKR` is a byte array in the VBATT backup domain (R01UM0007, Battery Backup Function
//! chapter): its contents survive every reset — including `NVIC_SystemReset()` and pin reset —
//! and clear only on a VBATT-domain power-on reset. The bootloader and app use it for
//! boot-mode handoff words. Writes require the PRCR.PRC1 unlock (key 0xA5); reads do not.
//!
//! Owns:        the handoff word layout (SPEC §1.4): offsets are *byte* offsets into VBTBKR and
//!              each word is 4 byte registers, most significant byte first. That is what one
//!              32-bit access produces on the chip, and the C users (the C bootloader, the C++
//!              applications, the Arduino core) all use `*(volatile uint32_t *)&VBTBKR[n]`.
//!              Measured on an RA4M1, over SWD and with the CPU's own `ldr`/`str`: byte
//!              registers `11 22 33 44` load as `0x11223344`, and a 32-bit store of
//!              `0xB007CAFE` leaves `B0 07 CA FE`. The bus packs byte register `[n]` into bits
//!              31:24, although the core is little-endian.
//! Not here:    the PRCR key and unlock bits (`clocks.rs`); the meaning of the magic values.
//! Invariants:  each write re-locks PRCR before returning; only bytes 0..12 are ever touched.
//! Depends on:  `clocks` (PRCR constants), the `ra4m1` PAC.
//! See also:    `clocks.rs`.

use crate::clocks::{PRCR_KEY, PRCR_PRC1_LPM_VBT};
use ra4m1::SYSTEM;

/// Byte offset of the stock double-tap / DFU-detach word
/// (magic `0x07738135`, SPEC §1.4).
pub const DOUBLE_TAP_WORD_OFFSET: usize = 0;
/// Byte offset of the app-requested CAN-update word
/// (magic `0xB007CAFE`, SPEC §1.4).
pub const CAN_UPDATE_WORD_OFFSET: usize = 4;

/// Read the word at `VBTBKR[byte_offset..+4]`, most significant byte first
/// (the value a C 32-bit load of that address returns).
///
/// `byte_offset` must be one of the named `*_WORD_OFFSET` constants: the
/// PAC exposes 512 byte slots but the RA4M1's real VBTBKR count is smaller
/// (unverified, SPEC §9.4) — this project only ever touches bytes 0..12.
pub fn read_word(system: &SYSTEM, byte_offset: usize) -> u32 {
    let mut bytes = [0u8; 4];
    for (i, byte) in bytes.iter_mut().enumerate() {
        *byte = system.vbtbkr[byte_offset + i].read().vbtbkr().bits();
    }
    u32::from_be_bytes(bytes)
}

/// Write `value` to `VBTBKR[byte_offset..+4]`, most significant byte first
/// (what a C 32-bit store to that address leaves), under the PRC1 unlock.
/// Same `byte_offset` contract as [`read_word`].
pub fn write_word(system: &SYSTEM, byte_offset: usize, value: u32) {
    // SAFETY: whole-register PRCR write of the documented key + PRC1 value
    // (R01UM0007, Register Write Protection) — unlocks the battery-backup
    // registers for the byte writes below; re-locked before returning.
    system
        .prcr
        .write(|w| unsafe { w.bits(PRCR_KEY | PRCR_PRC1_LPM_VBT) });
    for (i, byte) in value.to_be_bytes().iter().enumerate() {
        // SAFETY: VBTBKR is a full 8-bit data field — every u8 value is
        // valid (R01UM0007, Battery Backup Function, VBTBKR description).
        system.vbtbkr[byte_offset + i].write(|w| unsafe { w.vbtbkr().bits(*byte) });
    }
    // SAFETY: whole-register PRCR write of the documented key (re-lock).
    system.prcr.write(|w| unsafe { w.bits(PRCR_KEY) });
}

/// Clear the word at `byte_offset` to 0 (the "handoff consumed" state the
/// boot decision expects, SPEC §2).
pub fn clear_word(system: &SYSTEM, byte_offset: usize) {
    write_word(system, byte_offset, 0);
}
