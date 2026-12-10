//! Code-flash partition map for the R7FA4M1AB (256 KB code flash, 128 × 2 KB erase blocks).
//!
//! The map matches the C/C++ bootloader's `src/boot/memory_map.h` (issue #51), so one
//! application image runs under either bootloader: a 16 KB bootloader, the app slot at
//! `0x4000` (119 blocks) and the metadata record in the last block. It replaces the
//! 32 KB / `0x8000` map of docs/plan.md §1.2. It also places the unit serial record in data
//! flash, in the 1 KB block the DFU config block starts.
//!
//! Owns:        the partition constants; the linker scripts (`bootloader/memory.x`,
//!              `demo-app/memory.x`, `crates/ra4m1-hal/memory.x`) must agree with these values.
//!              Also the data-flash address of the unit serial record
//!              ([`SERIAL_RECORD_ADDR`]).
//! Not here:    the DFU config block's address (`dfu_config`) and the two layouts
//!              (`dfu_config`, `serial_record`).
//! Invariants:  the const-asserts at the bottom prove the partitions tile the flash exactly and
//!              stay erase-block aligned, and that the serial record lies in the config block's
//!              data-flash block, clear of the config block — any inconsistent edit fails to
//!              compile.
//! See also:    `bootloader/memory.x`, `demo-app/memory.x`, `crates/ra4m1-hal/memory.x`;
//!              `serial_record.rs`.

use crate::dfu_config::{DFU_CONFIG_ADDR, V2_BLOCK_LEN};
use crate::serial_record::{SERIAL_RECORD_LEN, SERIAL_RECORD_OFFSET};

/// Code flash is memory-mapped at address 0 (SPEC §1.1).
pub const CODE_FLASH_BASE: u32 = 0x0000_0000;

/// Total code flash: 256 KB (SPEC §1.1).
pub const CODE_FLASH_SIZE: u32 = 0x0004_0000;

/// Erase-block size in bytes (SPEC §1.1 `FLASH_BLOCK_SIZE`).
pub const FLASH_BLOCK_SIZE: u32 = 2048;

/// Code-flash write unit in bytes — programs are 8-byte-aligned multiples
/// (SPEC §1.1 `FLASH_WRITE_UNIT`).
pub const FLASH_WRITE_UNIT: u32 = 8;

/// Bootloader region size: 16 KB, blocks 0–7 (the C++ `BOOT_SIZE`, issue #51).
/// Also the runtime never-write-below floor (R3).
pub const BOOT_SIZE: u32 = 0x4000;

/// App slot base and vector-table address: `0x0000_4000` (the C++ `APP_BASE`,
/// issue #51). VTOR/MSP/entry are taken from here.
pub const APP_BASE: u32 = CODE_FLASH_BASE + BOOT_SIZE;

/// App slot size: 243,712 B, `0x4000..0x3F800` (the C++ `APP_SLOT_SIZE`,
/// issue #51). Upper bound for `image_size` and the SIZE command.
pub const APP_SLOT_SIZE: u32 = 0x0003_B800;

/// App slot erase-block count, derived — 119 under the C++ map
/// (const-asserted below).
pub const APP_BLOCK_COUNT: u32 = APP_SLOT_SIZE / FLASH_BLOCK_SIZE;

/// Metadata block base: last 2 KB erase block, holding the 16-byte image
/// metadata record (SPEC §3.1), written last during an update.
pub const METADATA_ADDR: u32 = 0x0003_F800;

/// Metadata region is exactly one erase block.
pub const METADATA_SIZE: u32 = FLASH_BLOCK_SIZE;

/// SRAM base (SPEC §1.3). An initial SP equal to this would be a zero-size
/// stack and is rejected by validation.
pub const SRAM_BASE: u32 = 0x2000_0000;

/// SRAM size: 32 KB (SPEC §1.3).
pub const SRAM_SIZE: u32 = 0x0000_8000;

/// One past the last SRAM byte (`0x2000_8000`, exclusive) — legal as a
/// full-descending initial-SP top (SPEC §1.3).
pub const SRAM_END: u32 = SRAM_BASE + SRAM_SIZE;

/// Data-flash erase-block size in bytes (SPEC §1.2: 8 × 1 KB).
pub const DATA_FLASH_BLOCK_SIZE: u32 = 1024;

/// Data-flash address of the unit serial record: `0x4010_1D00`, the config
/// base plus the record's offset. Read it only when the data-flash gate
/// proved readability (R34), as the config block.
pub const SERIAL_RECORD_ADDR: u32 = DFU_CONFIG_ADDR + SERIAL_RECORD_OFFSET;

// --- Compile-time partition consistency (plan §6 U0.4) ------------------

const _: () = assert!(
    BOOT_SIZE + APP_SLOT_SIZE + METADATA_SIZE == CODE_FLASH_SIZE,
    "bootloader + app slot + metadata block must tile the 256 KB code flash exactly"
);
const _: () = assert!(
    METADATA_ADDR == APP_BASE + APP_SLOT_SIZE,
    "metadata block must start immediately after the app slot"
);
const _: () = assert!(
    METADATA_ADDR + METADATA_SIZE == CODE_FLASH_SIZE,
    "metadata block must be the last erase block"
);
const _: () = assert!(
    APP_BASE == 0x4000,
    "APP_BASE must match the C++ bootloader's 0x4000 (issue #51)"
);
const _: () = assert!(
    BOOT_SIZE.is_multiple_of(FLASH_BLOCK_SIZE),
    "bootloader region must be a whole number of erase blocks"
);
const _: () = assert!(
    APP_BASE.is_multiple_of(FLASH_BLOCK_SIZE),
    "APP_BASE must be erase-block aligned"
);
const _: () = assert!(
    METADATA_ADDR.is_multiple_of(FLASH_BLOCK_SIZE),
    "METADATA_ADDR must be erase-block aligned"
);
const _: () = assert!(
    APP_SLOT_SIZE.is_multiple_of(FLASH_BLOCK_SIZE),
    "app slot must be a whole number of erase blocks"
);
const _: () = assert!(
    APP_BLOCK_COUNT == 119,
    "the app slot must match the C++ bootloader's 119 blocks (issue #51)"
);
const _: () = assert!(
    DFU_CONFIG_ADDR.is_multiple_of(DATA_FLASH_BLOCK_SIZE),
    "the config block must start a data-flash block"
);
// Lossless casts: u32 → usize on the 32-bit target and any ≥ 32-bit host.
const _: () = assert!(
    SERIAL_RECORD_OFFSET as usize >= V2_BLOCK_LEN,
    "the serial record must not overlap the DFU config block"
);
const _: () = assert!(
    SERIAL_RECORD_OFFSET as usize + SERIAL_RECORD_LEN <= DATA_FLASH_BLOCK_SIZE as usize,
    "the serial record must fit the config block's 1 KB data-flash block"
);

#[cfg(test)]
mod tests {
    use super::*;

    /// Restates the C++ `memory_map.h` literals so a constant edit shows up as
    /// a test diff too, not only as a const-assert compile error.
    #[test]
    fn cpp_bootloader_map_values() {
        assert_eq!(APP_BASE, 0x4000);
        assert_eq!(APP_SLOT_SIZE, 243_712);
        assert_eq!(APP_BLOCK_COUNT, 119);
        assert_eq!(BOOT_SIZE, 16_384);
        assert_eq!(METADATA_ADDR, 0x0003_F800);
    }

    /// The unit serial record's address, as the contract and the README state it.
    #[test]
    fn serial_record_address() {
        assert_eq!(SERIAL_RECORD_ADDR, 0x4010_1D00);
    }

    #[test]
    fn sram_bounds() {
        assert_eq!(SRAM_END, 0x2000_8000);
    }
}
