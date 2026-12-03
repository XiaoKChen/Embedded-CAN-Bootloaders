/*
 * Flash and RAM regions of the bootloader image, consumed via cortex-m-rt's link.x.
 *
 * The single source of truth for where the bootloader links (values from R01UM0007 and
 * `boot_logic::memory_map` -- reviewed like unsafe code). The shipped image must fit the 16 KB
 * below the application slot, the same region the C++ bootloader occupies.
 *
 * Owns:        the bootloader's FLASH/RAM regions, the `.ofs` option-setting section placement,
 *              the `_stext` bump past it, and the `.flash_lp_anchor` GC root.
 * Not here:    the option words' values (bootloader/src/ofs.rs); the partition constants the
 *              code uses (crates/boot-logic/src/memory_map.rs); the app slot's own partition
 *              (demo-app/memory.x).
 * Invariants:  `.ofs` sits at flash 0x400 and is exactly 64 bytes (ASSERTed below; brick risk,
 *              SPEC §1.5). The shipped (default-feature) image ends at or below 0x4000
 *              (`BOOT_SIZE` = `APP_BASE`): the 16 KB FLASH region makes the linker refuse a
 *              larger one. The bootloader never hands RAM to the app; the app re-owns all
 *              32 KB after the jump.
 * See also:    bootloader/src/ofs.rs; bootloader/src/drivers/flash_lp.rs; bootloader/build.rs;
 *              bootloader/Cargo.toml (`defmt` feature).
 *
 * Flash layout:
 *
 *   0x0000_0000 .vector_table  cortex-m-rt: SP + reset + 14 exceptions
 *                              (0x40) + 240 default IRQ vectors (0x3C0)
 *                              = exactly 0x400 bytes
 *   0x0000_0400 .ofs           OFS0/OFS1/Security-MPU words (src/ofs.rs,
 *                              SPEC §1.5 -- brick risk, byte-checked in CI)
 *   0x0000_0440 .text          _stext moved past the option words
 *   ...
 *   0x0000_4000                end of the 16 KB bootloader region; the app
 *                              slot starts here (`APP_BASE`)
 *
 * RAM: 32 KB SRAM at 0x2000_0000 (whole chip).
 *
 * Debug flavor (`--features defmt`): the logging build does not fit 16 KB, so build.rs defines
 * `__debug_flavor_flash` and FLASH grows to 32 KB. That image OVERLAPS THE APP SLOT
 * (0x4000..0x7FFF) and is not a shippable layout: an application cannot live beside it, and
 * an update it performs erases its own code from 0x4000 up. Use it on the bench, over SWD, for
 * the paths that stop short of an update.
 */

MEMORY
{
  FLASH : ORIGIN = 0x00000000, LENGTH = DEFINED(__debug_flavor_flash) ? 32K : 16K
  RAM   : ORIGIN = 0x20000000, LENGTH = 32K
}

/* Code resumes after the option/ID words; overrides the PROVIDE(_stext =
 * end of .vector_table) default in cortex-m-rt's link.x. */
_stext = ORIGIN(FLASH) + 0x440;

/* Option-setting words at their hardware-mandated flash address
 * (R01UM0007, Option-Setting Memory: OFS0 at 0x400, OFS1 at 0x404,
 * Security-MPU words through 0x43F). */
SECTIONS
{
  .ofs ORIGIN(FLASH) + 0x400 :
  {
    KEEP(*(.ofs));
  } > FLASH
} INSERT AFTER .vector_table;

ASSERT(ADDR(.ofs) == ORIGIN(FLASH) + 0x400, "
ERROR(memory.x): the .ofs option-byte section must sit at flash 0x400 —
flashing an image with it elsewhere risks bricking the board (SPEC §1.5).");

ASSERT(SIZEOF(.ofs) == 0x40, "
ERROR(memory.x): .ofs must be exactly 64 bytes (OFS0/OFS1 + Security-MPU
words, 0x400..0x43F) — check bootloader/src/ofs.rs.");

/* GC root for the flash-LP RAM-resident P/E leaves (U1.1,
 * src/drivers/flash_lp.rs): rustc links with --gc-sections, and until
 * U1.3/U1.4 call the driver this KEEP'd 40-byte fn-pointer table is the only
 * reference chain that keeps the `.data`-resident leaf functions in the
 * image — which is what makes their RAM residency verifiable with llvm-nm.
 * (#[used(linker)] would do this from Rust alone, but it is unstable on the
 * pinned toolchain.) Harmless to keep once the driver has real callers. */
SECTIONS
{
  .flash_lp_anchor : ALIGN(4)
  {
    KEEP(*(.flash_lp_anchor));
  } > FLASH
} INSERT AFTER .rodata;
