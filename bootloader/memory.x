/*
 * Flash and RAM regions of the bootloader image, consumed via cortex-m-rt's link.x.
 *
 * The single source of truth for where the bootloader links (values from R01UM0007 and
 * `boot_logic::memory_map` -- reviewed like unsafe code). The shipped image must fit the 16 KB
 * below the application slot, the same region the C++ bootloader occupies.
 *
 * Owns:        the bootloader's FLASH/RAM regions, `__bootloader_flash_end`, the `.ofs`
 *              option-setting section placement, the `_stext` bump past it, the `.boot_low`
 *              section that puts code in the hole below `.ofs`, and the `.flash_lp_anchor`
 *              GC root.
 * Not here:    the option words' values (bootloader/src/ofs.rs); the partition constants the
 *              code uses (crates/boot-logic/src/memory_map.rs); the app slot's own partition
 *              (demo-app/memory.x); which functions go in `.boot_low` (each one names
 *              `.text.boot_low` itself: bootloader/src/drivers/can0.rs and usbfs.rs; the
 *              rules for choosing them are at the `.boot_low` statement below).
 * Invariants:  `.ofs` sits at flash 0x400 and is exactly 64 bytes (ASSERTed below; brick risk,
 *              SPEC §1.5). `.boot_low` ends at or below `.ofs` (ASSERTed below), in both
 *              flavors. The shipped (default-feature) image ends at or below 0x4000
 *              (`BOOT_SIZE` = `APP_BASE`): the 16 KB FLASH region makes the linker refuse a
 *              larger one. The bootloader never hands RAM to the app; the app re-owns all
 *              32 KB after the jump.
 * See also:    bootloader/src/ofs.rs; bootloader/src/drivers/flash_lp.rs; bootloader/build.rs;
 *              bootloader/Cargo.toml (`defmt` feature, the `ra4m1-embassy` pin).
 *
 * Flash layout:
 *
 *   0x0000_0000 .vector_table  cortex-m-rt: SP + reset + 14 exceptions
 *                              (0x40) + the 32 ICU interrupt vectors of
 *                              ra4m1-embassy's `__INTERRUPTS` (0x80)
 *                              = 0xC0 bytes; the RA4M1's NVIC has no line
 *                              past them
 *   0x0000_00C0 .boot_low      the functions marked `.text.boot_low`, in the
 *                              832 B up to the option words (the C++
 *                              bootloader's BOOT_LOW_FLASH); the link fails
 *                              if they do not fit
 *   0x0000_0400 .ofs           OFS0/OFS1/Security-MPU words (src/ofs.rs,
 *                              SPEC §1.5 -- brick risk, byte-checked in CI)
 *   0x0000_0440 .text          _stext, right after the option words
 *   ...
 *   0x0000_4000                end of the 16 KB bootloader region; the app
 *                              slot starts here (`APP_BASE`)
 *
 * RAM: 32 KB SRAM at 0x2000_0000 (whole chip).
 *
 * Debug flavor (`--features defmt`): the logging build does not fit 16 KB, so build.rs defines
 * `__debug_flavor_flash` and FLASH grows to 32 KB. That image OVERLAPS THE APP SLOT
 * (0x4000..0x7FFF) and is not a shippable layout: an application cannot live beside it. It
 * guards itself: the flash driver refuses every erase/program below `__bootloader_flash_end`,
 * so an update fails with a flash error at its first app block instead of erasing the code
 * that runs it, and the boot decision always parks instead of reading its own code at 0x4000
 * as an application. Use it on the bench, over SWD, for the paths that stop short of an
 * update.
 */

MEMORY
{
  FLASH : ORIGIN = 0x00000000, LENGTH = DEFINED(__debug_flavor_flash) ? 32K : 16K
  RAM   : ORIGIN = 0x20000000, LENGTH = 32K
}

/* End of the region this image links into. The debug flavor's flash driver
 * takes its erase/program floor from here (src/drivers/flash_lp.rs), so the
 * floor cannot drift from the FLASH length above. */
__bootloader_flash_end = ORIGIN(FLASH) + LENGTH(FLASH);

/* `.text` resumes right after the option words; overrides the
 * PROVIDE(_stext = end of .vector_table) default in cortex-m-rt's link.x.
 * Derived from `.ofs`, whose address and size the ASSERTs below pin, so no
 * second copy of either number exists to drift. */
_stext = ADDR(.ofs) + SIZEOF(.ofs);

SECTIONS
{
  /* Bootloader code in the hole between the end of the vector table and the
   * option words, which would otherwise be zero fill. It starts where
   * `.vector_table` ends (it has no address of its own) and must end at or
   * below `.ofs` (ASSERTed below). A function opts in with
   * `#[link_section = ".text.boot_low"]` and `#[inline(never)]` (a handler
   * reached only through its vector, like `IEL1`, needs only the first);
   * this statement comes before `.text` in the final script, so it takes
   * that input section before link.x's `*(.text .text.*)` can.
   *
   * Choosing the functions:
   * - None may log, directly or through anything inlined into it: the debug
   *   flavor would grow it and overflow the hole while the lean build links.
   * - Leave slack. The compiler decides their size (inlining, alignment
   *   nops) and rust-toolchain.toml follows `stable`, so a new compiler can
   *   grow them with no source change. `arm-none-eabi-nm -n -S` on the ELF
   *   lists the section's functions and sizes.
   * - After an overflow, take the attributes off the smallest function that
   *   makes the rest fit; it goes back to `.text`. */
  .boot_low :
  {
    *(.text.boot_low);
  } > FLASH

  /* Option-setting words at their hardware-mandated flash address
   * (R01UM0007, Option-Setting Memory: OFS0 at 0x400, OFS1 at 0x404,
   * Security-MPU words through 0x43F). */
  .ofs ORIGIN(FLASH) + 0x400 :
  {
    KEEP(*(.ofs));
  } > FLASH
} INSERT AFTER .vector_table;

ASSERT(ADDR(.boot_low) + SIZEOF(.boot_low) <= ADDR(.ofs), "
ERROR(memory.x): .boot_low (the `.text.boot_low` functions below the option
bytes) runs into .ofs at flash 0x400 — take a function out of that section.");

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
