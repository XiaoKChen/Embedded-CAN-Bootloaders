/*
 * Flash and RAM regions for the demo app, consumed via cortex-m-rt's link.x.
 *
 * Links the image into the bootloader's app slot at 0x4000, the app base of the C++ bootloader
 * and of stock Arduino IDE sketches (issue #51), so one image runs under either bootloader.
 *
 * Owns:        the demo app's FLASH/RAM regions (app slot 0x4000..0x3F800).
 * Not here:    the OFS0/OFS1/Security-MPU option bytes at 0x400, which live inside the
 *              *bootloader* image (bootloader/src/ofs.rs); the app slot sits entirely past
 *              them, so there is deliberately NO `.ofs` section and no `_stext` bump.
 * Invariants:  ORIGIN/LENGTH agree with the bootloader's BOOT_SIZE/APP_SLOT_SIZE
 *              (crates/boot-logic/src/memory_map.rs).
 * See also:    bootloader/memory.x; demo-app/build.rs.
 */

MEMORY
{
  FLASH : ORIGIN = 0x00004000, LENGTH = 0x3B800
  RAM   : ORIGIN = 0x20000000, LENGTH = 32K
}
