/**
 * @file    serial_record.h
 * @brief   Pure-logic parse/validate of the per-board unit serial record.
 *
 * Each board can carry a serial text such as "A7-000-IDU", written once at
 * provisioning. The bootloader reports it over CAN and USB and the application
 * reads the same record; nothing in the firmware ever writes it. It is a
 * record of its own, next to the DFU config block and independent of it: a
 * board may have a valid record with a v1, v2 or absent config block.
 *
 * UNIT SERIAL RECORD v1 (44 bytes, little-endian), at the config base +
 * SERIAL_RECORD_CONFIG_OFFSET:
 *   0x00 u32      magic      = SERIAL_RECORD_MAGIC
 *   0x04 u8       version    = 1
 *   0x05 u8       serial_len   0..32 (0 = no serial)
 *   0x06 u16      reserved   = 0xFFFF (ignored on read)
 *   0x08 char[32] serial       ASCII; bytes past serial_len = 0xFF; not
 *                              NUL-terminated
 *   0x28 u32      crc32      = crc32_ieee over the first 40 bytes (0x00..0x27)
 *
 * Validity (ALL must hold, else the board has no serial): magic matches AND
 * version == 1 AND serial_len <= 32 AND the crc32 matches AND every one of the
 * serial_len serial bytes is printable ASCII (SERIAL_RECORD_CHAR_MIN..
 * SERIAL_RECORD_CHAR_MAX, space..tilde). The serial is shown on terminals and
 * handed to USB hosts as it is, so a record carrying a control or non-ASCII
 * byte is no serial at all rather than a serial to be cleaned up. The fill
 * past serial_len and any naming pattern are not checked.
 *
 * Owns:         The record layout (above), its magic, offsets and validity
 *               rules, and its offset from the config base.
 * Not here:     Reading the record from flash and the config base address (on
 *               RA4M1: memory_map.h SERIAL_RECORD_ADDR); the config block
 *               (dfu_config.h); the CAN query and the USB string (the
 *               integration layer).
 * Invariants:   FROZEN SHARED CONTRACT — identical in every bootloader variant,
 *               the provisioning flasher(s) and the applications that read the
 *               serial. Do not change any value or offset here without changing
 *               it there in lock-step.
 * Errors:       serial_record_parse() returns 0 for "no serial", whatever the
 *               reason, and leaves its out-param untouched.
 * Depends on:   crc32.h. Pure C over a byte buffer — no flash or peripheral
 *               access — so it compiles and unit-tests on the host (tests/).
 *
 * @see     serial_record.c, test_serial_record.c, dfu_config.h
 */

#ifndef SERIAL_RECORD_H
#define SERIAL_RECORD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -----------------------------------------------------------------------------
 * Frozen contract constants
 * ----------------------------------------------------------------------------- */
#define SERIAL_RECORD_MAGIC          0xDF5E71A1u
#define SERIAL_RECORD_VERSION        1u
#define SERIAL_RECORD_SIZE           44u      /* total record size                */
#define SERIAL_RECORD_STR_MAX        32u      /* max ASCII chars in the serial    */
#define SERIAL_RECORD_CHAR_MIN       0x20u    /* serial bytes are printable ASCII: */
#define SERIAL_RECORD_CHAR_MAX       0x7Eu    /* space .. tilde                    */
#define SERIAL_RECORD_CONFIG_OFFSET  0x100u   /* record address - config base     */

/* Fixed byte offsets into the record (explicit little-endian byte loads, never
 * a struct overlay). The crc32 covers every byte before it. */
#define SERIAL_RECORD_OFF_MAGIC      0x00u
#define SERIAL_RECORD_OFF_VERSION    0x04u
#define SERIAL_RECORD_OFF_SERIAL_LEN 0x05u
#define SERIAL_RECORD_OFF_RESERVED   0x06u
#define SERIAL_RECORD_OFF_SERIAL     0x08u
#define SERIAL_RECORD_OFF_CRC        0x28u

/* -----------------------------------------------------------------------------
 * Public API
 * ----------------------------------------------------------------------------- */

/**
 * Validate a unit serial record and locate its serial text.
 *
 * Pure: no hardware access. The serial is not NUL-terminated.
 *
 * @param record      SERIAL_RECORD_SIZE bytes (on RA4M1: SERIAL_RECORD_ADDR).
 * @param out_serial  Receives a pointer to the serial bytes within @p record
 *                    when the return value is non-zero; untouched otherwise.
 * @return The serial length, 1..SERIAL_RECORD_STR_MAX, or 0 when the board has
 *         no serial (record absent or invalid, a serial byte that is not
 *         printable ASCII, or serial_len 0).
 */
uint8_t serial_record_parse(const uint8_t *record, const char **out_serial);

#ifdef __cplusplus
}
#endif

#endif /* SERIAL_RECORD_H */
