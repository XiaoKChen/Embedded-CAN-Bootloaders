/**
 * @file    serial_record.h
 * @brief   Pure-logic parse/validate of the flash-time unit serial record.
 *
 * A per-board unit serial (e.g. "S3-001-IDU") is provisioned at flash time next to the DFU config
 * block. The updater reports it over CAN (SERIAL, 0x0B) and as its USB serial-number string, and
 * a running app reads the same record. An absent or invalid record => "no serial", so
 * unprovisioned boards behave exactly as before.
 *
 * Owns:         The record layout (below), its magic, offsets and validity rule.
 * Not here:     Reading the record from flash (the caller: on ESP32 the `cancfg` partition at
 *               SERIAL_RECORD_CONFIG_OFFSET); the CAN reply (can_update.h); the DFU config block
 *               (dfu_config.h) and the board profile (board_profile.h), which are independent.
 * Invariants:   FROZEN SHARED CONTRACT — identical on every bootloader variant and in the
 *               provisioning flasher(s). Do not change any value or offset here without changing
 *               it there in lock-step. Firmware only reads the record. Length-only policy: the
 *               characters and any naming pattern are not checked.
 * Errors:       serial_record_parse() returns 0 for "no serial" and leaves its out-param
 *               untouched.
 * Depends on:   crc32.h. Pure C over a byte buffer — no flash or peripheral access — so it
 *               compiles and unit-tests on the host (tests/).
 *
 * @see     serial_record.c, test_serial_record.c, docs/reference/can-protocol.md
 */

/*
 * Unit serial record v1 — little-endian, 44 bytes, at <config base> + 0x100:
 *   0x00 u32      magic      = SERIAL_RECORD_MAGIC
 *   0x04 u8       version    = 1
 *   0x05 u8       serial_len   0..32 (0 = no serial)
 *   0x06 u16      reserved   = 0xFFFF (ignored on read)
 *   0x08 char[32] serial       ASCII; bytes past serial_len = 0xFF, not NUL-terminated
 *   0x28 u32      crc32      = crc32_ieee over the first 40 bytes (0x00..0x27)
 *
 * Validity (ALL must hold, else no serial): magic matches AND version == 1 AND
 * serial_len <= 32 AND the crc32 matches.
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

/* Offset of the record from the config base (ESP32: the start of `cancfg`). */
#define SERIAL_RECORD_CONFIG_OFFSET  0x100u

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
 * Parse and validate a unit serial record.
 *
 * @param record      SERIAL_RECORD_SIZE bytes (on target: config base +
 *                    SERIAL_RECORD_CONFIG_OFFSET).
 * @param out_serial  Receives a pointer to the serial bytes within @p record
 *                    (ASCII, NOT NUL-terminated); untouched when 0 is returned.
 * @return the serial length 1..SERIAL_RECORD_STR_MAX, or 0 for "no serial"
 *         (invalid record, or a valid one with serial_len 0).
 */
uint8_t serial_record_parse(const uint8_t *record, const char **out_serial);

#ifdef __cplusplus
}
#endif

#endif /* SERIAL_RECORD_H */
