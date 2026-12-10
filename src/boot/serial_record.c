/**
 * @file    serial_record.c
 * @brief   Pure-logic parse/validate of the per-board unit serial record (see
 *          serial_record.h for the interface and the frozen record layout).
 *
 * Implementation notes: fail-closed — the serial bytes are exposed only after
 * the crc32 authenticates the whole record and every one of them is printable
 * ASCII. serial_len is read once: the value that was bounds-checked is the
 * one the character check runs over and the one returned. Multi-byte reads go
 * through explicit little-endian byte loads, never an aliased load from the
 * buffer (mirrors dfu_config.c).
 *
 * @see     serial_record.h, test_serial_record.c
 */

#include "serial_record.h"

#include "crc32.h"

/* -----------------------------------------------------------------------------
 * Private helpers
 * ----------------------------------------------------------------------------- */
static uint32_t load_le32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

/* -----------------------------------------------------------------------------
 * Public API
 * ----------------------------------------------------------------------------- */
uint8_t serial_record_parse(const uint8_t *record, const char **out_serial)
{
    const uint8_t serial_len = record[SERIAL_RECORD_OFF_SERIAL_LEN];

    if (load_le32(&record[SERIAL_RECORD_OFF_MAGIC]) != SERIAL_RECORD_MAGIC ||
        record[SERIAL_RECORD_OFF_VERSION] != SERIAL_RECORD_VERSION ||
        serial_len == 0u || serial_len > SERIAL_RECORD_STR_MAX ||
        crc32_ieee(record, SERIAL_RECORD_OFF_CRC) !=
            load_le32(&record[SERIAL_RECORD_OFF_CRC])) {
        return 0u;
    }

    for (uint8_t i = 0u; i < serial_len; i++) {
        const uint8_t c = record[SERIAL_RECORD_OFF_SERIAL + i];
        if (c < SERIAL_RECORD_CHAR_MIN || c > SERIAL_RECORD_CHAR_MAX) {
            return 0u;
        }
    }

    *out_serial = (const char *)&record[SERIAL_RECORD_OFF_SERIAL];
    return serial_len;
}
