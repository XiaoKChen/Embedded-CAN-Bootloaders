/**
 * @file    test_serial_record.c
 * @brief   Host-side Unity tests for serial_record_parse.
 *
 * A 44-byte buffer stands in for the unit serial record in data flash. Pure
 * logic: no hardware, mirrors test_dfu_config.c.
 *
 * Covers:       A valid record and the 32-character boundary; every reason
 *               for "no serial" (serial_len 0 or over the maximum, bad magic,
 *               unknown version, bad CRC, a serial byte outside printable
 *               ASCII in a CRC-valid record, erased and all-zero flash), each
 *               leaving the out-param untouched; space, punctuation and both
 *               ends of the printable range staying valid; the reserved field
 *               and the fill past serial_len being ignored; a byte-exact
 *               golden record, so every writer and reader of the contract can
 *               be checked against the same bytes.
 * Not covered:  Reading the record from data flash on target; the CAN SERIAL
 *               reply and the USB serial string (the fork's src/main.c and
 *               src/usb_descriptors.c).
 *
 * @see     serial_record.h, rules/testing.md
 */

#include <string.h>

#include "unity.h"

#include "crc32.h"
#include "serial_record.h"

/* -----------------------------------------------------------------------------
 * Fixture: a self-consistent valid record
 * ----------------------------------------------------------------------------- */
static uint8_t s_record[SERIAL_RECORD_SIZE];

static const char TEST_SERIAL[]    = "A7-000-IDU";                        /* 10 */
static const char TEST_SERIAL_32[] = "A7-999999-ODU-0123456789-ABCDEFG";  /* 32 */

/* Stands in for "the caller's pointer before the call". */
static const char k_untouched[] = "untouched";

/* The record for TEST_SERIAL, built independently of this code (Python
 * struct + zlib.crc32). */
static const uint8_t k_golden_record[SERIAL_RECORD_SIZE] = {
    0xA1, 0x71, 0x5E, 0xDF, 0x01, 0x0A, 0xFF, 0xFF,
    0x41, 0x37, 0x2D, 0x30, 0x30, 0x30, 0x2D, 0x49,
    0x44, 0x55, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0x31, 0xB3, 0x1F, 0xE1,
};

static void store_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void fix_crc(void)
{
    store_le32(&s_record[SERIAL_RECORD_OFF_CRC],
               crc32_ieee(s_record, SERIAL_RECORD_OFF_CRC));
}

static void build_valid_record(const char *serial, uint8_t serial_len)
{
    memset(s_record, 0xFF, sizeof(s_record));  /* erased fill; pads = 0xFF */
    store_le32(&s_record[SERIAL_RECORD_OFF_MAGIC], SERIAL_RECORD_MAGIC);
    s_record[SERIAL_RECORD_OFF_VERSION]    = (uint8_t)SERIAL_RECORD_VERSION;
    s_record[SERIAL_RECORD_OFF_SERIAL_LEN] = serial_len;
    memcpy(&s_record[SERIAL_RECORD_OFF_SERIAL], serial, serial_len);
    fix_crc();
}

static void assert_no_serial(const uint8_t *record)
{
    const char *serial = k_untouched;
    TEST_ASSERT_EQUAL_UINT8(0u, serial_record_parse(record, &serial));
    TEST_ASSERT_EQUAL_PTR(k_untouched, serial);
}

void setUp(void)
{
    build_valid_record(TEST_SERIAL, (uint8_t)strlen(TEST_SERIAL));
}
void tearDown(void) {}

/* -----------------------------------------------------------------------------
 * Valid records
 * ----------------------------------------------------------------------------- */
static void test_valid_record_returns_serial(void)
{
    const char *serial = NULL;

    TEST_ASSERT_EQUAL_UINT8((uint8_t)strlen(TEST_SERIAL),
                            serial_record_parse(s_record, &serial));
    /* The out-param points into the record itself, not a copy. */
    TEST_ASSERT_EQUAL_PTR(&s_record[SERIAL_RECORD_OFF_SERIAL], serial);
    TEST_ASSERT_EQUAL_MEMORY(TEST_SERIAL, serial, strlen(TEST_SERIAL));
}

static void test_fixture_matches_golden_record(void)
{
    const char *serial = NULL;

    TEST_ASSERT_EQUAL_HEX8_ARRAY(k_golden_record, s_record, SERIAL_RECORD_SIZE);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)strlen(TEST_SERIAL),
                            serial_record_parse(k_golden_record, &serial));
    TEST_ASSERT_EQUAL_MEMORY(TEST_SERIAL, serial, strlen(TEST_SERIAL));
}

static void test_serial_of_max_length_is_allowed(void)
{
    const char *serial = NULL;
    build_valid_record(TEST_SERIAL_32, (uint8_t)SERIAL_RECORD_STR_MAX);

    TEST_ASSERT_EQUAL_UINT8(SERIAL_RECORD_STR_MAX,
                            serial_record_parse(s_record, &serial));
    TEST_ASSERT_EQUAL_MEMORY(TEST_SERIAL_32, serial, SERIAL_RECORD_STR_MAX);
}

/* Printable ASCII is 0x20..0x7E inclusive: a space, punctuation and both
 * ends of the range are serial characters like any other. */
static void test_space_and_punctuation_stay_valid(void)
{
    static const char punctuated[] = " A7 000/IDU #1 (rev.B)~";
    const uint8_t len = (uint8_t)strlen(punctuated);
    const char *serial = NULL;
    build_valid_record(punctuated, len);

    TEST_ASSERT_EQUAL_HEX8(SERIAL_RECORD_CHAR_MIN, (uint8_t)punctuated[0]);
    TEST_ASSERT_EQUAL_HEX8(SERIAL_RECORD_CHAR_MAX, (uint8_t)punctuated[len - 1u]);
    TEST_ASSERT_EQUAL_UINT8(len, serial_record_parse(s_record, &serial));
    TEST_ASSERT_EQUAL_MEMORY(punctuated, serial, len);
}

/* Only the serial_len serial bytes are characters: the fill after them is
 * 0xFF in a well-formed record and is not checked either way. */
static void test_fill_past_serial_len_is_not_checked(void)
{
    const char *serial = NULL;
    s_record[SERIAL_RECORD_OFF_SERIAL + strlen(TEST_SERIAL)] = 0x1Bu;
    fix_crc();

    TEST_ASSERT_EQUAL_UINT8((uint8_t)strlen(TEST_SERIAL),
                            serial_record_parse(s_record, &serial));
}

static void test_reserved_field_is_ignored(void)
{
    const char *serial = NULL;
    s_record[SERIAL_RECORD_OFF_RESERVED]      = 0x00u;
    s_record[SERIAL_RECORD_OFF_RESERVED + 1u] = 0x12u;
    fix_crc();

    TEST_ASSERT_EQUAL_UINT8((uint8_t)strlen(TEST_SERIAL),
                            serial_record_parse(s_record, &serial));
}

/* -----------------------------------------------------------------------------
 * No serial — one per reason
 * ----------------------------------------------------------------------------- */
static void test_serial_len_zero_is_no_serial(void)
{
    build_valid_record("", 0u);
    assert_no_serial(s_record);
}

static void test_serial_len_over_max_is_no_serial(void)
{
    s_record[SERIAL_RECORD_OFF_SERIAL_LEN] = (uint8_t)(SERIAL_RECORD_STR_MAX + 1u);
    fix_crc();
    assert_no_serial(s_record);
}

static void test_bad_magic_is_no_serial(void)
{
    s_record[SERIAL_RECORD_OFF_MAGIC] ^= 0x01u;
    fix_crc();  /* the magic alone must reject it */
    assert_no_serial(s_record);
}

static void test_unknown_version_is_no_serial(void)
{
    s_record[SERIAL_RECORD_OFF_VERSION] = 0x02u;
    fix_crc();  /* the version alone must reject it */
    assert_no_serial(s_record);
}

static void test_bad_crc_is_no_serial(void)
{
    s_record[SERIAL_RECORD_OFF_CRC] ^= 0x01u;  /* flip a stored CRC bit */
    assert_no_serial(s_record);
}

static void test_serial_change_without_crc_fix_is_no_serial(void)
{
    s_record[SERIAL_RECORD_OFF_SERIAL] ^= 0x20u;  /* mutate a serial byte */
    assert_no_serial(s_record);
}

/* A CRC-valid record is still no serial when one of its serial bytes is not
 * printable ASCII, wherever that byte sits: ESC, LF, NUL, DEL, a high byte,
 * and the two values just outside 0x20..0x7E. */
static void test_non_printable_serial_byte_is_no_serial(void)
{
    static const uint8_t rejected[] = {
        0x1Bu, 0x0Au, 0x00u, 0x7Fu, 0x80u,
        (uint8_t)(SERIAL_RECORD_CHAR_MIN - 1u), (uint8_t)(SERIAL_RECORD_CHAR_MAX + 1u),
        0xFFu,
    };
    const uint8_t serial_len = (uint8_t)strlen(TEST_SERIAL);

    for (uint32_t i = 0u; i < sizeof(rejected); i++) {
        for (uint8_t at = 0u; at < serial_len; at++) {
            build_valid_record(TEST_SERIAL, serial_len);
            s_record[SERIAL_RECORD_OFF_SERIAL + at] = rejected[i];
            fix_crc();  /* CRC valid: the character rule alone must reject it */
            assert_no_serial(s_record);
        }
    }
}

/* The rule covers the last of 32 characters too. */
static void test_non_printable_last_byte_of_max_length_is_no_serial(void)
{
    build_valid_record(TEST_SERIAL_32, (uint8_t)SERIAL_RECORD_STR_MAX);
    s_record[SERIAL_RECORD_OFF_SERIAL + SERIAL_RECORD_STR_MAX - 1u] = 0x7Fu;
    fix_crc();
    assert_no_serial(s_record);
}

static void test_erased_record_is_no_serial(void)
{
    memset(s_record, 0xFF, sizeof(s_record));  /* fresh/erased data flash */
    assert_no_serial(s_record);
}

/* Data flash read while DFLCTL.DFLEN is clear returns zeros. */
static void test_all_zero_record_is_no_serial(void)
{
    memset(s_record, 0x00, sizeof(s_record));
    assert_no_serial(s_record);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_valid_record_returns_serial);
    RUN_TEST(test_fixture_matches_golden_record);
    RUN_TEST(test_serial_of_max_length_is_allowed);
    RUN_TEST(test_space_and_punctuation_stay_valid);
    RUN_TEST(test_fill_past_serial_len_is_not_checked);
    RUN_TEST(test_reserved_field_is_ignored);
    RUN_TEST(test_serial_len_zero_is_no_serial);
    RUN_TEST(test_serial_len_over_max_is_no_serial);
    RUN_TEST(test_bad_magic_is_no_serial);
    RUN_TEST(test_unknown_version_is_no_serial);
    RUN_TEST(test_bad_crc_is_no_serial);
    RUN_TEST(test_serial_change_without_crc_fix_is_no_serial);
    RUN_TEST(test_non_printable_serial_byte_is_no_serial);
    RUN_TEST(test_non_printable_last_byte_of_max_length_is_no_serial);
    RUN_TEST(test_erased_record_is_no_serial);
    RUN_TEST(test_all_zero_record_is_no_serial);
    return UNITY_END();
}
