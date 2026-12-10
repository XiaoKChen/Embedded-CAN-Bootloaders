/**
 * @file    test_serial_record.c
 * @brief   Host-side Unity tests for serial_record_parse.
 *
 * A 44-byte buffer stands in for the unit serial record at config base + 0x100. Pure logic: no
 * hardware, mirrors test_dfu_config.c.
 *
 * Covers:       A valid record, the 32-char and empty boundaries, every rejection (length over
 *               the maximum, magic, version, crc, a serial byte that is not printable ASCII),
 *               the erased and all-zero flash images, the contract's shared golden record
 *               ("A7-000-IDU", a 44-byte literal) and the bytes of this branch's "S3-001-IDU"
 *               example.
 * Not covered:  Reading the record from flash on target.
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

static const char TEST_SERIAL[]   = "S3-001-IDU";                        /* 10 chars */
static const char TEST_SERIAL32[] = "S3-001-IDU-0123456789ABCDEFGHIJK";  /* 32 chars */

/* Sentinel proving a rejected record leaves the out-param untouched. */
static const char UNTOUCHED[] = "untouched";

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
    memset(s_record, 0xFF, sizeof(s_record));  /* erased-flash fill; pads = 0xFF */
    store_le32(&s_record[SERIAL_RECORD_OFF_MAGIC], SERIAL_RECORD_MAGIC);
    s_record[SERIAL_RECORD_OFF_VERSION] = (uint8_t)SERIAL_RECORD_VERSION;
    s_record[SERIAL_RECORD_OFF_SERIAL_LEN]     = serial_len;
    memcpy(&s_record[SERIAL_RECORD_OFF_SERIAL], serial, serial_len);
    fix_crc();
}

static void assert_no_serial(void)
{
    const char *serial = UNTOUCHED;
    TEST_ASSERT_EQUAL_UINT8(0u, serial_record_parse(s_record, &serial));
    TEST_ASSERT_EQUAL_PTR(UNTOUCHED, serial);
}

void setUp(void)
{
    build_valid_record(TEST_SERIAL, (uint8_t)strlen(TEST_SERIAL));
}
void tearDown(void) {}

/* -----------------------------------------------------------------------------
 * Accepted records
 * ----------------------------------------------------------------------------- */
static void test_valid_record_returns_serial(void)
{
    const char *serial = NULL;

    TEST_ASSERT_EQUAL_UINT8(strlen(TEST_SERIAL), serial_record_parse(s_record, &serial));
    TEST_ASSERT_EQUAL_PTR(&s_record[SERIAL_RECORD_OFF_SERIAL], serial);
    TEST_ASSERT_EQUAL_MEMORY(TEST_SERIAL, serial, strlen(TEST_SERIAL));
}

static void test_len_exactly_max_is_allowed(void)
{
    const char *serial = NULL;
    build_valid_record(TEST_SERIAL32, (uint8_t)SERIAL_RECORD_STR_MAX);

    TEST_ASSERT_EQUAL_UINT8(SERIAL_RECORD_STR_MAX, serial_record_parse(s_record, &serial));
    TEST_ASSERT_EQUAL_MEMORY(TEST_SERIAL32, serial, SERIAL_RECORD_STR_MAX);
}

/* Any printable ASCII is a serial: the naming scheme is not firmware's business. */
static void test_space_and_punctuation_are_allowed(void)
{
    static const char punctuated[] = " S3 001/IDU_#7 (rev.B) ~!\"";
    const char *serial = NULL;
    build_valid_record(punctuated, (uint8_t)strlen(punctuated));

    TEST_ASSERT_EQUAL_UINT8(strlen(punctuated), serial_record_parse(s_record, &serial));
    TEST_ASSERT_EQUAL_MEMORY(punctuated, serial, strlen(punctuated));
}

static void test_every_printable_ascii_byte_is_allowed(void)
{
    for (uint32_t c = SERIAL_RECORD_CHAR_MIN; c <= SERIAL_RECORD_CHAR_MAX; ++c) {
        const char one = (char)c;
        const char *serial = NULL;
        build_valid_record(&one, 1u);
        TEST_ASSERT_EQUAL_UINT8(1u, serial_record_parse(s_record, &serial));
    }
    TEST_ASSERT_EQUAL_HEX8(0x20u, SERIAL_RECORD_CHAR_MIN);
    TEST_ASSERT_EQUAL_HEX8(0x7Eu, SERIAL_RECORD_CHAR_MAX);
}

/* The reserved field is ignored on read (it is still covered by the crc). */
static void test_reserved_field_is_ignored(void)
{
    const char *serial = NULL;
    s_record[SERIAL_RECORD_OFF_RESERVED]      = 0x00u;
    s_record[SERIAL_RECORD_OFF_RESERVED + 1u] = 0x12u;
    fix_crc();

    TEST_ASSERT_EQUAL_UINT8(strlen(TEST_SERIAL), serial_record_parse(s_record, &serial));
}

/* The contract's shared golden record, "A7-000-IDU", as the 44 bytes every bootloader variant
 * and provisioning tool must produce and accept. A literal, not built by this file's helpers,
 * so an error shared by the builder and the parser cannot hide. */
static void test_shared_golden_record_parses(void)
{
    static const uint8_t golden[SERIAL_RECORD_SIZE] = {
        0xA1, 0x71, 0x5E, 0xDF, 0x01, 0x0A, 0xFF, 0xFF,
        0x41, 0x37, 0x2D, 0x30, 0x30, 0x30, 0x2D, 0x49, 0x44, 0x55,
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0x31, 0xB3, 0x1F, 0xE1,
    };
    const char *serial = NULL;

    TEST_ASSERT_EQUAL_UINT8(10u, serial_record_parse(golden, &serial));
    TEST_ASSERT_EQUAL_PTR(&golden[SERIAL_RECORD_OFF_SERIAL], serial);
    TEST_ASSERT_EQUAL_MEMORY("A7-000-IDU", serial, 10u);
}

/* Byte-exact record for this branch's example serial "S3-001-IDU" (the docs quote its bytes):
 * what the fixture builds is what a provisioning tool writes. */
static void test_golden_record(void)
{
    static const uint8_t golden_head[] = {
        0xA1, 0x71, 0x5E, 0xDF,              /* magic 0xDF5E71A1, little-endian */
        0x01,                                /* version                        */
        0x0A,                                /* serial_len 10                  */
        0xFF, 0xFF,                          /* reserved                       */
        'S', '3', '-', '0', '0', '1', '-', 'I', 'D', 'U',
    };
    static const uint8_t golden_crc[] = { 0xC8, 0x68, 0x90, 0x91 };  /* zlib.crc32 = 0x919068C8 */

    TEST_ASSERT_EQUAL_MEMORY(golden_head, s_record, sizeof(golden_head));
    for (uint32_t i = sizeof(golden_head); i < SERIAL_RECORD_OFF_CRC; ++i) {
        TEST_ASSERT_EQUAL_HEX8(0xFFu, s_record[i]);
    }
    TEST_ASSERT_EQUAL_MEMORY(golden_crc, &s_record[SERIAL_RECORD_OFF_CRC], sizeof(golden_crc));
    TEST_ASSERT_EQUAL_UINT32(44u, SERIAL_RECORD_SIZE);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_RECORD_SIZE, SERIAL_RECORD_OFF_CRC + 4u);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_RECORD_OFF_CRC,
                             SERIAL_RECORD_OFF_SERIAL + SERIAL_RECORD_STR_MAX);
}

/* -----------------------------------------------------------------------------
 * "No serial" — one per rejection, out-param untouched
 * ----------------------------------------------------------------------------- */
static void test_serial_len_zero_is_no_serial(void)
{
    build_valid_record("", 0u);
    assert_no_serial();
}

static void test_serial_len_over_max_fails(void)
{
    s_record[SERIAL_RECORD_OFF_SERIAL_LEN] = (uint8_t)(SERIAL_RECORD_STR_MAX + 1u);
    fix_crc();  /* crc valid: the length check alone must reject it */
    assert_no_serial();
}

static void test_bad_magic_fails(void)
{
    s_record[SERIAL_RECORD_OFF_MAGIC] ^= 0x01u;
    fix_crc();
    assert_no_serial();
}

static void test_unknown_version_fails(void)
{
    s_record[SERIAL_RECORD_OFF_VERSION] = 2u;
    fix_crc();
    assert_no_serial();
}

static void test_bad_crc_fails(void)
{
    s_record[SERIAL_RECORD_OFF_CRC] ^= 0x01u;
    assert_no_serial();
}

static void test_serial_change_without_crc_fix_fails(void)
{
    s_record[SERIAL_RECORD_OFF_SERIAL] ^= 0x20u;
    assert_no_serial();
}

/* A crc-valid record is still "no serial" when one serial byte is not printable ASCII, wherever
 * it sits: ESC, LF, NUL, DEL, a high byte, and the bytes just outside 0x20..0x7E. */
static void test_non_printable_serial_byte_fails(void)
{
    static const uint8_t rejected[] = { 0x1Bu, 0x0Au, 0x00u, 0x7Fu, 0x80u, 0x1Fu, 0xFFu };
    const uint8_t serial_len = (uint8_t)strlen(TEST_SERIAL);

    for (uint32_t i = 0u; i < sizeof(rejected); ++i) {
        for (uint8_t at = 0u; at < serial_len; ++at) {
            build_valid_record(TEST_SERIAL, serial_len);
            s_record[SERIAL_RECORD_OFF_SERIAL + at] = rejected[i];
            fix_crc();  /* crc valid: the character check alone must reject it */
            assert_no_serial();
        }
    }
}

/* Only the serial_len serial bytes are checked: the fill after them is not a character. */
static void test_fill_past_serial_len_is_not_checked(void)
{
    const char *serial = NULL;
    s_record[SERIAL_RECORD_OFF_SERIAL + strlen(TEST_SERIAL)] = 0x1Bu;
    fix_crc();

    TEST_ASSERT_EQUAL_UINT8(strlen(TEST_SERIAL), serial_record_parse(s_record, &serial));
}

static void test_erased_record_is_no_serial(void)
{
    memset(s_record, 0xFF, sizeof(s_record));
    assert_no_serial();
}

static void test_all_zero_record_is_no_serial(void)
{
    memset(s_record, 0x00, sizeof(s_record));
    assert_no_serial();
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_valid_record_returns_serial);
    RUN_TEST(test_len_exactly_max_is_allowed);
    RUN_TEST(test_space_and_punctuation_are_allowed);
    RUN_TEST(test_every_printable_ascii_byte_is_allowed);
    RUN_TEST(test_reserved_field_is_ignored);
    RUN_TEST(test_shared_golden_record_parses);
    RUN_TEST(test_golden_record);
    RUN_TEST(test_serial_len_zero_is_no_serial);
    RUN_TEST(test_serial_len_over_max_fails);
    RUN_TEST(test_bad_magic_fails);
    RUN_TEST(test_unknown_version_fails);
    RUN_TEST(test_bad_crc_fails);
    RUN_TEST(test_serial_change_without_crc_fix_fails);
    RUN_TEST(test_non_printable_serial_byte_fails);
    RUN_TEST(test_fill_past_serial_len_is_not_checked);
    RUN_TEST(test_erased_record_is_no_serial);
    RUN_TEST(test_all_zero_record_is_no_serial);
    return UNITY_END();
}
