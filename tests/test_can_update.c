/**
 * @file    test_can_update.c
 * @brief   Host-side Unity tests for the CAN update state machine.
 *
 * Fake HAL over a static 256 KB flash array with NOR-like semantics (program
 * only into erased bytes, write-unit alignment enforced).
 *
 * Covers:       The happy path end-to-end (transfer -> metadata ->
 *               image_validate == IMAGE_VALID), every NAK path, window rewind
 *               after a seq gap, flash failure injection (a failed program
 *               writes part of its data first) dropping the session to IDLE,
 *               final-short-block 0xFF padding, frame filtering (DLC, command
 *               range, 0xFF padding, ISO-TP-like app traffic: no reply),
 *               re-ACKs of exact SIZE/ERASE/VERIFY repeats and of a resent
 *               final DATA window (nothing reprogrammed), the VERIFY vector
 *               check, the deferred vector unit (erased until VERIFY, then
 *               programmed exactly once, before the record), the flash
 *               lock / ownership seen by USB DFU, and the byte-exact INFO /
 *               SERIAL reply encoding (header, 8-byte split, 0x00 padding) at
 *               text lengths 0, 10 and 32.
 * Not covered:  The target flash HAL and the update-in-progress marker write
 *               (the fork's src/main.c; the fake erase is atomic), and what
 *               main.c decides around a text query: where the text comes
 *               from, SERIAL's silence during a transfer, and that SERIAL
 *               never restarts a timeout.
 *
 * @see     can_update.h, rules/testing.md
 */

#include <string.h>

#include "unity.h"

#include "can_update.h"
#include "crc32.h"
#include "image_validate.h"

/* -----------------------------------------------------------------------------
 * Fake flash + HAL
 * ----------------------------------------------------------------------------- */
static uint8_t  s_flash[FLASH_SIZE];
static bool     s_fail_erase;
static bool     s_fail_next_program;
static uint32_t s_fail_program_at;       /* fail the program at this address; 0: none */
static uint32_t s_vector_unit_programs;  /* programs at APP_BASE */
static bool     s_flash_locked;
static uint32_t s_erase_count;
static uint32_t s_last_program_addr;
static uint32_t s_last_program_len;

static bool fake_erase_app_and_metadata(void)
{
    if (s_fail_erase) {
        return false;
    }
    s_erase_count++;
    /* Contract: the marker is in place before the app slot is erased (what
     * that erases first is update_start_plan's decision, tested in
     * test_image_validate.c). The fake is atomic and writes no marker. */
    memset(&s_flash[METADATA_ADDR], 0xFF, METADATA_BLOCK_SIZE);
    memset(&s_flash[APP_BASE], 0xFF, APP_SLOT_SIZE);
    return true;
}

static bool fake_program(uint32_t addr, const uint8_t *data, uint32_t len)
{
    if (s_fail_next_program || (s_fail_program_at != 0u && addr == s_fail_program_at)) {
        /* Like a real failed program: the first half landed, then the
         * read-back verify failed. Those bytes are no longer erased. */
        s_fail_next_program = false;
        s_fail_program_at   = 0u;
        memcpy(&s_flash[addr], data, len / 2u);
        return false;
    }

    /* Enforce the flash discipline the engine promised. */
    TEST_ASSERT_EQUAL_UINT32(0u, addr % FLASH_WRITE_UNIT);
    TEST_ASSERT_EQUAL_UINT32(0u, len % FLASH_WRITE_UNIT);
    TEST_ASSERT_TRUE(len > 0u);
    TEST_ASSERT_TRUE((uint64_t)addr + len <= FLASH_SIZE);
    for (uint32_t i = 0u; i < len; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xFFu, s_flash[addr + i]);  /* NOR: erased only */
    }

    memcpy(&s_flash[addr], data, len);
    if (addr == APP_BASE) {
        s_vector_unit_programs++;
    }
    s_last_program_addr = addr;
    s_last_program_len  = len;
    return true;
}

static bool fake_flash_locked(void)
{
    return s_flash_locked;
}

static const can_update_hal_t s_hal = {
    .flash_erase_app_and_metadata = fake_erase_app_and_metadata,
    .flash_program                = fake_program,
    .flash_base                   = s_flash,
    .flash_locked                 = fake_flash_locked,
};

/* -----------------------------------------------------------------------------
 * Frame plumbing
 * ----------------------------------------------------------------------------- */
static can_update_state_t  s_state;
static uint8_t             s_reply[8];
static bool                s_replied;
static can_update_action_t s_action;
static uint32_t            s_cmd_id;  /* host -> boot ID the engine is keyed on */

static void store_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static bool send_frame(const uint8_t data[8])
{
    memset(s_reply, 0, sizeof(s_reply));
    s_replied = can_update_handle_frame(&s_state, s_cmd_id, 8u, data,
                                        s_reply, &s_action);
    return s_replied;
}

/* Command frame with a LE word in bytes 2..5 (SIZE/VERIFY) or all-0xFF fill. */
static bool send_cmd(uint8_t cmd, uint8_t byte1, bool has_word, uint32_t word)
{
    uint8_t d[8];
    memset(d, 0xFF, sizeof(d));
    d[0] = cmd;
    d[1] = byte1;
    if (has_word) {
        store_le32(&d[2], word);
    }
    return send_frame(d);
}

static void assert_reply(uint8_t cmd_echo, uint8_t err, uint8_t arg)
{
    TEST_ASSERT_TRUE(s_replied);
    TEST_ASSERT_EQUAL_HEX8(CAN_UPDATE_REPLY_MARKER, s_reply[0]);
    TEST_ASSERT_EQUAL_HEX8(cmd_echo, s_reply[1]);
    TEST_ASSERT_EQUAL_HEX8(err, s_reply[2]);
    TEST_ASSERT_EQUAL_HEX8(arg, s_reply[3]);
}

/* -----------------------------------------------------------------------------
 * Synthetic image: ~5 KB, deliberately awkward sizes
 *   5003 = 2 full blocks + 907-byte final block; 907 = 151x6 + 1 (short final
 *   DATA frame), pads to 912 (multiple of FLASH_WRITE_UNIT).
 * ----------------------------------------------------------------------------- */
#define TEST_IMAGE_SIZE       5003u
#define TEST_FINAL_BLOCK_LEN  (TEST_IMAGE_SIZE - 2u * FLASH_BLOCK_SIZE)  /* 907 */
#define TEST_FINAL_PADDED_LEN 912u

static uint8_t s_image[TEST_IMAGE_SIZE];
static uint8_t s_seq;  /* running DATA seq the "host" side maintains */

static void build_test_image(void)
{
    for (uint32_t i = 0u; i < TEST_IMAGE_SIZE; i++) {
        s_image[i] = (uint8_t)(i * 31u + 7u);
    }
    /* Real vectors so the flashed image also passes image_validate(). */
    store_le32(&s_image[0], SRAM_END);                /* initial SP  */
    store_le32(&s_image[4], (APP_BASE + 0x200u) | 1u); /* Thumb entry */
}

/* Stream one window (block) of DATA frames. Mid-window frames must produce
 * no reply; the block-completing frame must be ACKed with arg = its seq. */
static void stream_block(uint32_t block_start)
{
    const uint32_t block_len = (TEST_IMAGE_SIZE - block_start < FLASH_BLOCK_SIZE)
                                   ? (TEST_IMAGE_SIZE - block_start)
                                   : FLASH_BLOCK_SIZE;
    uint32_t off = 0u;
    while (off < block_len) {
        uint32_t chunk = block_len - off;
        if (chunk > CAN_UPDATE_DATA_BYTES_PER_FRAME) {
            chunk = CAN_UPDATE_DATA_BYTES_PER_FRAME;
        }

        uint8_t d[8];
        memset(d, 0xFF, sizeof(d));
        d[0] = CAN_UPDATE_CMD_DATA;
        d[1] = s_seq;
        memcpy(&d[2], &s_image[block_start + off], chunk);

        const bool is_block_final = (off + chunk == block_len);
        const bool replied        = send_frame(d);
        if (is_block_final) {
            assert_reply(CAN_UPDATE_CMD_DATA, CAN_UPDATE_OK, s_seq);
        } else {
            TEST_ASSERT_FALSE(replied);
        }
        s_seq++;
        off += chunk;
    }
}

/* Drive HELLO -> SIZE -> ERASE and leave the engine awaiting DATA. */
static void enter_transfer_phase(void)
{
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    assert_reply(CAN_UPDATE_CMD_HELLO, CAN_UPDATE_OK, CAN_UPDATE_PROTOCOL_VERSION);

    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_OK, 0u);

    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_ERASE, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_ERASE, CAN_UPDATE_OK, 0u);

    s_seq = 0u;
}

static void transfer_whole_image(void)
{
    enter_transfer_phase();
    for (uint32_t start = 0u; start < TEST_IMAGE_SIZE; start += FLASH_BLOCK_SIZE) {
        stream_block(start);
    }
}

void setUp(void)
{
    /* Fresh non-erased flash: any program before ERASE would trip the fake's
     * NOR check, proving the engine never writes an unerased block. */
    memset(s_flash, 0x00, sizeof(s_flash));
    s_fail_erase         = false;
    s_fail_next_program  = false;
    s_fail_program_at    = 0u;
    s_vector_unit_programs = 0u;
    s_flash_locked       = false;
    s_erase_count        = 0u;
    s_last_program_addr  = 0u;
    s_last_program_len   = 0u;
    s_seq                = 0u;
    s_action             = CAN_UPDATE_ACTION_NONE;
    s_cmd_id             = CAN_ID_HOST_TO_BOOT;  /* default; overridden per-test */
    build_test_image();
    can_update_init(&s_state, &s_hal, s_cmd_id);
}

void tearDown(void) {}

/* -----------------------------------------------------------------------------
 * Tests
 * ----------------------------------------------------------------------------- */
static void test_frames_on_other_ids_are_ignored(void)
{
    uint8_t d[8];
    memset(d, 0xFF, sizeof(d));
    d[0] = CAN_UPDATE_CMD_HELLO;
    d[1] = CAN_UPDATE_PROTOCOL_VERSION;
    TEST_ASSERT_FALSE(can_update_handle_frame(&s_state, 0x123u, 8u, d, s_reply,
                                              &s_action));
    TEST_ASSERT_FALSE(can_update_handle_frame(&s_state, CAN_ID_BOOT_TO_HOST, 8u,
                                              d, s_reply, &s_action));
}

static void test_hello_ack_carries_version_and_slot_size(void)
{
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    assert_reply(CAN_UPDATE_CMD_HELLO, CAN_UPDATE_OK, CAN_UPDATE_PROTOCOL_VERSION);

    uint8_t expected_size[4];
    store_le32(expected_size, APP_SLOT_SIZE);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_size, &s_reply[4], 4);
}

static void test_hello_wrong_version_naks(void)
{
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO, 0x02u, false, 0u));
    assert_reply(CAN_UPDATE_CMD_HELLO, CAN_UPDATE_ERR_STATE, 0u);
}

static void test_happy_path_full_update(void)
{
    transfer_whole_image();

    /* Final short block: 907 bytes padded with 0xFF to 912 (multiple of 8). */
    TEST_ASSERT_EQUAL_UINT32(APP_BASE + 2u * FLASH_BLOCK_SIZE, s_last_program_addr);
    TEST_ASSERT_EQUAL_UINT32(TEST_FINAL_PADDED_LEN, s_last_program_len);
    for (uint32_t i = TEST_IMAGE_SIZE; i < 2u * FLASH_BLOCK_SIZE + TEST_FINAL_PADDED_LEN; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xFFu, s_flash[APP_BASE + i]);
    }
    /* Everything but the vector unit, which waits for VERIFY. */
    TEST_ASSERT_EQUAL_HEX8_ARRAY(&s_image[IMAGE_VECTOR_UNIT_SIZE],
                                 &s_flash[APP_BASE + IMAGE_VECTOR_UNIT_SIZE],
                                 TEST_IMAGE_SIZE - IMAGE_VECTOR_UNIT_SIZE);

    /* VERIFY commits the metadata block. */
    const uint32_t image_crc = crc32_ieee(s_image, TEST_IMAGE_SIZE);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_OK, 0u);

    uint8_t expected_meta[IMAGE_META_SIZE];
    store_le32(&expected_meta[0], IMAGE_META_MAGIC);
    store_le32(&expected_meta[4], TEST_IMAGE_SIZE);
    store_le32(&expected_meta[8], image_crc);
    store_le32(&expected_meta[12],
               crc32_ieee(expected_meta, IMAGE_META_CRC_COVERAGE));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected_meta, &s_flash[METADATA_ADDR],
                                 IMAGE_META_SIZE);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(s_image, &s_flash[APP_BASE], TEST_IMAGE_SIZE);

    /* The flashed result passes the boot-time validator. */
    TEST_ASSERT_EQUAL(IMAGE_VALID, image_validate(s_flash));

    /* GO is only now legal and requests the reset. */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_GO, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_GO, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ACTION_RESET, s_action);
}

static void test_out_of_order_command_naks_state(void)
{
    /* SIZE before HELLO. */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_ERR_STATE, 0u);

    /* ERASE straight after HELLO (SIZE skipped). */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_ERASE, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_ERASE, CAN_UPDATE_ERR_STATE, 0u);

    /* Unknown command: not a protocol frame, so no reply at all. */
    TEST_ASSERT_FALSE(send_cmd(0x7Fu, 0xFFu, false, 0u));
}

static void test_go_before_verify_naks_state(void)
{
    transfer_whole_image();  /* image fully programmed, VERIFY not sent */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_GO, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_GO, CAN_UPDATE_ERR_STATE, 0u);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ACTION_NONE, s_action);
}

static void test_size_out_of_bounds_naks(void)
{
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));

    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, 0u));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_ERR_SIZE, 0u);

    /* Too small to hold the SP and reset vector words. */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, IMAGE_MIN_SIZE - 1u));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_ERR_SIZE, 0u);

    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true,
                              APP_SLOT_SIZE + 1u));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_ERR_SIZE, 0u);

    /* Still awaiting SIZE: a legal size is accepted after the NAKs. */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, APP_SLOT_SIZE));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_OK, 0u);
}

static void test_seq_gap_mid_window_rewinds_and_recovers(void)
{
    enter_transfer_phase();
    stream_block(0u);  /* block 0 done; window 1 starts at seq 86 */
    const uint8_t window1_start = s_seq;
    TEST_ASSERT_EQUAL_HEX8(86u, window1_start);

    /* A few good frames into window 1, then skip one seq. */
    for (uint32_t i = 0u; i < 5u; i++) {
        uint8_t d[8];
        memset(d, 0xFF, sizeof(d));
        d[0] = CAN_UPDATE_CMD_DATA;
        d[1] = s_seq;
        memcpy(&d[2], &s_image[FLASH_BLOCK_SIZE + i * 6u], 6u);
        TEST_ASSERT_FALSE(send_frame(d));
        s_seq++;
    }
    uint8_t gap[8];
    memset(gap, 0xFF, sizeof(gap));
    gap[0] = CAN_UPDATE_CMD_DATA;
    gap[1] = (uint8_t)(s_seq + 1u);  /* one frame lost */
    TEST_ASSERT_TRUE(send_frame(gap));
    assert_reply(CAN_UPDATE_CMD_DATA, CAN_UPDATE_ERR_SEQ, window1_start);

    /* Retransmit window 1 from its first seq, then finish the image. */
    s_seq = window1_start;
    stream_block(FLASH_BLOCK_SIZE);
    stream_block(2u * FLASH_BLOCK_SIZE);

    const uint32_t image_crc = crc32_ieee(s_image, TEST_IMAGE_SIZE);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL(IMAGE_VALID, image_validate(s_flash));
}

static void test_verify_wrong_crc_naks_and_leaves_metadata_erased(void)
{
    transfer_whole_image();

    const uint32_t wrong_crc = crc32_ieee(s_image, TEST_IMAGE_SIZE) ^ 0xDEADBEEFu;
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, wrong_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_ERR_CRC, 0u);

    /* Fail closed: metadata block untouched (still erased) -> image invalid. */
    for (uint32_t i = 0u; i < METADATA_BLOCK_SIZE; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xFFu, s_flash[METADATA_ADDR + i]);
    }
    TEST_ASSERT_EQUAL(IMAGE_ERR_MAGIC, image_validate(s_flash));

    /* GO after a failed VERIFY stays refused. */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_GO, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_GO, CAN_UPDATE_ERR_STATE, 0u);
}

static void test_erase_failure_naks_flash_error(void)
{
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));

    s_fail_erase = true;
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_ERASE, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_ERASE, CAN_UPDATE_ERR_FLASH, 0u);

    /* ERASE may be retried once the fault clears. */
    s_fail_erase = false;
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_ERASE, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_ERASE, CAN_UPDATE_OK, 0u);
}

static void test_program_failure_drops_to_idle_and_restart_recovers(void)
{
    enter_transfer_phase();

    /* Stream block 0 with the program call rigged to fail after writing half
     * the block: mid-window frames stay silent, the block-completing frame
     * NAKs err 0x02. */
    s_fail_next_program = true;
    uint32_t off = 0u;
    while (off < FLASH_BLOCK_SIZE) {
        const uint32_t chunk = (FLASH_BLOCK_SIZE - off > 6u) ? 6u
                                                             : (FLASH_BLOCK_SIZE - off);
        uint8_t d[8];
        memset(d, 0xFF, sizeof(d));
        d[0] = CAN_UPDATE_CMD_DATA;
        d[1] = s_seq;
        memcpy(&d[2], &s_image[off], chunk);
        const bool replied = send_frame(d);
        if (off + chunk == FLASH_BLOCK_SIZE) {
            assert_reply(CAN_UPDATE_CMD_DATA, CAN_UPDATE_ERR_FLASH, 0u);
        } else {
            TEST_ASSERT_FALSE(replied);
        }
        s_seq++;
        off += chunk;
    }

    /* Block 0 is half programmed and cannot be programmed again without an
     * erase: the session is gone, a window retransmit is refused... */
    uint8_t d[8];
    memset(d, 0xFF, sizeof(d));
    d[0] = CAN_UPDATE_CMD_DATA;
    d[1] = 0u;
    TEST_ASSERT_FALSE(send_frame(d));  /* DATA outside TRANSFER is ignored */
    TEST_ASSERT_FALSE(can_update_owns_flash(&s_state));

    /* ...and a restart from HELLO (with a fresh ERASE) completes the update.
     * The fake's NOR check proves nothing is programmed over stale bytes. */
    transfer_whole_image();
    TEST_ASSERT_EQUAL_UINT32(2u, s_erase_count);
    const uint32_t image_crc = crc32_ieee(s_image, TEST_IMAGE_SIZE);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL(IMAGE_VALID, image_validate(s_flash));
}

static void test_hello_restarts_session_mid_transfer(void)
{
    enter_transfer_phase();
    stream_block(0u);  /* one block in */

    /* HELLO resets the session; the next required command is SIZE again. */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    assert_reply(CAN_UPDATE_CMD_HELLO, CAN_UPDATE_OK, CAN_UPDATE_PROTOCOL_VERSION);

    /* DATA outside TRANSFER gets no reply (see accepts_frame). */
    TEST_ASSERT_FALSE(send_cmd(CAN_UPDATE_CMD_DATA, 0u, false, 0u));

    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_OK, 0u);
}

static void test_malformed_dlc_is_ignored(void)
{
    uint8_t d[8];
    memset(d, 0xFF, sizeof(d));
    d[0] = CAN_UPDATE_CMD_HELLO;
    d[1] = CAN_UPDATE_PROTOCOL_VERSION;
    TEST_ASSERT_FALSE(can_update_handle_frame(&s_state, CAN_ID_HOST_TO_BOOT, 4u,
                                              d, s_reply, &s_action));
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_IDLE, s_state.phase);
}

/* App traffic shares a provisioned board's command ID: ISO-TP single frames
 * start with 0x01..0x07, but carry data or non-0xFF padding. */
static void test_accepts_only_padded_protocol_frames(void)
{
    static const uint8_t accepted[][8] = {
        {0x01, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},  /* HELLO           */
        {0x01, 0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},  /* HELLO, bad ver. */
        {0x02, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},  /* ERASE           */
        {0x04, 0xFF, 0x8B, 0x13, 0x00, 0x00, 0xFF, 0xFF},  /* SIZE            */
        {0x05, 0xFF, 0x12, 0x34, 0x56, 0x78, 0xFF, 0xFF},  /* VERIFY          */
        {0x06, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},  /* GO              */
        {0x07, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},  /* INFO            */
        {0x0B, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},  /* SERIAL          */
    };
    static const uint8_t rejected[][8] = {
        {0x02, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00},  /* ISO-TP SF, 0x00 pad */
        {0x07, 0x22, 0xF1, 0x90, 0x01, 0x02, 0x03, 0x04},  /* ISO-TP SF len 7    */
        {0x01, 0x01, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},  /* HELLO, byte 2 used */
        {0x04, 0x00, 0x8B, 0x13, 0x00, 0x00, 0xFF, 0xFF},  /* SIZE, byte 1 used  */
        {0x05, 0xFF, 0x12, 0x34, 0x56, 0x78, 0x00, 0xFF},  /* VERIFY, byte 6     */
        {0x06, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00},  /* GO, byte 7         */
        {0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},  /* below HELLO        */
        {0x08, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},  /* above INFO         */
        {0x0B, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00},  /* SERIAL, byte 7     */
        {0x0C, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},  /* above SERIAL       */
        {0x10, 0x14, 0x22, 0xF1, 0x90, 0x00, 0x00, 0x00},  /* ISO-TP first frame */
        {0x79, 0x05, 0x05, 0x00, 0xFF, 0xFF, 0xFF, 0xFF},  /* our own NAK        */
    };
    for (uint32_t i = 0u; i < sizeof(accepted) / sizeof(accepted[0]); i++) {
        TEST_ASSERT_TRUE(can_update_accepts_frame(&s_state, s_cmd_id, 8u, accepted[i]));
        TEST_ASSERT_FALSE(can_update_accepts_frame(&s_state, s_cmd_id, 7u, accepted[i]));
        TEST_ASSERT_FALSE(can_update_accepts_frame(&s_state, s_cmd_id + 1u, 8u,
                                                   accepted[i]));
    }
    for (uint32_t i = 0u; i < sizeof(rejected) / sizeof(rejected[0]); i++) {
        TEST_ASSERT_FALSE(can_update_accepts_frame(&s_state, s_cmd_id, 8u, rejected[i]));
        TEST_ASSERT_FALSE(send_frame(rejected[i]));
    }

    /* A 3-byte ISO-TP single frame starts with the DATA command byte and DATA
     * carries payload, so it cannot be told apart by padding: outside TRANSFER
     * it is ignored (no NAK, no idle-timer refresh), inside TRANSFER it is
     * DATA (the master's polling is stopped while a host flashes). */
    static const uint8_t data_like[8] = {0x03, 0x22, 0xF1, 0x90, 0xCC, 0xCC, 0xCC, 0xCC};
    TEST_ASSERT_FALSE(can_update_accepts_frame(&s_state, s_cmd_id, 8u, data_like));
    TEST_ASSERT_FALSE(send_frame(data_like));
    enter_transfer_phase();
    TEST_ASSERT_TRUE(can_update_accepts_frame(&s_state, s_cmd_id, 8u, data_like));
    TEST_ASSERT_FALSE(can_update_accepts_frame(&s_state, s_cmd_id, 7u, data_like));
}

static void test_unpadded_command_does_not_advance_session(void)
{
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));

    /* An app poll that looks like ERASE except for its padding. */
    uint8_t poll[8] = {CAN_UPDATE_CMD_ERASE, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00};
    TEST_ASSERT_FALSE(send_frame(poll));
    TEST_ASSERT_EQUAL_UINT32(0u, s_erase_count);
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_SIZED, s_state.phase);
}

static void test_info_is_left_to_the_integration_layer(void)
{
    TEST_ASSERT_FALSE(send_cmd(CAN_UPDATE_CMD_INFO, 0xFFu, false, 0u));
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_IDLE, s_state.phase);
}

/* 0x08..0x0A are other variants' commands (APP_INFO, ENTER_UPDATER,
 * EXIT_UPDATER). Here they stay what they were before SERIAL existed: not
 * protocol frames, so no reply, no idle-timer refresh and no session change,
 * in or out of a session. */
static void test_commands_between_info_and_serial_stay_unknown(void)
{
    for (uint8_t cmd = 0x08u; cmd <= 0x0Au; cmd++) {
        uint8_t d[8];
        memset(d, 0xFF, sizeof(d));
        d[0] = cmd;
        TEST_ASSERT_FALSE(can_update_accepts_frame(&s_state, s_cmd_id, 8u, d));
        TEST_ASSERT_FALSE(send_frame(d));
        TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_IDLE, s_state.phase);
    }

    enter_transfer_phase();
    const uint32_t erase_count = s_erase_count;
    const uint8_t  expected_seq = s_state.expected_seq;
    for (uint8_t cmd = 0x08u; cmd <= 0x0Au; cmd++) {
        uint8_t d[8];
        memset(d, 0xFF, sizeof(d));
        d[0] = cmd;
        TEST_ASSERT_FALSE(can_update_accepts_frame(&s_state, s_cmd_id, 8u, d));
        TEST_ASSERT_FALSE(send_frame(d));
        TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_TRANSFER, s_state.phase);
        TEST_ASSERT_EQUAL_UINT8(expected_seq, s_state.expected_seq);
        TEST_ASSERT_EQUAL_UINT32(erase_count, s_erase_count);
    }
}

/* SERIAL (0x0B) may arrive at any point of a session: it is an accepted
 * frame, but the engine neither answers it nor lets it move the session or
 * its flash ownership. */
static void test_serial_is_left_to_the_integration_layer_mid_session(void)
{
    static const uint8_t serial[8] = {0x0B, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    TEST_ASSERT_EQUAL_HEX8(0x0Bu, CAN_UPDATE_CMD_SERIAL);

    TEST_ASSERT_TRUE(can_update_accepts_frame(&s_state, s_cmd_id, 8u, serial));
    TEST_ASSERT_FALSE(send_frame(serial));
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_IDLE, s_state.phase);
    TEST_ASSERT_FALSE(can_update_owns_flash(&s_state));

    enter_transfer_phase();
    const uint32_t erase_count = s_erase_count;
    const uint8_t  expected_seq = s_state.expected_seq;
    TEST_ASSERT_TRUE(can_update_accepts_frame(&s_state, s_cmd_id, 8u, serial));
    TEST_ASSERT_FALSE(send_frame(serial));
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_TRANSFER, s_state.phase);
    TEST_ASSERT_EQUAL_UINT8(expected_seq, s_state.expected_seq);
    TEST_ASSERT_EQUAL_UINT32(erase_count, s_erase_count);
    TEST_ASSERT_TRUE(can_update_owns_flash(&s_state));
}

/* -----------------------------------------------------------------------------
 * INFO / SERIAL reply encoding: the 5-frame wire layout every variant and
 * host shares. The expected bytes are written out as literals on purpose.
 * ----------------------------------------------------------------------------- */
static const uint8_t TEXT_10[] = "A7-000-IDU";
static const uint8_t TEXT_32[] = "A7-999999-ODU-0123456789-ABCDEFG";

/* Encode into a buffer pre-filled with a value no reply byte takes here, and
 * compare all 40 bytes: header, text in order, 0x00 padding. */
static void assert_text_reply(uint8_t cmd, const uint8_t *text, uint8_t text_len)
{
    uint8_t reply[CAN_UPDATE_TEXT_REPLY_SIZE];
    uint8_t expected[40];

    memset(expected, 0x00, sizeof(expected));
    expected[0] = 0x79u;
    expected[1] = cmd;
    expected[2] = text_len;
    expected[3] = 0x01u;  /* protocol version */
    memset(&expected[4], 0xFF, 4u);
    for (uint8_t i = 0u; i < text_len; i++) {
        expected[8u + i] = text[i];
    }

    memset(reply, 0xA5, sizeof(reply));
    can_update_encode_text_reply(cmd, text, text_len, reply);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, sizeof(expected));
}

static void test_text_reply_geometry_is_five_frames(void)
{
    TEST_ASSERT_EQUAL_UINT32(32u, CAN_UPDATE_TEXT_FIELD_SIZE);
    TEST_ASSERT_EQUAL_UINT32(5u, CAN_UPDATE_TEXT_REPLY_FRAMES);
    TEST_ASSERT_EQUAL_UINT32(40u, CAN_UPDATE_TEXT_REPLY_SIZE);
    TEST_ASSERT_EQUAL_UINT32(10u, sizeof(TEXT_10) - 1u);
    TEST_ASSERT_EQUAL_UINT32(32u, sizeof(TEXT_32) - 1u);
}

static void test_info_reply_at_lengths_0_10_32(void)
{
    assert_text_reply(CAN_UPDATE_CMD_INFO, NULL, 0u);
    assert_text_reply(CAN_UPDATE_CMD_INFO, TEXT_10, 10u);
    assert_text_reply(CAN_UPDATE_CMD_INFO, TEXT_32, 32u);
}

static void test_serial_reply_at_lengths_0_10_32(void)
{
    assert_text_reply(CAN_UPDATE_CMD_SERIAL, NULL, 0u);
    assert_text_reply(CAN_UPDATE_CMD_SERIAL, TEXT_10, 10u);
    assert_text_reply(CAN_UPDATE_CMD_SERIAL, TEXT_32, 32u);
}

/* The SERIAL reply for "A7-000-IDU", frame by frame as it goes on the bus. */
static void test_serial_reply_golden_frames(void)
{
    static const uint8_t golden[5][8] = {
        {0x79, 0x0B, 0x0A, 0x01, 0xFF, 0xFF, 0xFF, 0xFF},
        {'A',  '7',  '-',  '0',  '0',  '0',  '-',  'I'},
        {'D',  'U',  0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
        {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
        {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    };
    uint8_t reply[CAN_UPDATE_TEXT_REPLY_SIZE];

    memset(reply, 0xA5, sizeof(reply));
    can_update_encode_text_reply(CAN_UPDATE_CMD_SERIAL, TEXT_10, 10u, reply);
    for (uint32_t frame = 0u; frame < 5u; frame++) {
        TEST_ASSERT_EQUAL_HEX8_ARRAY(golden[frame], &reply[frame * 8u], 8u);
    }
}

/* A 32-character text fills the field exactly: no padding, nothing past it. */
static void test_text_reply_of_max_length_stays_inside_the_reply(void)
{
    uint8_t guarded[CAN_UPDATE_TEXT_REPLY_SIZE + 8u];

    memset(guarded, 0xA5, sizeof(guarded));
    can_update_encode_text_reply(CAN_UPDATE_CMD_SERIAL, TEXT_32, 32u, guarded);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(TEXT_32, &guarded[8], 32u);
    for (uint32_t i = CAN_UPDATE_TEXT_REPLY_SIZE; i < sizeof(guarded); i++) {
        TEST_ASSERT_EQUAL_HEX8(0xA5u, guarded[i]);
    }
}

/* A length the field cannot hold is "no text", never a copy past the field. */
static void test_text_reply_length_over_the_field_encodes_no_text(void)
{
    uint8_t oversized[64];
    uint8_t guarded[CAN_UPDATE_TEXT_REPLY_SIZE + 8u];
    static const uint8_t no_text_header[8] =
        {0x79, 0x0B, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF};

    memset(oversized, 'X', sizeof(oversized));
    static const uint8_t too_long[] = {33u, 64u, 255u};
    for (uint32_t i = 0u; i < sizeof(too_long); i++) {
        memset(guarded, 0xA5, sizeof(guarded));
        can_update_encode_text_reply(CAN_UPDATE_CMD_SERIAL, oversized,
                                     too_long[i], guarded);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(no_text_header, guarded, 8u);
        for (uint32_t b = 8u; b < CAN_UPDATE_TEXT_REPLY_SIZE; b++) {
            TEST_ASSERT_EQUAL_HEX8(0x00u, guarded[b]);
        }
        for (uint32_t b = CAN_UPDATE_TEXT_REPLY_SIZE; b < sizeof(guarded); b++) {
            TEST_ASSERT_EQUAL_HEX8(0xA5u, guarded[b]);
        }
    }
}

/* -----------------------------------------------------------------------------
 * Host retries after a lost ACK (#40 item 12)
 * ----------------------------------------------------------------------------- */
static void test_repeated_size_is_reacked(void)
{
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_OK, 0u);

    /* A different size is not a repeat. */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE + 1u));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_ERR_STATE, 0u);
    TEST_ASSERT_EQUAL_UINT32(TEST_IMAGE_SIZE, s_state.image_size);
}

static void test_repeated_erase_is_reacked_without_erasing(void)
{
    enter_transfer_phase();
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_ERASE, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_ERASE, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL_UINT32(1u, s_erase_count);

    /* Once DATA has arrived, ERASE is out of phase again. */
    uint8_t d[8];
    memset(d, 0xFF, sizeof(d));
    d[0] = CAN_UPDATE_CMD_DATA;
    d[1] = 0u;
    memcpy(&d[2], s_image, 6u);
    TEST_ASSERT_FALSE(send_frame(d));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_ERASE, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_ERASE, CAN_UPDATE_ERR_STATE, 0u);
    TEST_ASSERT_EQUAL_UINT32(1u, s_erase_count);
}

static void test_repeated_verify_is_reacked_without_rewriting(void)
{
    transfer_whole_image();
    const uint32_t image_crc = crc32_ieee(s_image, TEST_IMAGE_SIZE);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_OK, 0u);

    /* The fake's NOR check would fail a second record write. */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_OK, 0u);

    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc ^ 1u));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_ERR_STATE, 0u);

    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_GO, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_GO, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL(IMAGE_VALID, image_validate(s_flash));
}

/* A lost ACK on the final window: the host resends that window after the
 * engine has moved to TRANSFERRED. */
static void test_resent_final_window_is_reacked_without_programming(void)
{
    enter_transfer_phase();
    stream_block(0u);
    stream_block(FLASH_BLOCK_SIZE);
    const uint8_t last_window_start = s_seq;
    stream_block(2u * FLASH_BLOCK_SIZE);
    const uint8_t final_seq = (uint8_t)(s_seq - 1u);
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_TRANSFERRED, s_state.phase);

    /* The whole window again: silent until its final frame, then the same
     * ACK. The fake's NOR check fails any second program of the block. */
    const uint32_t last_program_addr = s_last_program_addr;
    s_seq = last_window_start;
    stream_block(2u * FLASH_BLOCK_SIZE);
    TEST_ASSERT_EQUAL_UINT32(last_program_addr, s_last_program_addr);
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_TRANSFERRED, s_state.phase);

    /* DATA outside the last window is not a protocol frame: no reply. */
    uint8_t d[8];
    memset(d, 0xFF, sizeof(d));
    d[0] = CAN_UPDATE_CMD_DATA;
    d[1] = (uint8_t)(last_window_start - 1u);  /* the previous window's */
    TEST_ASSERT_FALSE(can_update_accepts_frame(&s_state, s_cmd_id, 8u, d));
    TEST_ASSERT_FALSE(send_frame(d));
    d[1] = (uint8_t)(final_seq + 1u);
    TEST_ASSERT_FALSE(can_update_accepts_frame(&s_state, s_cmd_id, 8u, d));
    TEST_ASSERT_FALSE(send_frame(d));
    d[1] = final_seq;
    TEST_ASSERT_TRUE(send_frame(d));
    assert_reply(CAN_UPDATE_CMD_DATA, CAN_UPDATE_OK, final_seq);

    const uint32_t image_crc = crc32_ieee(s_image, TEST_IMAGE_SIZE);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL(IMAGE_VALID, image_validate(s_flash));

    /* Once VERIFIED, DATA is app traffic again. */
    TEST_ASSERT_FALSE(send_frame(d));
}

/* -----------------------------------------------------------------------------
 * VERIFY commit checks and failures
 * ----------------------------------------------------------------------------- */
static void test_verify_rejects_bad_vectors_even_with_matching_crc(void)
{
    store_le32(&s_image[0], 0xFFFFFFFFu);  /* no initial SP */
    transfer_whole_image();
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true,
                              crc32_ieee(s_image, TEST_IMAGE_SIZE)));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_ERR_CRC, 0u);
    for (uint32_t i = 0u; i < IMAGE_META_SIZE; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xFFu, s_flash[METADATA_ADDR + i]);
    }
    TEST_ASSERT_EQUAL_UINT32(0u, s_vector_unit_programs);
}

static void test_verify_flash_failure_drops_to_idle(void)
{
    transfer_whole_image();
    s_fail_next_program = true;  /* the vector unit, VERIFY's first program */
    const uint32_t image_crc = crc32_ieee(s_image, TEST_IMAGE_SIZE);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_ERR_FLASH, 0u);

    /* Half a record landed: no retry over it, and GO stays refused. */
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_IDLE, s_state.phase);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_ERR_STATE, 0u);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_GO, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_GO, CAN_UPDATE_ERR_STATE, 0u);
    TEST_ASSERT_NOT_EQUAL(IMAGE_VALID, image_validate(s_flash));
    for (uint32_t i = 0u; i < IMAGE_META_SIZE; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xFFu, s_flash[METADATA_ADDR + i]);
    }
}

static void test_verify_record_failure_drops_to_idle_and_restart_recovers(void)
{
    transfer_whole_image();
    s_fail_program_at = METADATA_ADDR;
    const uint32_t image_crc = crc32_ieee(s_image, TEST_IMAGE_SIZE);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_ERR_FLASH, 0u);
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_IDLE, s_state.phase);
    TEST_ASSERT_EQUAL_UINT32(1u, s_vector_unit_programs);  /* landed before the record */
    TEST_ASSERT_NOT_EQUAL(IMAGE_VALID, image_validate(s_flash));

    /* A full restart re-erases the slot; the NOR check proves nothing is
     * programmed over the old vector unit or the half record. */
    transfer_whole_image();
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL(IMAGE_VALID, image_validate(s_flash));
}

/* -----------------------------------------------------------------------------
 * Deferred vector unit (#40 second review, W4)
 * ----------------------------------------------------------------------------- */
static void test_vector_unit_stays_erased_until_verify_then_programmed_once(void)
{
    enter_transfer_phase();
    stream_block(0u);
    for (uint32_t i = 0u; i < IMAGE_VECTOR_UNIT_SIZE; i++) {
        TEST_ASSERT_EQUAL_HEX8(0xFFu, s_flash[APP_BASE + i]);  /* SP word erased */
    }
    stream_block(FLASH_BLOCK_SIZE);
    stream_block(2u * FLASH_BLOCK_SIZE);
    TEST_ASSERT_EQUAL_UINT32(0u, s_vector_unit_programs);

    /* With no record and no marker, the SP-word fallback must not boot it. */
    TEST_ASSERT_EQUAL(BOOT_DECISION_PARK, boot_decide(s_flash));

    /* A wrong CRC commits nothing. */
    const uint32_t image_crc = crc32_ieee(s_image, TEST_IMAGE_SIZE);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc ^ 1u));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_ERR_CRC, 0u);
    TEST_ASSERT_EQUAL_UINT32(0u, s_vector_unit_programs);

    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL_UINT32(1u, s_vector_unit_programs);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(s_image, &s_flash[APP_BASE], IMAGE_VECTOR_UNIT_SIZE);

    /* A repeated VERIFY does not program it again. */
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL_UINT32(1u, s_vector_unit_programs);
    TEST_ASSERT_EQUAL(BOOT_DECISION_APP, boot_decide(s_flash));
}

/* An image of only the vector unit: block 0 has nothing left to program
 * before VERIFY, and VERIFY refuses it (no entry point past the vectors). */
static void test_vector_unit_only_image_programs_nothing_and_fails_verify(void)
{
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, IMAGE_MIN_SIZE));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_ERASE, 0xFFu, false, 0u));

    uint8_t d[8];
    memset(d, 0xFF, sizeof(d));
    d[0] = CAN_UPDATE_CMD_DATA;
    d[1] = 0u;
    memcpy(&d[2], s_image, 6u);
    TEST_ASSERT_FALSE(send_frame(d));
    d[1] = 1u;
    memcpy(&d[2], &s_image[6], 2u);
    TEST_ASSERT_TRUE(send_frame(d));
    assert_reply(CAN_UPDATE_CMD_DATA, CAN_UPDATE_OK, 1u);
    TEST_ASSERT_EQUAL_UINT32(0u, s_last_program_len);

    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true,
                              crc32_ieee(s_image, IMAGE_MIN_SIZE)));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_ERR_CRC, 0u);
    TEST_ASSERT_EQUAL_UINT32(0u, s_vector_unit_programs);
}

/* -----------------------------------------------------------------------------
 * Flash ownership between CAN and USB DFU (#40 item 19)
 * ----------------------------------------------------------------------------- */
static void test_flash_locked_by_dfu_naks_size_without_claiming_flash(void)
{
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    s_flash_locked = true;
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_ERR_STATE, 0u);
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_GREETED, s_state.phase);
    TEST_ASSERT_FALSE(can_update_owns_flash(&s_state));

    s_flash_locked = false;
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));
    assert_reply(CAN_UPDATE_CMD_SIZE, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_TRUE(can_update_owns_flash(&s_state));
}

static void test_flash_locked_by_dfu_naks_erase_without_erasing(void)
{
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));

    s_flash_locked = true;
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_ERASE, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_ERASE, CAN_UPDATE_ERR_STATE, 0u);
    TEST_ASSERT_EQUAL_UINT32(0u, s_erase_count);
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_SIZED, s_state.phase);

    s_flash_locked = false;
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_ERASE, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_ERASE, CAN_UPDATE_OK, 0u);
}

static void test_flash_locked_by_dfu_naks_data_and_verify(void)
{
    enter_transfer_phase();
    s_flash_locked = true;
    uint8_t d[8];
    memset(d, 0xFF, sizeof(d));
    d[0] = CAN_UPDATE_CMD_DATA;
    d[1] = 0u;
    TEST_ASSERT_TRUE(send_frame(d));
    assert_reply(CAN_UPDATE_CMD_DATA, CAN_UPDATE_ERR_STATE, 0u);

    s_flash_locked = false;
    transfer_whole_image();
    s_flash_locked = true;
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true,
                              crc32_ieee(s_image, TEST_IMAGE_SIZE)));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_ERR_STATE, 0u);
    TEST_ASSERT_EQUAL(IMAGE_ERR_MAGIC, image_validate(s_flash));
}

static void test_end_session_releases_flash_without_touching_it(void)
{
    enter_transfer_phase();
    stream_block(0u);
    const uint32_t last_program_addr = s_last_program_addr;
    TEST_ASSERT_TRUE(can_update_owns_flash(&s_state));

    can_update_end_session(&s_state);
    TEST_ASSERT_FALSE(can_update_owns_flash(&s_state));
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_IDLE, s_state.phase);
    TEST_ASSERT_EQUAL_UINT32(1u, s_erase_count);
    TEST_ASSERT_EQUAL_UINT32(last_program_addr, s_last_program_addr);

    /* The host's next DATA is ignored; it must restart from HELLO. */
    TEST_ASSERT_FALSE(send_cmd(CAN_UPDATE_CMD_DATA, s_seq, false, 0u));
}

static void test_owns_flash_from_size_until_hello(void)
{
    TEST_ASSERT_FALSE(can_update_owns_flash(&s_state));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    TEST_ASSERT_FALSE(can_update_owns_flash(&s_state));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_SIZE, 0xFFu, true, TEST_IMAGE_SIZE));
    TEST_ASSERT_TRUE(can_update_owns_flash(&s_state));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_ERASE, 0xFFu, false, 0u));
    TEST_ASSERT_TRUE(can_update_owns_flash(&s_state));
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_HELLO,
                              CAN_UPDATE_PROTOCOL_VERSION, false, 0u));
    TEST_ASSERT_FALSE(can_update_owns_flash(&s_state));
}

/* Per-device ID: an engine keyed on a non-default cmd_id answers only on that
 * ID (the default 0x79E is now ignored), and the full protocol still works. */
static void test_custom_cmd_id_is_matched_and_default_ignored(void)
{
    const uint32_t custom_id = 0x123u;
    s_cmd_id = custom_id;
    can_update_init(&s_state, &s_hal, custom_id);

    /* The old default ID no longer addresses this engine. */
    uint8_t hello[8];
    memset(hello, 0xFF, sizeof(hello));
    hello[0] = CAN_UPDATE_CMD_HELLO;
    hello[1] = CAN_UPDATE_PROTOCOL_VERSION;
    TEST_ASSERT_FALSE(can_update_handle_frame(&s_state, CAN_ID_HOST_TO_BOOT, 8u,
                                              hello, s_reply, &s_action));

    /* Full transfer on the custom ID: framing/acks unchanged. */
    transfer_whole_image();
    const uint32_t image_crc = crc32_ieee(s_image, TEST_IMAGE_SIZE);
    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_VERIFY, 0xFFu, true, image_crc));
    assert_reply(CAN_UPDATE_CMD_VERIFY, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL(IMAGE_VALID, image_validate(s_flash));

    TEST_ASSERT_TRUE(send_cmd(CAN_UPDATE_CMD_GO, 0xFFu, false, 0u));
    assert_reply(CAN_UPDATE_CMD_GO, CAN_UPDATE_OK, 0u);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ACTION_RESET, s_action);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_frames_on_other_ids_are_ignored);
    RUN_TEST(test_hello_ack_carries_version_and_slot_size);
    RUN_TEST(test_hello_wrong_version_naks);
    RUN_TEST(test_happy_path_full_update);
    RUN_TEST(test_out_of_order_command_naks_state);
    RUN_TEST(test_go_before_verify_naks_state);
    RUN_TEST(test_size_out_of_bounds_naks);
    RUN_TEST(test_seq_gap_mid_window_rewinds_and_recovers);
    RUN_TEST(test_verify_wrong_crc_naks_and_leaves_metadata_erased);
    RUN_TEST(test_erase_failure_naks_flash_error);
    RUN_TEST(test_program_failure_drops_to_idle_and_restart_recovers);
    RUN_TEST(test_hello_restarts_session_mid_transfer);
    RUN_TEST(test_malformed_dlc_is_ignored);
    RUN_TEST(test_accepts_only_padded_protocol_frames);
    RUN_TEST(test_unpadded_command_does_not_advance_session);
    RUN_TEST(test_info_is_left_to_the_integration_layer);
    RUN_TEST(test_commands_between_info_and_serial_stay_unknown);
    RUN_TEST(test_serial_is_left_to_the_integration_layer_mid_session);
    RUN_TEST(test_text_reply_geometry_is_five_frames);
    RUN_TEST(test_info_reply_at_lengths_0_10_32);
    RUN_TEST(test_serial_reply_at_lengths_0_10_32);
    RUN_TEST(test_serial_reply_golden_frames);
    RUN_TEST(test_text_reply_of_max_length_stays_inside_the_reply);
    RUN_TEST(test_text_reply_length_over_the_field_encodes_no_text);
    RUN_TEST(test_repeated_size_is_reacked);
    RUN_TEST(test_repeated_erase_is_reacked_without_erasing);
    RUN_TEST(test_repeated_verify_is_reacked_without_rewriting);
    RUN_TEST(test_resent_final_window_is_reacked_without_programming);
    RUN_TEST(test_verify_rejects_bad_vectors_even_with_matching_crc);
    RUN_TEST(test_verify_flash_failure_drops_to_idle);
    RUN_TEST(test_verify_record_failure_drops_to_idle_and_restart_recovers);
    RUN_TEST(test_vector_unit_stays_erased_until_verify_then_programmed_once);
    RUN_TEST(test_vector_unit_only_image_programs_nothing_and_fails_verify);
    RUN_TEST(test_flash_locked_by_dfu_naks_size_without_claiming_flash);
    RUN_TEST(test_flash_locked_by_dfu_naks_erase_without_erasing);
    RUN_TEST(test_flash_locked_by_dfu_naks_data_and_verify);
    RUN_TEST(test_owns_flash_from_size_until_hello);
    RUN_TEST(test_end_session_releases_flash_without_touching_it);
    RUN_TEST(test_custom_cmd_id_is_matched_and_default_ignored);
    return UNITY_END();
}
