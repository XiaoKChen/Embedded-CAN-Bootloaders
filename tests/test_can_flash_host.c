/**
 * @file    test_can_flash_host.c
 * @brief   Host-side Unity tests for can_flash_host against the real node engine, a RAM slot and a
 *          fake clock.
 *
 * A node is either parked (the real can_update engine, plus INFO and, when s_serial_aware, SERIAL)
 * or running its app (s_app_mode: answers only APP_INFO / ENTER_UPDATER through the same
 * app_control codec as examples/node_app; ENTER "restarts" it into the updater). A parked node
 * that is not serial-aware is an older updater: the real engine NAKs SERIAL as unknown. A
 * serial-aware one is silent to SERIAL for SERIAL_QUIET_MS after a DATA frame or the ERASE ACK,
 * the rule of node_updater/main/main.c restated here on the fake clock.
 *
 * Covers:       Clean multi-window flashes; lost, dropped and duplicate frames and ACKs;
 *               sequence wrap and rewind; clock wrap; CRC, size and image rejection; flash
 *               failure retry; INFO, scan and discovery (mixed apps and updaters, capacity,
 *               foreign frames, also inside an INFO or SERIAL reply); APP_INFO and ENTER_UPDATER
 *               outcomes; the SERIAL query (present, none, legacy NAK, silence, short bursts,
 *               non-zero padding, an oversized length, non-printable bytes, a slow burst
 *               against the attempt deadline, an updater silent after DATA, in discovery);
 *               transport errors.
 * Not covered:  Real TWAI timing and bus-off (can_link, the bench tests); the updater's own
 *               SERIAL gate in main.c (only the copy of its rule in this file's fake node).
 *
 * @see     can_flash_host.h, can_update.h, app_control.h, rules/testing.md
 */
#include <stdio.h>
#include <string.h>
#include "unity.h"
#include "can_flash_host.h"
#include "crc32.h"

#define SLOT_BYTES 0x1C0000u
#define IMAGE_BYTES (2u * CAN_UPDATE_WINDOW_SIZE + 1003u)
#define LARGE_BYTES (132u * CAN_UPDATE_WINDOW_SIZE + 19u)
#define QUEUE_FRAMES 64u
#define NODES 3u      /* the three-node updater scans use nodes 0..2 */
#define NODES_MAX 5u  /* nodes 3..4 add custom IDs for mixed app/updater scans */
#define NO_FAULT UINT32_MAX

static uint8_t s_image[SLOT_BYTES];
static uint8_t s_slot[SLOT_BYTES];
static can_update_state_t s_nodes[NODES_MAX];
static const uint16_t s_cmd[NODES_MAX] = { CAN_ID_HOST_TO_BOOT, 0x705u, 7u, 0x05u, 0x701u };
static const uint16_t s_reply[NODES_MAX] = { CAN_ID_BOOT_TO_HOST, 0x7ABu, 0x7CDu, 0x06u, 0x702u };
static char s_names[NODES_MAX][DFU_CONFIG_STR_MAX + 1u];
static uint8_t s_name_len[NODES_MAX];
static can_flash_host_frame_t s_queue[QUEUE_FRAMES];
static uint32_t s_head, s_tail, s_now, s_node_count, s_data_count, s_progress;
static uint32_t s_drop_data, s_drop_ack_window, s_duplicate_data, s_reset_data;
static uint32_t s_fail_programs, s_verify_count, s_commands[UINT8_MAX + 1u];
static uint8_t s_drop_command_ack;
static bool s_corrupt, s_reject, s_activated, s_fail_send, s_bad_dlc;
static bool s_app_mode[NODES_MAX], s_app_ext_noise, s_app_noise, s_app_corrupt, s_drop_enter_ack, s_app_refuse;
static uint32_t s_app_drop_frame, s_app_restarts, s_exit_restarts, s_exit_boot_delay, s_app_silent_until;
static bool s_app_bootable, s_fail_exit_prepare, s_legacy_updater, s_ignore_exit;
static bool s_serial_aware[NODES_MAX];
static char s_serials[NODES_MAX][SERIAL_RECORD_STR_MAX + 1u];
static uint8_t s_serial_len[NODES_MAX];
static uint32_t s_serial_drop_frame;
static bool s_text_noise;      /* a foreign frame before every frame of an INFO / SERIAL reply */
static uint32_t s_frame_ms;    /* fake-clock time each delivered frame takes (a slow bus) */
#define SERIAL_QUIET_MS 2000u  /* node_updater/main/main.c SERIAL_QUIET_AFTER_DATA_MS */
static bool s_transfer_seen[NODES_MAX];
static uint32_t s_transfer_at[NODES_MAX];  /* s_now at the last DATA frame or ERASE ACK */
#define NOISE_ID 0x123u
#define APP_VERSION "v2.4.1-node"
#define APP_PROJECT "node_app"
static can_flash_host_t s_host;
static can_flash_host_result_t s_result;
static FILE *s_trace;

static bool erase_slot(void) { memset(s_slot, 0xFF, sizeof(s_slot)); s_activated = false; return true; }
static bool program_slot(uint32_t offset, const uint8_t *data, uint32_t len)
{
    if (s_fail_programs != 0u) { --s_fail_programs; return false; }
    TEST_ASSERT_TRUE(offset + len <= SLOT_BYTES);
    memcpy(&s_slot[offset], data, len);
    return true;
}
static bool read_slot(uint32_t offset, uint8_t *buf, uint32_t len)
{
    TEST_ASSERT_TRUE(offset + len <= SLOT_BYTES);
    memcpy(buf, &s_slot[offset], len);
    if (s_corrupt && offset == 0u) { buf[0] ^= 1u; }
    return true;
}
static bool commit_slot(void) { return !s_reject; }
static bool activate_slot(void) { s_activated = true; return true; }
static bool app_bootable(void) { return s_app_bootable; }
static bool exit_prepare(void) { return !s_fail_exit_prepare; }
static const can_update_hal_t s_hal = {
    .slot_size = SLOT_BYTES, .slot_erase = erase_slot, .slot_program = program_slot,
    .slot_read = read_slot, .slot_commit = commit_slot, .slot_activate = activate_slot,
    .app_bootable = app_bootable, .exit_prepare = exit_prepare,
};

static void enqueue(uint16_t id, const uint8_t data[8])
{
    TEST_ASSERT_TRUE(s_tail - s_head < QUEUE_FRAMES);
    can_flash_host_frame_t *f = &s_queue[s_tail++ % QUEUE_FRAMES];
    memset(f, 0, sizeof(*f));
    f->id = id;
    f->dlc = s_bad_dlc ? 7u : CAN_FLASH_HOST_DLC;
    memcpy(f->data, data, sizeof(f->data));
}

/* One frame of an INFO / SERIAL reply; with s_text_noise, unrelated traffic that would pass
 * for text is queued ahead of it. */
static void enqueue_text(uint16_t id, const uint8_t data[8])
{
    static const uint8_t noise[8] = { 'N', 'O', 'I', 'S', 'E', '-', '-', '-' };
    if (s_text_noise) { enqueue(NOISE_ID, noise); }
    enqueue(id, data);
}

/* examples/node_app's CAN service in miniature. */
static void dispatch_app(uint32_t node, const can_flash_host_frame_t *frame)
{
    uint8_t reply[8];
    switch (app_control_parse_request(frame->dlc, frame->data)) {
    case APP_CONTROL_REQ_APP_INFO: {
        uint8_t frames[APP_CONTROL_INFO_BYTES];
        app_control_encode_info(APP_VERSION, APP_PROJECT, frames);
        if (s_app_corrupt) { frames[10] ^= 1u; }
        if (s_app_ext_noise) {  /* valid-looking header that is not a standard data frame */
            enqueue(s_reply[node], frames);
            s_queue[(s_tail - 1u) % QUEUE_FRAMES].extended = true;
            enqueue(s_reply[node], frames);
            s_queue[(s_tail - 1u) % QUEUE_FRAMES].remote = true;
            enqueue(s_reply[node], frames);
            s_queue[(s_tail - 1u) % QUEUE_FRAMES].error = true;
        }
        for (uint32_t i = 0u; i < APP_CONTROL_INFO_FRAMES; ++i) {
            if (s_app_noise) {
                const uint8_t noise[8] = { CAN_UPDATE_REPLY_MARKER, CAN_UPDATE_CMD_APP_INFO, 0, 0, 0, 0, 0, 0 };
                enqueue(NOISE_ID, noise);
            }
            if (i == s_app_drop_frame) { s_app_drop_frame = NO_FAULT; continue; }
            enqueue(s_reply[node], &frames[i * 8u]);
        }
        return;
    }
    case APP_CONTROL_REQ_ENTER_UPDATER:
        if (s_app_refuse) {
            app_control_encode_reply(CAN_UPDATE_CMD_ENTER_UPDATER, CAN_UPDATE_ERR_FLASH, reply);
            enqueue(s_reply[node], reply);
            return;
        }
        app_control_encode_reply(CAN_UPDATE_CMD_ENTER_UPDATER, CAN_UPDATE_OK, reply);
        if (!s_drop_enter_ack) { enqueue(s_reply[node], reply); }
        s_drop_enter_ack = false;
        s_app_mode[node] = false;  /* clean restart into the updater */
        can_update_init(&s_nodes[node], &s_hal, s_cmd[node]);
        ++s_app_restarts;
        return;
    case APP_CONTROL_REQ_MALFORMED:
        app_control_encode_reply(frame->data[0], CAN_UPDATE_ERR_STATE, reply);
        enqueue(s_reply[node], reply);
        return;
    default:
        return;  /* HELLO, INFO, ...: an app never answers updater commands */
    }
}

static void dispatch(uint32_t node, const can_flash_host_frame_t *frame)
{
    if (s_app_mode[node]) {
        if (s_now >= s_app_silent_until) { dispatch_app(node, frame); }  /* else: app still booting */
        return;
    }
    if (frame->data[0] == CAN_UPDATE_CMD_EXIT_UPDATER && (s_legacy_updater || s_ignore_exit)) {
        if (s_legacy_updater) {  /* a v1.3.0 updater: the unknown-command NAK, arg 0x00 */
            const uint8_t legacy[8] = { CAN_UPDATE_REPLY_MARKER, CAN_UPDATE_CMD_EXIT_UPDATER,
                                        CAN_UPDATE_ERR_STATE, 0x00u, 0xFFu, 0xFFu, 0xFFu, 0xFFu };
            enqueue(s_reply[node], legacy);
        }
        return;
    }
    if (frame->data[0] == CAN_UPDATE_CMD_SERIAL && s_serial_aware[node]) {
        /* As the updater: silent while DATA is recent, and SERIAL itself is not activity. */
        if (s_transfer_seen[node] && s_now - s_transfer_at[node] < SERIAL_QUIET_MS) { return; }
        const uint8_t header[8] = { CAN_UPDATE_REPLY_MARKER, CAN_UPDATE_CMD_SERIAL, s_serial_len[node],
                                    CAN_UPDATE_PROTOCOL_VERSION, 0xFFu, 0xFFu, 0xFFu, 0xFFu };
        for (uint32_t i = 0u; i <= SERIAL_RECORD_STR_MAX / CAN_FLASH_HOST_DLC; ++i) {
            if (i == s_serial_drop_frame) { s_serial_drop_frame = NO_FAULT; continue; }
            enqueue_text(s_reply[node], i == 0u ? header : (const uint8_t *)&s_serials[node][(i - 1u) * CAN_FLASH_HOST_DLC]);
        }
        return;
    }
    if (frame->data[0] == CAN_UPDATE_CMD_INFO) {
        uint8_t header[8] = { CAN_UPDATE_REPLY_MARKER, CAN_UPDATE_CMD_INFO, 0u,
                             CAN_UPDATE_PROTOCOL_VERSION, 0xFFu, 0xFFu, 0xFFu, 0xFFu };
        header[2] = s_name_len[node];
        enqueue_text(s_reply[node], header);
        for (uint32_t off = 0u; off < DFU_CONFIG_STR_MAX; off += CAN_FLASH_HOST_DLC) {
            enqueue_text(s_reply[node], (const uint8_t *)&s_names[node][off]);
        }
        return;
    }
    uint8_t reply[8];
    can_update_action_t action;
    const bool was_in_transfer = (s_nodes[node].phase == CAN_UPDATE_PHASE_TRANSFER);
    const bool replied = can_update_handle_frame(&s_nodes[node], frame->id, frame->dlc, frame->data,
                                                 reply, &action);
    if (frame->data[0] == CAN_UPDATE_CMD_DATA ||
        (!was_in_transfer && s_nodes[node].phase == CAN_UPDATE_PHASE_TRANSFER)) {
        s_transfer_seen[node] = true;
        s_transfer_at[node] = s_now;
    }
    if (action == CAN_UPDATE_ACTION_EXIT) {
        s_app_mode[node] = true;  /* restart into the selected app, which never answers EXIT */
        s_app_silent_until = s_now + s_exit_boot_delay;
        ++s_exit_restarts;
    }
    if (replied) {
        if (reply[2] == CAN_UPDATE_OK && reply[1] == CAN_UPDATE_CMD_DATA &&
            s_nodes[node].block_index - 1u == s_drop_ack_window) {
            s_drop_ack_window = NO_FAULT;
            return;
        }
        if (reply[2] == CAN_UPDATE_OK && reply[1] == s_drop_command_ack) {
            s_drop_command_ack = 0u;
            return;
        }
        enqueue(s_reply[node], reply);
    }
}

static can_flash_host_io_t bus_send(void *user, const can_flash_host_frame_t *f, uint32_t timeout)
{
    (void)user;
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_SEND_MS, timeout);
    TEST_ASSERT_FALSE(f->extended);
    TEST_ASSERT_FALSE(f->remote);
    TEST_ASSERT_EQUAL_UINT8(CAN_FLASH_HOST_DLC, f->dlc);
    if (s_fail_send) { return CAN_FLASH_HOST_IO_ERROR; }
    if (s_trace != NULL) { TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_DLC, fwrite(f->data, 1u, CAN_FLASH_HOST_DLC, s_trace)); }
    ++s_commands[f->data[0]];
    if (f->data[0] == CAN_UPDATE_CMD_VERIFY) { ++s_verify_count; }
    bool duplicate = false;
    if (f->data[0] == CAN_UPDATE_CMD_DATA) {
        const uint32_t index = s_data_count++;
        if (index == s_drop_data) { s_drop_data = NO_FAULT; return CAN_FLASH_HOST_IO_OK; }
        if (index == s_reset_data) { can_update_init(&s_nodes[0], &s_hal, s_cmd[0]); s_reset_data = NO_FAULT; }
        duplicate = index == s_duplicate_data;
    }
    for (uint32_t i = 0u; i < s_node_count; ++i) {
        if (f->id == s_cmd[i]) {
            dispatch(i, f);
            if (duplicate) { dispatch(i, f); }
        }
    }
    return CAN_FLASH_HOST_IO_OK;
}

static can_flash_host_io_t bus_receive(void *user, can_flash_host_frame_t *f, uint32_t timeout)
{
    (void)user;
    if (s_head == s_tail) { s_now += timeout; return CAN_FLASH_HOST_IO_TIMEOUT; }
    *f = s_queue[s_head++ % QUEUE_FRAMES];
    s_now += s_frame_ms;
    return CAN_FLASH_HOST_IO_OK;
}
static uint32_t clock_ms(void *user) { (void)user; return s_now; }
static bool read_image(void *user, uint32_t off, uint8_t *buf, uint32_t len)
{
    (void)user;
    if (off > SLOT_BYTES || len > SLOT_BYTES - off) { return false; }
    memcpy(buf, &s_image[off], len);
    return true;
}
static void progress(void *user, uint32_t bytes, uint32_t total)
{
    (void)user;
    TEST_ASSERT_TRUE(bytes <= total);
    TEST_ASSERT_TRUE(bytes >= s_progress);
    s_progress = bytes;
}

void setUp(void)
{
    s_head = s_tail = s_now = s_data_count = s_progress = s_verify_count = 0u;
    s_fail_programs = 0u;
    s_node_count = 1u;
    s_drop_data = s_drop_ack_window = s_duplicate_data = s_reset_data = NO_FAULT;
    s_drop_command_ack = 0u;
    s_corrupt = s_reject = s_activated = s_fail_send = s_bad_dlc = false;
    memset(s_app_mode, 0, sizeof(s_app_mode));
    s_app_ext_noise = s_app_noise = s_app_corrupt = s_drop_enter_ack = s_app_refuse = false;
    s_app_drop_frame = NO_FAULT;
    s_app_restarts = s_exit_restarts = s_exit_boot_delay = s_app_silent_until = 0u;
    s_app_bootable = true;
    s_fail_exit_prepare = s_legacy_updater = s_ignore_exit = false;
    memset(s_commands, 0, sizeof(s_commands));
    memset(s_names, 0, sizeof(s_names));
    memset(s_name_len, 0, sizeof(s_name_len));
    memset(s_serial_aware, 0, sizeof(s_serial_aware));
    memset(s_serials, 0, sizeof(s_serials));
    memset(s_serial_len, 0, sizeof(s_serial_len));
    s_serial_drop_frame = NO_FAULT;
    s_text_noise = false;
    s_frame_ms = 0u;
    memset(s_transfer_seen, 0, sizeof(s_transfer_seen));
    memset(s_transfer_at, 0, sizeof(s_transfer_at));
    for (uint32_t i = 0u; i < SLOT_BYTES; ++i) { s_image[i] = (uint8_t)((i * 37u) ^ (i >> 8u)); }
    for (uint32_t i = 0u; i < NODES_MAX; ++i) { can_update_init(&s_nodes[i], &s_hal, s_cmd[i]); }
    s_host = (can_flash_host_t){ .send = bus_send, .receive = bus_receive,
        .clock_ms = clock_ms, .read = read_image, .progress = progress };
}
void tearDown(void) {}

static can_flash_host_status_t flash(uint32_t size)
{
    return can_flash_host_flash(&s_host, s_cmd[0], s_reply[0], size, &s_result);
}
static void assert_clean(uint32_t size)
{
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, flash(size));
    TEST_ASSERT_EQUAL_MEMORY(s_image, s_slot, size);
    TEST_ASSERT_EQUAL_HEX32(crc32_ieee(s_image, size), s_result.crc32);
    TEST_ASSERT_TRUE(s_activated);
    TEST_ASSERT_EQUAL_UINT32(size, s_progress);
    TEST_ASSERT_EQUAL_UINT32(size, s_result.bytes);
}
static void test_clean_multi_window(void) { assert_clean(IMAGE_BYTES); }
static void test_large_sequence_wrap_rewind(void)
{
    s_drop_data = 130u * CAN_FLASH_HOST_FRAMES_PER_WINDOW + 13u;
    s_drop_ack_window = 129u;
    assert_clean(LARGE_BYTES);
    TEST_ASSERT_TRUE(s_data_count > 132u * CAN_FLASH_HOST_FRAMES_PER_WINDOW);
}
static void test_dropped_data(void) { s_drop_data = 400u; assert_clean(IMAGE_BYTES); }
static void test_lost_ack(void) { s_drop_ack_window = 0u; assert_clean(IMAGE_BYTES); }
static void test_duplicate_data(void) { s_duplicate_data = 400u; assert_clean(IMAGE_BYTES); }
static void test_final_ack_probe(void)
{
    s_drop_ack_window = 2u;
    assert_clean(IMAGE_BYTES);
    TEST_ASSERT_EQUAL_UINT32(1u, s_verify_count);
    TEST_ASSERT_EQUAL_UINT32(2u * CAN_FLASH_HOST_FRAMES_PER_WINDOW + (1003u + 5u) / 6u, s_data_count);
}
static void test_final_frame_lost_probe_state_retry(void)
{
    s_drop_data = 2u * CAN_FLASH_HOST_FRAMES_PER_WINDOW + (1003u + 5u) / 6u - 1u;
    assert_clean(IMAGE_BYTES);
    TEST_ASSERT_EQUAL_UINT32(2u, s_verify_count);
}
static void test_final_ack_probe_crc_failure(void)
{
    s_drop_ack_window = 2u;
    s_corrupt = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_NAK, flash(IMAGE_BYTES));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_VERIFY, s_result.step);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ERR_CRC, s_result.nak);
    TEST_ASSERT_FALSE(s_activated);
}
static void test_reset_then_fresh_session(void)
{
    s_reset_data = 400u;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_NAK, flash(IMAGE_BYTES));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_DATA, s_result.step);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ERR_STATE, s_result.nak);
    s_progress = 0u;
    assert_clean(IMAGE_BYTES);
}
static void test_crc_mismatch(void)
{
    s_corrupt = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_NAK, flash(IMAGE_BYTES));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_VERIFY, s_result.step);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ERR_CRC, s_result.nak);
    TEST_ASSERT_FALSE(s_activated);
}
static void test_image_rejected(void)
{
    s_reject = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_NAK, flash(IMAGE_BYTES));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_VERIFY, s_result.step);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ERR_IMAGE, s_result.nak);
    char text[160];
    can_flash_host_result_text(&s_result, text, sizeof(text));
    TEST_ASSERT_NOT_NULL(strstr(text, "VERIFY rejected: image rejected 0x06"));
    TEST_ASSERT_FALSE(s_activated);
}
static void test_oversized_size_nak(void)
{
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_NAK, flash(SLOT_BYTES + 1u));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_SIZE, s_result.step);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ERR_SIZE, s_result.nak);
    TEST_ASSERT_EQUAL_UINT32(0u, s_commands[CAN_UPDATE_CMD_ERASE]);
}
static void test_absent_info_hello_timeouts(void)
{
    s_node_count = 0u;
    can_flash_host_info_t info;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TIMEOUT, can_flash_host_info(&s_host, s_cmd[0], s_reply[0], &info));
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_ATTEMPTS * (CAN_FLASH_HOST_ACK_MS + CAN_FLASH_HOST_QUIET_MS), s_now);
    s_now = 0u;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TIMEOUT, flash(IMAGE_BYTES));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_HELLO, s_result.step);
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_ATTEMPTS * CAN_FLASH_HOST_ACK_MS, s_now);
}
static void test_three_node_scan(void)
{
    s_node_count = NODES;
    const char *const names[] = { "Legacy", "Sensor-Node-B", "Known-Device-C" };
    for (uint32_t i = 0u; i < NODES; ++i) {
        s_name_len[i] = (uint8_t)strlen(names[i]);
        memcpy(s_names[i], names[i], s_name_len[i]);
    }
    can_flash_host_info_t found[NODES];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, can_flash_host_scan(&s_host, CAN_FLASH_HOST_SCAN_FROM,
                      CAN_FLASH_HOST_SCAN_TO, found, NODES, &count));
    TEST_ASSERT_EQUAL_UINT32(NODES, count);
    for (uint32_t i = 0u; i < NODES; ++i) {
        const uint32_t n = NODES - 1u - i;
        TEST_ASSERT_EQUAL_UINT16(s_cmd[n], found[i].cmd_id);
        TEST_ASSERT_EQUAL_UINT16(s_reply[n], found[i].reply_id);
        TEST_ASSERT_EQUAL_STRING(s_names[n], found[i].name);
        TEST_ASSERT_EQUAL_UINT8(CAN_UPDATE_PROTOCOL_VERSION, found[i].protocol_version);
    }
    TEST_ASSERT_EQUAL_UINT32(38u, s_commands[CAN_UPDATE_CMD_INFO]);
}
static void test_info_all_name_lengths(void)
{
    for (uint8_t len = 0u; len <= DFU_CONFIG_STR_MAX; ++len) {
        memset(s_names[0], 0, sizeof(s_names[0]));
        memset(s_names[0], 'A', len);
        s_name_len[0] = len;
        can_flash_host_info_t info;
        TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, can_flash_host_info(&s_host, s_cmd[0], s_reply[0], &info));
        TEST_ASSERT_EQUAL_UINT8(len, info.name_len);
        TEST_ASSERT_EQUAL_STRING(s_names[0], info.name);
    }
}
static void test_scan_capacity(void)
{
    s_node_count = NODES;
    can_flash_host_info_t found[1];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_CAPACITY, can_flash_host_scan(&s_host, CAN_FLASH_HOST_SCAN_FROM,
                      CAN_FLASH_HOST_SCAN_TO, found, 1u, &count));
    TEST_ASSERT_EQUAL_UINT32(1u, count);
}
static void test_flash_failure_retry_limit(void)
{
    s_fail_programs = CAN_FLASH_HOST_ATTEMPTS;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TIMEOUT, flash(IMAGE_BYTES));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_DATA, s_result.step);
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_ATTEMPTS, s_result.attempts);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ERR_FLASH, s_result.nak);
    TEST_ASSERT_FALSE(s_activated);
}
static void test_flash_failure_recovers(void) { s_fail_programs = 1u; assert_clean(IMAGE_BYTES); }
static void test_lost_size_ack_is_strict_state_failure(void)
{
    s_drop_command_ack = CAN_UPDATE_CMD_SIZE;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_NAK, flash(IMAGE_BYTES));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_SIZE, s_result.step);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ERR_STATE, s_result.nak);
    TEST_ASSERT_FALSE(s_activated);
}
static void test_transport_error(void)
{
    s_fail_send = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TRANSPORT, flash(IMAGE_BYTES));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_HELLO, s_result.step);
}
static void test_malformed_reply(void)
{
    s_bad_dlc = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_PROTOCOL, flash(IMAGE_BYTES));
}
static void test_clock_wrap(void) { s_now = UINT32_MAX - 10u; assert_clean(IMAGE_BYTES); }

static can_flash_host_status_t app_info(app_control_info_t *info)
{
    return can_flash_host_app_info(&s_host, s_cmd[0], s_reply[0], info);
}
static can_flash_host_status_t enter_updater(void)
{
    return can_flash_host_enter_updater(&s_host, s_cmd[0], s_reply[0]);
}
static void test_app_info_running_app(void)
{
    s_app_mode[0] = true;
    s_app_noise = true;  /* other traffic interleaved on a live bus */
    app_control_info_t info;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, app_info(&info));
    TEST_ASSERT_EQUAL_STRING(APP_VERSION, info.version);
    TEST_ASSERT_EQUAL_STRING(APP_PROJECT, info.project_name);
    TEST_ASSERT_EQUAL_UINT8(CAN_UPDATE_PROTOCOL_VERSION, info.protocol_version);
    TEST_ASSERT_EQUAL_UINT32(1u, s_host.result.attempts);
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_APP_INFO, s_host.result.step);
}
static void test_app_ignores_updater_commands(void)
{
    s_app_mode[0] = true;
    can_flash_host_info_t info;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TIMEOUT, can_flash_host_info(&s_host, s_cmd[0], s_reply[0], &info));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TIMEOUT, flash(IMAGE_BYTES));
    TEST_ASSERT_EQUAL_UINT32(0u, s_tail);  /* the app never transmitted */
}
static void test_app_info_updater_nak(void)
{
    app_control_info_t info;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_IN_UPDATER, app_info(&info));
    TEST_ASSERT_EQUAL(CAN_UPDATE_ERR_STATE, s_host.result.nak);
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_IDLE, s_nodes[0].phase);
    char text[160];
    can_flash_host_result_text(&s_host.result, text, sizeof(text));
    TEST_ASSERT_NOT_NULL(strstr(text, "APP_INFO: node is in its updater"));
    assert_clean(IMAGE_BYTES);  /* the probe left the updater fully usable */
}
static void test_app_info_timeout(void)
{
    s_node_count = 0u;
    app_control_info_t info;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TIMEOUT, app_info(&info));
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_APP_ATTEMPTS * CAN_FLASH_HOST_APP_MS, s_now);
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_APP_ATTEMPTS, s_commands[CAN_UPDATE_CMD_APP_INFO]);
}
static void test_app_info_malformed(void)
{
    s_app_mode[0] = true;
    s_app_corrupt = true;
    app_control_info_t info;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_PROTOCOL, app_info(&info));
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_APP_ATTEMPTS, s_host.result.attempts);
    TEST_ASSERT_EQUAL_STRING("", info.version);
}
static void test_app_info_partial_burst_retried(void)
{
    s_app_mode[0] = true;
    s_app_drop_frame = 4u;
    app_control_info_t info;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, app_info(&info));
    TEST_ASSERT_EQUAL_UINT32(2u, s_host.result.attempts);
    TEST_ASSERT_EQUAL_STRING(APP_PROJECT, info.project_name);
}
static void test_enter_updater_then_flash(void)
{
    s_app_mode[0] = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, enter_updater());
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_ENTER_UPDATER, s_host.result.step);
    TEST_ASSERT_EQUAL_HEX8(CAN_UPDATE_APP_MARKER, s_host.result.arg);
    TEST_ASSERT_EQUAL_UINT32(1u, s_app_restarts);
    can_flash_host_info_t info;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, can_flash_host_info(&s_host, s_cmd[0], s_reply[0], &info));
    assert_clean(IMAGE_BYTES);
}
static void test_enter_updater_lost_ack(void)
{
    s_app_mode[0] = true;
    s_drop_enter_ack = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_IN_UPDATER, enter_updater());
    TEST_ASSERT_EQUAL_UINT32(2u, s_host.result.attempts);
    TEST_ASSERT_EQUAL_UINT32(1u, s_app_restarts);
}
static void test_enter_updater_already_parked(void)
{
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_IN_UPDATER, enter_updater());
    TEST_ASSERT_EQUAL_UINT32(1u, s_host.result.attempts);
    TEST_ASSERT_EQUAL_UINT32(0u, s_app_restarts);
}
static void test_enter_updater_refused(void)
{
    s_app_mode[0] = true;
    s_app_refuse = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_NAK, enter_updater());
    TEST_ASSERT_EQUAL(CAN_UPDATE_ERR_FLASH, s_host.result.nak);
    TEST_ASSERT_TRUE(s_app_mode[0]);
}
static void test_enter_updater_timeout(void)
{
    s_node_count = 0u;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TIMEOUT, enter_updater());
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_APP_ATTEMPTS * CAN_FLASH_HOST_APP_MS, s_now);
}
static void test_enter_updater_malformed(void)
{
    s_app_mode[0] = true;
    s_app_refuse = true;
    s_bad_dlc = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_PROTOCOL, enter_updater());
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_APP_ATTEMPTS, s_host.result.attempts);
}
static can_flash_host_status_t exit_updater(void)
{
    return can_flash_host_exit_updater(&s_host, s_cmd[0], s_reply[0]);
}
static void exit_text(char *text, size_t len)
{
    can_flash_host_result_text(&s_host.result, text, len);
}
static void test_exit_updater_releases_parked_node(void)
{
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, exit_updater());
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_EXIT_UPDATER, s_host.result.step);
    TEST_ASSERT_EQUAL_HEX8(CAN_UPDATE_OK, s_host.result.nak);
    TEST_ASSERT_EQUAL_UINT32(1u, s_host.result.attempts);
    TEST_ASSERT_FALSE(s_host.result.ack_lost);
    TEST_ASSERT_EQUAL_UINT32(1u, s_exit_restarts);
    char text[96];
    exit_text(text, sizeof(text));
    TEST_ASSERT_NOT_NULL(strstr(text, "released"));
    app_control_info_t info;  /* the node now runs its app and answers APP_INFO */
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, app_info(&info));
    TEST_ASSERT_EQUAL_STRING(APP_PROJECT, info.project_name);
}
static void test_exit_updater_no_bootable_app_is_a_nak(void)
{
    s_app_bootable = false;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_NAK, exit_updater());
    TEST_ASSERT_EQUAL_HEX8(CAN_UPDATE_ERR_NO_APP, s_host.result.nak);
    TEST_ASSERT_EQUAL_HEX8(CAN_UPDATE_EXIT_NAK_ARG, s_host.result.arg);
    TEST_ASSERT_EQUAL_UINT32(0u, s_exit_restarts);
    TEST_ASSERT_EQUAL_UINT32(1u, s_commands[CAN_UPDATE_CMD_EXIT_UPDATER]);  /* a refusal is final */
    char text[128];
    exit_text(text, sizeof(text));
    TEST_ASSERT_NOT_NULL(strstr(text, "EXIT_UPDATER"));
    TEST_ASSERT_NOT_NULL(strstr(text, "no bootable app"));
}
static void test_exit_updater_counter_clear_failure_has_its_own_text(void)
{
    s_fail_exit_prepare = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_NAK, exit_updater());
    TEST_ASSERT_EQUAL_HEX8(CAN_UPDATE_ERR_FLASH, s_host.result.nak);
    TEST_ASSERT_EQUAL_UINT32(0u, s_exit_restarts);
    char text[128];
    exit_text(text, sizeof(text));
    TEST_ASSERT_NOT_NULL(strstr(text, "counters could not be cleared"));
}
static void test_exit_updater_accepted_with_a_session_open(void)
{
    uint8_t hello[8] = { CAN_UPDATE_CMD_HELLO, CAN_UPDATE_PROTOCOL_VERSION, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    can_flash_host_frame_t frame = { .id = s_cmd[0], .dlc = 8u };
    memcpy(frame.data, hello, sizeof(hello));
    dispatch(0u, &frame);  /* an abandoned HELLO..VERIFY session must not block the release */
    s_head = s_tail;       /* drop the HELLO ACK */
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, exit_updater());
    TEST_ASSERT_EQUAL_UINT32(1u, s_exit_restarts);
}
static void test_exit_updater_legacy_updater_is_too_old(void)
{
    s_legacy_updater = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_UPDATER_OLD, exit_updater());
    TEST_ASSERT_EQUAL_HEX8(CAN_UPDATE_ERR_STATE, s_host.result.nak);
    TEST_ASSERT_EQUAL_HEX8(0x00u, s_host.result.arg);
    TEST_ASSERT_EQUAL_UINT32(1u, s_commands[CAN_UPDATE_CMD_EXIT_UPDATER]);
    char text[128];
    exit_text(text, sizeof(text));
    TEST_ASSERT_NOT_NULL(strstr(text, "too old"));
    TEST_ASSERT_NULL(strstr(text, "bad state"));  /* never reported as an ordinary refusal */
}
static void test_exit_updater_absent_node_times_out_after_every_window_and_the_reprobe(void)
{
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TIMEOUT, can_flash_host_exit_updater(&s_host, 0x55u, 0x56u));
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_EXIT_ATTEMPTS, s_host.result.attempts);
    TEST_ASSERT_TRUE(s_now >= CAN_FLASH_HOST_EXIT_ATTEMPTS * CAN_FLASH_HOST_EXIT_MS + CAN_FLASH_HOST_APP_BOOT_MS);
    char text[128];
    exit_text(text, sizeof(text));
    TEST_ASSERT_NOT_NULL(strstr(text, "no reply"));
}
static void test_exit_updater_lost_ack_is_confirmed_by_app_info(void)
{
    s_drop_command_ack = CAN_UPDATE_CMD_EXIT_UPDATER;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, exit_updater());
    TEST_ASSERT_TRUE(s_host.result.ack_lost);
    TEST_ASSERT_EQUAL_UINT32(1u, s_exit_restarts);  /* the node did exit; only the ACK was lost */
    char text[128];
    exit_text(text, sizeof(text));
    TEST_ASSERT_NOT_NULL(strstr(text, "ACK lost"));
}
static void test_exit_updater_slow_app_start_still_counts_as_released(void)
{
    s_drop_command_ack = CAN_UPDATE_CMD_EXIT_UPDATER;
    s_exit_boot_delay = 3u * CAN_FLASH_HOST_EXIT_MS + 3000u;  /* TWAI up only 3 s into the re-probe */
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, exit_updater());
    TEST_ASSERT_TRUE(s_host.result.ack_lost);
}
static void test_exit_updater_no_reply_from_a_node_still_in_its_updater(void)
{
    s_ignore_exit = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_IN_UPDATER, exit_updater());
    TEST_ASSERT_EQUAL_UINT32(0u, s_exit_restarts);
    char text[128];
    exit_text(text, sizeof(text));
    TEST_ASSERT_NOT_NULL(strstr(text, "still in its updater"));
}
static void test_exit_updater_late_reply_is_classified_not_flushed(void)
{
    static const uint8_t ack[8]    = { 0x79, 0x0A, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF };
    static const uint8_t no_app[8] = { 0x79, 0x0A, 0x07, 0x0A, 0xFF, 0xFF, 0xFF, 0xFF };
    enqueue(NOISE_ID, ack);       /* unrelated traffic before it is skipped */
    enqueue(s_reply[0], ack);     /* the reply of an earlier attempt, delivered late */
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, exit_updater());
    TEST_ASSERT_EQUAL_UINT32(0u, s_commands[CAN_UPDATE_CMD_EXIT_UPDATER]);  /* no resend */
    TEST_ASSERT_EQUAL_UINT32(1u, s_host.result.attempts);

    setUp();
    enqueue(s_reply[0], no_app);
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_NAK, exit_updater());
    TEST_ASSERT_EQUAL_HEX8(CAN_UPDATE_ERR_NO_APP, s_host.result.nak);
    TEST_ASSERT_EQUAL_UINT32(0u, s_commands[CAN_UPDATE_CMD_EXIT_UPDATER]);
}
static void test_app_control_invalid_args(void)
{
    app_control_info_t info;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_app_info(&s_host, 0x800u, 1u, &info));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_app_info(&s_host, 1u, 1u, NULL));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_enter_updater(NULL, 1u, 1u));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_enter_updater(&s_host, 1u, 0x800u));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_exit_updater(NULL, 1u, 1u));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_exit_updater(&s_host, 0x800u, 1u));
    TEST_ASSERT_EQUAL_UINT32(0u, s_commands[CAN_UPDATE_CMD_APP_INFO] + s_commands[CAN_UPDATE_CMD_ENTER_UPDATER] +
                                 s_commands[CAN_UPDATE_CMD_EXIT_UPDATER]);
}

static void name_node(uint32_t node, const char *name)
{
    s_name_len[node] = (uint8_t)strlen(name);
    memcpy(s_names[node], name, s_name_len[node]);
}
/* Bus: updater 0x79E, app 0x705, updater 0x07, app 0x05, updater 0x701. */
static void mixed_bus(void)
{
    s_node_count = NODES_MAX;
    s_app_mode[1] = true;
    s_app_mode[3] = true;
    name_node(0u, "Legacy");
    name_node(2u, "Known-C");
    name_node(4u, "Custom-E");
}
static void assert_updater(const can_flash_host_node_t *n, uint32_t node)
{
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_NODE_UPDATER, n->mode);
    TEST_ASSERT_EQUAL_UINT16(s_cmd[node], n->cmd_id);
    TEST_ASSERT_EQUAL_UINT16(s_reply[node], n->reply_id);
    TEST_ASSERT_EQUAL_UINT8(CAN_UPDATE_PROTOCOL_VERSION, n->protocol_version);
    TEST_ASSERT_EQUAL_UINT8(s_name_len[node], n->name_len);
    TEST_ASSERT_EQUAL_STRING(s_names[node], n->name);
    TEST_ASSERT_EQUAL_STRING("", n->project);
    TEST_ASSERT_EQUAL_STRING("", n->version);
}
static void assert_app(const can_flash_host_node_t *n, uint32_t node)
{
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_NODE_APP, n->mode);
    TEST_ASSERT_EQUAL_UINT16(s_cmd[node], n->cmd_id);
    TEST_ASSERT_EQUAL_UINT16(s_reply[node], n->reply_id);
    TEST_ASSERT_EQUAL_UINT8(CAN_UPDATE_PROTOCOL_VERSION, n->protocol_version);
    TEST_ASSERT_EQUAL_STRING(APP_PROJECT, n->project);
    TEST_ASSERT_EQUAL_STRING(APP_VERSION, n->version);
    TEST_ASSERT_EQUAL_UINT8(0u, n->name_len);
    TEST_ASSERT_EQUAL_STRING("", n->name);
}
static can_flash_host_status_t discover(can_flash_host_node_t *found, uint32_t max, uint32_t *count)
{
    return can_flash_host_discover(&s_host, CAN_FLASH_HOST_SCAN_FROM, CAN_FLASH_HOST_SCAN_TO, found, max, count);
}
static void assert_mixed_found(const can_flash_host_node_t found[NODES_MAX])
{
    assert_app(&found[0], 3u);      /* 0x05 / 0x06 */
    assert_updater(&found[1], 2u);  /* 0x07 / 0x7CD */
    assert_updater(&found[2], 4u);  /* 0x701 / 0x702 */
    assert_app(&found[3], 1u);      /* 0x705 / 0x7AB */
    assert_updater(&found[4], 0u);  /* 0x79E / 0x79F */
}
static void test_discover_mixed_apps_and_updaters(void)
{
    mixed_bus();
    can_flash_host_node_t found[NODES_MAX];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, discover(found, NODES_MAX, &count));
    TEST_ASSERT_EQUAL_UINT32(NODES_MAX, count);
    assert_mixed_found(found);
    /* One APP_INFO probe per ID; INFO only follows an updater's NAK. */
    TEST_ASSERT_EQUAL_UINT32(38u, s_commands[CAN_UPDATE_CMD_APP_INFO]);
    TEST_ASSERT_EQUAL_UINT32(3u, s_commands[CAN_UPDATE_CMD_INFO]);
    /* Only silent IDs consume a window: no slower than a plain scan. */
    TEST_ASSERT_EQUAL_UINT32((38u - NODES_MAX) * CAN_FLASH_HOST_SCAN_MS, s_now);
    TEST_ASSERT_TRUE(s_now <= 38u * CAN_FLASH_HOST_SCAN_MS);
}
static void test_discover_silence_costs_one_window_per_id(void)
{
    can_flash_host_node_t found[1];
    uint32_t count = 99u;
    s_node_count = 0u;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, discover(found, 1u, &count));
    TEST_ASSERT_EQUAL_UINT32(0u, count);
    TEST_ASSERT_EQUAL_UINT32(38u * CAN_FLASH_HOST_SCAN_MS, s_now);
}
static void test_discover_ignores_non_standard_and_foreign_frames(void)
{
    mixed_bus();
    s_app_ext_noise = true;
    s_app_noise = true;
    can_flash_host_node_t found[NODES_MAX];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, discover(found, NODES_MAX, &count));
    TEST_ASSERT_EQUAL_UINT32(NODES_MAX, count);
    assert_mixed_found(found);
}
static void test_discover_skips_corrupt_and_partial_app_bursts(void)
{
    mixed_bus();
    s_app_corrupt = true;
    can_flash_host_node_t found[NODES_MAX];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, discover(found, NODES_MAX, &count));
    TEST_ASSERT_EQUAL_UINT32(3u, count);  /* the three updaters only */
    for (uint32_t i = 0u; i < count; ++i) { TEST_ASSERT_EQUAL(CAN_FLASH_HOST_NODE_UPDATER, found[i].mode); }
    s_app_corrupt = false;
    s_app_drop_frame = 4u;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, discover(found, NODES_MAX, &count));
    TEST_ASSERT_EQUAL_UINT32(4u, count);  /* the first app burst lost a frame */
}
static void test_discover_capacity_and_invalid_args(void)
{
    mixed_bus();
    can_flash_host_node_t found[2];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_CAPACITY, discover(found, 2u, &count));
    TEST_ASSERT_EQUAL_UINT32(2u, count);
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_discover(&s_host, 5u, 4u, found, 2u, &count));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_discover(&s_host, 0u, 0x800u, found, 2u, &count));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_discover(&s_host, 0u, 1u, NULL, 2u, &count));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_discover(&s_host, 0u, 1u, found, 2u, NULL));
}
static void test_discover_transport_error(void)
{
    s_fail_send = true;
    can_flash_host_node_t found[1];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TRANSPORT, discover(found, 1u, &count));
}
static void provision_serial(uint32_t node, const char *serial)
{
    s_serial_aware[node] = true;
    s_serial_len[node] = (uint8_t)strlen(serial);
    memset(s_serials[node], 0, sizeof(s_serials[node]));
    memcpy(s_serials[node], serial, s_serial_len[node]);
}
static can_flash_host_status_t query_serial(can_flash_host_serial_t *serial)
{
    memset(serial, 0xA5, sizeof(*serial));  /* the query must overwrite every field */
    return can_flash_host_serial(&s_host, s_cmd[0], s_reply[0], serial);
}
static void test_serial_present(void)
{
    static const uint8_t request[8] = { 0x0B, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    provision_serial(0u, "S3-001-IDU");
    can_flash_host_serial_t serial;
    s_trace = tmpfile();
    TEST_ASSERT_NOT_NULL(s_trace);
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    uint8_t sent[8];
    rewind(s_trace);
    TEST_ASSERT_EQUAL_UINT32(sizeof(sent), fread(sent, 1u, sizeof(sent), s_trace));
    TEST_ASSERT_EQUAL_INT(0, fclose(s_trace));
    s_trace = NULL;
    TEST_ASSERT_EQUAL_HEX8_ARRAY(request, sent, sizeof(request));
    TEST_ASSERT_TRUE(serial.known);
    TEST_ASSERT_EQUAL_UINT8(10u, serial.serial_len);
    TEST_ASSERT_EQUAL_STRING("S3-001-IDU", serial.serial);
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STEP_SERIAL, s_host.result.step);
    TEST_ASSERT_EQUAL_UINT32(1u, s_commands[CAN_UPDATE_CMD_SERIAL]);
    TEST_ASSERT_EQUAL_UINT32(0u, s_now);
    char text[96];
    can_flash_host_result_text(&s_host.result, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("SERIAL: success (attempts 1)", text);
}
static void test_serial_every_length(void)
{
    char text[SERIAL_RECORD_STR_MAX + 1u];
    for (uint8_t len = 1u; len <= SERIAL_RECORD_STR_MAX; ++len) {
        memset(text, 'S', len);
        text[len] = '\0';
        provision_serial(0u, text);
        can_flash_host_serial_t serial;
        TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
        TEST_ASSERT_TRUE(serial.known);
        TEST_ASSERT_EQUAL_UINT8(len, serial.serial_len);
        TEST_ASSERT_EQUAL_STRING(text, serial.serial);
    }
}
static void test_serial_not_provisioned_is_known_and_empty(void)
{
    provision_serial(0u, "");
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_TRUE(serial.known);
    TEST_ASSERT_EQUAL_UINT8(0u, serial.serial_len);
    TEST_ASSERT_EQUAL_STRING("", serial.serial);
    TEST_ASSERT_EQUAL_UINT32(1u, s_commands[CAN_UPDATE_CMD_SERIAL]);
}
/* An older updater: the real engine's unknown-command NAK. Unknown, at once, without a retry. */
static void test_serial_legacy_updater_nak_is_unknown(void)
{
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_FALSE(serial.known);
    TEST_ASSERT_EQUAL_UINT8(0u, serial.serial_len);
    TEST_ASSERT_EQUAL_STRING("", serial.serial);
    TEST_ASSERT_EQUAL(CAN_UPDATE_ERR_STATE, s_host.result.nak);
    TEST_ASSERT_EQUAL_UINT8(0x00u, s_host.result.arg);
    TEST_ASSERT_EQUAL_UINT32(1u, s_commands[CAN_UPDATE_CMD_SERIAL]);
    TEST_ASSERT_EQUAL_UINT32(0u, s_now);
}
static void test_serial_timeout_is_unknown_after_every_attempt(void)
{
    s_node_count = 0u;
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_FALSE(serial.known);
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_ATTEMPTS, s_commands[CAN_UPDATE_CMD_SERIAL]);
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_ATTEMPTS, s_host.result.attempts);
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_ATTEMPTS * CAN_FLASH_HOST_ACK_MS, s_now);
}
/* A running app parses 0x0B as no app-control opcode and stays silent. */
static void test_serial_running_app_is_silent(void)
{
    provision_serial(0u, "S3-001-IDU");
    s_app_mode[0] = true;
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_FALSE(serial.known);
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_ATTEMPTS, s_commands[CAN_UPDATE_CMD_SERIAL]);
    TEST_ASSERT_EQUAL_UINT32(0u, s_app_restarts);
}
static void test_serial_partial_burst_is_retried(void)
{
    provision_serial(0u, "S3-001-IDU");
    s_serial_drop_frame = 2u;
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_TRUE(serial.known);
    TEST_ASSERT_EQUAL_STRING("S3-001-IDU", serial.serial);
    TEST_ASSERT_EQUAL_UINT32(2u, s_commands[CAN_UPDATE_CMD_SERIAL]);
}
/* The four field frames end at the attempt's deadline, not a fresh one each: with frames that
 * take 300 ms each and one of them lost, the first attempt is over 2 s after its send. */
static void test_serial_attempt_ends_at_its_deadline_when_frames_arrive_slowly(void)
{
    provision_serial(0u, "S3-001-IDU");
    s_serial_drop_frame = 2u;
    s_frame_ms = 300u;
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_TRUE(serial.known);
    TEST_ASSERT_EQUAL_STRING("S3-001-IDU", serial.serial);
    TEST_ASSERT_EQUAL_UINT32(2u, s_commands[CAN_UPDATE_CMD_SERIAL]);
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_ACK_MS + 5u * 300u, s_now);
    TEST_ASSERT_TRUE(s_now <= CAN_FLASH_HOST_ATTEMPTS * CAN_FLASH_HOST_ACK_MS);
}
/* Running apps keep the bus busy and the brain's link accepts every ID: frames of other
 * traffic between the reply's five frames are skipped, not taken for the end of the burst. */
static void test_serial_reply_is_read_through_foreign_frames(void)
{
    provision_serial(0u, "S3-001-IDU");
    s_text_noise = true;
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_TRUE(serial.known);
    TEST_ASSERT_EQUAL_UINT8(10u, serial.serial_len);
    TEST_ASSERT_EQUAL_STRING("S3-001-IDU", serial.serial);
    TEST_ASSERT_EQUAL_UINT32(1u, s_commands[CAN_UPDATE_CMD_SERIAL]);
    TEST_ASSERT_EQUAL_UINT32(0u, s_now);
}
static void test_info_reply_is_read_through_foreign_frames(void)
{
    name_node(0u, "Sensor-Node-B");
    s_text_noise = true;
    can_flash_host_info_t info;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, can_flash_host_info(&s_host, s_cmd[0], s_reply[0], &info));
    TEST_ASSERT_EQUAL_UINT8(13u, info.name_len);
    TEST_ASSERT_EQUAL_STRING("Sensor-Node-B", info.name);
    TEST_ASSERT_EQUAL_UINT32(1u, s_commands[CAN_UPDATE_CMD_INFO]);
}
/* Bytes past serial_len must be 0x00, and serial_len at most 32: otherwise no serial is reported. */
static void test_serial_nonzero_padding_or_oversized_length_is_unknown(void)
{
    provision_serial(0u, "S3-001-IDU");
    s_serial_len[0] = 4u;
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_FALSE(serial.known);
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_ATTEMPTS, s_commands[CAN_UPDATE_CMD_SERIAL]);
    s_serial_len[0] = SERIAL_RECORD_STR_MAX + 1u;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_FALSE(serial.known);
}
static void test_serial_malformed_dlc_is_unknown(void)
{
    provision_serial(0u, "S3-001-IDU");
    s_bad_dlc = true;
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_FALSE(serial.known);
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, s_host.result.status);
}
/* A reply that is complete and well framed but carries a byte outside printable ASCII is never
 * handed to the caller, wherever the byte sits; a space or punctuation is an ordinary serial. */
static void test_serial_with_a_non_printable_byte_is_unknown(void)
{
    static const uint8_t rejected[] = { 0x1Bu, 0x0Au, 0x00u, 0x7Fu, 0x80u, 0x1Fu, 0xFFu };
    can_flash_host_serial_t serial;
    for (uint32_t i = 0u; i < sizeof(rejected); ++i) {
        for (uint32_t at = 0u; at < 10u; at += 9u) {
            provision_serial(0u, "S3-001-IDU");
            s_serials[0][at] = (char)rejected[i];
            TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
            TEST_ASSERT_FALSE(serial.known);
            TEST_ASSERT_EQUAL_UINT8(0u, serial.serial_len);
            TEST_ASSERT_EQUAL_STRING("", serial.serial);
        }
    }
    provision_serial(0u, " S3 001/IDU_#7 (rev.B) ~!\"");
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_TRUE(serial.known);
    TEST_ASSERT_EQUAL_STRING(" S3 001/IDU_#7 (rev.B) ~!\"", serial.serial);
}
/* HELLO -> SIZE -> ERASE -> one DATA frame, then nothing: a transfer its host abandoned. */
static void strand_mid_transfer(uint32_t node)
{
    static const uint8_t hello[8] = { CAN_UPDATE_CMD_HELLO, CAN_UPDATE_PROTOCOL_VERSION, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    static const uint8_t size[8]  = { CAN_UPDATE_CMD_SIZE, 0xFF, 0x00, 0x10, 0x00, 0x00, 0xFF, 0xFF };
    static const uint8_t erase[8] = { CAN_UPDATE_CMD_ERASE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    static const uint8_t data[8]  = { CAN_UPDATE_CMD_DATA, 0x00, 1, 2, 3, 4, 5, 6 };
    const uint8_t *const session[] = { hello, size, erase, data };

    for (uint32_t i = 0u; i < sizeof(session) / sizeof(session[0]); ++i) {
        can_flash_host_frame_t frame = { .id = s_cmd[node], .dlc = CAN_FLASH_HOST_DLC };
        memcpy(frame.data, session[i], sizeof(frame.data));
        dispatch(node, &frame);
    }
    s_head = s_tail;  /* drop the ACKs */
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_TRANSFER, s_nodes[node].phase);
}
/* The updater does not answer SERIAL while DATA is recent, so the first attempt runs out. No
 * session timeout ends the abandoned transfer, yet the serial is not lost with it: the second
 * attempt, 2 s after the last DATA frame, is answered, and the session is exactly where it was
 * (SERIAL is not activity). */
static void test_serial_after_an_abandoned_transfer_is_read_on_the_second_attempt(void)
{
    static can_update_state_t before;

    provision_serial(0u, "S3-001-IDU");
    strand_mid_transfer(0u);
    memcpy(&before, &s_nodes[0], sizeof(before));

    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_TRUE(serial.known);
    TEST_ASSERT_EQUAL_STRING("S3-001-IDU", serial.serial);
    TEST_ASSERT_EQUAL_UINT32(2u, s_commands[CAN_UPDATE_CMD_SERIAL]);
    TEST_ASSERT_EQUAL_UINT32(CAN_FLASH_HOST_ACK_MS, s_now);
    TEST_ASSERT_EQUAL_MEMORY(&before, &s_nodes[0], sizeof(before));
}
static void test_serial_transport_error_and_invalid_args(void)
{
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_serial(NULL, 1u, 1u, &serial));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_serial(&s_host, 0x800u, 1u, &serial));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_serial(&s_host, 1u, 0x800u, &serial));
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_INVALID_ARG, can_flash_host_serial(&s_host, 1u, 1u, NULL));
    TEST_ASSERT_EQUAL_UINT32(0u, s_commands[CAN_UPDATE_CMD_SERIAL]);
    s_fail_send = true;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_TRANSPORT, query_serial(&serial));
    TEST_ASSERT_FALSE(serial.known);
}
/* The query is answered outside the engine: a flash right after it (and after a legacy NAK from
 * the engine itself) still runs clean. */
static void test_serial_query_leaves_the_update_session_alone(void)
{
    can_flash_host_serial_t serial;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));  /* legacy NAK */
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_IDLE, s_nodes[0].phase);
    provision_serial(0u, "S3-001-IDU");
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, query_serial(&serial));
    TEST_ASSERT_TRUE(serial.known);
    TEST_ASSERT_EQUAL(CAN_UPDATE_PHASE_IDLE, s_nodes[0].phase);
    assert_clean(IMAGE_BYTES);
}
/* Discovery adds one SERIAL query per parked updater, answered at once by new and old updaters
 * alike, so it costs no extra scan window. */
static void test_discover_reports_updater_serials(void)
{
    mixed_bus();
    provision_serial(2u, "S3-001-IDU");  /* 0x07: provisioned     */
    provision_serial(4u, "");            /* 0x701: no serial      */
    provision_serial(1u, "APP-HIDDEN");  /* 0x705: a running app  */
    can_flash_host_node_t found[NODES_MAX];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, discover(found, NODES_MAX, &count));
    TEST_ASSERT_EQUAL_UINT32(NODES_MAX, count);
    assert_mixed_found(found);
    TEST_ASSERT_FALSE(found[0].serial.known);            /* app                       */
    TEST_ASSERT_TRUE(found[1].serial.known);
    TEST_ASSERT_EQUAL_STRING("S3-001-IDU", found[1].serial.serial);
    TEST_ASSERT_EQUAL_UINT8(10u, found[1].serial.serial_len);
    TEST_ASSERT_TRUE(found[2].serial.known);
    TEST_ASSERT_EQUAL_UINT8(0u, found[2].serial.serial_len);
    TEST_ASSERT_FALSE(found[3].serial.known);            /* app: never asked          */
    TEST_ASSERT_FALSE(found[4].serial.known);            /* legacy updater: NAK       */
    TEST_ASSERT_EQUAL_UINT32(3u, s_commands[CAN_UPDATE_CMD_SERIAL]);
    TEST_ASSERT_EQUAL_UINT32((38u - NODES_MAX) * CAN_FLASH_HOST_SCAN_MS, s_now);
}
/* A node that is receiving a transfer is still found and named (the engine NAKs APP_INFO and
 * INFO is answered in every phase); only its serial is unknown, at the cost of the one window
 * its silence lets run out. The probes leave its session alone. */
static void test_discover_lists_an_updater_mid_transfer_without_its_serial(void)
{
    static can_update_state_t before;

    mixed_bus();
    provision_serial(2u, "S3-001-IDU");  /* 0x07: mid-transfer */
    provision_serial(4u, "S3-002-ODU");  /* 0x701: idle        */
    strand_mid_transfer(2u);
    memcpy(&before, &s_nodes[2], sizeof(before));

    can_flash_host_node_t found[NODES_MAX];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, discover(found, NODES_MAX, &count));
    TEST_ASSERT_EQUAL_UINT32(NODES_MAX, count);
    assert_mixed_found(found);
    TEST_ASSERT_FALSE(found[1].serial.known);
    TEST_ASSERT_EQUAL_UINT8(0u, found[1].serial.serial_len);
    TEST_ASSERT_EQUAL_STRING("", found[1].serial.serial);
    TEST_ASSERT_TRUE(found[2].serial.known);
    TEST_ASSERT_EQUAL_STRING("S3-002-ODU", found[2].serial.serial);
    TEST_ASSERT_EQUAL_UINT32(3u, s_commands[CAN_UPDATE_CMD_SERIAL]);  /* one try per updater */
    TEST_ASSERT_EQUAL_UINT32((38u - NODES_MAX + 1u) * CAN_FLASH_HOST_SCAN_MS, s_now);
    TEST_ASSERT_EQUAL_MEMORY(&before, &s_nodes[2], sizeof(before));
}
/* Foreign frames inside the INFO and SERIAL replies cost a scan neither the name nor the
 * serial, although it has a single try for each. */
static void test_discover_reads_names_and_serials_through_foreign_frames(void)
{
    mixed_bus();
    provision_serial(2u, "S3-001-IDU");
    provision_serial(4u, "");
    s_text_noise = true;
    can_flash_host_node_t found[NODES_MAX];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, discover(found, NODES_MAX, &count));
    TEST_ASSERT_EQUAL_UINT32(NODES_MAX, count);
    assert_mixed_found(found);
    TEST_ASSERT_TRUE(found[1].serial.known);
    TEST_ASSERT_EQUAL_STRING("S3-001-IDU", found[1].serial.serial);
    TEST_ASSERT_TRUE(found[2].serial.known);
    TEST_ASSERT_EQUAL_UINT8(0u, found[2].serial.serial_len);
    TEST_ASSERT_FALSE(found[4].serial.known);  /* legacy updater: NAK */
    TEST_ASSERT_EQUAL_UINT32(3u, s_commands[CAN_UPDATE_CMD_INFO]);
    TEST_ASSERT_EQUAL_UINT32(3u, s_commands[CAN_UPDATE_CMD_SERIAL]);
    TEST_ASSERT_EQUAL_UINT32((38u - NODES_MAX) * CAN_FLASH_HOST_SCAN_MS, s_now);
}
static void test_scan_still_lists_updaters_only(void)
{
    mixed_bus();
    can_flash_host_info_t found[NODES_MAX];
    uint32_t count;
    TEST_ASSERT_EQUAL(CAN_FLASH_HOST_STATUS_OK, can_flash_host_scan(&s_host, CAN_FLASH_HOST_SCAN_FROM,
                      CAN_FLASH_HOST_SCAN_TO, found, NODES_MAX, &count));
    TEST_ASSERT_EQUAL_UINT32(3u, count);
    TEST_ASSERT_EQUAL_UINT32(0u, s_commands[CAN_UPDATE_CMD_APP_INFO]);
}

int main(int argc, char **argv)
{
    UNITY_BEGIN();
    if (argc == 2) {
#ifdef _MSC_VER
        if (fopen_s(&s_trace, argv[1], "wb") != 0) { return 2; }
#else
        s_trace = fopen(argv[1], "wb");
#endif
        if (s_trace == NULL) { return 2; }
        RUN_TEST(test_clean_multi_window);
        if (fclose(s_trace) != 0) { return 2; }
        s_trace = NULL;
        return UNITY_END();
    }
    RUN_TEST(test_clean_multi_window);
    RUN_TEST(test_large_sequence_wrap_rewind);
    RUN_TEST(test_dropped_data);
    RUN_TEST(test_lost_ack);
    RUN_TEST(test_duplicate_data);
    RUN_TEST(test_final_ack_probe);
    RUN_TEST(test_final_frame_lost_probe_state_retry);
    RUN_TEST(test_final_ack_probe_crc_failure);
    RUN_TEST(test_reset_then_fresh_session);
    RUN_TEST(test_crc_mismatch);
    RUN_TEST(test_image_rejected);
    RUN_TEST(test_oversized_size_nak);
    RUN_TEST(test_absent_info_hello_timeouts);
    RUN_TEST(test_three_node_scan);
    RUN_TEST(test_info_all_name_lengths);
    RUN_TEST(test_scan_capacity);
    RUN_TEST(test_flash_failure_retry_limit);
    RUN_TEST(test_flash_failure_recovers);
    RUN_TEST(test_lost_size_ack_is_strict_state_failure);
    RUN_TEST(test_transport_error);
    RUN_TEST(test_malformed_reply);
    RUN_TEST(test_clock_wrap);
    RUN_TEST(test_app_info_running_app);
    RUN_TEST(test_app_ignores_updater_commands);
    RUN_TEST(test_app_info_updater_nak);
    RUN_TEST(test_app_info_timeout);
    RUN_TEST(test_app_info_malformed);
    RUN_TEST(test_app_info_partial_burst_retried);
    RUN_TEST(test_enter_updater_then_flash);
    RUN_TEST(test_enter_updater_lost_ack);
    RUN_TEST(test_enter_updater_already_parked);
    RUN_TEST(test_enter_updater_refused);
    RUN_TEST(test_enter_updater_timeout);
    RUN_TEST(test_enter_updater_malformed);
    RUN_TEST(test_exit_updater_releases_parked_node);
    RUN_TEST(test_exit_updater_no_bootable_app_is_a_nak);
    RUN_TEST(test_exit_updater_counter_clear_failure_has_its_own_text);
    RUN_TEST(test_exit_updater_accepted_with_a_session_open);
    RUN_TEST(test_exit_updater_legacy_updater_is_too_old);
    RUN_TEST(test_exit_updater_absent_node_times_out_after_every_window_and_the_reprobe);
    RUN_TEST(test_exit_updater_lost_ack_is_confirmed_by_app_info);
    RUN_TEST(test_exit_updater_slow_app_start_still_counts_as_released);
    RUN_TEST(test_exit_updater_no_reply_from_a_node_still_in_its_updater);
    RUN_TEST(test_exit_updater_late_reply_is_classified_not_flushed);
    RUN_TEST(test_app_control_invalid_args);
    RUN_TEST(test_discover_mixed_apps_and_updaters);
    RUN_TEST(test_discover_silence_costs_one_window_per_id);
    RUN_TEST(test_discover_ignores_non_standard_and_foreign_frames);
    RUN_TEST(test_discover_skips_corrupt_and_partial_app_bursts);
    RUN_TEST(test_discover_capacity_and_invalid_args);
    RUN_TEST(test_discover_transport_error);
    RUN_TEST(test_serial_present);
    RUN_TEST(test_serial_every_length);
    RUN_TEST(test_serial_not_provisioned_is_known_and_empty);
    RUN_TEST(test_serial_legacy_updater_nak_is_unknown);
    RUN_TEST(test_serial_timeout_is_unknown_after_every_attempt);
    RUN_TEST(test_serial_running_app_is_silent);
    RUN_TEST(test_serial_partial_burst_is_retried);
    RUN_TEST(test_serial_attempt_ends_at_its_deadline_when_frames_arrive_slowly);
    RUN_TEST(test_serial_reply_is_read_through_foreign_frames);
    RUN_TEST(test_info_reply_is_read_through_foreign_frames);
    RUN_TEST(test_serial_nonzero_padding_or_oversized_length_is_unknown);
    RUN_TEST(test_serial_malformed_dlc_is_unknown);
    RUN_TEST(test_serial_transport_error_and_invalid_args);
    RUN_TEST(test_serial_with_a_non_printable_byte_is_unknown);
    RUN_TEST(test_serial_after_an_abandoned_transfer_is_read_on_the_second_attempt);
    RUN_TEST(test_serial_query_leaves_the_update_session_alone);
    RUN_TEST(test_discover_reports_updater_serials);
    RUN_TEST(test_discover_lists_an_updater_mid_transfer_without_its_serial);
    RUN_TEST(test_discover_reads_names_and_serials_through_foreign_frames);
    RUN_TEST(test_scan_still_lists_updaters_only);
    return UNITY_END();
}
