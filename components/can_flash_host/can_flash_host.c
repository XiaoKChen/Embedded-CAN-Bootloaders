/**
 * @file    can_flash_host.c
 * @brief   Blocking host protocol over injected bus and image callbacks (see can_flash_host.h for
 *          the contract).
 *
 * Implementation notes: every wait is bounded by a deadline measured with clock_ms(), modulo
 * 2^32. Updater requests first drain the bus until it has been quiet for
 * CAN_FLASH_HOST_QUIET_MS; app-control requests, scans and the SERIAL query only flush the
 * frames already queued, because running apps keep the bus busy.
 *
 * @see     can_flash_host.h, test_can_flash_host.c
 */
#include "can_flash_host.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "crc32.h"

static const uint16_t s_known_cmd_ids[] = { 0x01u, 0x03u, 0x05u, 0x07u, 0x09u };

static uint32_t minimum(uint32_t a, uint32_t b) { return a < b ? a : b; }

static bool valid_host(const can_flash_host_t *h)
{
    return h != NULL && h->send != NULL && h->receive != NULL && h->clock_ms != NULL;
}

static can_flash_host_status_t outcome(can_flash_host_t *h, can_flash_host_status_t status)
{
    h->result.status = status;
    return status;
}

static uint32_t remaining(can_flash_host_t *h, uint32_t start, uint32_t timeout)
{
    const uint32_t elapsed = h->clock_ms(h->user) - start;
    return elapsed < timeout ? timeout - elapsed : 0u;
}

static bool data_frame(const can_flash_host_frame_t *f)
{
    return !f->extended && !f->remote && !f->error && f->id <= DFU_CONFIG_CAN_ID_MAX &&
           f->dlc == CAN_FLASH_HOST_DLC;
}

static void payload(uint8_t p[CAN_FLASH_HOST_DLC], uint8_t cmd, uint32_t value)
{
    memset(p, CAN_UPDATE_FILL_BYTE, CAN_FLASH_HOST_DLC);
    p[0] = cmd;
    if (cmd == CAN_UPDATE_CMD_HELLO) {
        p[1] = CAN_UPDATE_PROTOCOL_VERSION;
    } else if (cmd == CAN_UPDATE_CMD_SIZE || cmd == CAN_UPDATE_CMD_VERIFY) {
        for (uint32_t i = 0u; i < sizeof(value); ++i) {
            p[2u + i] = (uint8_t)(value >> (i * 8u));
        }
    }
}

static can_flash_host_status_t send_frame(can_flash_host_t *h, uint16_t id, const uint8_t *p)
{
    can_flash_host_frame_t f = { .id = id, .dlc = CAN_FLASH_HOST_DLC };
    memcpy(f.data, p, sizeof(f.data));
    const can_flash_host_io_t io = h->send(h->user, &f, CAN_FLASH_HOST_SEND_MS);
    return io == CAN_FLASH_HOST_IO_OK ? CAN_FLASH_HOST_STATUS_OK :
           outcome(h, CAN_FLASH_HOST_STATUS_TRANSPORT);
}

static can_flash_host_status_t flush_queued(can_flash_host_t *h);
static can_flash_host_status_t text_field(can_flash_host_t *h, uint16_t reply_id, uint32_t start,
                                          uint32_t timeout, char field[CAN_UPDATE_TEXT_FIELD_SIZE]);

static can_flash_host_status_t drain(can_flash_host_t *h, uint32_t quiet)
{
    can_flash_host_frame_t f;
    /* Also bound a continuously busy/foreign bus, rather than hang forever. */
    const uint32_t start = h->clock_ms(h->user);
    for (;;) {
        const can_flash_host_io_t io = h->receive(h->user, &f, quiet);
        if (io == CAN_FLASH_HOST_IO_TIMEOUT) { return CAN_FLASH_HOST_STATUS_OK; }
        if (io != CAN_FLASH_HOST_IO_OK) { return outcome(h, CAN_FLASH_HOST_STATUS_TRANSPORT); }
        if (remaining(h, start, CAN_FLASH_HOST_ACK_MS) == 0u) {
            return outcome(h, CAN_FLASH_HOST_STATUS_TIMEOUT);
        }
    }
}

static can_flash_host_status_t wait_reply(can_flash_host_t *h, uint16_t reply_id,
                                          bool any_id, uint8_t cmd, uint32_t timeout,
                                          bool poll, can_flash_host_frame_t *f)
{
    const uint32_t start = h->clock_ms(h->user);
    do {
        const can_flash_host_io_t io = h->receive(h->user, f, remaining(h, start, timeout));
        if (io == CAN_FLASH_HOST_IO_TIMEOUT) { return CAN_FLASH_HOST_STATUS_TIMEOUT; }
        if (io != CAN_FLASH_HOST_IO_OK) { return outcome(h, CAN_FLASH_HOST_STATUS_TRANSPORT); }
        if (!any_id && f->id == reply_id && !f->extended && !f->remote && !f->error &&
            f->dlc != CAN_FLASH_HOST_DLC && !poll) {
            return outcome(h, CAN_FLASH_HOST_STATUS_PROTOCOL);
        }
        if (data_frame(f) && (any_id || f->id == reply_id) &&
            f->data[0] == CAN_UPDATE_REPLY_MARKER && f->data[1] == cmd) {
            return CAN_FLASH_HOST_STATUS_OK;
        }
    } while (!poll && remaining(h, start, timeout) != 0u);
    return CAN_FLASH_HOST_STATUS_TIMEOUT;
}

static can_flash_host_status_t command(can_flash_host_t *h, uint16_t cmd_id, uint16_t reply_id,
                                       uint8_t cmd, uint32_t value, can_flash_host_frame_t *reply)
{
    uint8_t p[CAN_FLASH_HOST_DLC];
    payload(p, cmd, value);
    h->result.step = (can_flash_host_step_t)cmd;
    h->result.nak = 0u;
    h->result.arg = 0u;
    for (uint32_t attempt = 1u; attempt <= CAN_FLASH_HOST_ATTEMPTS; ++attempt) {
        h->result.attempts = attempt;
        if (send_frame(h, cmd_id, p) != CAN_FLASH_HOST_STATUS_OK) { return h->result.status; }
        const can_flash_host_status_t status = wait_reply(h, reply_id, false, cmd,
            cmd == CAN_UPDATE_CMD_ERASE ? CAN_FLASH_HOST_ERASE_MS : CAN_FLASH_HOST_ACK_MS,
            false, reply);
        if (status == CAN_FLASH_HOST_STATUS_TIMEOUT) { continue; }
        if (status != CAN_FLASH_HOST_STATUS_OK) { return outcome(h, status); }
        h->result.nak = reply->data[2];
        h->result.arg = reply->data[3];
        return outcome(h, h->result.nak == CAN_UPDATE_OK ? CAN_FLASH_HOST_STATUS_OK : CAN_FLASH_HOST_STATUS_NAK);
    }
    return outcome(h, CAN_FLASH_HOST_STATUS_TIMEOUT);
}

static can_flash_host_status_t info_probe(can_flash_host_t *h, uint16_t cmd_id,
                                          uint16_t reply_id, bool scan, can_flash_host_info_t *info)
{
    uint8_t p[CAN_FLASH_HOST_DLC];
    payload(p, CAN_UPDATE_CMD_INFO, 0u);
    h->result.step = CAN_FLASH_HOST_STEP_INFO;
    const uint32_t timeout = scan ? CAN_FLASH_HOST_SCAN_MS : CAN_FLASH_HOST_ACK_MS;
    const uint32_t tries = scan ? 1u : CAN_FLASH_HOST_ATTEMPTS;
    for (uint32_t attempt = 1u; attempt <= tries; ++attempt) {
        h->result.attempts = attempt;
        /* A scan must not wait for a quiet bus: running apps never offer one. */
        if ((scan ? flush_queued(h) : drain(h, CAN_FLASH_HOST_QUIET_MS)) != CAN_FLASH_HOST_STATUS_OK ||
            send_frame(h, cmd_id, p) != CAN_FLASH_HOST_STATUS_OK) { return h->result.status; }
        const uint32_t start = h->clock_ms(h->user);
        can_flash_host_frame_t f;
        can_flash_host_status_t status = wait_reply(h, reply_id, scan, CAN_UPDATE_CMD_INFO, timeout, false, &f);
        if (status == CAN_FLASH_HOST_STATUS_TIMEOUT) { continue; }
        if (status != CAN_FLASH_HOST_STATUS_OK) { return outcome(h, status); }
        can_flash_host_info_t found = {
            .cmd_id = cmd_id, .reply_id = (uint16_t)f.id,
            .name_len = f.data[2], .protocol_version = f.data[3],
        };
        status = text_field(h, found.reply_id, start, timeout, found.name);
        if (status == CAN_FLASH_HOST_STATUS_TRANSPORT) { return status; }
        if (status != CAN_FLASH_HOST_STATUS_OK || found.name_len > DFU_CONFIG_STR_MAX) { continue; }
        found.name[found.name_len] = '\0';
        *info = found;
        return outcome(h, CAN_FLASH_HOST_STATUS_OK);
    }
    return outcome(h, CAN_FLASH_HOST_STATUS_TIMEOUT);
}

can_flash_host_status_t can_flash_host_info(can_flash_host_t *h, uint16_t cmd_id,
                                           uint16_t reply_id, can_flash_host_info_t *info)
{
    if (!valid_host(h) || info == NULL || cmd_id > DFU_CONFIG_CAN_ID_MAX || reply_id > DFU_CONFIG_CAN_ID_MAX) {
        return CAN_FLASH_HOST_STATUS_INVALID_ARG;
    }
    memset(&h->result, 0, sizeof(h->result));
    memset(info, 0, sizeof(*info));
    return info_probe(h, cmd_id, reply_id, false, info);
}

static bool scan_candidate(uint16_t id, uint16_t from, uint16_t to)
{
    if ((id >= from && id <= to) || id == CAN_ID_HOST_TO_BOOT) { return true; }
    for (size_t i = 0u; i < sizeof(s_known_cmd_ids) / sizeof(s_known_cmd_ids[0]); ++i) {
        if (id == s_known_cmd_ids[i]) { return true; }
    }
    return false;
}

can_flash_host_status_t can_flash_host_scan(can_flash_host_t *h, uint16_t from, uint16_t to,
                                           can_flash_host_info_t results[], uint32_t max, uint32_t *count)
{
    if (!valid_host(h) || count == NULL || (max != 0u && results == NULL) || from > to || to > DFU_CONFIG_CAN_ID_MAX) {
        return CAN_FLASH_HOST_STATUS_INVALID_ARG;
    }
    memset(&h->result, 0, sizeof(h->result));
    *count = 0u;
    bool full = false;
    for (uint16_t id = 0u; id <= DFU_CONFIG_CAN_ID_MAX; ++id) {
        if (!scan_candidate(id, from, to)) { continue; }
        can_flash_host_info_t info;
        const can_flash_host_status_t status = info_probe(h, id, 0u, true, &info);
        if (status == CAN_FLASH_HOST_STATUS_TIMEOUT) { continue; }
        if (status != CAN_FLASH_HOST_STATUS_OK) { return status; }
        if (*count < max) { results[(*count)++] = info; } else { full = true; }
    }
    return outcome(h, full ? CAN_FLASH_HOST_STATUS_CAPACITY : CAN_FLASH_HOST_STATUS_OK);
}

static uint8_t start_seq(uint32_t window)
{
    return (uint8_t)(window * CAN_FLASH_HOST_FRAMES_PER_WINDOW);
}

static can_flash_host_status_t send_window(can_flash_host_t *h, uint16_t cmd_id, uint16_t reply_id,
                                           uint32_t size, uint32_t window, can_flash_host_frame_t *reply)
{
    const uint32_t offset = window * CAN_UPDATE_WINDOW_SIZE;
    const uint32_t len = minimum(CAN_UPDATE_WINDOW_SIZE, size - offset);
    if (!h->read(h->user, offset, h->buffer, len)) { return outcome(h, CAN_FLASH_HOST_STATUS_READ); }
    uint32_t frame = 0u;
    for (uint32_t off = 0u; off < len; off += CAN_UPDATE_DATA_BYTES_PER_FRAME, ++frame) {
        uint8_t p[CAN_FLASH_HOST_DLC];
        payload(p, CAN_UPDATE_CMD_DATA, 0u);
        p[1] = (uint8_t)(start_seq(window) + frame);
        memcpy(&p[2], &h->buffer[off], minimum(CAN_UPDATE_DATA_BYTES_PER_FRAME, len - off));
        if (send_frame(h, cmd_id, p) != CAN_FLASH_HOST_STATUS_OK) { return h->result.status; }
        const can_flash_host_status_t status = wait_reply(h, reply_id, false, CAN_UPDATE_CMD_DATA,
            (frame + 1u) % CAN_FLASH_HOST_EARLY_FRAMES == 0u ? CAN_FLASH_HOST_EARLY_MS : 0u, true, reply);
        if (status != CAN_FLASH_HOST_STATUS_TIMEOUT) { return status; }
    }
    return wait_reply(h, reply_id, false, CAN_UPDATE_CMD_DATA, CAN_FLASH_HOST_ACK_MS, false, reply);
}

static can_flash_host_status_t transfer(can_flash_host_t *h, uint16_t cmd_id, uint16_t reply_id, uint32_t size)
{
    const uint32_t windows = (size - 1u) / CAN_UPDATE_WINDOW_SIZE + 1u;
    uint32_t window = 0u;
    uint32_t attempts = 0u;
    can_flash_host_frame_t reply;
    bool verified = false;
    while (window < windows) {
        h->result.step = CAN_FLASH_HOST_STEP_DATA;
        h->result.window = window;
        h->result.attempts = attempts;
        if (attempts == CAN_FLASH_HOST_ATTEMPTS) { return outcome(h, CAN_FLASH_HOST_STATUS_TIMEOUT); }
        h->result.attempts = ++attempts;
        can_flash_host_status_t status = send_window(h, cmd_id, reply_id, size, window, &reply);
        if (status == CAN_FLASH_HOST_STATUS_TIMEOUT && window + 1u == windows) {
            /* VERIFY is harmless in TRANSFER (STATE, no mutation). In
             * TRANSFERRED it proves all bytes arrived, including their CRC. */
            status = command(h, cmd_id, reply_id, CAN_UPDATE_CMD_VERIFY, h->result.crc32, &reply);
            if (status == CAN_FLASH_HOST_STATUS_OK) {
                verified = true;
                ++window;
                break;
            }
            if (status != CAN_FLASH_HOST_STATUS_NAK || h->result.nak != CAN_UPDATE_ERR_STATE) { return status; }
            status = CAN_FLASH_HOST_STATUS_TIMEOUT;
        }
        if (status == CAN_FLASH_HOST_STATUS_TIMEOUT) {
            if (drain(h, CAN_FLASH_HOST_QUIET_MS) != CAN_FLASH_HOST_STATUS_OK) { return h->result.status; }
            continue;
        }
        if (status != CAN_FLASH_HOST_STATUS_OK) { return outcome(h, status); }
        h->result.nak = reply.data[2];
        h->result.arg = reply.data[3];
        const uint32_t len = minimum(CAN_UPDATE_WINDOW_SIZE, size - window * CAN_UPDATE_WINDOW_SIZE);
        const uint32_t frames = (len + CAN_UPDATE_DATA_BYTES_PER_FRAME - 1u) / CAN_UPDATE_DATA_BYTES_PER_FRAME;
        if (reply.data[2] == CAN_UPDATE_OK && reply.data[3] == (uint8_t)(start_seq(window) + frames - 1u)) {
            ++window;
            attempts = 0u;
        } else {
            if (reply.data[2] != CAN_UPDATE_OK && reply.data[2] != CAN_UPDATE_ERR_SEQ && reply.data[2] != CAN_UPDATE_ERR_FLASH) {
                return outcome(h, CAN_FLASH_HOST_STATUS_NAK);
            }
            if (drain(h, CAN_FLASH_HOST_QUIET_MS) != CAN_FLASH_HOST_STATUS_OK) { return h->result.status; }
            if (reply.data[2] == CAN_UPDATE_ERR_SEQ) {
                if (window + 1u < windows && reply.data[3] == start_seq(window + 1u)) {
                    ++window;
                    attempts = 0u;
                } else if (reply.data[3] != start_seq(window)) {
                    return outcome(h, CAN_FLASH_HOST_STATUS_PROTOCOL);
                }
            }
        }
        h->result.bytes = minimum(window * CAN_UPDATE_WINDOW_SIZE, size);
        if (h->progress != NULL) { h->progress(h->user, h->result.bytes, size); }
    }
    h->result.bytes = size;
    if (h->progress != NULL) { h->progress(h->user, size, size); }
    if (!verified && command(h, cmd_id, reply_id, CAN_UPDATE_CMD_VERIFY, h->result.crc32, &reply) != CAN_FLASH_HOST_STATUS_OK) {
        return h->result.status;
    }
    return command(h, cmd_id, reply_id, CAN_UPDATE_CMD_GO, 0u, &reply);
}

can_flash_host_status_t can_flash_host_flash(can_flash_host_t *h, uint16_t cmd_id,
                                            uint16_t reply_id, uint32_t image_size, can_flash_host_result_t *result)
{
    if (result == NULL) { return CAN_FLASH_HOST_STATUS_INVALID_ARG; }
    memset(result, 0, sizeof(*result));
    if (!valid_host(h) || h->read == NULL || image_size == 0u ||
        cmd_id > DFU_CONFIG_CAN_ID_MAX || reply_id > DFU_CONFIG_CAN_ID_MAX) {
        result->status = CAN_FLASH_HOST_STATUS_INVALID_ARG;
        return result->status;
    }
    memset(&h->result, 0, sizeof(h->result));
    can_flash_host_frame_t reply;
    if (command(h, cmd_id, reply_id, CAN_UPDATE_CMD_HELLO, 0u, &reply) != CAN_FLASH_HOST_STATUS_OK) { goto done; }
    if (reply.data[3] != CAN_UPDATE_PROTOCOL_VERSION) { outcome(h, CAN_FLASH_HOST_STATUS_PROTOCOL); goto done; }
    for (uint32_t i = 0u; i < sizeof(h->result.slot_size); ++i) {
        h->result.slot_size |= (uint32_t)reply.data[4u + i] << (i * 8u);
    }
    if (command(h, cmd_id, reply_id, CAN_UPDATE_CMD_SIZE, image_size, &reply) != CAN_FLASH_HOST_STATUS_OK) { goto done; }
    /* CRC before mutation, over the immutable image, not retransmitted bytes. */
    for (uint32_t off = 0u; off < image_size;) {
        const uint32_t len = minimum(CAN_UPDATE_WINDOW_SIZE, image_size - off);
        if (!h->read(h->user, off, h->buffer, len)) { outcome(h, CAN_FLASH_HOST_STATUS_READ); goto done; }
        h->result.crc32 = crc32_ieee_update(h->result.crc32, h->buffer, len);
        off += len;
    }
    if (command(h, cmd_id, reply_id, CAN_UPDATE_CMD_ERASE, 0u, &reply) != CAN_FLASH_HOST_STATUS_OK) { goto done; }
    outcome(h, transfer(h, cmd_id, reply_id, image_size));
done:
    *result = h->result;
    return result->status;
}

/* Discard frames already queued (stale replies) without waiting for a quiet
 * bus, which a bus full of running apps may never offer. */
static can_flash_host_status_t flush_queued(can_flash_host_t *h)
{
    can_flash_host_frame_t f;
    for (uint32_t i = 0u; i < CAN_FLASH_HOST_FLUSH_FRAMES; ++i) {
        const can_flash_host_io_t io = h->receive(h->user, &f, 0u);
        if (io == CAN_FLASH_HOST_IO_TIMEOUT) { return CAN_FLASH_HOST_STATUS_OK; }
        if (io != CAN_FLASH_HOST_IO_OK) { return outcome(h, CAN_FLASH_HOST_STATUS_TRANSPORT); }
    }
    return CAN_FLASH_HOST_STATUS_OK;
}

/* Next standard data frame on reply_id before the attempt deadline. Frames on
 * other IDs belong to other traffic and are skipped. */
static can_flash_host_status_t app_frame(can_flash_host_t *h, uint16_t reply_id, uint32_t start,
                                         uint32_t timeout, can_flash_host_frame_t *f)
{
    for (;;) {
        const uint32_t left = remaining(h, start, timeout);
        if (left == 0u) { return CAN_FLASH_HOST_STATUS_TIMEOUT; }
        const can_flash_host_io_t io = h->receive(h->user, f, left);
        if (io == CAN_FLASH_HOST_IO_TIMEOUT) { return CAN_FLASH_HOST_STATUS_TIMEOUT; }
        if (io != CAN_FLASH_HOST_IO_OK) { return outcome(h, CAN_FLASH_HOST_STATUS_TRANSPORT); }
        if (f->id == reply_id && !f->extended && !f->remote && !f->error) {
            return f->dlc == CAN_FLASH_HOST_DLC ? CAN_FLASH_HOST_STATUS_OK : CAN_FLASH_HOST_STATUS_PROTOCOL;
        }
    }
}

_Static_assert(DFU_CONFIG_STR_MAX == CAN_UPDATE_TEXT_FIELD_SIZE &&
               SERIAL_RECORD_STR_MAX == CAN_UPDATE_TEXT_FIELD_SIZE,
               "an INFO name and a unit serial are each read through text_field");

/* The four field frames of an INFO or SERIAL reply, after its header, into field. They carry
 * no sequence numbers, so they are taken in order on reply_id until the attempt deadline;
 * app_frame skips the frames of other traffic in between. Anything but OK leaves the field
 * incomplete: TIMEOUT, PROTOCOL (a frame on reply_id that is not DLC 8) or TRANSPORT. */
static can_flash_host_status_t text_field(can_flash_host_t *h, uint16_t reply_id, uint32_t start,
                                          uint32_t timeout, char field[CAN_UPDATE_TEXT_FIELD_SIZE])
{
    for (uint32_t off = 0u; off < CAN_UPDATE_TEXT_FIELD_SIZE; off += CAN_FLASH_HOST_DLC) {
        can_flash_host_frame_t f;
        const can_flash_host_status_t status = app_frame(h, reply_id, start, timeout, &f);
        if (status != CAN_FLASH_HOST_STATUS_OK) { return status; }
        memcpy(&field[off], f.data, CAN_FLASH_HOST_DLC);
    }
    return CAN_FLASH_HOST_STATUS_OK;
}

/* The 8 APP_INFO body frames after an accepted header, then the codec's
 * complete-burst checks. */
static can_flash_host_status_t app_info_body(can_flash_host_t *h, uint16_t reply_id, uint32_t start,
                                             uint32_t timeout, const can_flash_host_frame_t *header,
                                             app_control_info_t *info)
{
    uint8_t frames[APP_CONTROL_INFO_BYTES];
    memcpy(frames, header->data, CAN_FLASH_HOST_DLC);
    for (uint32_t off = CAN_FLASH_HOST_DLC; off < sizeof(frames); off += CAN_FLASH_HOST_DLC) {
        can_flash_host_frame_t f;
        const can_flash_host_status_t status = app_frame(h, reply_id, start, timeout, &f);
        if (status != CAN_FLASH_HOST_STATUS_OK) { return status; }
        memcpy(&frames[off], f.data, CAN_FLASH_HOST_DLC);
    }
    return app_control_decode_info(frames, info) ? CAN_FLASH_HOST_STATUS_OK : CAN_FLASH_HOST_STATUS_PROTOCOL;
}

/* Wait for one classifiable reply to cmd within window_ms. OK: *kind is set. TIMEOUT: nothing
 * usable; PROTOCOL/TRANSPORT as app_frame. *answered records a malformed reply to our command. */
static can_flash_host_status_t await_reply(can_flash_host_t *h, uint16_t reply_id, uint8_t cmd,
                                           uint32_t start, uint32_t window_ms,
                                           can_flash_host_frame_t *f, app_control_reply_t *kind,
                                           bool *answered)
{
    can_flash_host_status_t status;
    *kind = APP_CONTROL_REPLY_FOREIGN;
    do {
        status = app_frame(h, reply_id, start, window_ms, f);
        if (status == CAN_FLASH_HOST_STATUS_OK) {
            *kind = app_control_classify_reply(cmd, f->data);
            /* Our echo with nonsense is malformed; other replies on the
             * ID (stale HELLO/INFO answers) are just skipped. */
            if (*kind == APP_CONTROL_REPLY_FOREIGN && f->data[0] == CAN_UPDATE_REPLY_MARKER &&
                f->data[1] == cmd) { *answered = true; }
        } else if (status == CAN_FLASH_HOST_STATUS_PROTOCOL) {
            *answered = true;
        }
    } while (*kind == APP_CONTROL_REPLY_FOREIGN &&
             (status == CAN_FLASH_HOST_STATUS_OK || status == CAN_FLASH_HOST_STATUS_PROTOCOL));
    return status;
}

/* EXIT only: a reply that outlived its attempt must not be thrown away with the stale frames.
 * Drains the queue like flush_queued, but stops at the first frame that classifies as an EXIT
 * reply and returns it. */
static can_flash_host_status_t flush_keeping_exit_reply(can_flash_host_t *h, uint16_t reply_id,
                                                        can_flash_host_frame_t *f,
                                                        app_control_reply_t *kind)
{
    *kind = APP_CONTROL_REPLY_FOREIGN;
    for (uint32_t i = 0u; i < CAN_FLASH_HOST_FLUSH_FRAMES; ++i) {
        const can_flash_host_io_t io = h->receive(h->user, f, 0u);
        if (io == CAN_FLASH_HOST_IO_TIMEOUT) { return CAN_FLASH_HOST_STATUS_OK; }
        if (io != CAN_FLASH_HOST_IO_OK) { return outcome(h, CAN_FLASH_HOST_STATUS_TRANSPORT); }
        if (f->id == reply_id && data_frame(f)) {
            *kind = app_control_classify_reply(CAN_UPDATE_CMD_EXIT_UPDATER, f->data);
            if (*kind != APP_CONTROL_REPLY_FOREIGN) { return CAN_FLASH_HOST_STATUS_OK; }
        }
    }
    return CAN_FLASH_HOST_STATUS_OK;
}

/* One app-control request with bounded retries; info is NULL for ENTER and EXIT. */
static can_flash_host_status_t app_request(can_flash_host_t *h, uint16_t cmd_id, uint16_t reply_id,
                                           uint8_t cmd, app_control_info_t *info,
                                           uint32_t attempts, uint32_t window_ms)
{
    uint8_t request[CAN_FLASH_HOST_DLC];
    app_control_encode_request(cmd, request);
    h->result.step = (can_flash_host_step_t)cmd;
    bool answered = false;  /* something spoke on reply_id, never validly */
    for (uint32_t attempt = 1u; attempt <= attempts; ++attempt) {
        h->result.attempts = attempt;
        can_flash_host_frame_t f;
        app_control_reply_t kind = APP_CONTROL_REPLY_FOREIGN;
        can_flash_host_status_t status = CAN_FLASH_HOST_STATUS_OK;
        uint32_t start = 0u;
        if (cmd == CAN_UPDATE_CMD_EXIT_UPDATER) {
            if (flush_keeping_exit_reply(h, reply_id, &f, &kind) != CAN_FLASH_HOST_STATUS_OK) {
                return h->result.status;
            }
        } else if (flush_queued(h) != CAN_FLASH_HOST_STATUS_OK) {
            return h->result.status;
        }
        if (kind == APP_CONTROL_REPLY_FOREIGN) {  /* no late EXIT reply: ask (again) */
            if (send_frame(h, cmd_id, request) != CAN_FLASH_HOST_STATUS_OK) { return h->result.status; }
            start = h->clock_ms(h->user);
            status = await_reply(h, reply_id, cmd, start, window_ms, &f, &kind, &answered);
        }
        if (status == CAN_FLASH_HOST_STATUS_TRANSPORT) { return status; }
        if (status == CAN_FLASH_HOST_STATUS_TIMEOUT) { continue; }
        h->result.nak = f.data[2];
        h->result.arg = f.data[3];
        if (kind == APP_CONTROL_REPLY_UPDATER_NAK) {
            return outcome(h, cmd == CAN_UPDATE_CMD_EXIT_UPDATER ? CAN_FLASH_HOST_STATUS_UPDATER_OLD
                                                                 : CAN_FLASH_HOST_STATUS_IN_UPDATER);
        }
        if (kind == APP_CONTROL_REPLY_APP_NAK || kind == APP_CONTROL_REPLY_UPDATER_REFUSED) {
            return outcome(h, CAN_FLASH_HOST_STATUS_NAK);
        }
        if (info == NULL) { return outcome(h, CAN_FLASH_HOST_STATUS_OK); }
        status = app_info_body(h, reply_id, start, window_ms, &f, info);
        if (status == CAN_FLASH_HOST_STATUS_OK || status == CAN_FLASH_HOST_STATUS_TRANSPORT) {
            return outcome(h, status);
        }
        answered = true;  /* header without a complete, valid burst */
    }
    return outcome(h, answered ? CAN_FLASH_HOST_STATUS_PROTOCOL : CAN_FLASH_HOST_STATUS_TIMEOUT);
}

static bool valid_ids(const can_flash_host_t *h, uint16_t cmd_id, uint16_t reply_id)
{
    return valid_host(h) && cmd_id <= DFU_CONFIG_CAN_ID_MAX && reply_id <= DFU_CONFIG_CAN_ID_MAX;
}

can_flash_host_status_t can_flash_host_app_info(can_flash_host_t *h, uint16_t cmd_id,
                                               uint16_t reply_id, app_control_info_t *info)
{
    if (info == NULL || !valid_ids(h, cmd_id, reply_id)) { return CAN_FLASH_HOST_STATUS_INVALID_ARG; }
    memset(&h->result, 0, sizeof(h->result));
    memset(info, 0, sizeof(*info));
    return app_request(h, cmd_id, reply_id, CAN_UPDATE_CMD_APP_INFO, info,
                       CAN_FLASH_HOST_APP_ATTEMPTS, CAN_FLASH_HOST_APP_MS);
}

can_flash_host_status_t can_flash_host_enter_updater(can_flash_host_t *h, uint16_t cmd_id,
                                                    uint16_t reply_id)
{
    if (!valid_ids(h, cmd_id, reply_id)) { return CAN_FLASH_HOST_STATUS_INVALID_ARG; }
    memset(&h->result, 0, sizeof(h->result));
    return app_request(h, cmd_id, reply_id, CAN_UPDATE_CMD_ENTER_UPDATER, NULL,
                       CAN_FLASH_HOST_APP_ATTEMPTS, CAN_FLASH_HOST_APP_MS);
}

/* After an EXIT without any reply: the node either restarted (ACK lost) and its app needs a few
 * seconds to start TWAI, or never exited. Re-probe APP_INFO until CAN_FLASH_HOST_APP_BOOT_MS. */
static can_flash_host_status_t confirm_released(can_flash_host_t *h, uint16_t cmd_id,
                                                uint16_t reply_id)
{
    const can_flash_host_result_t exit_result = h->result;
    const uint32_t start = h->clock_ms(h->user);
    app_control_info_t info;
    do {
        const can_flash_host_status_t status = app_request(h, cmd_id, reply_id, CAN_UPDATE_CMD_APP_INFO,
                                                          &info, 1u, CAN_FLASH_HOST_APP_MS);
        if (status == CAN_FLASH_HOST_STATUS_TRANSPORT) { return status; }
        if (status == CAN_FLASH_HOST_STATUS_OK || status == CAN_FLASH_HOST_STATUS_NAK ||
            status == CAN_FLASH_HOST_STATUS_IN_UPDATER) {
            const bool released = (status != CAN_FLASH_HOST_STATUS_IN_UPDATER);
            h->result = exit_result;
            h->result.ack_lost = released;
            return outcome(h, released ? CAN_FLASH_HOST_STATUS_OK : CAN_FLASH_HOST_STATUS_IN_UPDATER);
        }
    } while (remaining(h, start, CAN_FLASH_HOST_APP_BOOT_MS) > 0u);
    h->result = exit_result;
    return outcome(h, CAN_FLASH_HOST_STATUS_TIMEOUT);
}

can_flash_host_status_t can_flash_host_exit_updater(can_flash_host_t *h, uint16_t cmd_id,
                                                   uint16_t reply_id)
{
    if (!valid_ids(h, cmd_id, reply_id)) { return CAN_FLASH_HOST_STATUS_INVALID_ARG; }
    memset(&h->result, 0, sizeof(h->result));
    const can_flash_host_status_t status = app_request(h, cmd_id, reply_id, CAN_UPDATE_CMD_EXIT_UPDATER,
                                                      NULL, CAN_FLASH_HOST_EXIT_ATTEMPTS, CAN_FLASH_HOST_EXIT_MS);
    return status == CAN_FLASH_HOST_STATUS_TIMEOUT ? confirm_released(h, cmd_id, reply_id) : status;
}

/* SERIAL: a header plus four field frames on reply_id, like INFO. Anything but that complete
 * reply with the protocol version in header byte3 leaves serial->known false and is still OK:
 * the caller simply has no serial. */
static can_flash_host_status_t serial_probe(can_flash_host_t *h, uint16_t cmd_id, uint16_t reply_id,
                                            bool scan, can_flash_host_serial_t *serial)
{
    uint8_t p[CAN_FLASH_HOST_DLC];
    payload(p, CAN_UPDATE_CMD_SERIAL, 0u);
    h->result.step = CAN_FLASH_HOST_STEP_SERIAL;
    h->result.nak = 0u;
    h->result.arg = 0u;
    const uint32_t timeout = scan ? CAN_FLASH_HOST_SCAN_MS : CAN_FLASH_HOST_ACK_MS;
    const uint32_t tries = scan ? 1u : CAN_FLASH_HOST_ATTEMPTS;
    for (uint32_t attempt = 1u; attempt <= tries; ++attempt) {
        h->result.attempts = attempt;
        if (flush_queued(h) != CAN_FLASH_HOST_STATUS_OK ||
            send_frame(h, cmd_id, p) != CAN_FLASH_HOST_STATUS_OK) { return h->result.status; }
        const uint32_t start = h->clock_ms(h->user);
        can_flash_host_frame_t f;
        const can_flash_host_status_t status = wait_reply(h, reply_id, false, CAN_UPDATE_CMD_SERIAL, timeout, false, &f);
        if (status == CAN_FLASH_HOST_STATUS_TRANSPORT) { return status; }
        if (status == CAN_FLASH_HOST_STATUS_TIMEOUT) { continue; }
        if (status != CAN_FLASH_HOST_STATUS_OK) { break; }
        if (f.data[3] != CAN_UPDATE_PROTOCOL_VERSION) {
            /* An updater without SERIAL NAKs the unknown command (err 0x05, arg 0x00): it
             * answered, so asking again cannot help. */
            h->result.nak = f.data[2];
            h->result.arg = f.data[3];
            break;
        }
        can_flash_host_serial_t found = { .known = true, .serial_len = f.data[2] };
        const can_flash_host_status_t body = text_field(h, reply_id, start, timeout, found.serial);
        if (body == CAN_FLASH_HOST_STATUS_TRANSPORT) { return body; }
        if (body != CAN_FLASH_HOST_STATUS_OK || found.serial_len > SERIAL_RECORD_STR_MAX) { continue; }
        /* The frames carry no sequence numbers: a serial byte that is not printable ASCII (the
         * record's own rule) or non-zero padding means a lost or foreign frame, and such text
         * must never reach a caller's terminal or JSON. */
        uint32_t good = 0u;
        for (; good < SERIAL_RECORD_STR_MAX; ++good) {
            const uint8_t c = (uint8_t)found.serial[good];
            const bool ok = (good < found.serial_len)
                                ? (c >= SERIAL_RECORD_CHAR_MIN && c <= SERIAL_RECORD_CHAR_MAX)
                                : (c == 0u);
            if (!ok) { break; }
        }
        if (good != SERIAL_RECORD_STR_MAX) { continue; }
        *serial = found;
        break;
    }
    return outcome(h, CAN_FLASH_HOST_STATUS_OK);
}

can_flash_host_status_t can_flash_host_serial(can_flash_host_t *h, uint16_t cmd_id,
                                             uint16_t reply_id, can_flash_host_serial_t *serial)
{
    if (serial == NULL || !valid_ids(h, cmd_id, reply_id)) { return CAN_FLASH_HOST_STATUS_INVALID_ARG; }
    memset(&h->result, 0, sizeof(h->result));
    memset(serial, 0, sizeof(*serial));
    return serial_probe(h, cmd_id, reply_id, false, serial);
}

/* One scan probe: APP_INFO on any reply ID within one SCAN_MS window. TIMEOUT
 * means nothing usable answered. */
static can_flash_host_status_t discover_probe(can_flash_host_t *h, uint16_t cmd_id,
                                              can_flash_host_node_t *node)
{
    uint8_t request[CAN_FLASH_HOST_DLC];
    app_control_encode_request(CAN_UPDATE_CMD_APP_INFO, request);
    h->result.step = CAN_FLASH_HOST_STEP_APP_INFO;
    h->result.attempts = 1u;
    if (flush_queued(h) != CAN_FLASH_HOST_STATUS_OK ||
        send_frame(h, cmd_id, request) != CAN_FLASH_HOST_STATUS_OK) { return h->result.status; }
    const uint32_t start = h->clock_ms(h->user);
    for (;;) {
        can_flash_host_frame_t f;
        const can_flash_host_io_t io = h->receive(h->user, &f, remaining(h, start, CAN_FLASH_HOST_SCAN_MS));
        if (io == CAN_FLASH_HOST_IO_TIMEOUT) { return CAN_FLASH_HOST_STATUS_TIMEOUT; }
        if (io != CAN_FLASH_HOST_IO_OK) { return outcome(h, CAN_FLASH_HOST_STATUS_TRANSPORT); }
        if (!data_frame(&f)) { continue; }
        const app_control_reply_t kind = app_control_classify_reply(CAN_UPDATE_CMD_APP_INFO, f.data);
        if (kind == APP_CONTROL_REPLY_UPDATER_NAK) {
            can_flash_host_info_t updater;
            const can_flash_host_status_t status = info_probe(h, cmd_id, 0u, true, &updater);
            if (status != CAN_FLASH_HOST_STATUS_OK) { return status; }
            node->mode = CAN_FLASH_HOST_NODE_UPDATER;
            node->reply_id = updater.reply_id;
            node->protocol_version = updater.protocol_version;
            node->name_len = updater.name_len;
            memcpy(node->name, updater.name, sizeof(node->name));
            return serial_probe(h, cmd_id, updater.reply_id, true, &node->serial);
        }
        if (kind != APP_CONTROL_REPLY_APP_ACK) { continue; }
        app_control_info_t app;
        const can_flash_host_status_t status =
            app_info_body(h, (uint16_t)f.id, start, CAN_FLASH_HOST_SCAN_MS, &f, &app);
        if (status == CAN_FLASH_HOST_STATUS_TRANSPORT) { return status; }
        if (status != CAN_FLASH_HOST_STATUS_OK) { return CAN_FLASH_HOST_STATUS_TIMEOUT; }
        node->mode = CAN_FLASH_HOST_NODE_APP;
        node->reply_id = (uint16_t)f.id;
        node->protocol_version = app.protocol_version;
        memcpy(node->project, app.project_name, sizeof(node->project));
        memcpy(node->version, app.version, sizeof(node->version));
        return outcome(h, CAN_FLASH_HOST_STATUS_OK);
    }
}

can_flash_host_status_t can_flash_host_discover(can_flash_host_t *h, uint16_t from, uint16_t to,
                                               can_flash_host_node_t results[], uint32_t max, uint32_t *count)
{
    if (!valid_host(h) || count == NULL || (max != 0u && results == NULL) || from > to || to > DFU_CONFIG_CAN_ID_MAX) {
        return CAN_FLASH_HOST_STATUS_INVALID_ARG;
    }
    memset(&h->result, 0, sizeof(h->result));
    *count = 0u;
    bool full = false;
    for (uint16_t id = 0u; id <= DFU_CONFIG_CAN_ID_MAX; ++id) {
        if (!scan_candidate(id, from, to)) { continue; }
        can_flash_host_node_t node;
        memset(&node, 0, sizeof(node));
        node.cmd_id = id;
        const can_flash_host_status_t status = discover_probe(h, id, &node);
        if (status == CAN_FLASH_HOST_STATUS_TIMEOUT) { continue; }
        if (status != CAN_FLASH_HOST_STATUS_OK) { return status; }
        if (*count < max) { results[(*count)++] = node; } else { full = true; }
    }
    return outcome(h, full ? CAN_FLASH_HOST_STATUS_CAPACITY : CAN_FLASH_HOST_STATUS_OK);
}

/* EXIT_UPDATER has its own wording: the generic one says "rejected" for a lost ACK's follow-up. */
static bool exit_result_text(const can_flash_host_result_t *r, char *buf, size_t len)
{
    const char *text;
    switch (r->status) {
    case CAN_FLASH_HOST_STATUS_OK:
        text = r->ack_lost ? "EXIT_UPDATER: released (ACK lost; the app answers APP_INFO)"
                           : "EXIT_UPDATER: released";
        break;
    case CAN_FLASH_HOST_STATUS_UPDATER_OLD:
        text = "EXIT_UPDATER: updater too old, no EXIT support (reinstall over USB)";
        break;
    case CAN_FLASH_HOST_STATUS_IN_UPDATER:
        text = "EXIT_UPDATER: not acknowledged, node still in its updater";
        break;
    case CAN_FLASH_HOST_STATUS_TIMEOUT:
        text = "EXIT_UPDATER: no reply and no app answered (node absent or not in its updater)";
        break;
    case CAN_FLASH_HOST_STATUS_NAK:
        text = (r->nak == CAN_UPDATE_ERR_NO_APP) ? "EXIT_UPDATER refused: no bootable app, node stays in its updater"
             : (r->nak == CAN_UPDATE_ERR_FLASH)  ? "EXIT_UPDATER refused: recovery counters could not be cleared (flash failure)"
             : (r->nak == CAN_UPDATE_ERR_STATE)  ? "EXIT_UPDATER refused: bad request or an update already activated"
                                                  : "EXIT_UPDATER refused: unknown NAK";
        break;
    default:
        return false;
    }
    (void)snprintf(buf, len, "%s (attempts %" PRIu32 ")", text, r->attempts);
    return true;
}

void can_flash_host_result_text(const can_flash_host_result_t *r, char *buf, size_t len)
{
    static const char *const steps[] = { "NONE", "HELLO", "ERASE", "DATA", "SIZE", "VERIFY", "GO", "INFO", "APP_INFO", "ENTER_UPDATER", "EXIT_UPDATER", "SERIAL" };
    static const char *const errors[] = { "OK", "unexpected sequence", "flash failure", "CRC mismatch", "size out of bounds", "bad state", "image rejected", "no bootable app" };
    static const char *const statuses[] = { "success", "invalid argument", "transport failure", "timeout", "rejected", "invalid reply", "image read failed", "scan capacity exceeded", "node is in its updater", "updater too old" };
    if (r == NULL || buf == NULL || len == 0u) { return; }
    if (r->step == CAN_FLASH_HOST_STEP_EXIT_UPDATER && exit_result_text(r, buf, len)) { return; }
    const char *step = (unsigned)r->step < sizeof(steps) / sizeof(steps[0]) ? steps[r->step] : "?";
    const char *status = (unsigned)r->status < sizeof(statuses) / sizeof(statuses[0]) ? statuses[r->status] : "?";
    if (r->status == CAN_FLASH_HOST_STATUS_NAK) {
        (void)snprintf(buf, len, "%s rejected: %s 0x%02X (window %" PRIu32 ", arg 0x%02X)", step,
            r->nak < sizeof(errors) / sizeof(errors[0]) ? errors[r->nak] : "unknown NAK", r->nak, r->window, r->arg);
    } else if (r->step == CAN_FLASH_HOST_STEP_DATA && r->status == CAN_FLASH_HOST_STATUS_TIMEOUT) {
        (void)snprintf(buf, len, "DATA window %" PRIu32 " not accepted after %" PRIu32 " attempts", r->window, r->attempts);
    } else {
        (void)snprintf(buf, len, "%s: %s (attempts %" PRIu32 ")", step, status, r->attempts);
    }
}
