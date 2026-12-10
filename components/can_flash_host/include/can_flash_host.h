/**
 * @file    can_flash_host.h
 * @brief   Allocation-free CAN Update Protocol v1 host: discovery, flashing and app control.
 *
 * Drives nodes over injected bus, clock and image callbacks: INFO, the unit serial query, scan
 * and discovery, the HELLO -> GO flash sequence and the app-control requests. Constants and CRC
 * are shared with the real node engine, which the host tests run it against.
 *
 * Owns:         The host-side timeouts, retries and window rewinds, and the last operation's
 *               result (can_flash_host_t.result).
 * Not here:     The CAN transport, clock and image storage (the caller's callbacks); the node
 *               engine (can_update.h) and the app-control codec (app_control.h).
 * Invariants:   The transport must deliver standard frames from ANY reply ID for discovery. No
 *               ESP-IDF types.
 * Concurrency:  Blocking, single-owner API. Use one context per bus and serialize operations.
 * Errors:       Every operation returns can_flash_host_status_t and records the step, NAK and
 *               window in result; can_flash_host_result_text() renders it.
 * Depends on:   app_control.h, can_update.h, dfu_config.h, serial_record.h (field size only).
 *
 * @see     can_flash_host.c, test_can_flash_host.c, docs/reference/can-protocol.md
 */
#ifndef CAN_FLASH_HOST_H
#define CAN_FLASH_HOST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_control.h"
#include "can_update.h"
#include "dfu_config.h"
#include "serial_record.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_FLASH_HOST_SCAN_FROM 0x700u
#define CAN_FLASH_HOST_SCAN_TO 0x71Fu
#define CAN_FLASH_HOST_ATTEMPTS 4u
#define CAN_FLASH_HOST_ACK_MS 2000u
#define CAN_FLASH_HOST_ERASE_MS 15000u
#define CAN_FLASH_HOST_SCAN_MS 300u
#define CAN_FLASH_HOST_SEND_MS 2000u
#define CAN_FLASH_HOST_QUIET_MS 150u
#define CAN_FLASH_HOST_EARLY_FRAMES 32u
#define CAN_FLASH_HOST_EARLY_MS 1u
#define CAN_FLASH_HOST_DLC 8u
/* App-control requests (APP_INFO / ENTER_UPDATER): a running app answers from
 * a task within milliseconds, so fewer, shorter attempts than the updater's. */
#define CAN_FLASH_HOST_APP_ATTEMPTS 3u
#define CAN_FLASH_HOST_APP_MS 500u
/* EXIT_UPDATER: the updater verifies its selected app (up to ~2 s for a 1.75 MB slot) before it
 * answers, so each attempt waits CAN_FLASH_HOST_EXIT_MS. When no attempt is answered the node is
 * re-probed with APP_INFO for CAN_FLASH_HOST_APP_BOOT_MS (an app needs seconds to start TWAI). */
#define CAN_FLASH_HOST_EXIT_ATTEMPTS 3u
#define CAN_FLASH_HOST_EXIT_MS 2000u
#define CAN_FLASH_HOST_APP_BOOT_MS 5000u
#define CAN_FLASH_HOST_FLUSH_FRAMES 64u /* stale frames discarded per request */
#define CAN_FLASH_HOST_FRAMES_PER_WINDOW \
    ((CAN_UPDATE_WINDOW_SIZE + CAN_UPDATE_DATA_BYTES_PER_FRAME - 1u) / CAN_UPDATE_DATA_BYTES_PER_FRAME)

typedef enum {
    CAN_FLASH_HOST_STATUS_OK = 0,
    CAN_FLASH_HOST_STATUS_INVALID_ARG,
    CAN_FLASH_HOST_STATUS_TRANSPORT,
    CAN_FLASH_HOST_STATUS_TIMEOUT,
    CAN_FLASH_HOST_STATUS_NAK,
    CAN_FLASH_HOST_STATUS_PROTOCOL,
    CAN_FLASH_HOST_STATUS_READ,
    CAN_FLASH_HOST_STATUS_CAPACITY,
    CAN_FLASH_HOST_STATUS_IN_UPDATER, /* the updater NAKed an app-control request */
    CAN_FLASH_HOST_STATUS_UPDATER_OLD, /* EXIT_UPDATER: a legacy updater (<= v1.3.0) NAKed it
                                          as an unknown command (arg 0x00): reinstall over USB */
} can_flash_host_status_t;

typedef enum {
    CAN_FLASH_HOST_IO_OK = 0,
    CAN_FLASH_HOST_IO_TIMEOUT,
    CAN_FLASH_HOST_IO_ERROR,
} can_flash_host_io_t;

typedef enum {
    CAN_FLASH_HOST_STEP_NONE = 0,
    CAN_FLASH_HOST_STEP_HELLO = CAN_UPDATE_CMD_HELLO,
    CAN_FLASH_HOST_STEP_ERASE = CAN_UPDATE_CMD_ERASE,
    CAN_FLASH_HOST_STEP_DATA = CAN_UPDATE_CMD_DATA,
    CAN_FLASH_HOST_STEP_SIZE = CAN_UPDATE_CMD_SIZE,
    CAN_FLASH_HOST_STEP_VERIFY = CAN_UPDATE_CMD_VERIFY,
    CAN_FLASH_HOST_STEP_GO = CAN_UPDATE_CMD_GO,
    CAN_FLASH_HOST_STEP_INFO = CAN_UPDATE_CMD_INFO,
    CAN_FLASH_HOST_STEP_APP_INFO = CAN_UPDATE_CMD_APP_INFO,
    CAN_FLASH_HOST_STEP_ENTER_UPDATER = CAN_UPDATE_CMD_ENTER_UPDATER,
    CAN_FLASH_HOST_STEP_EXIT_UPDATER = CAN_UPDATE_CMD_EXIT_UPDATER,
    CAN_FLASH_HOST_STEP_SERIAL = CAN_UPDATE_CMD_SERIAL,
} can_flash_host_step_t;

typedef struct {
    uint32_t id;
    uint8_t dlc;
    bool extended;
    bool remote;
    bool error;
    uint8_t data[CAN_FLASH_HOST_DLC];
} can_flash_host_frame_t;

typedef struct {
    can_flash_host_status_t status;
    can_flash_host_step_t step;
    uint8_t nak;
    uint8_t arg;
    uint32_t window;          /* zero-based */
    uint32_t attempts;
    uint32_t bytes;
    uint32_t slot_size;
    uint32_t crc32;
    bool ack_lost;            /* EXIT_UPDATER OK without an ACK: the app answered APP_INFO */
} can_flash_host_result_t;

typedef struct {
    uint16_t cmd_id;
    uint16_t reply_id;
    uint8_t protocol_version;
    uint8_t name_len;
    char name[DFU_CONFIG_STR_MAX + 1u]; /* raw ASCII bytes + NUL; use name_len */
} can_flash_host_info_t;

/* A parked updater's unit serial (SERIAL, 0x0B). known is false when the updater did not give
 * the complete, valid v1 reply: it predates SERIAL (unknown-command NAK), stayed silent (as it
 * does for 2 s after each DATA frame and after the ERASE ACK of a firmware transfer), or the
 * burst was short or malformed. known with serial_len 0 means "no serial provisioned". */
typedef struct {
    bool known;
    uint8_t serial_len;
    char serial[SERIAL_RECORD_STR_MAX + 1u]; /* printable ASCII (0x20..0x7E) + NUL */
} can_flash_host_serial_t;

typedef enum {
    CAN_FLASH_HOST_NODE_UPDATER = 0, /* parked in its updater: answers INFO */
    CAN_FLASH_HOST_NODE_APP,         /* running its app: answers APP_INFO   */
} can_flash_host_node_mode_t;

/* One discovered node. UPDATER fills name_len/name (INFO) and serial (SERIAL);
 * APP fills project/version (APP_INFO, NUL-terminated, no embedded NULs). The
 * fields of the other mode are zeroed (serial.known false). */
typedef struct {
    can_flash_host_node_mode_t mode;
    uint16_t cmd_id;
    uint16_t reply_id;
    uint8_t protocol_version;
    uint8_t name_len;
    char name[DFU_CONFIG_STR_MAX + 1u];
    char project[APP_CONTROL_STR_MAX + 1u];
    char version[APP_CONTROL_STR_MAX + 1u];
    can_flash_host_serial_t serial;
} can_flash_host_node_t;

typedef struct {
    void *user;
    /* send must wait for queue space up to timeout_ms; report permanent errors.
     * recv(0) polls; a timeout advances the clock by the requested interval in
     * simulations. Both callbacks must return within their bounded deadline. */
    can_flash_host_io_t (*send)(void *user, const can_flash_host_frame_t *frame, uint32_t timeout_ms);
    can_flash_host_io_t (*receive)(void *user, can_flash_host_frame_t *frame, uint32_t timeout_ms);
    uint32_t (*clock_ms)(void *user); /* monotonic modulo 2^32 */
    bool (*read)(void *user, uint32_t offset, uint8_t *buf, uint32_t len);
    void (*progress)(void *user, uint32_t accepted_bytes, uint32_t total_bytes);
    can_flash_host_result_t result; /* last operation, including INFO/scan errors */
    uint8_t buffer[CAN_UPDATE_WINDOW_SIZE];
} can_flash_host_t;

/* Zero-initialize context, then assign callbacks. read is required only for
 * flash and must expose immutable bytes throughout the operation (random reads
 * are used for retry and CRC). All output storage is caller-owned. */
can_flash_host_status_t can_flash_host_info(can_flash_host_t *host, uint16_t cmd_id,
                                           uint16_t reply_id, can_flash_host_info_t *info);
/* Unit serial of a parked updater (a running app never answers it). Up to
 * CAN_FLASH_HOST_ATTEMPTS sends; each attempt, header and field frames together, ends
 * CAN_FLASH_HOST_ACK_MS after its send, so the query is bounded by ATTEMPTS x ACK_MS. Frames
 * already queued are discarded first (no quiet-bus wait), and frames on other IDs between the
 * reply's frames are skipped. OK covers every answer and the lack of one: check
 * serial->known (see can_flash_host_serial_t). An updater's unknown-command NAK ends the query
 * at once (result.nak / result.arg hold it); only silence and short bursts are retried, which
 * is also how the serial of an updater that just stopped receiving DATA is read: its 2 s of
 * silence use up the first attempt and the second is answered. A
 * reply is accepted only if all five frames are DLC 8, serial_len <= 32, every serial byte is
 * printable ASCII and the padding past serial_len is 0x00, so a shifted burst or a control
 * character is never handed on; a malformed or short frame on the reply ID also ends as
 * "unknown", not as an error. TRANSPORT and INVALID_ARG as elsewhere. Never changes the node's
 * update session, and the updater does not count the query as session activity. Do not query
 * a node another master is flashing (can_update.h). */
can_flash_host_status_t can_flash_host_serial(can_flash_host_t *host, uint16_t cmd_id,
                                             uint16_t reply_id, can_flash_host_serial_t *serial);
/* Parked updaters only: a running app is silent to INFO (see _discover).
 * Probe sorted unique range + legacy 0x79E + known IDs 1/3/5/7/9, just as Python.
 * One 300 ms probe per ID; arbitrary reply pairing. count = stored hits.
 * CAPACITY means more hits exist than max; never writes beyond results[max]. */
can_flash_host_status_t can_flash_host_scan(can_flash_host_t *host, uint16_t from,
                                           uint16_t to, can_flash_host_info_t results[],
                                           uint32_t max, uint32_t *count);
/* Like can_flash_host_scan over the same candidate IDs, but finds running apps
 * too. Each ID is probed with APP_INFO first, listening on any standard reply
 * ID: an app's complete valid burst reports APP; the updater's unknown-command
 * NAK (0x05/0x00) triggers the INFO exchange and reports UPDATER, followed by
 * one SERIAL query on its reply ID (answered at once by every updater: the
 * serial, or a legacy updater's NAK = serial.known false; only an updater that
 * received DATA or acknowledged ERASE in the last 2 s stays silent and lets
 * that window run out: it is listed with serial.known false); silence or
 * anything else is skipped. Silent IDs cost one CAN_FLASH_HOST_SCAN_MS window
 * (as scan); a parked updater costs up to three. Like app requests, stale frames
 * are flushed without a quiet-bus wait, so a busy bus does not stall it, and
 * frames on other IDs inside an INFO or SERIAL reply are skipped. Do not run
 * it while another master is flashing on the bus (can_update.h).
 * Results are sorted by cmd ID; count/CAPACITY as scan. */
can_flash_host_status_t can_flash_host_discover(can_flash_host_t *host, uint16_t from,
                                               uint16_t to, can_flash_host_node_t results[],
                                               uint32_t max, uint32_t *count);
/* HELLO -> SIZE -> ERASE -> DATA -> VERIFY -> GO. Four attempts, 2 s ACK,
 * 15 s ERASE, early NAK poll every frame (1 ms every 32), 150 ms quiet drain.
 * Rewinds resolve only current/next window. Unlike Python, a final DATA timeout
 * probes VERIFY: ACK proves delivery; STATE permits retry; CRC fails closed.
 * Lost SIZE/ERASE/VERIFY ACKs remain fatal on strict-phase nodes. GO timeout is
 * ambiguous (the app may already run); never report success without its ACK.
 * SIZE is sent even when larger than HELLO's slot so the target supplies its
 * authoritative SIZE NAK. No ERASE follows a rejected SIZE.
 * Power loss: host staging is disposable; node boot selection changes only GO.
 */
can_flash_host_status_t can_flash_host_flash(can_flash_host_t *host, uint16_t cmd_id,
                                            uint16_t reply_id, uint32_t image_size,
                                            can_flash_host_result_t *result);
/* App-control requests to a node that may be running its app (can_update.h).
 * Up to CAN_FLASH_HOST_APP_ATTEMPTS sends, CAN_FLASH_HOST_APP_MS each; frames
 * already queued are discarded first (no quiet-bus wait: running apps keep the
 * bus busy) and frames on other IDs are ignored. Results:
 *   OK          a running app answered (app_info: decoded and filled in;
 *               enter_updater: ACK received, the app restarts into its updater)
 *   IN_UPDATER  the updater NAKed the opcode: the node is already parked
 *   NAK         the app refused (result.nak; e.g. no updater partition)
 *   PROTOCOL    something answered on reply_id, but never a valid reply
 *               (including a partial or check-failing APP_INFO burst)
 *   TIMEOUT     nothing answered; TRANSPORT and INVALID_ARG as elsewhere
 * enter_updater is safe to retry: after a lost ACK the restarted node's
 * updater NAKs the retry, so IN_UPDATER also means "entered". */
can_flash_host_status_t can_flash_host_app_info(can_flash_host_t *host, uint16_t cmd_id,
                                               uint16_t reply_id, app_control_info_t *info);
can_flash_host_status_t can_flash_host_enter_updater(can_flash_host_t *host, uint16_t cmd_id,
                                                    uint16_t reply_id);
/* EXIT_UPDATER to a node parked in its updater (send it only after discovery said "updater").
 * Up to CAN_FLASH_HOST_EXIT_ATTEMPTS sends, CAN_FLASH_HOST_EXIT_MS each. Frames already queued
 * are flushed first EXCEPT a late EXIT reply, which is classified instead (no resend). Results:
 *   OK            the updater ACKed {0x79, 0x0A, 0x00, 0x00} and restarts into its app, or (with
 *                 result.ack_lost) no reply came but the node then answered APP_INFO as an app
 *   NAK           an EXIT-aware updater refused (arg 0x0A; result.nak: 0x05 bad request or GO
 *                 already activated, 0x07 no bootable app, 0x02 counter clear failed); stays parked
 *   UPDATER_OLD   a legacy updater NAKed the unknown command (err 0x05, arg 0x00)
 *   IN_UPDATER    no reply to EXIT, and the node still answers as an updater
 *   TIMEOUT       no reply and no app within CAN_FLASH_HOST_APP_BOOT_MS (node absent, or not in
 *                 its updater: a running app never answers EXIT)
 *   PROTOCOL / TRANSPORT / INVALID_ARG as elsewhere. */
can_flash_host_status_t can_flash_host_exit_updater(can_flash_host_t *host, uint16_t cmd_id,
                                                   uint16_t reply_id);
/* Bounded diagnostic, including step, DATA window/attempts and NAK code/name. */
void can_flash_host_result_text(const can_flash_host_result_t *result, char *buf, size_t len);

#ifdef __cplusplus
}
#endif
#endif /* CAN_FLASH_HOST_H */
