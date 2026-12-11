/**
 * @file    can_update.h
 * @brief   CAN Update Protocol v1 state machine (pure logic).
 *
 * Frame-in / frame-out engine for the flash-over-CAN update path. The CAN driver feeds it received
 * frames and sends the replies it produces on the boot -> host reply ID; every access to the
 * update slot goes through the injected slot HAL, so the whole protocol unit-tests on the host and
 * the same engine serves any target (ESP32-S3: the HAL wraps esp_ota_begin/write/end on the
 * inactive OTA partition).
 *
 * Owns:         The protocol constants (below), the session phases and window buffer
 *               (can_update_state_t) and the slot HAL contract (can_update_hal_t).
 * Not here:     Answering INFO and SERIAL: the integration layer (node_updater/main/main.c)
 *               picks the text and decides whether to answer; this file only encodes the reply
 *               (can_update_encode_text_reply). The unit serial record (serial_record.h); the
 *               app-control codec (app_control.h); the CAN driver and the reset after GO or
 *               EXIT_UPDATER (the caller).
 * Invariants:   Per-device IDs: the host -> boot command ID the engine matches on is a runtime
 *               value supplied to can_update_init (default CAN_ID_HOST_TO_BOOT); the caller
 *               transmits every reply on the paired boot -> host ID (default CAN_ID_BOOT_TO_HOST).
 *               This lets several parked boards share one bus, each addressed on its own ID (see
 *               dfu_config.h v2 config block). The slot being written is never selected for boot
 *               before GO (fail-safe table below).
 * Errors:       A rejected frame is answered with a NAK carrying a CAN_UPDATE_ERR_* code; frames
 *               on other IDs get no reply.
 * Depends on:   boot_config.h only. No hardware, no heap.
 *
 * @see     can_update.c, app_control.h, test_can_update.c, docs/reference/can-protocol.md
 */

/*
 * Protocol v1 (classic CAN, 11-bit IDs, every frame DLC 8, unused bytes 0xFF):
 *
 *   Host -> boot (byte0 = command), required order
 *   HELLO -> SIZE -> ERASE -> DATA... -> VERIFY -> GO:
 *     0x01 HELLO   byte1 = protocol version (0x01)
 *     0x02 ERASE   prepare the update slot (never touches the boot image)
 *     0x03 DATA    byte1 = seq (uint8, starts at 0, mod 256 across the whole
 *                  transfer), bytes2..7 = 6 image bytes (final frame may carry
 *                  fewer valid bytes — the receiver counts against image_size)
 *     0x04 SIZE    bytes2..5 = image_size, uint32 LE
 *     0x05 VERIFY  bytes2..5 = expected image CRC32, uint32 LE
 *     0x06 GO
 *
 *   Boot -> host on CAN_ID_BOOT_TO_HOST:
 *     ACK  {0x79, cmd_echo, 0x00, arg, 0xFF, 0xFF, 0xFF, 0xFF}
 *     NAK  {0x79, cmd_echo, err,  arg, 0xFF, 0xFF, 0xFF, 0xFF}
 *     HELLO ACK: byte3 = bootloader protocol version, bytes4..7 = the slot
 *     size (hal->slot_size) uint32 LE. DATA-window ACK: arg = last accepted
 *     seq.
 *
 *   Windowing: one window = CAN_UPDATE_WINDOW_SIZE (2048) image bytes (342
 *   DATA frames: 341 x 6 + 1 x 2 bytes) or the final short window. DATA frames
 *   inside an incomplete window get NO reply; the window-completing frame is
 *   ACKed after slot_program succeeds. On an unexpected seq: NAK err 0x01 with
 *   arg = the first seq of the current window; the window buffer is discarded
 *   and the host retransmits the window starting from that seq. Window start
 *   seqs repeat every 128 windows, so a host resolves a rewind against its
 *   current window and the next one only (a slot > 256 KB spans > 128).
 *
 * App-control extension (answered by a RUNNING app, never by this engine;
 * codec in app_control.h). Same IDs, DLC 8, 0xFF fill:
 *     0x08 APP_INFO       byte1 = protocol version
 *     0x09 ENTER_UPDATER  byte1 = protocol version, bytes2..5 =
 *                         CAN_UPDATE_ENTER_KEY uint32 LE (guards against a
 *                         stray frame parking a running node)
 *   App replies keep the ACK/NAK layout with arg = CAN_UPDATE_APP_MARKER:
 *     ACK  {0x79, cmd_echo, 0x00, 0xA5, 0xFF, 0xFF, 0xFF, 0xFF}
 *     NAK  {0x79, cmd_echo, err,  0xA5, 0xFF, 0xFF, 0xFF, 0xFF}
 *     APP_INFO ACK = 9 frames: header {0x79, 0x08, 0x00, 0xA5, proto,
 *     version_len, project_len, check}, then the 32-byte app version field
 *     (4 frames) and the 32-byte project name field (4 frames), each 0x00-
 *     padded past its length. check = low byte of CRC32 over bytes4..6 of the
 *     header plus both 32-byte fields.
 *   ENTER_UPDATER ACK goes out BEFORE the app restarts (clean esp_restart)
 *   into the updater. This engine treats 0x08/0x09 as unknown commands in
 *   every phase: NAK {0x79, cmd, 0x05, 0x00, 0xFF x4}, session untouched. So
 *   arg 0xA5 means "a running app answered", arg 0x00 with err 0x05 means "the
 *   node is already in its updater", and silence means neither.
 *
 * Release extension (answered by the PARKED updater, this engine; a running app ignores it):
 *     0x0A EXIT_UPDATER   byte1 = protocol version, bytes2..5 = CAN_UPDATE_ENTER_KEY
 *                         uint32 LE. Releases a node a shared-reset recovery parked in its
 *                         updater: restart into the app otadata selects. Accepted in any phase
 *                         until GO has activated a slot (an abandoned HELLO..VERIFY session is
 *                         closed first); otadata is only ever read.
 *     ACK  {0x79, 0x0A, 0x00, 0x00, 0xFF x4}, sent BEFORE the restart; the recovery counters are
 *          cleared first so this restart does not count towards the next recovery.
 *     NAK  {0x79, 0x0A, err, 0x0A, 0xFF x4}: arg 0x0A marks an EXIT-aware (v1.4.0+) updater.
 *          err 0x05 bad version/key/DLC, or GO already activated a slot;
 *          err 0x07 nothing bootable (stays parked); err 0x02 the counter clear failed.
 *          A legacy updater (<= v1.3.0) answers the unknown command {0x79, 0x0A, 0x05, 0x00}:
 *          arg 0x00 tells a host "updater too old".
 *   "Bootable" is conservative: only the slot otadata selects after the bootloader's
 *   PENDING_VERIFY -> ABORTED rule, and only if its image passes the bootloader's own check. A
 *   pending (never confirmed) image with an older VALID entry is therefore NOT started: EXIT
 *   rolls back to the older entry (the bootloader writes ABORTED for the pending one).
 *   A running app never answers 0x0A (app_control.h parses it as no app-control opcode), so a
 *   host sends it only after discovery said "updater".
 *
 * Unit serial query (answered by the PARKED updater's integration layer like INFO, never by
 * can_update_handle_frame; a running app ignores it and reads the record itself,
 * serial_record.h):
 *     0x0B SERIAL         request {0x0B, 0xFF x7}
 *     Reply = 5 frames: header {0x79, 0x0B, serial_len, 0x01 (protocol version), 0xFF x4}, then
 *     the 32-byte serial field (4 frames), 0x00-padded past serial_len. No serial provisioned:
 *     the same reply with serial_len 0 and 32 zero bytes. Never changes the session phase.
 *     INFO's reply has the same layout with cmd 0x07 and the product name;
 *     can_update_encode_text_reply encodes both.
 *     An updater without SERIAL answers the unknown command {0x79, 0x0B, 0x05, 0x00, 0xFF x4},
 *     so a host treats anything but the full 5-frame reply with header byte3 == 0x01 as
 *     "serial unknown".
 *   SERIAL is never session activity: answering it must not refresh an idle timeout, a
 *   last-frame timestamp or a stay-in-updater timer, or a master polling serials could hold a
 *   stranded session open. (This engine keeps no clock; an integration layer that does must
 *   leave it alone for 0x0B.)
 *   A device may stay silent to SERIAL while a transfer is in flight, so the 5-frame reply can
 *   neither delay nor crowd out a DATA window; the host reads the silence as "serial unknown"
 *   and asks again later. The rule needs a clock, so it is the integration layer's: the
 *   ESP32-S3 updater is silent for 2 s after each DATA frame and after the ERASE ACK, in
 *   whatever phase, and answers at any other time. An abandoned transfer therefore silences
 *   SERIAL for 2 s, not until the next HELLO.
 *   That protection is SERIAL's only. INFO keeps answering in every phase, also between DATA
 *   frames, on purpose: existing hosts depend on it. So do not scan or query a bus while
 *   another master is flashing on it: a query on a command ID that master is streaming DATA on
 *   collides with its frames (same ID, different data: bit errors), and an INFO reply can crowd
 *   out DATA; both end in window rewinds.
 *
 * Session restart: HELLO is additionally accepted in ANY phase and resets the
 * session (documented deviation for host-retry robustness; every other
 * command is strictly ordered and NAKs err 0x05 out of order).
 *
 * Fail-safe (power loss at any instant) — the HAL contract below guarantees
 * the slot being written is never selected for boot before GO:
 *   during ERASE / DATA ..... slot partial, not selected for boot -> the
 *                             device comes back up in the updater
 *   after VERIFY, before GO . image accepted but not selected -> updater
 *   GO (slot_activate) ...... the target's atomic boot-selection write; the
 *                             new image boots only once it has completed
 * There is no state that bricks: the engine never writes the updater itself.
 */

#ifndef CAN_UPDATE_H
#define CAN_UPDATE_H

#include <stdbool.h>
#include <stdint.h>

#include "boot_config.h"  /* default CAN IDs (see the header comment) */

#ifdef __cplusplus
extern "C" {
#endif

/* -----------------------------------------------------------------------------
 * Protocol constants
 * ----------------------------------------------------------------------------- */
#define CAN_UPDATE_PROTOCOL_VERSION  0x01u

#define CAN_UPDATE_CMD_HELLO         0x01u
#define CAN_UPDATE_CMD_ERASE         0x02u
#define CAN_UPDATE_CMD_DATA          0x03u
#define CAN_UPDATE_CMD_SIZE          0x04u
#define CAN_UPDATE_CMD_VERIFY        0x05u
#define CAN_UPDATE_CMD_GO            0x06u
/* INFO is answered by the bootloader integration layer (main.c CAN service),
 * NOT by this engine: its reply is 5 frames, which the single-reply engine
 * cannot express. The constant is reserved here so main and the engine agree
 * on 0x07; if a frame with this command ever reaches the engine it falls
 * through to the default case and is NAKed as an unknown command. */
#define CAN_UPDATE_CMD_INFO          0x07u
/* App-control extension (see the header comment and app_control.h): answered
 * only by a running app. The engine NAKs both as unknown commands. */
#define CAN_UPDATE_CMD_APP_INFO      0x08u
#define CAN_UPDATE_CMD_ENTER_UPDATER 0x09u
/* Release extension: answered by the parked updater (this engine), ignored by apps. */
#define CAN_UPDATE_CMD_EXIT_UPDATER  0x0Au
/* Unit serial query: like INFO, answered by the integration layer with a 5-frame
 * reply. If a frame with this command ever reaches the engine it is NAKed as an
 * unknown command, session untouched. */
#define CAN_UPDATE_CMD_SERIAL        0x0Bu
#define CAN_UPDATE_APP_MARKER        0xA5u  /* byte3 of every app reply; the
                                               engine's NAK arg is 0x00 here */
#define CAN_UPDATE_ENTER_KEY         CAN_UPDATE_MAGIC  /* ENTER_UPDATER and
                                               EXIT_UPDATER bytes2..5: the same
                                               "enter CAN update" magic the
                                               RA4M1 app hands off */

#define CAN_UPDATE_REPLY_MARKER      0x79u  /* byte0 of every ACK/NAK          */
#define CAN_UPDATE_OK                0x00u  /* byte2 of an ACK                 */
#define CAN_UPDATE_ERR_SEQ           0x01u  /* unexpected seq; arg = expected  */
#define CAN_UPDATE_ERR_FLASH         0x02u  /* program/erase/read-back failure */
#define CAN_UPDATE_ERR_CRC           0x03u  /* VERIFY CRC mismatch             */
#define CAN_UPDATE_ERR_SIZE          0x04u  /* SIZE zero or > slot size        */
#define CAN_UPDATE_ERR_STATE         0x05u  /* out-of-order/unknown/malformed  */
#define CAN_UPDATE_ERR_IMAGE         0x06u  /* CRC ok, but the target rejected
                                               the image (ESP32: esp_ota_end
                                               format/chip/SHA-256 checks)     */
#define CAN_UPDATE_ERR_NO_APP        0x07u  /* EXIT_UPDATER: otadata selects no
                                               bootable app; stays parked      */
#define CAN_UPDATE_EXIT_NAK_ARG      0x0Au  /* arg of every EXIT_UPDATER NAK from a
                                               v1.4.0+ updater; a legacy updater's
                                               unknown-command NAK has arg 0x00 */

/* INFO / SERIAL reply (can_update_encode_text_reply): one header frame, then
 * the text field, 8 bytes per frame. */
#define CAN_UPDATE_TEXT_FIELD_SIZE   32u
#define CAN_UPDATE_TEXT_PAD_BYTE     0x00u  /* text field past text_len        */
#define CAN_UPDATE_TEXT_REPLY_FRAMES (1u + CAN_UPDATE_TEXT_FIELD_SIZE / 8u)
#define CAN_UPDATE_TEXT_REPLY_SIZE   (CAN_UPDATE_TEXT_REPLY_FRAMES * 8u)

#define CAN_UPDATE_DATA_BYTES_PER_FRAME 6u
#define CAN_UPDATE_FILL_BYTE            0xFFu
#define CAN_UPDATE_WINDOW_SIZE          2048u  /* image bytes per DATA window;
                                                  frozen protocol constant    */

/* -----------------------------------------------------------------------------
 * Slot HAL seam — the only way the engine reaches hardware
 * -----------------------------------------------------------------------------
 * Offsets are relative to the start of the update slot. The contract every
 * implementation keeps (it is what makes the fail-safe table hold): the slot
 * written here is never the one selected for boot (ESP32: otadata) until
 * slot_activate has returned true.
 */
typedef struct {
    /* Bytes the slot can hold: announced in the HELLO ACK, bounds SIZE. */
    uint32_t slot_size;

    /* ERASE: start a fresh write session on the slot, abandoning any earlier
     * one. May defer the physical erase into slot_program. */
    bool (*slot_erase)(void);

    /* Write `len` bytes (one window, <= CAN_UPDATE_WINDOW_SIZE) at `offset`.
     * The engine calls it in ascending window order and retries the same
     * offset after a failure. The implementation pads to its flash write unit
     * itself, performs write + read-back verify, and returns false on any
     * failure (including a retry it cannot honour). */
    bool (*slot_program)(uint32_t offset, const uint8_t *data, uint32_t len);

    /* Read `len` bytes back from `offset` (VERIFY CRCs the slot through it). */
    bool (*slot_read)(uint32_t offset, uint8_t *buf, uint32_t len);

    /* VERIFY, once the CRC matched: the target's own acceptance of the image
     * (format / signature checks). false -> NAK CAN_UPDATE_ERR_IMAGE. */
    bool (*slot_commit)(void);

    /* GO: make the verified slot the boot image. false -> NAK
     * CAN_UPDATE_ERR_FLASH and the device stays in the updater. */
    bool (*slot_activate)(void);

    /* EXIT_UPDATER: true when the target's boot selection (ESP32: otadata, after the
     * bootloader's PENDING_VERIFY -> ABORTED rule) names an app it can start. Conservative:
     * only the selected slot is considered. NULL counts as false. */
    bool (*app_bootable)(void);

    /* EXIT_UPDATER, once an app is bootable: clear the recovery counters so the coming restart
     * is not counted. false -> NAK CAN_UPDATE_ERR_FLASH, stays parked. NULL skips the step. */
    bool (*exit_prepare)(void);

    /* EXIT_UPDATER, once accepted: close any open write session (ESP32: esp_ota_abort).
     * NULL skips the step. */
    void (*slot_abort)(void);
} can_update_hal_t;

/* -----------------------------------------------------------------------------
 * Engine state — statically allocatable, no heap
 * ----------------------------------------------------------------------------- */
typedef enum {
    CAN_UPDATE_PHASE_IDLE = 0,     /* awaiting HELLO                           */
    CAN_UPDATE_PHASE_GREETED,      /* awaiting SIZE                            */
    CAN_UPDATE_PHASE_SIZED,        /* awaiting ERASE                           */
    CAN_UPDATE_PHASE_TRANSFER,     /* awaiting DATA                            */
    CAN_UPDATE_PHASE_TRANSFERRED,  /* all image bytes programmed; await VERIFY */
    CAN_UPDATE_PHASE_VERIFIED,     /* CRC + slot_commit passed; awaiting GO    */
} can_update_phase_t;

typedef enum {
    CAN_UPDATE_ACTION_NONE = 0,
    CAN_UPDATE_ACTION_RESET,       /* GO accepted, slot activated: the caller
                                      performs the reset                      */
    CAN_UPDATE_ACTION_EXIT,        /* EXIT_UPDATER accepted and ACKed: the caller
                                      restarts without touching otadata       */
} can_update_action_t;

typedef struct {
    const can_update_hal_t *hal;
    uint32_t cmd_id;               /* host -> boot ID this engine answers      */
    can_update_phase_t phase;
    bool     activated;            /* GO has activated a slot: EXIT_UPDATER refused */
    uint32_t image_size;           /* from SIZE                                */
    uint32_t bytes_received;       /* image bytes accepted so far              */
    uint32_t block_index;          /* next/current window                      */
    uint32_t block_fill;           /* bytes buffered for the current window    */
    uint8_t  expected_seq;         /* seq of the next DATA frame               */
    uint8_t  window_start_seq;     /* first seq of the current window          */
    uint8_t  block_buf[CAN_UPDATE_WINDOW_SIZE];  /* window; VERIFY read buffer */
} can_update_state_t;

/* -----------------------------------------------------------------------------
 * Public API
 * ----------------------------------------------------------------------------- */
void can_update_init(can_update_state_t *st, const can_update_hal_t *hal,
                     uint32_t cmd_id);

/**
 * Feed one received CAN frame to the engine.
 *
 * @param st          Engine state.
 * @param id          Received CAN ID; frames not addressed to the engine's
 *                    configured cmd_id (see can_update_init) are silently
 *                    ignored.
 * @param dlc         Received DLC; protocol frames must be DLC 8.
 * @param data        8 payload bytes.
 * @param reply_data  Out: 8-byte reply payload for CAN_ID_BOOT_TO_HOST.
 * @param out_action  Out: CAN_UPDATE_ACTION_RESET after an accepted GO (the
 *                    slot is already activated; the caller only resets), or
 *                    CAN_UPDATE_ACTION_EXIT after an accepted EXIT_UPDATER (the
 *                    caller sends the ACK first, then restarts).
 * @return true when reply_data holds a reply to transmit; false otherwise.
 */
bool can_update_handle_frame(can_update_state_t *st, uint32_t id, uint8_t dlc,
                             const uint8_t data[8], uint8_t reply_data[8],
                             can_update_action_t *out_action);

/**
 * Encode the 5-frame reply to a text query (INFO or SERIAL). This is the
 * wire layout every bootloader variant and every host shares:
 *
 *   reply[0..7]   header frame {CAN_UPDATE_REPLY_MARKER, cmd, text_len,
 *                 CAN_UPDATE_PROTOCOL_VERSION, 0xFF, 0xFF, 0xFF, 0xFF}
 *   reply[8..39]  the text field; frame n (1..4) is reply[8n .. 8n + 7]:
 *                 text_len bytes of text, then CAN_UPDATE_TEXT_PAD_BYTE
 *
 * Pure: no session state, no hardware. The caller sends the
 * CAN_UPDATE_TEXT_REPLY_FRAMES frames in order on the reply ID, and decides
 * whether to answer at all.
 *
 * @param cmd       The query being answered, echoed in the header
 *                  (CAN_UPDATE_CMD_INFO or CAN_UPDATE_CMD_SERIAL).
 * @param text      text_len bytes; not read (may be NULL) when text_len is 0.
 * @param text_len  0..CAN_UPDATE_TEXT_FIELD_SIZE. A larger value is encoded as
 *                  0, "no text": fail closed, never a copy past the field.
 * @param reply     Out: CAN_UPDATE_TEXT_REPLY_SIZE bytes, all of them written.
 */
void can_update_encode_text_reply(uint8_t cmd, const uint8_t *text,
                                  uint8_t text_len,
                                  uint8_t reply[CAN_UPDATE_TEXT_REPLY_SIZE]);

#ifdef __cplusplus
}
#endif

#endif /* CAN_UPDATE_H */
