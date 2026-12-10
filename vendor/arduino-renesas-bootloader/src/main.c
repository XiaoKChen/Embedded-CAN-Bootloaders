/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2019 Ha Thach (tinyusb.org)
 * Copyright (c) 2023 Arduino SA
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 */

#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "bsp/board_api.h"
#include "tusb.h"
#include "bsp_api.h"
#ifdef LED_FADE_PWM_CHANNEL
#include "r_gpt.h"
#endif

#include "flash.h"
#include "can_diag.h"  /* no-op hooks unless CAN_LOADER && CAN_DIAG */

#ifdef CAN_LOADER
/* Flash-over-CAN update path (UNO R4 Minima): pure-logic engine + validation
 * from the repo's /src tree, polled CAN0 driver on D4/D5. See
 * docs/research/r4-minima-can-bootloader.md and src/boot/memory_map.h. */
#include "boot/can_update.h"
#include "boot/crc32.h"
#include "boot/dfu_config.h"  /* DFU_CONFIG_STR_MAX; dfu_config_parse (INFO)   */
#include "boot/image_validate.h"
#include "boot/serial_record.h"  /* serial_record_parse (unit serial latch)    */
#include "drivers/can_polled.h"

static bool can_initialized = false;
static uint32_t can_reinit_ms;  /* last CAN drop or init attempt (board_millis) */

/* CAN0 is unusable until can_polled_init() succeeds again. The parked loop's
 * next init waits CAN_REINIT_INTERVAL_MS from this drop: the driver has just
 * run (and failed) its own forced re-init. */
static void can_mark_down(void)
{
  can_initialized = false;
  can_reinit_ms = board_millis();
}
#endif

/* Flash program source of the DFU download: one whole code flash block
 * (PROGRAM_BLOCK_SIZE), aligned to the 8 B write unit. */
_Alignas(8) uint8_t aucbuffer[PROGRAM_BLOCK_SIZE];
#ifndef CAN_LOADER
uint16_t auclen = 0;
uint16_t auc_block_num = 0;
#endif

/* Only called for data-flash background operations (data_flash_bgo below is
 * false), so the CAN_LOADER build, whose DFU session tracks its own length,
 * keeps it a no-op. */
void bgo_callback(flash_callback_args_t *p_args)
{
#ifdef CAN_LOADER
  (void) p_args;
#else
  if (p_args->event == FLASH_EVENT_WRITE_COMPLETE && auclen > 0) {
    tud_dfu_finish_flashing(DFU_STATUS_OK);
    auclen = 0;
  }
#endif
}

void flash_ready_interrupt_handler();
void flash_error_interrupt_handler();

flash_instance_ctrl_t g_flash_ctrl;
const flash_cfg_t g_flash_cfg =
{ .data_flash_bgo = false, .p_callback = bgo_callback, .p_context = NULL,
  .irq = 7,
  .err_irq = 8,
  .err_ipl = (2),
  .ipl = (2),
};

/* Instance structure to use this module. No .p_api: every caller uses the
 * R_FLASH_* functions directly, and the API table would keep the whole driver
 * (ID code, access window, startup-area swap, ...) linked into the 16 KB
 * region. */
const flash_instance_t g_flash ={ .p_ctrl = &g_flash_ctrl, .p_cfg = &g_flash_cfg };

//--------------------------------------------------------------------+
// MACRO CONSTANT TYPEDEF PROTYPES
//--------------------------------------------------------------------+

/* Blink pattern
 * - 250 ms  : device not mounted
 * - 1000 ms : device mounted
 * - 2500 ms : device is suspended
 */
enum  {
  BLINK_NOT_MOUNTED = 250,
  BLINK_MOUNTED = 1000,
  BLINK_SUSPENDED = 2500,
};

static uint32_t blink_interval_ms = BLINK_NOT_MOUNTED;

/* Set by tud_dfu_detach_cb (inside tud_task); the main loop drains USB for
 * DFU_DETACH_DRAIN_MS and resets, so tud_task is never re-entered. */
static bool dfu_detach_requested;
#define DFU_DETACH_DRAIN_MS 100u

void led_blinking_task(void);
void set_double_tap_data(uint32_t data);

/* Jump sequence per rules/bootloader.md: IRQs off first, then deinit every
 * peripheral the bootloader touched, stop SysTick and clear its pending bit,
 * disable and clear every NVIC interrupt, then VTOR, CONTROL, MSP and the
 * reset vector. The application re-enables IRQs itself. */
void boot5(uint32_t address) {
  __disable_irq();

#ifdef CAN_LOADER
  /* No current caller reaches here with CAN up; kept self-contained. */
  if (can_initialized) {
    can_polled_deinit();
    can_initialized = false;
  }
#endif

  R_SYSTEM->PRCR = (uint16_t) BSP_PRV_PRCR_PRC1_UNLOCK;
  R_BSP_MODULE_STOP(FSP_IP_USBFS, 0);
  R_BSP_MODULE_STOP(FSP_IP_USBHS, 0);
  R_SYSTEM->PRCR = (uint16_t) BSP_PRV_PRCR_LOCK;

    /* Disable MSP monitoring. */
#if BSP_FEATURE_TZ_HAS_TRUSTZONE
    __set_MSPLIM(0);
#else
    R_MPU_SPMON->SP[0].CTL = 0;
#endif

  SysTick->CTRL = 0;
  SysTick->LOAD = 0;
  SysTick->VAL  = 0;
  SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
  for (uint32_t i = 0; i < sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0]); i++) {
    NVIC->ICER[i] = 0xFFFFFFFFu;
    NVIC->ICPR[i] = 0xFFFFFFFFu;
  }
  __DSB();
  __ISB();

  SCB->VTOR = address;
  __DSB();
  __ISB();

  /* Both vector words go into registers before MSP moves: nothing may use
   * the old stack after that. CONTROL = 0 selects MSP in privileged thread
   * mode and clears FPCA (no lazy FP context carried into the app). MSP and
   * the branch are one asm block, so the compiler cannot spill to the stack
   * between them. */
  uint32_t app_sp    = *(const volatile uint32_t *) address;
  uint32_t app_entry = *(const volatile uint32_t *) (address + 4u);
  __set_CONTROL(0);
  __ISB();
  __asm volatile ("msr msp, %0\n"
                  "bx  %1\n"
                  : : "r" (app_sp), "r" (app_entry) : "memory");
  __builtin_unreachable();
}

#if defined(RENESAS_CORTEX_M23)
#define BOOT_DOUBLE_TAP_DATA              (*((volatile uint32_t *)0x20007FF0))
#else
#define BOOT_DOUBLE_TAP_DATA              (*((volatile uint32_t *) &R_SYSTEM->VBTBKR[0]))
#endif
#define DOUBLE_TAP_MAGIC                  0x07738135

#ifdef CAN_LOADER
/* CAN-update request handoff: the word at VBTBKR[4..7] (VBTBKR is a byte
 * array; VBTBKR[0..3] stays the stock DFU double-tap word). Written by the
 * application before reset, cleared here on entry; PRC1 unlock required,
 * exactly as for BOOT_DOUBLE_TAP_DATA. */
/* VBTBKR is a byte array; bytes 4..7 form a naturally aligned word (the
 * uintptr_t round-trip keeps -Wcast-align quiet about it). */
#define CAN_UPDATE_REQUEST_DATA           (*((volatile uint32_t *) (uintptr_t) &R_SYSTEM->VBTBKR[4]))

_Static_assert(SKETCH_FLASH_OFFSET == APP_BASE,
               "memory_map.h APP_BASE must match the stock SKETCH_FLASH_OFFSET");

/* drivers/can_polled.c derives its bit timing from PCLKB = 24 MHz and its
 * timeouts from ICLK = 48 MHz (can_polled.h): pin the BSP clock tree. */
_Static_assert(BSP_CFG_CLOCK_SOURCE == BSP_CLOCKS_SOURCE_CLOCK_HOCO && BSP_HOCO_HZ == 48000000,
               "CAN driver assumes the 48 MHz HOCO as the system clock");
_Static_assert(BSP_CFG_ICLK_DIV == BSP_CLOCKS_SYS_CLOCK_DIV_1 &&
               BSP_CFG_PCLKB_DIV == BSP_CLOCKS_SYS_CLOCK_DIV_2,
               "CAN driver assumes ICLK = 48 MHz and PCLKB = 24 MHz");

static void set_can_update_request(uint32_t data)
{
  R_SYSTEM->PRCR = (uint16_t) BSP_PRV_PRCR_PRC1_UNLOCK;
  CAN_UPDATE_REQUEST_DATA = data;
  R_SYSTEM->PRCR = (uint16_t) BSP_PRV_PRCR_LOCK;
}

/* ---- Data-flash read gate ----------------------------------------------
 * Target-specific (RA4M1 flash, FSP r_flash_lp MF3): loads from the data
 * flash window (0x4010_0000; the bootloader reads only its last 1 KB block,
 * which holds the DFU config block at DFU_CONFIG_ADDR and the unit serial
 * record at SERIAL_RECORD_ADDR) are legal only when
 * DFLCTL.DFLEN = 1 and tDSTOP (~6 us; FSP FLASH_LP_WAIT_TDSTOP) has elapsed
 * after the 0->1 edge, and the FACI is in read mode. Violating that returns
 * garbage at best and bus-faults at worst — and this image's BusFault/
 * HardFault handlers are FSP's Default_Handler -> __BKPT(0), which locks the
 * core up with no debugger attached: a dead board until the next reset pin /
 * power cycle.
 *
 * R_FLASH_LP_Open() normally enables DFLEN and waits tDSTOP, BUT
 *   (a) it SKIPS the settle when DFLCTL already reads 1 (state that can
 *       survive the application's NVIC_SystemReset() on the magic-handoff
 *       entry — unlike the pin reset of the double-tap entry), and
 *   (b) it can fail before touching DFLEN at all (FCLK gate) or after
 *       entering data-flash P/E mode (P/E-exit timeout on a FACI left dirty
 *       by the application), and R_FLASH_LP_Reset() is then a silent no-op
 *       (FSP param check: not-open).
 * So the only PROOF of readability is Open and Reset both returning
 * FSP_SUCCESS, plus an unconditional re-assert + settle that does not depend
 * on FSP's skip-if-already-1 shortcut. dfu_config_readable latches that
 * proof; nothing reads that block (config block or unit serial record) while
 * it is false — the compiled default IDs / empty INFO name / no unit serial
 * are used instead (fail-safe: the board always keeps serving CAN, never a
 * dead board). */
#define DATA_FLASH_TDSTOP_SETTLE_US  6u

bool dfu_config_readable = false;  /* declared in flash.h for usb_descriptors.c */

/* The unit serial, read from its record ONCE per run, right after the gate
 * above is established (unit_serial_latch). CAN SERIAL and USB string 3 are
 * both served from this RAM copy and never from data flash, so the identity
 * a board reports cannot change during a run: a failed erase or program
 * closes the gate, and a host retrying with `dfu-util -S <serial>` must
 * still find the board. unit_serial_len 0 = no serial (no valid record,
 * unproven window, or a build without DFU_CUSTOM_NAME). Declared in flash.h
 * for usb_descriptors.c. */
uint8_t unit_serial_len = 0;
uint8_t unit_serial[SERIAL_RECORD_STR_MAX];

static BOOT_LOW_FLASH bool flash_lp_open_df_read_ready(void)
{
#ifdef CAN_DIAG
  /* Same calls/short-circuits as stock, with the fsp_err_t values latched
   * for the stage-1 marker frame (can_diag.c). */
  can_diag_open_err = (uint16_t) R_FLASH_LP_Open(g_flash.p_ctrl, g_flash.p_cfg);
  if (can_diag_open_err != (uint16_t) FSP_SUCCESS) {
    return false;
  }
  can_diag_reset_err = (uint16_t) R_FLASH_LP_Reset(g_flash.p_ctrl);
  if (can_diag_reset_err != (uint16_t) FSP_SUCCESS) {
    return false;
  }
#else
  if (R_FLASH_LP_Open(g_flash.p_ctrl, g_flash.p_cfg) != FSP_SUCCESS) {
    /* Driver down: every flash HAL op fails cleanly (FSP_ERR_NOT_OPEN). */
    return false;
  }
  if (R_FLASH_LP_Reset(g_flash.p_ctrl) != FSP_SUCCESS) {
    return false;
  }
#endif
  /* Open guarantees DFLEN = 1 on success; re-assert and settle anyway so the
   * read gate holds by local proof, not by FSP internals. Safe here: the
   * successful Reset above left the FACI in read mode. */
  R_FACI_LP->DFLCTL = 1U;
  R_BSP_SoftwareDelay(DATA_FLASH_TDSTOP_SETTLE_US, BSP_DELAY_UNITS_MICROSECONDS);
  return true;
}

/* Call once, right after dfu_config_readable is established. The record is
 * copied out of data flash in one read and validated in RAM, so the bytes
 * that passed serial_record_parse are the bytes kept. */
static void unit_serial_latch(void)
{
#ifdef DFU_CUSTOM_NAME
  if (!dfu_config_readable) {
    return;
  }
  uint8_t record[SERIAL_RECORD_SIZE];
  const char *serial = NULL;
  memcpy(record, (const void *) SERIAL_RECORD_ADDR, sizeof(record));
  unit_serial_len = serial_record_parse(record, &serial);
  if (unit_serial_len != 0) {
    memcpy(unit_serial, serial, unit_serial_len);
  }
#endif
}

/* ---- can_update engine flash HAL (r_flash_lp) --------------------------
 * Power-loss outcomes of every mutation here are enumerated in
 * src/boot/can_update.h; in short: the update-in-progress marker is in
 * place before the app slot is erased (update_start_plan decides what that
 * costs), and the image's vector unit and then the record are written last,
 * after the image's CRC has passed, so an interruption at any instant
 * leaves either the old app intact or the marker parking the device in this
 * bootloader (boot_decide). The bootloader's own 8 flash blocks
 * (0x0000-0x3FFF) are never touched. Shared with the USB DFU download. */

/* Both helpers close the data-flash read gate on any failure: a failed P/E
 * operation may leave the FACI in P/E mode, where reading the last
 * data-flash block (DFU config block, unit serial record) is not safe, so
 * INFO and the USB name strings fall back to their defaults until the next
 * reset re-proves the gate. The unit serial is not read again after startup
 * (unit_serial_latch), so SERIAL and the USB serial string keep reporting
 * it. */

/* The bootloader never erases or writes its own region (rules/bootloader.md):
 * both helpers refuse a range outside [APP_BASE, end of the metadata block)
 * before touching the flash driver. */
static bool flash_update_range_ok(uint32_t addr, uint32_t len)
{
  const uint32_t update_end = METADATA_ADDR + METADATA_BLOCK_SIZE;
  return addr >= APP_BASE && addr <= update_end && len <= update_end - addr;
}

/* One block per IRQ-off window, so USB stays serviceable between blocks. */
static bool flash_erase_block(uint32_t addr)
{
  if (!flash_update_range_ok(addr, FLASH_BLOCK_SIZE)) {
    return false;
  }
  __disable_irq();
  fsp_err_t err = R_FLASH_LP_Erase(g_flash.p_ctrl, addr, 1);
  __enable_irq();
  if (err != FSP_SUCCESS) {
    dfu_config_readable = false;
    return false;
  }
  return true;
}

static bool can_flash_program(uint32_t addr, const uint8_t *data, uint32_t len)
{
  if (!flash_update_range_ok(addr, len)) {
    return false;
  }
  __disable_irq();
  int err = R_FLASH_LP_Write(g_flash.p_ctrl, (uint32_t) data, addr, len);
  __enable_irq();
  /* Read-back verify: a failed verify is a failed write, never "probably
   * fine" (rules/bootloader.md). */
  if (err != FSP_SUCCESS || memcmp((const void *) addr, data, len) != 0) {
    dfu_config_readable = false;
    return false;
  }
  return true;
}

/* Leave the update-in-progress marker programmed and the record area blank.
 * Callers must not erase any app block unless this returns true: until then
 * a power loss still boots the old app, or parks. update_start_plan keeps
 * the marker of an interrupted update (erasing it would hand the partial
 * image to the SP-word fallback), and erases the APP_BASE block first when
 * the slot is not bootable, for the same reason. */
static bool flash_mark_update_pending(void)
{
  update_start_t plan = update_start_plan((const uint8_t *) FLASH_BASE);
  if (plan == UPDATE_START_MARKER_IN_PLACE) {
    return true;
  }
  /* The SP-word fallback reads only the first word: it must read erased
   * before the marker's block may be erased. */
  if (plan == UPDATE_START_ERASE_APP_THEN_METADATA &&
      (!flash_erase_block(APP_BASE) || *(const volatile uint32_t *) APP_BASE != 0xFFFFFFFFu)) {
    return false;
  }
  if (!flash_erase_block(METADATA_ADDR)) {
    return false;
  }
  /* Non-const so the source stays in RAM, like every other write here: code
   * flash is not readable while it is in P/E mode. */
  _Alignas(FLASH_WRITE_UNIT) uint32_t marker[2] = { IMAGE_PENDING_MAGIC,
                                                    (uint32_t) ~IMAGE_PENDING_MAGIC };
  return can_flash_program(METADATA_ADDR + IMAGE_PENDING_OFFSET,
                           (const uint8_t *) marker, sizeof(marker));
}

static bool can_flash_erase_app_and_metadata(void)
{
  if (!flash_mark_update_pending()) {
    return false;
  }
  for (uint32_t block = 0; block < (APP_SLOT_SIZE / FLASH_BLOCK_SIZE); block++) {
    if (!flash_erase_block(APP_BASE + block * FLASH_BLOCK_SIZE)) {
      return false;
    }
  }
  return true;
}

/* Flash owner latch between the two update transports of the parked loop:
 * the USB DFU download owns flash from block 0 until manifest, abort,
 * failure, unmount, the next (re)enumeration or its ownership timeout
 * (dfu_owns_flash); the CAN session owns it from SIZE until it
 * returns to IDLE/GREETED, its ownership timeout included
 * (can_update_owns_flash). Each side refuses to
 * start while the other owns it (DFU block 0 fails, CAN SIZE NAKs), and
 * CAN ERASE/DATA/VERIFY also NAK while DFU owns it, so their erases and
 * writes never interleave. A reset releases both. */
static bool dfu_owns_flash;
static uint32_t dfu_last_block_ms;  /* board_millis of the last accepted DFU block */
static uint32_t can_last_frame_ms;  /* board_millis of the last accepted CAN frame */

/* A transport that goes silent while it owns flash must not lock the other
 * out until a reset: after CAN_UPDATE_IDLE_TIMEOUT_MS without an accepted
 * frame (CAN) or block (DFU) its ownership ends. Nothing is erased; the
 * marker keeps the board parked until an update completes. */
static void flash_ownership_timeouts(void);

static bool can_flash_locked(void)
{
  return dfu_owns_flash;
}

static const can_update_hal_t can_hal = {
  .flash_erase_app_and_metadata = can_flash_erase_app_and_metadata,
  .flash_program                = can_flash_program,
  .flash_base                   = (const uint8_t *) 0,  /* code flash is mapped at 0 */
  .flash_locked                 = can_flash_locked,
};

static can_update_state_t can_state;

/* Effective per-device CAN update IDs. Default to the compiled constants; a
 * DFU_CUSTOM_NAME build reads the v2 config block (see can_load_ids) so several
 * parked boards can share one bus, each addressed on its own ID. The engine
 * matches RX frames on can_cmd_id (also the driver's RX filter) and every reply
 * / INFO frame goes out on can_reply_id. */
static uint32_t can_cmd_id   = CAN_ID_HOST_TO_BOOT;
static uint32_t can_reply_id = CAN_ID_BOOT_TO_HOST;

/* Load the per-device CAN IDs from the DFU config block at DFU_CONFIG_ADDR.
 * Reads only when dfu_config_readable proved the data-flash window readable
 * (see flash_lp_open_df_read_ready); an unproven window, an absent/invalid/v1
 * block or an out-of-range ID field leaves the compiled defaults
 * (dfu_config_can_ids fills them in). A build without DFU_CUSTOM_NAME has no
 * config parser, so it keeps the defaults. */
static void can_load_ids(void)
{
#ifdef DFU_CUSTOM_NAME
  if (!dfu_config_readable) {
    return;  /* data flash unproven: keep the compiled default IDs */
  }
  uint16_t cmd_id;
  uint16_t reply_id;
  dfu_config_can_ids((const uint8_t *) DFU_CONFIG_ADDR, &cmd_id, &reply_id);
  can_cmd_id   = cmd_id;
  can_reply_id = reply_id;
#endif
}

/* Replies are best effort (the host retries). A failed bus-off recovery marks
 * CAN down: CAN update mode then resets, the parked loop re-inits it. */
static void can_send_reply(const uint8_t frame[8])
{
  if (can_polled_send(can_reply_id, 8, frame) == CAN_POLLED_RECOVERY_FAILED) {
    can_mark_down();
  }
}

/* Every exit from a CAN service path re-runs the boot decision. */
static void can_deinit_and_reset(void)
{
  can_polled_deinit();  /* deinit every peripheral this path touched */
  NVIC_SystemReset();
}

/* INFO (host CMD 0x07) and SERIAL (host CMD 0x0B), the two text queries:
 * report the device's USB product name / its unit serial text so a host can
 * identify a board parked in the bootloader. Answered here, not in the update
 * engine, because the reply is 5 frames (the engine emits one per frame);
 * the frames themselves are encoded by can_update_encode_text_reply
 * (src/boot/can_update.h, the frozen wire layout, host-tested). One reply
 * path for both: only the echoed command and the text differ.
 *
 * Text source:
 *   INFO    dfu_config_parse's product name, from the v1 (76 B) or v2 (80 B)
 *           config block at DFU_CONFIG_ADDR in data flash, read only while
 *           dfu_config_readable holds (see flash_lp_open_df_read_ready);
 *   SERIAL  the RAM copy latched at startup (unit_serial_latch), never data
 *           flash. The two are independent: either may be present without
 *           the other.
 * No such text (unproven window, absent/invalid block or record) ->
 * text_len = 0 and all 32 text bytes 0x00; SERIAL is still answered then, so
 * a host can tell "no serial" from a bootloader without the command. A build
 * without DFU_CUSTOM_NAME has neither parser, so it reports text_len = 0.
 * Whether SERIAL is answered at all, and what counts as session activity, is
 * can_service_once's decision. */
_Static_assert(DFU_CONFIG_STR_MAX <= CAN_UPDATE_TEXT_FIELD_SIZE &&
               SERIAL_RECORD_STR_MAX <= CAN_UPDATE_TEXT_FIELD_SIZE,
               "the INFO and SERIAL texts must fit the reply's text field");

static void can_service_text_query(uint8_t cmd)
{
  const uint8_t *text = NULL;
  uint8_t text_len = 0;

  if (cmd == CAN_UPDATE_CMD_SERIAL) {
    text = unit_serial;
    text_len = unit_serial_len;
  }
#ifdef DFU_CUSTOM_NAME
  else if (dfu_config_readable) {
    const char *mfr;
    const char *prod;
    uint8_t mfr_len;
    uint8_t prod_len;
    if (dfu_config_parse((const uint8_t *) DFU_CONFIG_ADDR,
                         &mfr, &mfr_len, &prod, &prod_len) == DFU_CFG_OK) {
      text = (const uint8_t *) prod;
      text_len = prod_len;
    }
  }
#endif

  uint8_t reply[CAN_UPDATE_TEXT_REPLY_SIZE];
  can_update_encode_text_reply(cmd, text, text_len, reply);
  for (uint32_t off = 0; off < sizeof(reply); off += 8u) {
    can_send_reply(&reply[off]);
  }
}

/* Poll one frame through the update engine, transmit its reply, and perform
 * the GO reset. Shared by the CAN-only mode and the combined DFU+CAN loop.
 * Returns true once an accepted update-protocol frame has been handled
 * (can_update_accepts_frame: can_cmd_id, DLC 8, command byte HELLO..INFO or
 * SERIAL, 0xFF padding), except INFO while the session is IDLE and SERIAL
 * in every phase. The callers restart their timers on true only: the
 * CAN-only mode's idle timeout, and the parked loop's flash-ownership
 * timeout (can_last_frame_ms). Provisioned boards share can_cmd_id with
 * their app's request ID, so the master's periodic app polls (ISO-TP) land
 * here too: they get no reply and must not keep a stranded board in CAN-only
 * mode. Neither may a host that only scans with INFO/SERIAL. */
static bool can_service_once(void)
{
  /* Zero-init: out-params are written by the callees before use, but gcc
   * cannot always prove it under LTO, and -Werror=maybe-uninitialized would
   * trip. */
  uint32_t id = 0;
  uint8_t dlc = 0;
  uint8_t data[8] = {0};
  uint8_t reply[8] = {0};
  can_update_action_t action = CAN_UPDATE_ACTION_NONE;

  can_polled_status_t status = can_polled_receive(&id, &dlc, data);
  if (status == CAN_POLLED_RECOVERY_FAILED) {
    can_mark_down();
  }
  if (status != CAN_POLLED_OK) {
    return false;  /* empty FIFO, bus-off (the controller recovers), or CAN down */
  }

  if (!can_update_accepts_frame(&can_state, id, dlc, data)) {
    return false;
  }

  /* INFO and SERIAL are intercepted before the update engine: their 5-frame
   * reply does not fit the engine's one-reply-per-frame contract. Each is
   * matched by its own opcode, so a command accepted in the future cannot
   * fall into a text reply by sitting next to them. Answering either does
   * not touch or advance the update session state. */
  if (data[0] == CAN_UPDATE_CMD_INFO) {
    can_service_text_query(CAN_UPDATE_CMD_INFO);
    return can_state.phase != CAN_UPDATE_PHASE_IDLE;  /* activity only inside a session */
  }
  if (data[0] == CAN_UPDATE_CMD_SERIAL) {
    /* Silent during a transfer: the five blocking sends would starve DATA
     * reception (the host sends a window without waiting), and the host
     * takes silence as "serial unknown". Never activity, in any phase: a
     * host that keeps asking for the serial must not hold a session, flash
     * ownership or CAN update mode open. */
    if (can_state.phase != CAN_UPDATE_PHASE_TRANSFER) {
      can_service_text_query(CAN_UPDATE_CMD_SERIAL);
    }
    return false;
  }

  if (can_update_handle_frame(&can_state, id, dlc, data, reply, &action)) {
    can_send_reply(reply);
  }
  if (action == CAN_UPDATE_ACTION_RESET) {
    can_deinit_and_reset();
  }
  return true;
}

#ifndef CAN_DIAG
/* ---- CAN transceiver rail power-up (production fix) ----------------------
 * Hardware-confirmed via the DIAG4 staircase (one boot, real bus): CAN0 TX
 * is dead on the magic-entry path — operate mode reached, TRMREQ set, TEC
 * frozen at 0, i.e. the engine never sees bus-idle — at every preamble step
 * UNTIL tud_init() + board_init_after_tusb() run, after which the first send
 * succeeds. Board-level dependency: the external CAN transceiver/level-
 * shifter path is powered from the RA4M1's on-chip USB regulator rail
 * (VCC_USB), so CRX0 never shows recessive until that regulator is on. The
 * DFU path always powers it; this CAN-only path never did — the original
 * "silent CAN update mode" bug.
 *
 * Replicate ONLY the power-relevant writes of the proven DFU bring-up, in
 * its order, without starting the USB stack:
 *   1. USBFS module-stop release, MSTPCRB b11 (rusb2_ra.h:84-91)
 *   2. SYSCFG.SCKE = 1 — USB clock supply, gates the other USBFS registers
 *      (dcd_rusb2.c:696-697)
 *   3. USBMC.VDCEN = 1 — USB LDO regulator ON (board_init_after_tusb,
 *      hw/bsp/ra/family.c:138; RA4M1 USBMC b7 "Regulator ON/OFF control")
 * then let the regulator soak before the first CAN access. Harmless on
 * boards without the dependency: the LDO merely energizes an unused VCC_USB
 * pad. Compiled OUT of CAN_DIAG builds — the staircase (can_diag.c) must
 * keep reproducing the unpowered-rail conditions it diagnosed. */
#define CAN_USB_RAIL_SCKE_TIMEOUT_LOOPS  1000u
#define CAN_USB_RAIL_SETTLE_MS           5u

static void can_xcvr_usb_rail_power_on(void)
{
  R_BSP_MODULE_START(FSP_IP_USBFS, 0);

  R_USB_FS0->SYSCFG |= R_USB_FS0_SYSCFG_SCKE_Msk;
  for (uint32_t i = 0; i < CAN_USB_RAIL_SCKE_TIMEOUT_LOOPS; i++) {
    if (R_USB_FS0->SYSCFG & R_USB_FS0_SYSCFG_SCKE_Msk) {
      break;
    }
  }
  /* An SCKE timeout falls through deliberately: worst case the VDCEN write
   * below is lost and the board parks serving CAN exactly as before this
   * fix — degraded, never dead. */

  R_USB_FS0->USBMC |= R_USB_FS0_USBMC_VDCEN_Msk;

  /* FSP and the HW manual give no VDCEN ramp figure; 5 ms is comfortably
   * above typical LDO start-up plus downstream rail charge. */
  R_BSP_SoftwareDelay(CAN_USB_RAIL_SETTLE_MS, BSP_DELAY_UNITS_MILLISECONDS);
}
#endif /* !CAN_DIAG */

/* CAN update mode (entered via the VBTBKR[4] magic): CAN-only loop; it exits
 * through the GO reset above, an external reset, or (production build) a
 * reset when the driver reports a failed bus-off recovery or after
 * CAN_UPDATE_IDLE_TIMEOUT_MS without an accepted update-protocol frame, so a
 * pulled wire never leaves the board deaf to USB: before
 * ERASE the old app boots again, after ERASE boot_decide's marker check
 * parks it in DFU + CAN. The timebase is board_millis(): board_init()
 * started SysTick (1 ms, tinyusb RA family.c) and enabled IRQs, the same
 * clock main()'s 500 ms double-tap window uses. Ticks lost in the IRQ-off
 * flash windows only lengthen the timeout, and the timer restarts after
 * each handled frame because ERASE blocks this loop for seconds.
 *
 * This entry always follows the application's NVIC_SystemReset(), so the
 * flash open runs against whatever FACI/data-flash state survived that
 * software reset — the
 * gated helper (never a raw data-flash read) is what keeps a dirty
 * entry state from bus-faulting into a locked-up board. If the open fails,
 * the board still parks and serves CAN on the compiled default IDs, with no
 * unit serial. */
static void run_can_update_mode(void)
{
#ifdef CAN_DIAG
  /* Stage 0 of the bench markers (can_diag.c): CAN up on the default IDs
   * BEFORE any flash call. */
  can_initialized = can_diag_entry_bringup();
#else
  /* Power the CAN transceiver rail (USB LDO) BEFORE any CAN register access
   * — see can_xcvr_usb_rail_power_on above for the board-level dependency. */
  can_xcvr_usb_rail_power_on();
#endif

  dfu_config_readable = flash_lp_open_df_read_ready();
  unit_serial_latch();

  can_load_ids();  /* per-device IDs from the v2 config block (or defaults) */
  can_update_init(&can_state, &can_hal, can_cmd_id);
#ifdef CAN_DIAG
  /* Stages 1-3, then serve CAN with a heartbeat. A diag board never resets
   * off the bench, also when CAN init failed: every init failure leaves the
   * module clocked, so the register polls stay safe. */
  can_initialized = can_diag_entry_report(dfu_config_readable, can_cmd_id,
                                          can_reply_id, can_initialized);
  while (1) {
    (void) can_service_once();
    can_diag_heartbeat(can_reply_id);
  }
#else
  if (can_polled_init(CAN_BITRATE_BPS, can_cmd_id) != CAN_POLLED_OK) {
    NVIC_SystemReset();  /* CAN unusable: reset into the normal boot path */
  }
  can_initialized = true;
  uint32_t last_frame_ms = board_millis();
  while (can_initialized &&
         (board_millis() - last_frame_ms) < CAN_UPDATE_IDLE_TIMEOUT_MS) {
    if (can_service_once()) {
      last_frame_ms = board_millis();
    }
  }
  can_deinit_and_reset();  /* idle timeout, or bus-off recovery failed */
#endif /* CAN_DIAG */
}
#endif /* CAN_LOADER */

/* Status LED. Boards whose Makefile defines LED_FADE_PWM_CHANNEL keep the
 * stock GPT-driven fade; without it (UNO R4 Minima) the LED is a plain GPIO
 * blinking at blink_interval_ms, which saves the GPT driver's ~360 B of the
 * 16 KB region. */
#ifdef LED_FADE_PWM_CHANNEL
#define USEC_PER_SEC	(1000000U)
#define PERIOD 			(USEC_PER_SEC / 50U)
#define FADESTEP		2000

const gpt_extended_cfg_t g_timer_extend = {
  .gtioca = { .output_enabled = LED_FADE_PWM_OUT_A ? true : false, .stop_level = GPT_PIN_LEVEL_LOW },
  .gtiocb = { .output_enabled = LED_FADE_PWM_OUT_B ? true : false, .stop_level = GPT_PIN_LEVEL_LOW },
};


const timer_cfg_t pwm_cfg = {
    .mode = TIMER_MODE_PWM,
    .period_counts = (uint32_t) 0x9896, .duty_cycle_counts = 0x4c4b,
    .source_div =	(timer_source_div_t) LED_TIMER_SOURCE_DIV, .channel = LED_FADE_PWM_CHANNEL, .p_callback = NULL,
    .p_context = NULL, .p_extend = &g_timer_extend, .cycle_end_ipl = (BSP_IRQ_DISABLED),
};


static gpt_instance_ctrl_t pwm_ctrl;
#endif /* LED_FADE_PWM_CHANNEL */
#include "r_ioport.h"

static const ioport_pin_cfg_t extra_pin_cfg[] = {
#ifdef BOSSA_LOADER
  { .pin = BOSSA_TX_PIN, .pin_cfg = (IOPORT_CFG_PERIPHERAL_PIN  | IOPORT_CFG_PULLUP_ENABLE | BOSSA_PERIPHERAL_FLAGS) },
  { .pin = BOSSA_RX_PIN, .pin_cfg = (IOPORT_CFG_PERIPHERAL_PIN  | IOPORT_CFG_PULLUP_ENABLE | BOSSA_PERIPHERAL_FLAGS) },
#endif
#ifdef LED_FADE_PWM_CHANNEL
  { .pin = LED_FADE_GPIO, .pin_cfg = IOPORT_CFG_PERIPHERAL_PIN | IOPORT_PERIPHERAL_GPT1 }
#else
  { .pin = LED_FADE_GPIO, .pin_cfg = IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW }
#endif
};

static const ioport_cfg_t pin_cfg = {
    .number_of_pins = sizeof(extra_pin_cfg) / sizeof(ioport_pin_cfg_t),
    .p_pin_cfg_data = extra_pin_cfg,
};
ioport_instance_ctrl_t port_ctrl;

#ifdef LED_FADE_PWM_CHANNEL
int pwm_channel = LED_FADE_PWM_OUT_A ? GPT_IO_PIN_GTIOCA : GPT_IO_PIN_GTIOCB;
#endif

/* ***
 * UNO R4 MINIMA AND C33 BOOTLOADER ** ONLY DFU **
 * *** */
__WEAK void run_bootloader() {
  // init device stack on configured roothub port
  tud_init(BOARD_TUD_RHPORT);
  if (board_init_after_tusb) {
    board_init_after_tusb();
  }

  can_diag_stair_probe(4);  /* + tud_init: the full DFU preamble has now run */
  can_diag_stair_end();     /* staircase boot: reset into the boot decision */

#ifdef CAN_LOADER
  /* Recovery/parked mode keeps BOTH transports alive (research §5.2): DFU
   * as stock, plus the CAN update engine polled from the same loop. */
  can_load_ids();  /* per-device IDs from the v2 config block (or defaults) */
  can_update_init(&can_state, &can_hal, can_cmd_id);
  can_initialized = (can_polled_init(CAN_BITRATE_BPS, can_cmd_id) == CAN_POLLED_OK);
  can_reinit_ms = board_millis();
#endif
  while (1)
  {
    tud_task(); // tinyusb device task
    led_blinking_task();
    if (dfu_detach_requested) {
      uint32_t start_ms = board_millis();
      while (board_millis() - start_ms < DFU_DETACH_DRAIN_MS) {
        tud_task();  /* complete the DFU_DETACH status stage */
      }
      NVIC_SystemReset();
    }
#ifdef CAN_LOADER
    if (can_initialized) {
      if (can_service_once()) {  /* parked: no idle reset, only the ownership timeout */
        can_last_frame_ms = board_millis();
      }
    } else if ((board_millis() - can_reinit_ms) >= CAN_REINIT_INTERVAL_MS) {
      can_reinit_ms = board_millis();  /* init failed, or bus-off recovery did */
      can_initialized = (can_polled_init(CAN_BITRATE_BPS, can_cmd_id) == CAN_POLLED_OK);
    }
    flash_ownership_timeouts();
#endif
  }
}

/*------------- MAIN -------------*/
int main(void)
{
  board_init();

  /* CAN_DIAG builds: once per power cycle, run the DIAG4 staircase along
   * the real preamble below (can_diag.c). */
  if (can_diag_stair_begin()) {
    goto bootloader;
  }

  // set magic for double tap
  if (BOOT_DOUBLE_TAP_DATA == DOUBLE_TAP_MAGIC) {
    set_double_tap_data(0);
    goto bootloader;
  }

#ifdef CAN_LOADER
  // application-requested CAN update mode (mirrors the DFU-detach handoff)
  if (CAN_UPDATE_REQUEST_DATA == CAN_UPDATE_MAGIC) {
    set_can_update_request(0);
    run_can_update_mode();  // never returns; exits via NVIC_SystemReset()
  }
#endif

  if (!R_SYSTEM->RSTSR0_b.PORF) {
	set_double_tap_data(DOUBLE_TAP_MAGIC);
  }
#if !defined(RENESAS_CORTEX_M23) /* no double tap support in Muxto */
#ifdef TURN_OFF_CHARGER_LED
  i2c_begin();
  i2c_write(0x8, 0x9C, (1 << 7));
  i2c_write(0x8, 0x9E, (1 << 5));
#endif
  while (board_millis() < 500) {
  }
#endif
	set_double_tap_data(0);

#ifdef CAN_LOADER
  /* Validate -> decide (rules/bootloader.md; pure logic in
   * src/boot/image_validate.h): a valid CRC record boots. A record failing
   * any check, or the update-in-progress marker without a valid record (an
   * interrupted CAN or DFU update), parks here with DFU + CAN. Only with
   * neither record nor marker does the stock SP-word check apply
   * (documented deviation, for images flashed by tools that write no
   * record, e.g. SWD). */
  int app_valid = (boot_decide((const uint8_t *) 0) == BOOT_DECISION_APP);
#else
  int app_valid = (((*(uint32_t *) SKETCH_FLASH_OFFSET) & 0xFF000000) == 0x20000000);
#endif

  if (app_valid) {
      boot5(SKETCH_FLASH_OFFSET);
  }

bootloader:

  can_diag_stair_probe(0);  /* bare: board_init only (DIAG3's E0 conditions) */

  R_IOPORT_Open(&port_ctrl, &pin_cfg);

  can_diag_stair_probe(1);  /* + IOPORT open */

#ifdef LED_FADE_PWM_CHANNEL
  R_GPT_Open(&pwm_ctrl, &pwm_cfg);
  R_GPT_PeriodSet(&pwm_ctrl, PERIOD);
  R_GPT_DutyCycleSet(&pwm_ctrl, 0, pwm_channel);
  R_GPT_Start(&pwm_ctrl);
#endif

  can_diag_stair_probe(2);  /* + GPT open/period/duty/start (no-op without the fade) */

#if BSP_FEATURE_FLASH_HP_VERSION
  R_FLASH_HP_Open(g_flash.p_ctrl, g_flash.p_cfg);
  R_FLASH_HP_Reset(g_flash.p_ctrl);
  R_FLASH_HP_StartUpAreaSelect(g_flash.p_ctrl, FLASH_STARTUP_AREA_BLOCK0, true);
#endif

#if BSP_FEATURE_FLASH_LP_VERSION
 #ifdef CAN_LOADER
  /* Same Open+Reset as stock, through the shared gate so the CAN service in
   * run_bootloader() only reads the config block, and the unit serial is
   * only latched, once the last data-flash block is provably readable. */
  dfu_config_readable = flash_lp_open_df_read_ready();
  unit_serial_latch();
 #else
  R_FLASH_LP_Open(g_flash.p_ctrl, g_flash.p_cfg);
  R_FLASH_LP_Reset(g_flash.p_ctrl);
 #endif
#endif

  can_diag_stair_probe(3);  /* + FLASH_LP open/reset (data-flash gate) */

  run_bootloader();

  return 0;
}


#ifdef DFU_LOADER

/* !!!
*
* UNO R4 MINIMA / C33 / OPTA ANALOG / OPTA DIGITAL ->  define this so that they have DFU callbacks
*
* UNO WIFI  does ** NOT ** define this so it avoids DFU callback
*
* !!! */
  

//--------------------------------------------------------------------+
// Device callbacks
//--------------------------------------------------------------------+

// Invoked when device is mounted
void tud_mount_cb(void)
{
  blink_interval_ms = BLINK_MOUNTED;
#ifdef CAN_LOADER
  /* Every (re)enumeration ends a download: tinyusb 0.17 does not call
   * tud_umount_cb on a bus reset, e.g. after a killed dfu-util with the
   * cable still in, so a mount is what reliably follows it. */
  dfu_owns_flash = false;
#endif
}

// Invoked when device is unmounted
void tud_umount_cb(void)
{
  blink_interval_ms = BLINK_NOT_MOUNTED;
#ifdef CAN_LOADER
  dfu_owns_flash = false;  /* a download cut off by unplug never completes */
#endif
}

// Invoked when usb bus is suspended
// remote_wakeup_en : if host allow us  to perform remote wakeup
// Within 7ms, device must draw an average of current less than 2.5 mA from bus
void tud_suspend_cb(bool remote_wakeup_en)
{
  (void) remote_wakeup_en;
  blink_interval_ms = BLINK_SUSPENDED;
}

// Invoked when usb bus is resumed
void tud_resume_cb(void)
{
  blink_interval_ms = BLINK_MOUNTED;
}

//--------------------------------------------------------------------+
// DFU callbacks
// Note: alt is used as the partition number, in order to support multiple partitions like FLASH, EEPROM, etc.
//--------------------------------------------------------------------+

// Invoked right before tud_dfu_download_cb() (state=DFU_DNBUSY) or tud_dfu_manifest_cb() (state=DFU_MANIFEST)
// Application return timeout in milliseconds (bwPollTimeout) for the next download/manifest operation.
// During this period, USB host won't try to communicate with us.
uint32_t tud_dfu_get_timeout_cb(uint8_t alt, uint8_t state)
{
  (void) alt;
  (void) state;
  return 0;
}

#ifdef CAN_LOADER
/* ---- USB DFU download into the app slot -----------------------------------
 * Only alt 0 (@CodeFlash) downloads: alt 1 is advertised as @DataFlash, but
 * the stock callbacks below would write the app slot for it, so here it
 * fails with errTARGET before any flash operation. Uploads read the app slot
 * on either alt. A session starts only at block 0, which takes the flash
 * owner latch and puts the update-in-progress marker in place
 * (flash_mark_update_pending) before any app byte changes. Blocks must then
 * arrive in order and full-size except the last: the descriptor's 64 B
 * transfer size (CFG_TUD_DFU_XFER_BUFSIZE) is the only one accepted
 * (dfu-util raises a smaller -t to 64 by itself), so dfu_received_len
 * alone says where every byte goes and aucbuffer fills to exactly one flash
 * block; nothing may reach METADATA_ADDR. A flash block is erased on its
 * first byte and programmed + read back when full; the APP_BASE block skips
 * its vector unit (SP + reset vector), which waits in dfu_vector_unit. The
 * manifest programs the buffered tail, then commits only if
 * image_check_staged passes (the running CRC of the bytes received equals
 * the CRC of the vector unit followed by flash, and the vectors are in
 * bounds): the vector unit first, then the record. Any failure ends the
 * session with a DFU error status and leaves the marker, so the board parks
 * until an update completes; the SP word stays erased until the commit. */
_Static_assert(PROGRAM_BLOCK_SIZE == FLASH_BLOCK_SIZE,
               "aucbuffer must hold exactly one code flash block");
_Static_assert(PROGRAM_BLOCK_SIZE % CFG_TUD_DFU_XFER_BUFSIZE == 0,
               "full-size DFU blocks must tile a flash block");

static uint32_t dfu_received_len;
static uint32_t dfu_received_crc;  /* crc32_ieee_update over the bytes received */
static _Alignas(FLASH_WRITE_UNIT) uint8_t dfu_vector_unit[IMAGE_VECTOR_UNIT_SIZE];

/* Program `len` buffered bytes of the block at block_addr. The APP_BASE
 * block leaves its vector unit erased and keeps it for dfu_commit_image. */
static bool dfu_program_block(uint32_t block_addr, uint32_t len)
{
  uint32_t skip = 0;
  if (block_addr == APP_BASE) {
    memcpy(dfu_vector_unit, aucbuffer, IMAGE_VECTOR_UNIT_SIZE);
    skip = IMAGE_VECTOR_UNIT_SIZE;
  }
  return len == skip || can_flash_program(block_addr + skip, &aucbuffer[skip], len - skip);
}

static void dfu_session_fail(uint8_t status)
{
  dfu_owns_flash = false;
  tud_dfu_finish_flashing(status);
}

// Invoked when received DFU_DNLOAD (wLength>0) following by DFU_GETSTATUS (state=DFU_DNBUSY) requests
void tud_dfu_download_cb(uint8_t alt, uint16_t block_num, uint8_t const* data, uint16_t length)
{
  if (alt != 0) {
    dfu_session_fail(DFU_STATUS_ERR_TARGET);
    return;
  }

  if (block_num == 0) {
    dfu_owns_flash = false;  /* block 0 always starts a new session */
    if (can_update_owns_flash(&can_state)) {
      dfu_session_fail(DFU_STATUS_ERR_WRITE);  /* a CAN session holds flash */
      return;
    }
    if (!flash_mark_update_pending()) {
      dfu_session_fail(DFU_STATUS_ERR_ERASE);  /* no marker yet: boots or parks as before */
      return;
    }
    dfu_received_len = 0;
    dfu_received_crc = 0;
    dfu_owns_flash = true;
  }

  uint32_t fill = dfu_received_len % PROGRAM_BLOCK_SIZE;
  if (!dfu_owns_flash ||
      dfu_received_len != (uint32_t) block_num * CFG_TUD_DFU_XFER_BUFSIZE ||
      fill + length > sizeof(aucbuffer) ||
      length > APP_SLOT_SIZE - dfu_received_len) {
    dfu_session_fail(DFU_STATUS_ERR_ADDRESS);  /* out of order, after a short block, or too large */
    return;
  }

  uint32_t block_addr = APP_BASE + dfu_received_len - fill;
  if (fill == 0 && !flash_erase_block(block_addr)) {
    dfu_session_fail(DFU_STATUS_ERR_ERASE);
    return;
  }
  memcpy(&aucbuffer[fill], data, length);
  dfu_received_len += length;
  dfu_received_crc = crc32_ieee_update(dfu_received_crc, data, length);
  dfu_last_block_ms = board_millis();
  if (fill + length == sizeof(aucbuffer) && !dfu_program_block(block_addr, sizeof(aucbuffer))) {
    dfu_session_fail(DFU_STATUS_ERR_WRITE);
    return;
  }
  tud_dfu_finish_flashing(DFU_STATUS_OK);
}

/* Program the buffered tail, check what flash holds, then commit: the
 * vector unit, then the record. */
static uint8_t dfu_commit_image(void)
{
  if (!dfu_owns_flash) {
    return DFU_STATUS_ERR_NOTDONE;  /* no download, or it already failed */
  }
  uint32_t fill = dfu_received_len % PROGRAM_BLOCK_SIZE;
  if (fill != 0) {
    uint32_t padded = (fill + FLASH_WRITE_UNIT - 1u) & ~(FLASH_WRITE_UNIT - 1u);
    memset(&aucbuffer[fill], 0xFF, padded - fill);
    if (!dfu_program_block(APP_BASE + dfu_received_len - fill, padded)) {
      return DFU_STATUS_ERR_WRITE;
    }
  }
  image_validate_result_t staged = image_check_staged(dfu_vector_unit, (const uint8_t *) APP_BASE,
                                                      dfu_received_len, dfu_received_crc);
  if (staged == IMAGE_ERR_PAYLOAD_CRC) {
    return DFU_STATUS_ERR_VERIFY;
  }
  if (staged != IMAGE_VALID) {
    return DFU_STATUS_ERR_FIRMWARE;
  }
  /* Power loss from here: marker set, no record -> parks (can_update.h). */
  if (!can_flash_program(APP_BASE, dfu_vector_unit, IMAGE_VECTOR_UNIT_SIZE)) {
    return DFU_STATUS_ERR_WRITE;
  }
  _Alignas(FLASH_WRITE_UNIT) uint8_t meta[IMAGE_META_SIZE];
  image_meta_encode(meta, dfu_received_len, dfu_received_crc);
  return can_flash_program(METADATA_ADDR, meta, sizeof(meta)) ? DFU_STATUS_OK
                                                               : DFU_STATUS_ERR_WRITE;
}

// Invoked when download process is complete, received DFU_DNLOAD (wLength=0) following by DFU_GETSTATUS (state=Manifest)
void tud_dfu_manifest_cb(uint8_t alt)
{
  (void) alt;
  uint8_t status = dfu_commit_image();
  dfu_owns_flash = false;
  /* No R_FLASH_LP_Close(): the descriptor is manifestation-tolerant, so the
   * board stays parked here, and later CAN or DFU updates need the driver. */
  tud_dfu_finish_flashing(status);
}

// Invoked when received DFU_UPLOAD request: reads stop at the end of the app slot
uint16_t tud_dfu_upload_cb(uint8_t alt, uint16_t block_num, uint8_t* data, uint16_t length)
{
  (void) alt;
  uint32_t offset = (uint32_t) block_num * length;
  if (offset >= APP_SLOT_SIZE) {
    return 0;
  }
  uint32_t count = (APP_SLOT_SIZE - offset < length) ? (APP_SLOT_SIZE - offset) : length;
  memcpy(data, (const uint8_t *) APP_BASE + offset, count);
  return (uint16_t) count;
}

// Invoked when the Host has terminated a download or upload transfer
void tud_dfu_abort_cb(uint8_t alt)
{
  (void) alt;
  dfu_owns_flash = false;  /* the marker stays: an unfinished download parks */
}

static void flash_ownership_timeouts(void)
{
  uint32_t now_ms = board_millis();
  if (can_update_owns_flash(&can_state) &&
      now_ms - can_last_frame_ms >= CAN_UPDATE_IDLE_TIMEOUT_MS) {
    can_update_end_session(&can_state);
  }
  if (dfu_owns_flash && now_ms - dfu_last_block_ms >= CAN_UPDATE_IDLE_TIMEOUT_MS) {
    dfu_owns_flash = false;
  }
}

#else /* stock callbacks */

#ifndef ZEPHYR_SKETCH_FLASH_OFFSET
#define ZEPHYR_SKETCH_FLASH_OFFSET SKETCH_FLASH_OFFSET
#endif
static uint32_t _offset;

#if BSP_FEATURE_FLASH_HP_VERSION
int flash_write_block() {
  return R_FLASH_HP_Write(g_flash.p_ctrl, (uint32_t)aucbuffer, _offset + ((auc_block_num * CFG_TUD_DFU_XFER_BUFSIZE)/sizeof(aucbuffer))*sizeof(aucbuffer) , auclen);
}
#endif

#if BSP_FEATURE_FLASH_LP_VERSION
int flash_write_block() {
  return R_FLASH_LP_Write(g_flash.p_ctrl, (uint32_t)aucbuffer, _offset + ((auc_block_num * CFG_TUD_DFU_XFER_BUFSIZE)/sizeof(aucbuffer))*sizeof(aucbuffer) , PROGRAM_BLOCK_SIZE);
}
#endif

// Invoked when received DFU_DNLOAD (wLength>0) following by DFU_GETSTATUS (state=DFU_DNBUSY) requests
// This callback could be returned before flashing op is complete (async).
// Once finished flashing, application must call tud_dfu_finish_flashing()
void tud_dfu_download_cb(uint8_t alt, uint16_t block_num, uint8_t const* data, uint16_t length)
{
  _offset = alt == 0 ? SKETCH_FLASH_OFFSET : ZEPHYR_SKETCH_FLASH_OFFSET;
  auc_block_num = block_num;

  //printf("\r\nReceived Alt %u BlockNum %u of length %u\r\n", alt, block_num, length);

  /* Bounds the stock path lacked (#40): a new download never inherits an
   * aborted one's buffered bytes, and blocks that do not tile aucbuffer
   * (e.g. a short block before the last) are refused before they overrun
   * it or touch flash. */
  if (block_num == 0) {
    auclen = 0;
  }
  if (auclen + length > sizeof(aucbuffer)) {
    tud_dfu_finish_flashing(DFU_STATUS_ERR_ADDRESS);
    return;
  }

  if ((_offset + (block_num * CFG_TUD_DFU_XFER_BUFSIZE)) % PROGRAM_BLOCK_SIZE == 0) {
    // erase block
    __disable_irq();
#if BSP_FEATURE_FLASH_HP_VERSION
    int err = R_FLASH_HP_Erase(g_flash.p_ctrl, _offset + (block_num * CFG_TUD_DFU_XFER_BUFSIZE), 1);
#endif
#if BSP_FEATURE_FLASH_LP_VERSION
    int err = R_FLASH_LP_Erase(g_flash.p_ctrl, _offset + (block_num * CFG_TUD_DFU_XFER_BUFSIZE), 1);
#endif
    __enable_irq();
  }
  memcpy(&aucbuffer[auclen], data, length);
  auclen += length;

  if (auclen == sizeof(aucbuffer)) {
    __disable_irq();
    flash_write_block();
    __enable_irq();
    auclen = 0;
  }

  tud_dfu_finish_flashing(DFU_STATUS_OK);

  // flashing op for download complete without error
}

// Invoked when download process is complete, received DFU_DNLOAD (wLength=0) following by DFU_GETSTATUS (state=Manifest)
// Application can do checksum, or actual flashing if buffered entire image previously.
// Once finished flashing, application must call tud_dfu_finish_flashing()
void tud_dfu_manifest_cb(uint8_t alt)
{
  (void) alt;
  //printf("Download completed, enter manifestation\r\n");

  __disable_irq();
  flash_write_block();
  __enable_irq();

  // flashing op for manifest is complete without error
  // Application can perform checksum, should it fail, use appropriate status such as errVERIFY.
  tud_dfu_finish_flashing(DFU_STATUS_OK);

  // Try booting the application
  // boot5(SKETCH_FLASH_OFFSET);
#if BSP_FEATURE_FLASH_HP_VERSION
    R_FLASH_HP_Close(g_flash.p_ctrl);
#endif
#if BSP_FEATURE_FLASH_LP_VERSION
    R_FLASH_LP_Close(g_flash.p_ctrl);
#endif
}

// Invoked when received DFU_UPLOAD request
// Application must populate data with up to length bytes and
// Return the number of written bytes. Reads stop at the end of code flash
// (the end of the app slot): past it they would bus-fault.
uint16_t tud_dfu_upload_cb(uint8_t alt, uint16_t block_num, uint8_t* data, uint16_t length)
{
  _offset = alt == 0 ? SKETCH_FLASH_OFFSET : ZEPHYR_SKETCH_FLASH_OFFSET;

  uint32_t addr = _offset + (uint32_t) block_num * length;
  if (addr >= BSP_ROM_SIZE_BYTES) {
    return 0;
  }
  uint32_t count = (BSP_ROM_SIZE_BYTES - addr < length) ? (BSP_ROM_SIZE_BYTES - addr) : length;
  memcpy(data, (const void *) addr, count);

  return (uint16_t) count;
}

// Invoked when the Host has terminated a download or upload transfer
void tud_dfu_abort_cb(uint8_t alt)
{
  (void) alt;
  //printf("Host aborted transfer\r\n");
  auclen = 0;  /* the next download starts from an empty buffer */
}
#endif /* CAN_LOADER */

// Invoked when a DFU_DETACH request is received. This runs inside
// tud_task(): the drain and reset wait for the main loop (run_bootloader).
void tud_dfu_detach_cb(void)
{
  dfu_detach_requested = true;
}

#endif

//--------------------------------------------------------------------+
// BLINKING TASK + Indicator pulse
//--------------------------------------------------------------------+

#ifdef LED_FADE_PWM_CHANNEL
void pulse_led()
{
	static uint32_t pulse_width;
	static uint8_t dir;

  R_GPT_DutyCycleSet(&pwm_ctrl, pulse_width, pwm_channel);

	if (dir) {
		if (pulse_width < FADESTEP) {
			dir = 0U;
			pulse_width = FADESTEP;
		} else {
			pulse_width -= FADESTEP;
		}
	} else {
		pulse_width += FADESTEP;

		if (pulse_width >= PERIOD) {
			dir = 1U;
			pulse_width = PERIOD;
		}
	}
}

void led_blinking_task(void)
{
  static uint32_t start_ms = 0;

  // Blink every interval ms
  if ( board_millis() - start_ms < 100) return;
  start_ms += 100;

  pulse_led();
}
#else
/* Toggle the LED every blink_interval_ms: 250 ms with no USB host (the usual
 * parked state on a CAN-only node), 1 s mounted, 2.5 s suspended. */
void led_blinking_task(void)
{
  static uint32_t start_ms;
  static bsp_io_level_t led_level = BSP_IO_LEVEL_LOW;

  if (board_millis() - start_ms < blink_interval_ms) return;
  start_ms = board_millis();

  led_level = (led_level == BSP_IO_LEVEL_LOW) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW;
  (void) R_IOPORT_PinWrite(&port_ctrl, LED_FADE_GPIO, led_level);
}
#endif /* LED_FADE_PWM_CHANNEL */

//--------------------------------------------------------------------+
// Double tap magic
//--------------------------------------------------------------------+
void set_double_tap_data(uint32_t data)
{
  R_SYSTEM->PRCR = (uint16_t) BSP_PRV_PRCR_PRC1_UNLOCK;
  BOOT_DOUBLE_TAP_DATA = data;
  R_SYSTEM->PRCR = (uint16_t) BSP_PRV_PRCR_LOCK;
}
