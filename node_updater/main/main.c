/**
 * @file    main.c
 * @brief   Board-profiled ESP32-S3 CAN updater: the shared `factory` app.
 *
 * The node's ESP-IDF 2nd-stage bootloader runs this app when no OTA app is selected: on a fresh
 * board, after an app called can_updater_client (which points the boot partition here), or when
 * every OTA app failed validation / was rolled back. Recovery counters also select factory
 * without changing otadata. Provisioned GPIO holds and I2C safe writes precede services and the
 * writes repeat every second while parked; cancfg also selects TWAI wiring and USB CDC identity
 * (names and, when provisioned, the unit serial), with a 1200-baud ROM-download exit.
 *
 * Owns:         The slot HAL of the shared pure-logic engine (src/boot/can_update.c) over the
 *               ESP-IDF OTA API, answering INFO and SERIAL (and SERIAL's quiet time after DATA),
 *               CAN IDs, board profile and unit serial record from `cancfg`, the updater's
 *               GPIO-driver HAL for i2c_bitbang and the 1 s safe-write cadence.
 * Not here:     The protocol itself and the INFO / SERIAL reply layout (can_update.h); the
 *               serial record layout
 *               (serial_record.h); the recovery-counter decision
 *               (node_updater/bootloader_components/main/boot.c); the I2C sequence
 *               (i2c_bitbang.h).
 * Invariants:   In all those cases the user wants the updater, so it always parks serving CAN
 *               Update Protocol v1 — the only exits are a completed update (GO), EXIT_UPDATER
 *               into an already bootable app, or a re-flash over USB/UART. The factory
 *               partition (this app) is never written by anything here.
 *               Safety holds always win: default TWAI fallback is skipped if either default
 *               pin is held LOW; no failed-link recovery may reconfigure a held pin or drop the
 *               I2C safe writes. The writes repeat every SAFE_WRITE_PERIOD_MS (the CAN wait is
 *               cut to the next one), each run bounded by I2C_BB_WORST_CASE_US, well inside the
 *               TWAI RX queue's buffering; their failure never stops the updater.
 * Depends on:   can_link.h, can_update.h, ota_select.h, dfu_config.h, serial_record.h,
 *               board_profile.h, i2c_bitbang.h, cancfg.h, can_updater_client.h, usb_cdc.h.
 *
 * @see     can_update.h, docs/testing/bench/node-updater.md, docs/concepts/recovery.md
 */

/*
 * Slot HAL over the ESP-IDF OTA API:
 *   ERASE  -> esp_ota_begin(OTA_WITH_SEQUENTIAL_WRITES) on the inactive slot
 *   DATA   -> esp_ota_write + esp_partition_read read-back verify
 *   VERIFY -> engine CRC over esp_partition_read, then esp_ota_end
 *             (ESP image format, chip ID and SHA-256 validation)
 *   GO     -> verified recovery-counter clear, esp_ota_set_boot_partition, restart
 *   EXIT   -> bootable-app check (ota_select_boot_slot over otadata, then esp_image_verify of
 *             that slot), recovery-counter clear, abort of any open write session, ACK,
 *             restart; otadata is never written
 *
 * Power-loss table (the otadata write in GO is the only boot-selection change
 * and ESP-IDF makes it atomic across its two sectors):
 *   during ERASE/DATA/VERIFY .. target slot torn or unselected; otadata
 *                                unchanged -> reboots into this updater
 *   after VERIFY, before GO ... image complete but unselected -> updater
 *   during GO ................. otadata keeps its previous valid copy ->
 *                                updater, or the new app once it landed
 *   after GO .................. new app boots PENDING_VERIFY; if it never
 *                                calls esp_ota_mark_app_valid_cancel_rollback
 *                                the bootloader rolls back -> updater
 * For counter-forced entry, the prior OTA selection remains the fallback
 * after the counters clear (10 s stable or verified GO); interrupted updates
 * can return to that app and require recovery again. Pending rollback may
 * return to a prior valid OTA image instead of factory. A GO clear interrupted
 * before otadata changes never selects the new image. Clear failure rejects GO.
 */

#include <string.h>

#include "esp_err.h"
#include "esp_flash_partitions.h"
#include "esp_image_format.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "spi_flash_mmap.h"
#include "can_updater_client.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "can_link.h"
#include "can_update.h"
#include "ota_select.h"
#include "dfu_config.h"
#include "serial_record.h"
#include "board_profile.h"
#include "i2c_bitbang.h"
#include "../cancfg.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "usb_cdc.h"


/* -----------------------------------------------------------------------------
 * Service timing (partition identity lives in cancfg.h)
 * ----------------------------------------------------------------------------- */
#define RX_POLL_TIMEOUT_MS         1000u  /* bounds the watchdog-feed period */
#define RECOVERY_POLL_DELAY_MS     1000u  /* feed watchdog while USB-only   */
#define LINK_START_ATTEMPTS        2u     /* profile, then at most defaults */
#define EXIT_VERIFY_RETRY_MS       1000u  /* a repeated EXIT after a refusal is refused again
                                           * without another image verify              */
#define SAFE_WRITE_PERIOD_MS       1000u  /* re-arm a re-powered output chip well before
                                           * the EMC2305's 4 s power-up watchdog       */
#define SERIAL_QUIET_AFTER_DATA_MS 2000u  /* no SERIAL reply this long after a DATA frame
                                           * or the ERASE ACK: far longer than the pause
                                           * between two windows of a live transfer, short
                                           * enough that an abandoned one frees SERIAL  */

static const char *TAG = "can_updater";


/* -----------------------------------------------------------------------------
 * File-local state
 * ----------------------------------------------------------------------------- */
static const esp_partition_t *s_target;    /* OTA slot this updater writes    */
static esp_ota_handle_t       s_ota;
static bool                   s_ota_open;
static uint32_t               s_ota_written;  /* bytes accepted by s_ota       */
static uint8_t                s_readback[CAN_UPDATE_WINDOW_SIZE];

static uint8_t            s_cfg_block[BOARD_PROFILE_CANCFG_OFFSET + BOARD_PROFILE_SIZE];
static uint8_t            s_serial_record[SERIAL_RECORD_SIZE];
static board_profile_t    s_profile;
static bool               s_profile_from_record;
static uint16_t           s_cmd_id;
static uint16_t           s_reply_id;
static can_update_hal_t   s_hal;
static can_update_state_t s_engine;
static bool               s_i2c_ready;      /* I2C pins configured for safe writes */
static TickType_t         s_last_safe_write;
static bool               s_transfer_seen;  /* s_last_transfer_tick holds a real tick */
static TickType_t         s_last_transfer_tick;  /* last DATA frame or ERASE ACK    */


/* -----------------------------------------------------------------------------
 * Slot HAL over the ESP-IDF OTA API
 * ----------------------------------------------------------------------------- */
static void slot_abort(void)
{
    if (s_ota_open) {
        (void)esp_ota_abort(s_ota);
        s_ota_open = false;
    }
    s_ota_written = 0u;
}

static bool slot_erase(void)
{
    if (s_target == NULL) {
        return false;
    }
    slot_abort();  /* abandon the earlier session */

    /* Sequential mode erases each 4 KB sector as the write reaches it, so
     * ERASE answers at once instead of wiping ~1.8 MB up front (seconds; the
     * host waits 15 s at most) and each window ACK pays one sector erase. */
    if (esp_ota_begin(s_target, OTA_WITH_SEQUENTIAL_WRITES, &s_ota) != ESP_OK) {
        return false;
    }
    s_ota_open = true;
    return true;
}

static bool slot_program(uint32_t offset, const uint8_t *data, uint32_t len)
{
    /* A sequential OTA handle cannot rewind: a retry of a window whose write
     * already advanced the handle cannot be honoured, so it fails closed and
     * the host restarts the session with HELLO. */
    if (!s_ota_open || offset != s_ota_written) {
        return false;
    }
    if (esp_ota_write(s_ota, data, len) != ESP_OK) {
        return false;  /* handle not advanced: the window retry is legal */
    }
    s_ota_written += len;

    if (esp_partition_read(s_target, offset, s_readback, len) != ESP_OK) {
        return false;
    }
    return memcmp(s_readback, data, len) == 0;
}

static bool slot_read(uint32_t offset, uint8_t *buf, uint32_t len)
{
    return (s_target != NULL) && (esp_partition_read(s_target, offset, buf, len) == ESP_OK);
}

static bool slot_commit(void)
{
    if (!s_ota_open) {
        return false;
    }
    s_ota_open = false;  /* esp_ota_end releases the handle on every path */
    const esp_err_t err = esp_ota_end(s_ota);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "image rejected: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static bool slot_activate(void)
{
    /* The engine only calls this after successful VERIFY. Clear before OTA
     * selection so a small image can boot even inside the 10 s trip window. */
    const esp_err_t clear_err = can_updater_client_prepare_verified_boot();
    if (clear_err != ESP_OK) {
        ESP_LOGE(TAG, "recovery clear failed; GO refused: %s", esp_err_to_name(clear_err));
        return false;
    }
    const esp_err_t err = esp_ota_set_boot_partition(s_target);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set boot partition failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}


static uint32_t service_safe_writes(uint32_t idle_ms);

/* EXIT_UPDATER: would the bootloader start an OTA app from otadata alone? The slot decision is
 * ota_select_boot_slot (the bootloader's rule, host-tested); the selected slot's image must also
 * pass the bootloader's own image check, else the restart would just land back here. The verify
 * of a 1.75 MB slot takes a moment: the task watchdog and the I2C safe writes are serviced
 * around it, and a repeat within EXIT_VERIFY_RETRY_MS of a refusal is refused without verifying
 * again. Static storage keeps these large locals off the main task stack. */
static bool selected_app_bootable(void)
{
    static ota_select_entry_t entries[OTA_SELECT_ENTRY_COUNT];
    static esp_image_metadata_t meta;
    static TickType_t refused_at;
    static bool refused;

    if (refused && (xTaskGetTickCount() - refused_at) < pdMS_TO_TICKS(EXIT_VERIFY_RETRY_MS)) {
        return false;
    }
    refused    = true;
    refused_at = xTaskGetTickCount();

    const esp_partition_t *otadata = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, NULL);
    const uint32_t app_count = esp_ota_get_app_partition_count();
    if (otadata == NULL || app_count == 0u) {
        return false;
    }
    for (uint32_t i = 0u; i < OTA_SELECT_ENTRY_COUNT; ++i) {
        if (esp_partition_read(otadata, i * SPI_FLASH_SEC_SIZE, &entries[i], sizeof(entries[i])) != ESP_OK) {
            return false;
        }
    }
    const int slot = ota_select_boot_slot(entries, app_count);
    if (slot < 0) {
        return false;
    }
    const esp_partition_t *app = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, (esp_partition_subtype_t)(ESP_PARTITION_SUBTYPE_APP_OTA_MIN + slot), NULL);
    if (app == NULL) {
        return false;
    }
    const esp_partition_pos_t pos = { .offset = app->address, .size = app->size };

    (void)service_safe_writes(0u);
    (void)esp_task_wdt_reset();
    const TickType_t started = xTaskGetTickCount();
    const esp_err_t err = esp_image_verify(ESP_IMAGE_VERIFY_SILENT, &pos, &meta);
    (void)esp_task_wdt_reset();
    (void)service_safe_writes(0u);
    ESP_LOGI(TAG, "EXIT check: slot %d %s in %lu ms (main stack high-water %u bytes free)", slot,
             (err == ESP_OK) ? "verified" : "rejected",
             (unsigned long)pdTICKS_TO_MS(xTaskGetTickCount() - started),
             (unsigned)uxTaskGetStackHighWaterMark(NULL));
    refused = (err != ESP_OK);
    refused_at = xTaskGetTickCount();  /* after the verify, so a slow failed check still holds off a retry */
    return err == ESP_OK;
}

static bool exit_prepare(void)
{
    /* Same verified, read-back clear as GO: the restart this causes must not count. */
    const esp_err_t err = can_updater_client_prepare_verified_boot();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "recovery clear failed; EXIT_UPDATER refused: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}


/* -----------------------------------------------------------------------------
 * Per-device configuration
 * ----------------------------------------------------------------------------- */

/* Read the provisioning block from the raw `cancfg` partition. Missing
 * partition or failed read leaves the buffer erased (0xFF) — exactly what an
 * unprovisioned board holds — so dfu_config_* fall back to the defaults
 * (0x79E / 0x79F, no INFO name). Never faults. */
static void load_config_block(void)
{
    memset(s_cfg_block, 0xFF, sizeof(s_cfg_block));

    const esp_partition_t *cfg = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, CAN_CFG_PARTITION_SUBTYPE, CAN_CFG_PARTITION_LABEL);
    if (cfg == NULL ||
        esp_partition_read(cfg, 0u, s_cfg_block, sizeof(s_cfg_block)) != ESP_OK) {
        memset(s_cfg_block, 0xFF, sizeof(s_cfg_block));
        ESP_LOGW(TAG, "config partition unreadable; using default CAN IDs");
    }

    /* The unit serial record is read on its own so that it can never disturb the block above:
     * a failed read, or a partition too small to hold it (esp_partition_read bounds-checks),
     * leaves it erased, which parses as "no serial". */
    memset(s_serial_record, 0xFF, sizeof(s_serial_record));
    if (cfg != NULL && esp_partition_read(cfg, SERIAL_RECORD_CONFIG_OFFSET, s_serial_record,
                                          sizeof(s_serial_record)) != ESP_OK) {
        memset(s_serial_record, 0xFF, sizeof(s_serial_record));
    }

    s_profile_from_record = board_profile_parse(
        s_cfg_block + BOARD_PROFILE_CANCFG_OFFSET, BOARD_PROFILE_SIZE, &s_profile) == BOARD_PROFILE_OK;
    const uint64_t held = s_profile.hold_low_mask | s_profile.hold_high_mask;
    /* Set the output latch before enabling output: never pulse a held pin to the wrong level. */
    for (uint32_t pin = 0u; pin <= BOARD_PROFILE_MAX_GPIO; ++pin) {
        if ((held & (1ull << pin)) != 0u) {
            ESP_ERROR_CHECK(gpio_set_level((gpio_num_t)pin,
                                           (s_profile.hold_high_mask & (1ull << pin)) != 0u));
        }
    }
    if (held != 0u) {
        const gpio_config_t holds = {
            .pin_bit_mask = held,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&holds));
    }
    dfu_config_can_ids(s_cfg_block, &s_cmd_id, &s_reply_id);
}


/* -----------------------------------------------------------------------------
 * I2C safe writes (pins from the board profile; sequence in i2c_bitbang.c)
 * ----------------------------------------------------------------------------- */
static void i2c_sda_release(void *ctx, bool release)
{
    (void)ctx;
    (void)gpio_set_level((gpio_num_t)s_profile.i2c_sda_gpio, release);
}

static void i2c_scl_release(void *ctx, bool release)
{
    (void)ctx;
    (void)gpio_set_level((gpio_num_t)s_profile.i2c_scl_gpio, release);
}

static bool i2c_sda_read(void *ctx)
{
    (void)ctx;
    return gpio_get_level((gpio_num_t)s_profile.i2c_sda_gpio) != 0;
}

static bool i2c_scl_read(void *ctx)
{
    (void)ctx;
    return gpio_get_level((gpio_num_t)s_profile.i2c_scl_gpio) != 0;
}

static void i2c_delay_us(void *ctx, uint32_t us)
{
    (void)ctx;
    esp_rom_delay_us(us);
}

static const i2c_bb_hal_t s_i2c_hal = {
    NULL, i2c_sda_release, i2c_scl_release, i2c_sda_read, i2c_scl_read, i2c_delay_us,
};

/* Open-drain with pull-ups, released before the driver is enabled; the updater keeps the pins
 * for its whole life (the bootloader released them, the app owns them once it runs). */
static void start_safe_writes(void)
{
    if (s_profile.i2c_sda_gpio == BOARD_PROFILE_I2C_NONE) {
        return;
    }
    const gpio_config_t od = {
        .pin_bit_mask = (1ull << s_profile.i2c_sda_gpio) | (1ull << s_profile.i2c_scl_gpio),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_set_level((gpio_num_t)s_profile.i2c_sda_gpio, 1);
    (void)gpio_set_level((gpio_num_t)s_profile.i2c_scl_gpio, 1);
    const esp_err_t err = gpio_config(&od);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C safe-write pins unavailable: %s", esp_err_to_name(err));
        return;
    }
    s_i2c_ready = true;
    const uint8_t acked = i2c_bb_apply_safe_writes(&s_i2c_hal, &s_profile);
    s_last_safe_write = xTaskGetTickCount();
    ESP_LOGI(TAG, "I2C safe writes 0x%02X on SDA %u SCL %u: %u/%u ACKed; repeating every %u ms",
             (unsigned)s_profile.i2c_addr7, (unsigned)s_profile.i2c_sda_gpio,
             (unsigned)s_profile.i2c_scl_gpio, (unsigned)acked,
             (unsigned)s_profile.i2c_write_count, (unsigned)SAFE_WRITE_PERIOD_MS);
}

/* Repeat the writes once SAFE_WRITE_PERIOD_MS has passed; return how long the caller may block
 * (at most @p idle_ms) before calling again. */
static uint32_t service_safe_writes(uint32_t idle_ms)
{
    if (!s_i2c_ready) {
        return idle_ms;
    }
    const TickType_t period = pdMS_TO_TICKS(SAFE_WRITE_PERIOD_MS);
    TickType_t elapsed = xTaskGetTickCount() - s_last_safe_write;
    if (elapsed >= period) {
        (void)i2c_bb_apply_safe_writes(&s_i2c_hal, &s_profile);
        s_last_safe_write = xTaskGetTickCount();
        elapsed = 0u;
    }
    const uint32_t until_next_ms = (uint32_t)pdTICKS_TO_MS(period - elapsed);
    return (until_next_ms < idle_ms) ? until_next_ms : idle_ms;
}


/* -----------------------------------------------------------------------------
 * CAN service
 * ----------------------------------------------------------------------------- */

_Static_assert(DFU_CONFIG_STR_MAX == CAN_UPDATE_TEXT_FIELD_SIZE &&
               SERIAL_RECORD_STR_MAX == CAN_UPDATE_TEXT_FIELD_SIZE,
               "an INFO name and a unit serial each fill the reply's text field at most");

/* The 5-frame reply INFO and SERIAL share (layout: can_update_encode_text_reply).
 * Sent from here because the engine emits one reply per frame. */
static void send_text_reply(uint8_t cmd, const char *text, uint8_t text_len)
{
    uint8_t reply[CAN_UPDATE_TEXT_REPLY_SIZE];
    can_update_encode_text_reply(cmd, (const uint8_t *)text, text_len, reply);

    for (uint32_t off = 0u; off < sizeof(reply); off += 8u) {
        (void)can_link_send(s_reply_id, &reply[off]);  /* host retries the query on loss */
    }
}

/* INFO (host CMD 0x07), byte-identical to the RA4M1 bootloader. Name = the
 * config block's product string; absent/invalid block -> name_len 0. */
static void serve_info(void)
{
    const char *name = NULL;
    uint8_t name_len = 0u;

    const char *mfr;
    const char *prod;
    uint8_t mfr_len;
    uint8_t prod_len;
    if (dfu_config_parse(s_cfg_block, &mfr, &mfr_len, &prod, &prod_len) == DFU_CFG_OK) {
        name     = prod;
        name_len = prod_len;  /* dfu_config_parse guarantees <= 32 */
    }
    send_text_reply(CAN_UPDATE_CMD_INFO, name, name_len);
}

/* SERIAL (host CMD 0x0B): the unit serial record's text. No valid record still
 * answers, with serial_len 0, so a host can tell "no serial" from an updater
 * that predates the command (which NAKs it). */
static void serve_serial(void)
{
    const char *serial = NULL;
    const uint8_t serial_len = serial_record_parse(s_serial_record, &serial);  /* 0 or <= 32 */
    send_text_reply(CAN_UPDATE_CMD_SERIAL, serial, serial_len);
}

/* True for SERIAL_QUIET_AFTER_DATA_MS after the last DATA frame or ERASE ACK. The flag keeps
 * the first seconds after boot, when the tick count is still below that, from looking like a
 * transfer. */
static bool transfer_recently_active(void)
{
    return s_transfer_seen &&
           (xTaskGetTickCount() - s_last_transfer_tick) < pdMS_TO_TICKS(SERIAL_QUIET_AFTER_DATA_MS);
}

static bool bring_up_link(void)
{
    const uint64_t held_low_mask = s_profile.hold_low_mask;
    for (uint32_t attempt = 0u; attempt < LINK_START_ATTEMPTS; ++attempt) {
        ESP_LOGI(TAG, "TWAI profile %s: TX %u RX %u, %lu bit/s; safety holds 0x%llX",
                 s_profile_from_record ? "record" : "defaults",
                 s_profile.twai_tx_gpio, s_profile.twai_rx_gpio,
                 (unsigned long)board_profile_bitrate_bps(s_profile.bitrate),
                 (unsigned long long)held_low_mask);
        const can_link_config_t link_cfg = {
            .tx_gpio = s_profile.twai_tx_gpio,
            .rx_gpio = s_profile.twai_rx_gpio,
            .bitrate_bps = board_profile_bitrate_bps(s_profile.bitrate),
            .accept_id = s_cmd_id,
        };
        if (can_link_init(&link_cfg) == CAN_LINK_STATUS_OK) {
            return true;
        }
        ESP_LOGE(TAG, "TWAI init failed (TX %u RX %u)", s_profile.twai_tx_gpio, s_profile.twai_rx_gpio);
        if (attempt == 0u) {
            if ((held_low_mask & ((1ull << BOARD_PROFILE_DEFAULT_TX_GPIO) |
                                  (1ull << BOARD_PROFILE_DEFAULT_RX_GPIO))) != 0u) {
                ESP_LOGE(TAG, "default TWAI retry skipped: default pins are held LOW");
                return false;
            }
            ESP_LOGW(TAG, "retrying once with defaults; safety holds remain asserted");
        }
        /* Only the TWAI fields fall back: the driven holds and the I2C safe writes stay. */
        board_profile_t defaults;
        board_profile_defaults(&defaults);
        s_profile.twai_tx_gpio = defaults.twai_tx_gpio;
        s_profile.twai_rx_gpio = defaults.twai_rx_gpio;
        s_profile.bitrate      = defaults.bitrate;
        s_profile_from_record  = false;
    }
    return false;
}

static void serve_can_forever(void)
{
    for (;;) {
        (void)esp_task_wdt_reset();
        const uint32_t wait_ms = service_safe_writes(RX_POLL_TIMEOUT_MS);

        uint32_t id;
        uint8_t  dlc;
        uint8_t  data[8];
        if (can_link_receive(&id, &dlc, data, wait_ms) != CAN_LINK_STATUS_OK) {
            continue;
        }

        /* INFO and SERIAL bypass the engine and leave the session state untouched. No timer
         * keeps a session alive here, so neither can hold a stranded one open. INFO answers
         * in every phase, as existing hosts expect (can_update.h). */
        if (id == s_cmd_id && data[0] == CAN_UPDATE_CMD_INFO) {
            serve_info();
            continue;
        }
        /* A SERIAL frame of any other DLC goes to the engine, which NAKs it as malformed. */
        if (id == s_cmd_id && dlc == 8u && data[0] == CAN_UPDATE_CMD_SERIAL) {
            /* Silent while DATA windows are in flight: five more frames in the 8-deep TX queue
             * can fill it while the host's back-to-back DATA wins arbitration, and a full queue
             * blocks this loop (CAN_LINK_TX_WAIT_MS per frame) long enough to overflow the RX
             * queue. The host reads the silence as "serial unknown". Gated on how recently
             * DATA arrived, not on the session phase: nothing here ends an abandoned transfer,
             * and a host may still resend its last window after the final image byte. */
            if (!transfer_recently_active()) {
                serve_serial();
            }
            continue;  /* never refreshes s_last_transfer_tick: SERIAL is not session activity */
        }

        const bool was_in_transfer = (s_engine.phase == CAN_UPDATE_PHASE_TRANSFER);
        uint8_t reply[8];
        can_update_action_t action = CAN_UPDATE_ACTION_NONE;
        if (can_update_handle_frame(&s_engine, id, dlc, data, reply, &action)) {
            (void)can_link_send(s_reply_id, reply);  /* host retries on loss */
        }
        /* Stamped after the engine returns, so a window's flash write does not use up the
         * quiet time. ERASE acknowledged counts too: the first DATA frame follows at once. */
        if (id == s_cmd_id &&
            (data[0] == CAN_UPDATE_CMD_DATA ||
             (!was_in_transfer && s_engine.phase == CAN_UPDATE_PHASE_TRANSFER))) {
            s_transfer_seen      = true;
            s_last_transfer_tick = xTaskGetTickCount();
        }
        if (action == CAN_UPDATE_ACTION_RESET || action == CAN_UPDATE_ACTION_EXIT) {
            /* GO: the boot partition is already switched (slot_activate). EXIT_UPDATER:
             * otadata is left alone, the bootloader boots what it already selects. In both
             * cases can_link_deinit lets the ACK leave before the restart. A failed ACK send
             * still restarts (the decision is made and the counters are cleared): the host
             * re-probes APP_INFO and reports "released (ACK lost)". */
            can_link_deinit();
            esp_restart();
        }
    }
}


/* -----------------------------------------------------------------------------
 * Entry
 * ----------------------------------------------------------------------------- */
void app_main(void)
{
    load_config_block();  /* Holds and safe writes come before health, USB or CAN services. */
    start_safe_writes();
    ESP_ERROR_CHECK(can_updater_client_start_health());
    const esp_err_t usb_err = updater_usb_cdc_init(s_cfg_block, s_serial_record);
    if (usb_err != ESP_OK) {
        ESP_LOGE(TAG, "USB CDC unavailable: %s; CAN remains available", esp_err_to_name(usb_err));
    }

    /* The slot otadata does NOT select: ota_0 while the factory app is the
     * boot partition, otherwise the other one. Writing it never touches the
     * image the device currently boots. */
    s_target = esp_ota_get_next_update_partition(esp_ota_get_boot_partition());

    s_hal = (can_update_hal_t){
        .slot_size     = (s_target != NULL) ? (uint32_t)s_target->size : 0u,
        .slot_erase    = slot_erase,
        .slot_program  = slot_program,
        .slot_read     = slot_read,
        .slot_commit   = slot_commit,
        .slot_activate = slot_activate,
        .app_bootable  = selected_app_bootable,
        .exit_prepare  = exit_prepare,
        .slot_abort    = slot_abort,
    };
    can_update_init(&s_engine, &s_hal, s_cmd_id);

    if (s_target == NULL) {
        /* Still serve HELLO/INFO/SERIAL (slot size 0 NAKs every SIZE) so the board
         * stays identifiable on the bus instead of reboot-looping. */
        ESP_LOGE(TAG, "no OTA partition in the partition table");
    }
    ESP_LOGI(TAG, "parked: cmd ID 0x%03X, reply ID 0x%03X, %u bit/s, slot %s (%lu bytes)",
             s_cmd_id, s_reply_id, (unsigned)board_profile_bitrate_bps(s_profile.bitrate),
             (s_target != NULL) ? s_target->label : "none",
             (unsigned long)s_hal.slot_size);

    /* A hung updater must reset back into itself (CONFIG_ESP_TASK_WDT_PANIC).
     * A subscription failure is logged, not fatal: parking beats rebooting. */
    if (esp_task_wdt_add(NULL) != ESP_OK) {
        ESP_LOGW(TAG, "task watchdog subscription failed");
    }

    if (!bring_up_link()) {
        /* Keep USB recovery alive, without hammering a failed TWAI driver. */
        for (;;) {
            (void)esp_task_wdt_reset();  /* best effort if subscription failed */
            vTaskDelay(pdMS_TO_TICKS(service_safe_writes(RECOVERY_POLL_DELAY_MS)));
        }
    }
    serve_can_forever();
}
