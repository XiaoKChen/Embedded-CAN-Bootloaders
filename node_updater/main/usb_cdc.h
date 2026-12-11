/**
 * @file    usb_cdc.h
 * @brief   Provisioned USB CDC identity and 1200-baud ROM-download entry.
 *
 * Exposes the updater as a CDC-ACM device using the frozen v2 configuration's
 * names. The serial-number string is the provisioned unit serial when the
 * record is valid, else the chip MAC as 12 hex digits. Selecting 1200 baud
 * restarts into ROM download.
 *
 * Owns:         USB descriptors and the CDC line-coding callback.
 * Not here:     UART0 logging and CAN firmware transfer (main.c).
 * Invariants:   Descriptor storage lives for the lifetime of the USB driver.
 *               esp_tinyusb 1.7.6 sends at most 31 characters of any string
 *               descriptor: a 32-character name or serial loses its last one
 *               over USB (CAN reports all 32).
 * Concurrency:  Call init once from app_main; callbacks run in TinyUSB's task.
 * Errors:       Initialization returns an ESP-IDF error; CAN may still run.
 *
 * @see     usb_cdc.c, dfu_config.h, serial_record.h
 */
#ifndef UPDATER_USB_CDC_H
#define UPDATER_USB_CDC_H

#include <stdint.h>
#include "esp_err.h"
#include "dfu_config.h"
#include "serial_record.h"

esp_err_t updater_usb_cdc_init(const uint8_t config[DFU_CONFIG_SIZE],
                               const uint8_t serial_record[SERIAL_RECORD_SIZE]);

#endif
