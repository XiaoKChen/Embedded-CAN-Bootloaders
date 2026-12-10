/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2019 Ha Thach (tinyusb.org)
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

#include "tusb.h"
#include "class/dfu/dfu_device.h"
#include "bsp_api.h"

#ifdef DFU_CUSTOM_NAME
/* Flash-time-configurable manufacturer (index 1) / product (index 2) strings,
 * read from a config block in RA4M1 data flash; independent of CAN_LOADER.
 * The serial (index 3) is the unit serial only in a CAN_LOADER build. */
#include "memory_map.h"
#include "dfu_config.h"

#ifdef CAN_LOADER
/* main.c's data-flash read gate (dfu_config_readable) and the unit serial it
 * latched behind that gate at startup (unit_serial). A CAN_LOADER=0 build has
 * neither: it opens flash the stock way, reads the name strings ungated as
 * it always did, and keeps the chip ID as its serial string. */
#include "flash.h"
#define DFU_CUSTOM_STRING_LAST 3  /* manufacturer, product, serial */
#else
#define DFU_CUSTOM_STRING_LAST 2  /* manufacturer, product */
#endif
#endif

//--------------------------------------------------------------------+
// Device Descriptors
//--------------------------------------------------------------------+
tusb_desc_device_t const desc_device =
{
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,

  #if CFG_TUD_CDC
    // Use Interface Association Descriptor (IAD) for CDC
    // As required by USB Specs IAD's subclass must be common class (2) and protocol must be IAD (1)
    .bDeviceClass       = TUSB_CLASS_MISC,
    .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol    = MISC_PROTOCOL_IAD,
  #else
    .bDeviceClass       = 0x00,
    .bDeviceSubClass    = 0x00,
    .bDeviceProtocol    = 0x00,
  #endif

    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,

    .idVendor           = 0x2341,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0100,  /* fixed: Arduino's Windows DFU driver INF matches Rev_0100 only */

    .iManufacturer      = 0x01,
    .iProduct           = 0x02,
    .iSerialNumber      = 0x03,

    .bNumConfigurations = 0x01
};

// Invoked when received GET DEVICE DESCRIPTOR
// Application return pointer to descriptor
uint8_t const * tud_descriptor_device_cb(void)
{
  return (uint8_t const *) &desc_device;
}

//--------------------------------------------------------------------+
// Configuration Descriptor
//--------------------------------------------------------------------+

// Number of Alternate Interface (each for 1 flash partition)
#ifndef SKETCH_FLASH_DESCRIPTOR
#define SKETCH_FLASH_DESCRIPTOR
#define ALT_COUNT   2
#else
#define ALT_COUNT   3
#endif


enum
{
  ITF_NUM_DFU_MODE,
  ITF_NUM_TOTAL
};

#define EPNUM_CDC_NOTIF   0x81
#define EPNUM_CDC_OUT     0x02
#define EPNUM_CDC_IN      0x82

#define CONFIG_TOTAL_LEN    (TUD_CONFIG_DESC_LEN + TUD_DFU_DESC_LEN(ALT_COUNT))

#define FUNC_ATTRS (DFU_ATTR_CAN_UPLOAD | DFU_ATTR_CAN_DOWNLOAD | DFU_ATTR_MANIFESTATION_TOLERANT)

uint8_t const desc_configuration[] =
{
  // Config number, interface count, string index, total length, attribute, power in mA
  TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 100),

  // Interface number, Alternate count, starting string index, attributes, detach timeout, transfer size
  TUD_DFU_DESCRIPTOR(ITF_NUM_DFU_MODE, ALT_COUNT, 4, FUNC_ATTRS, 1000, CFG_TUD_DFU_XFER_BUFSIZE),
};

// Invoked when received GET CONFIGURATION DESCRIPTOR
// Application return pointer to descriptor
// Descriptor contents must exist long enough for transfer to complete
uint8_t const * tud_descriptor_configuration_cb(uint8_t index)
{
  (void) index; // for multiple configurations
  return desc_configuration;
}

//--------------------------------------------------------------------+
// String Descriptors
//--------------------------------------------------------------------+

static void utox8(uint32_t val, char* s) {
	for (int i = 0; i < 8; i++) {
		int d = val & 0XF;
		val = (val >> 4);

		s[7 - i] = d > 9 ? 'A' + d - 10 : '0' + d;
	}
}

static char idString[32 * 2 + 1];

// array of pointer to string descriptors
char const* string_desc_arr [] =
{
  (const char[]) { 0x09, 0x04 }, // 0: is supported language is English (0x0409)
  "Arduino",                     // 1: Manufacturer
  BOARD_NAME" DFU",             // 2: Product
  idString,                      // 3: Serials, should use chip ID
  CODE_FLASH_DESCRIPTOR,          // 4: DFU Partition 1
  SKETCH_FLASH_DESCRIPTOR
  "@DataFlash /0x08000000/8*1Kg", // 5: DFU Partition 2
};

static uint16_t _desc_str[128];

#ifdef DFU_CUSTOM_NAME
// Widen the provisioned string for manufacturer (index 1) / product (index 2)
// / serial (index 3, CAN_LOADER only) into _desc_str[1..] as UTF-16LE and
// report its length. Returns false when there is none, so the caller falls
// back to the compiled default (the chip-ID string for the serial):
//  - index 1, 2: no valid config block, or (CAN_LOADER) main.c's data-flash
//    gate is closed. An unreadable window can bus-fault into a lockup.
//  - index 3: no unit serial was latched at startup. The latch is a RAM copy,
//    so this path never reads data flash and does not depend on the gate: the
//    serial string stays the same for the whole run.
static bool dfu_custom_string(uint8_t index, size_t* out_len)
{
  const char* str = NULL;
  uint8_t len = 0;

#ifdef CAN_LOADER
  if (index == 3) {
    if (unit_serial_len == 0) {
      return false;
    }
    str = (const char*) unit_serial;
    len = unit_serial_len;
  } else if (!dfu_config_readable) {
    return false;
  }
#endif
  if (str == NULL) {
    const char* mfr;
    const char* prod;
    uint8_t mfr_len;
    uint8_t prod_len;
    if (dfu_config_parse((const uint8_t*) DFU_CONFIG_ADDR,
                         &mfr, &mfr_len, &prod, &prod_len) != DFU_CFG_OK) {
      return false;
    }
    str = (index == 1) ? mfr : prod;
    len = (index == 1) ? mfr_len : prod_len;
  }

  for (uint8_t i = 0; i < len; i++) {
    _desc_str[1 + i] = (uint16_t)(uint8_t) str[i];
  }
  *out_len = len;
  return true;
}
#endif

// Invoked when received GET STRING DESCRIPTOR request
// Application return pointer to descriptor, whose contents must exist long enough for transfer to complete
uint16_t const* tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
  (void) langid;

  size_t chr_count;

  if ( index == 0)
  {
    memcpy(&_desc_str[1], string_desc_arr[0], 2);
    chr_count = 1;
  }
  else
  {
    // Note: the 0xEE index string is a Microsoft OS 1.0 Descriptors.
    // https://docs.microsoft.com/en-us/windows-hardware/drivers/usbcon/microsoft-defined-usb-descriptors

    if ( !(index < sizeof(string_desc_arr)/sizeof(string_desc_arr[0])) ) return NULL;

    const char* str = string_desc_arr[index];

    if (!idString[0]) {
        const bsp_unique_id_t* t = R_BSP_UniqueIdGet();
        utox8(t->unique_id_words[0], &idString[0]);
        utox8(t->unique_id_words[1], &idString[8]);
        utox8(t->unique_id_words[2], &idString[16]);
        utox8(t->unique_id_words[3], &idString[24]);
    }

    bool custom = false;
#ifdef DFU_CUSTOM_NAME
    // Manufacturer (index 1) / product (index 2): use the flash-provisioned
    // string when a valid config block exists, else the compiled default.
    // Serial (index 3, CAN_LOADER builds): the unit serial main.c latched at
    // startup when there is one, else the chip ID. A CAN_LOADER=0 build has
    // no latch and always reports the chip ID.
    if (index >= 1 && index <= DFU_CUSTOM_STRING_LAST) {
      custom = dfu_custom_string(index, &chr_count);
    }
#endif

    if (!custom) {
      // Cap at max char
      chr_count = (uint8_t) strlen(str);

      // Convert ASCII string into UTF-16
      for(uint8_t i=0; i<chr_count; i++)
      {
        _desc_str[1+i] = str[i];
      }
    }
  }

  // first byte is length (including header), second byte is string type
  _desc_str[0] = (uint16_t)((((uint16_t)TUSB_DESC_STRING) << 8 ) | (2u*chr_count + 2u));

  return _desc_str;
}
