//! USB DFU 1.1 device logic for parked mode: SETUP decode, descriptors, requests, state machine.
//!
//! Everything about the bootloader's USB DFU device that needs no hardware (SPEC §6.1–6.3,
//! R36–R38). The firmware's `tasks/usb_dfu.rs` moves EP0 packets and flash blocks; this module
//! decides what they mean. It is the counterpart of the C++ bootloader's `usb_descriptors.c`,
//! the `tud_dfu_*` callbacks of its `main.c`, and the parts of TinyUSB's device stack and DFU
//! class those sit on.
//!
//! Owns:        the USB identity and descriptors (VID/PID, which text the serial-number string
//!              carries — the provisioned unit serial, else the chip's unique ID — and the
//!              memory-layout strings), the
//!              standard-request subset below, the DFU class requests ([`DfuDevice`]), the DFU
//!              state machine (`DfuMachine`), the storage seam it drives ([`DfuStorage`]) and
//!              the control-IN packetisation rule ([`in_packets`]).
//! Not here:    moving EP0 packets (`bootloader/src/drivers/usbfs.rs`); flash access, the LED
//!              and the DETACH reset (`bootloader/src/tasks/usb_dfu.rs`); reading the config
//!              block and the unit serial record (`dfu_config`, `serial_record`,
//!              `bootloader/src/main.rs`).
//! Invariants:  downloads clamp at the 119-block app slot (SPEC §6.3 oversize guard). A download
//!              never leaves a bootable half-written image: the update-in-progress marker is
//!              in place before the first app-slot erase, and the image's vector unit and then
//!              its record are programmed only by a manifest whose commit check passed
//!              (`image_meta`). No request panics on any SETUP bytes.
//! Errors:      a request this device does not serve is answered `None`, and the caller stalls
//!              EP0; `DfuMachine` reports [`StorageError`] through DFU status codes.
//!              The types derive plain `Debug` only, as the rest of this crate does; the
//!              firmware logs their wire values.
//! Depends on:  `crc32`, `dfu_config`, `image_meta`, `memory_map`, `serial_record`.
//! See also:    `bootloader/src/tasks/usb_dfu.rs`; `image_meta.rs`; SPEC §6.
//!
//! # Standard requests served
//!
//! GET_DESCRIPTOR (device, configuration, string), SET_ADDRESS, SET/GET_CONFIGURATION,
//! SET/GET_INTERFACE and GET_STATUS. Everything else stalls:
//!
//! - BOS and device-qualifier descriptors — a full-speed-only USB 2.00 device has neither, and
//!   the C++ bootloader's TinyUSB stalls them too;
//! - SET/CLEAR_FEATURE for remote wakeup and endpoint halt. TinyUSB would accept those; no host
//!   sends them to a device whose descriptors offer no remote wakeup and no endpoint besides
//!   EP0.
//!
//! # Where the DFU requests differ from TinyUSB's class driver
//!
//! TinyUSB (`dfu_device.c`) resets its DFU state on three requests in whatever state it is.
//! This device follows the DFU 1.1 state chart (§A.2) there instead:
//!
//! - DFU_CLRSTATUS is served only in `dfuERROR`; in any other state it stalls and changes
//!   nothing;
//! - DFU_ABORT is not served in `dfuERROR`: it stalls, and CLRSTATUS is the exit;
//! - SET_INTERFACE selects the alt setting and leaves the DFU state and a download in progress
//!   as they are.
//!
//! # DFU state chart
//!
//! DFU 1.1 §A.2 with a sync-completion shortcut: flash work finishes inside the request, so
//! `dfuDNBUSY`/`dfuMANIFEST` are never entered and every GETSTATUS answers with bwPollTimeout
//! = 0.
//!
//! ```text
//! dfuIDLE --DNLOAD(len>0: marker, erase+program block)--> dfuDNLOAD-SYNC
//!   dfuDNLOAD-SYNC --GETSTATUS--> dfuDNLOAD-IDLE
//!   dfuDNLOAD-IDLE --DNLOAD(len>0)--> dfuDNLOAD-SYNC          (next block)
//!   dfuDNLOAD-IDLE --DNLOAD(len=0)--> dfuMANIFEST-SYNC
//!   dfuMANIFEST-SYNC --GETSTATUS: check + commit--> dfuIDLE   (manifestation-tolerant)
//! dfuIDLE --UPLOAD--> dfuUPLOAD-IDLE --short frame--> dfuIDLE
//! any --guard/storage failure--> dfuERROR --CLRSTATUS--> dfuIDLE
//! any (device level) --DETACH--> the caller drains and resets (SPEC §6.1)
//! ```
//!
//! # Download and manifest
//!
//! The scheme of the C++ `tud_dfu_download_cb`, `tud_dfu_manifest_cb` and `dfu_commit_image`
//! (`main.c`), with one flash block per DNLOAD instead of 64 bytes:
//!
//! - block 0 takes flash for the download and puts the update-in-progress marker in place
//!   ([`DfuStorage::begin_update`]) before its erase. While the CAN transport owns flash it
//!   fails with `errWRITE`, before any flash access; a marker failure is `errERASE`;
//! - blocks must then arrive in order and full-size except the last: wValue is the block
//!   number, and a block that is not the next one — repeated, skipped, or following a short
//!   one — is `errADDRESS`. Block 0 always starts a new download;
//! - every block is erased, then programmed and read back. The first block is programmed
//!   without its first [`VECTOR_UNIT_LEN`] bytes, the image's initial SP and reset vector,
//!   which wait in RAM;
//! - a CRC-32 runs over the bytes as they are received;
//! - the manifest runs `image_meta::check_staged` — size, initial SP, entry point, then that
//!   the running CRC equals the CRC of the vector unit followed by flash — and only then
//!   [`DfuStorage::commit`] programs the vector unit and, last, the record. A bounds failure
//!   is `errFIRMWARE`, a CRC mismatch `errVERIFY`, a failed program `errWRITE`; nothing is
//!   committed then, the marker stays, and the board parks until an update completes.
//!
//! # Flash ownership
//!
//! The download owns flash ([`DfuStorage::owns_flash`]; the C++ `dfu_owns_flash`) from block 0
//! until the manifest has run (passed or failed), DFU_ABORT, any failure, a USB bus reset or a
//! change of configuration. The caller also takes it away
//! ([`DfuStorage::release_flash`]) when VBUS goes and when no block was accepted for the
//! ownership timeout. A block other than 0 that arrives without ownership is `errADDRESS`, a
//! manifest `errNOTDONE`; neither touches flash.
//!
//! Further guards (SPEC §6.3):
//!
//! - zero-length download (DNLOAD(0) straight from dfuIDLE) → `dfuERROR`;
//! - a DNLOAD whose data stage is not the `wLength` bytes its SETUP announced (longer than
//!   wTransferSize, or ended early by a short or zero-length packet) → stall and `dfuERROR` /
//!   `errSTALLEDPKT`; it is never taken for a short block or for the end of the download;
//! - every failure enters `dfuERROR` and gives flash up;
//! - writes beyond `APP_SLOT_SIZE` (119 blocks) → `errADDRESS`, which also keeps the metadata
//!   block out of `erase_block` / `program` reach entirely.

use crate::crc32::Crc32;
use crate::dfu_config::{self, DfuConfig};
use crate::image_meta::{check_staged, ImageError, ImageRead, MIN_IMAGE_SIZE, VECTOR_UNIT_LEN};
use crate::memory_map::{
    APP_BASE, APP_BLOCK_COUNT, APP_SLOT_SIZE, BOOT_SIZE, CODE_FLASH_SIZE, FLASH_BLOCK_SIZE,
    FLASH_WRITE_UNIT,
};
use crate::serial_record::UnitSerial;

// --- Identity & descriptors (SPEC §6.1, R36) -------------------------------

/// USB vendor ID: Arduino.
pub const USB_VID: u16 = 0x2341;
/// USB product ID: UNO R4 Minima DFU bootloader.
pub const USB_PID: u16 = 0x0369;
/// bcdDevice 1.00, fixed: Arduino's Windows DFU driver INF matches `Rev_0100` only.
const DEVICE_RELEASE_BCD: u16 = 0x0100;
/// bcdUSB 2.00.
const USB_VERSION_BCD: u16 = 0x0200;

/// EP0 max packet size for full-speed control transfers: the device descriptor's
/// `bMaxPacketSize0`, and the packet size of [`in_packets`].
pub const EP0_MAX_PACKET_SIZE: usize = 64;

/// Compiled-default manufacturer string; a valid config block overrides it
/// at enumeration (R37).
const DEFAULT_MANUFACTURER: &str = "Arduino";
/// Compiled-default product string (C++: `BOARD_NAME " DFU"`); config-block
/// override as above (R37).
const DEFAULT_PRODUCT: &str = "UNO R4 Minima DFU";

/// Alt-setting 0 memory-layout string, `dfu-util`-style
/// (`<name>/<address>/<blocks>*<size><unit><mode>`).
///
/// Byte-identical to the C++ bootloader's `CODE_FLASH_DESCRIPTOR` (`Makefile.minima`):
/// - `8*2Ka` read-only blocks = `BOOT_SIZE / FLASH_BLOCK_SIZE` = 16 KB / 2 KB = 8;
/// - `119*2Kg` erase/write blocks = the app slot (`APP_BLOCK_COUNT`), where downloads clamp
///   (the machine's SPEC §6.3 oversize guard);
/// - `1*2Ka` read-only block = the metadata block: only the update marker and the
///   manifest's commit write it, and uploads stop before it, as the C++'s do;
/// - 8 + 119 + 1 = 128 blocks = the whole 256 KB code flash.
///
/// Const-asserted below so a memory-map edit cannot silently desync it.
const CODE_FLASH_LAYOUT: &str = "@CodeFlash /0x00000000/8*2Ka,119*2Kg,1*2Ka";

/// Alt-setting 1 layout string, byte-identical to the C++ bootloader's
/// (8 × 1 KB data-flash blocks, SPEC §1.2). The `0x08000000` address is the
/// stock descriptor's value, kept frozen for tool parity — the RA4M1 data
/// flash actually sits at `0x4010_0000`.
const DATA_FLASH_LAYOUT: &str = "@DataFlash /0x08000000/8*1Kg";

const _: () = assert!(
    BOOT_SIZE / FLASH_BLOCK_SIZE == 8,
    "CODE_FLASH_LAYOUT '8*2Ka' desynced from the bootloader region"
);
const _: () = assert!(
    APP_BLOCK_COUNT == 119,
    "CODE_FLASH_LAYOUT '119*2Kg' desynced from the app slot"
);
const _: () = assert!(
    (8 + 119 + 1) * FLASH_BLOCK_SIZE == CODE_FLASH_SIZE,
    "CODE_FLASH_LAYOUT block counts must tile the code flash exactly"
);

/// String-descriptor indices, as in the C++ descriptors (`usb_descriptors.c`
/// `string_desc_arr`): 1–3 are the device's, the layout strings sit at 4 and 5.
const STRING_MANUFACTURER: u8 = 1;
const STRING_PRODUCT: u8 = 2;
const STRING_SERIAL: u8 = 3;
const STRING_CODE_FLASH: u8 = 4;
const STRING_DATA_FLASH: u8 = 5;

/// Standard descriptor types (USB 2.0 Table 9-5).
const DESC_DEVICE: u8 = 1;
const DESC_CONFIGURATION: u8 = 2;
const DESC_STRING: u8 = 3;
const DESC_INTERFACE: u8 = 4;
/// bDescriptorType of the DFU functional descriptor (DFU 1.1 §4.1.3).
const DESC_DFU_FUNCTIONAL: u8 = 0x21;

/// The one configuration's bConfigurationValue.
const CONFIGURATION_VALUE: u8 = 1;
/// The DFU interface's number, and how many alt settings it has.
const DFU_INTERFACE: u8 = 0;
const DFU_ALT_COUNT: u8 = 2;

/// DFU interface class triple (DFU 1.1 §4.2.3): application-specific /
/// DFU / **DFU-mode** protocol. The run-time protocol (`0x01`) is
/// deliberately absent — the bootloader is DFU mode itself.
const USB_CLASS_APPLICATION_SPECIFIC: u8 = 0xFE;
const DFU_SUBCLASS: u8 = 0x01;
const DFU_PROTOCOL_DFU_MODE: u8 = 0x02;

/// bmAttributes: bitCanDnload | bitCanUpload | bitManifestationTolerant —
/// the C++ build's `FUNC_ATTRS` exactly (no bitWillDetach: the host issues
/// DFU_DETACH and the device resets, SPEC §6.1).
const DFU_ATTRIBUTES: u8 = 0x07;

/// wDetachTimeOut in ms (C++ parity).
const DETACH_TIMEOUT_MS: u16 = 1000;

/// wTransferSize and the machine's window: exactly one erase block, so a
/// full DNLOAD chunk is erase-one-block/program-one-block (R39 granularity).
/// Deviation from the C++'s 64 B EP0-packet-sized value, sanctioned by plan
/// U2.2 — DFU control transfers may span many EP0 packets.
// Lossless: u32 → usize on the 32-bit target and any ≥ 32-bit host.
pub const TRANSFER_SIZE: usize = FLASH_BLOCK_SIZE as usize;
const _: () = assert!(
    TRANSFER_SIZE <= u16::MAX as usize,
    "wTransferSize is a 16-bit descriptor field"
);

/// bcdDFUVersion as TinyUSB's `TUD_DFU_DESCRIPTOR` emits it, so the C++
/// bootloader's (`usbd.h`).
const DFU_VERSION_BCD: u16 = 0x0101;

/// Length of the unique-ID serial-number string: the chip's four unique-ID
/// words as eight hex digits each.
const UNIQUE_ID_TEXT_LEN: usize = 32;

/// Device descriptor: the C++ bootloader's USB identity (`usb_descriptors.c`
/// `desc_device`) — bDeviceClass 0 (one function, no IAD), EP0 64 B, the
/// three device strings, one configuration.
const DEVICE_DESCRIPTOR: [u8; 18] = {
    let usb = USB_VERSION_BCD.to_le_bytes();
    let vid = USB_VID.to_le_bytes();
    let pid = USB_PID.to_le_bytes();
    let release = DEVICE_RELEASE_BCD.to_le_bytes();
    [
        18,
        DESC_DEVICE,
        usb[0],
        usb[1],
        0x00, // bDeviceClass
        0x00, // bDeviceSubClass
        0x00, // bDeviceProtocol
        EP0_MAX_PACKET_SIZE as u8,
        vid[0],
        vid[1],
        pid[0],
        pid[1],
        release[0],
        release[1],
        STRING_MANUFACTURER,
        STRING_PRODUCT,
        STRING_SERIAL,
        1, // bNumConfigurations
    ]
};

/// Configuration descriptor (TinyUSB `TUD_CONFIG_DESCRIPTOR` +
/// `TUD_DFU_DESCRIPTOR` layout): bus-powered 100 mA, one interface with the
/// two alt settings, then one DFU functional descriptor for both.
const CONFIG_DESCRIPTOR: [u8; 36] = {
    let detach = DETACH_TIMEOUT_MS.to_le_bytes();
    let transfer = (TRANSFER_SIZE as u16).to_le_bytes();
    let version = DFU_VERSION_BCD.to_le_bytes();
    [
        9,
        DESC_CONFIGURATION,
        36, // wTotalLength
        0,
        1, // bNumInterfaces
        CONFIGURATION_VALUE,
        0,    // iConfiguration
        0x80, // bmAttributes: bus-powered, no remote wakeup
        50,   // bMaxPower: 100 mA in 2 mA units
        // Alt 0: @CodeFlash.
        9,
        DESC_INTERFACE,
        DFU_INTERFACE,
        0, // bAlternateSetting
        0, // bNumEndpoints
        USB_CLASS_APPLICATION_SPECIFIC,
        DFU_SUBCLASS,
        DFU_PROTOCOL_DFU_MODE,
        STRING_CODE_FLASH,
        // Alt 1: @DataFlash.
        9,
        DESC_INTERFACE,
        DFU_INTERFACE,
        1, // bAlternateSetting
        0, // bNumEndpoints
        USB_CLASS_APPLICATION_SPECIFIC,
        DFU_SUBCLASS,
        DFU_PROTOCOL_DFU_MODE,
        STRING_DATA_FLASH,
        // DFU functional descriptor.
        9,
        DESC_DFU_FUNCTIONAL,
        DFU_ATTRIBUTES,
        detach[0],
        detach[1],
        transfer[0],
        transfer[1],
        version[0],
        version[1],
    ]
};

/// String descriptor 0: the one supported language, English (US) `0x0409`.
const LANG_ID_DESCRIPTOR: [u8; 4] = [4, DESC_STRING, 0x09, 0x04];

// --- Requests (USB 2.0 §9.3–9.4, DFU 1.1 §3) -------------------------------

/// bmRequestType direction bit: device-to-host.
const DIR_IN: u8 = 0x80;
/// bmRequestType recipient field and its "interface" value.
const RECIPIENT_MASK: u8 = 0x1F;
const RECIPIENT_INTERFACE: u8 = 0x01;
/// bmRequestType values served, without the direction bit.
const STANDARD_DEVICE: u8 = 0x00;
const STANDARD_INTERFACE: u8 = 0x01;
const STANDARD_ENDPOINT: u8 = 0x02;
const CLASS_INTERFACE: u8 = 0x21;

/// Standard request codes (USB 2.0 Table 9-4).
const REQ_GET_STATUS: u8 = 0;
const REQ_SET_ADDRESS: u8 = 5;
const REQ_GET_DESCRIPTOR: u8 = 6;
const REQ_GET_CONFIGURATION: u8 = 8;
const REQ_SET_CONFIGURATION: u8 = 9;
const REQ_GET_INTERFACE: u8 = 10;
const REQ_SET_INTERFACE: u8 = 11;

/// DFU 1.1 class request codes (§3).
const DFU_DETACH: u8 = 0;
const DFU_DNLOAD: u8 = 1;
const DFU_UPLOAD: u8 = 2;
const DFU_GETSTATUS: u8 = 3;
const DFU_CLRSTATUS: u8 = 4;
const DFU_GETSTATE: u8 = 5;
const DFU_ABORT: u8 = 6;

/// A decoded SETUP packet (USB 2.0 §9.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Setup {
    /// bmRequestType.
    pub request_type: u8,
    /// bRequest.
    pub request: u8,
    /// wValue.
    pub value: u16,
    /// wIndex.
    pub index: u16,
    /// wLength: the data stage's length in bytes.
    pub length: u16,
}

impl Setup {
    /// Decode the 8 SETUP bytes; the 16-bit fields are little-endian.
    #[must_use]
    pub fn parse(raw: [u8; 8]) -> Self {
        Self {
            request_type: raw[0],
            request: raw[1],
            value: u16::from_le_bytes([raw[2], raw[3]]),
            index: u16::from_le_bytes([raw[4], raw[5]]),
            length: u16::from_le_bytes([raw[6], raw[7]]),
        }
    }

    /// True for a device-to-host request: its data stage, if any, is IN.
    #[must_use]
    pub fn is_in(&self) -> bool {
        self.request_type & DIR_IN != 0
    }
}

/// Encode `text` as a string descriptor in `buf`, one UTF-16 unit per byte —
/// the C++ bootloader's widening, exact for the ASCII these strings hold.
/// `None` when the descriptor would not fit its one-byte bLength: more than
/// 126 bytes of text (every caller's is under 50).
fn string_descriptor<'a>(buf: &'a mut [u8; TRANSFER_SIZE], text: &[u8]) -> Option<&'a [u8]> {
    let len = 2 + 2 * text.len();
    let (header, units) = buf.split_at_mut(2);
    header[0] = u8::try_from(len).ok()?;
    header[1] = DESC_STRING;
    for (unit, &byte) in units.as_chunks_mut::<2>().0.iter_mut().zip(text) {
        *unit = [byte, 0];
    }
    buf.get(..len)
}

/// The serial-number string of a board without a provisioned unit serial,
/// from its chip's unique ID `unique_id`: each word, first to last, as eight
/// upper-case hex digits, most significant first — the C++ bootloader's
/// `idString` (`usb_descriptors.c` `utox8`), which `dfu-util -S` tells boards
/// apart by.
fn unique_id_text(unique_id: &[u32; 4]) -> [u8; UNIQUE_ID_TEXT_LEN] {
    let mut text = [0; UNIQUE_ID_TEXT_LEN];
    for (digits, word) in text.as_chunks_mut::<8>().0.iter_mut().zip(unique_id) {
        for (digit, shift) in digits.iter_mut().zip((0..32).step_by(4).rev()) {
            // Masked to one hex digit, which is then the word's low byte.
            let [nibble, ..] = (word >> shift & 0xF).to_le_bytes();
            *digit = hex_digit(nibble);
        }
    }
    text
}

/// The upper-case hex digit of `nibble` (0..=15).
fn hex_digit(nibble: u8) -> u8 {
    if nibble < 10 {
        b'0' + nibble
    } else {
        b'A' - 10 + nibble
    }
}

/// A config-block name field (`DfuConfig::{manufacturer,product}` + its
/// length), or the compiled default when the block left it empty (R37).
fn name_or<'a>(name: &'a [u8; dfu_config::NAME_LEN], len: u8, default: &'a str) -> &'a [u8] {
    match name.get(..usize::from(len)) {
        Some(name) if !name.is_empty() => name,
        _ => default.as_bytes(),
    }
}

/// The EP0 packets of a control-IN data stage: `reply` cut to the `requested`
/// (wLength) bytes, in [`EP0_MAX_PACKET_SIZE`] packets.
///
/// The stage ends with a short packet. When the bytes sent are a whole number
/// of packets and fewer than `requested`, that short packet is a zero-length
/// one, which the iterator yields last; when they are exactly `requested`,
/// the host expects nothing more and no zero-length packet follows (USB 2.0
/// §8.5.3.2; TinyUSB `usbd_control.c`). A `requested` of 0 has no data stage
/// and yields nothing.
#[must_use]
pub fn in_packets(reply: &[u8], requested: u16) -> InPackets<'_> {
    let requested = usize::from(requested);
    let data = reply.get(..requested).unwrap_or(reply);
    InPackets {
        data,
        zero_length: data.len() < requested && data.len().is_multiple_of(EP0_MAX_PACKET_SIZE),
    }
}

/// Iterator returned by [`in_packets`].
#[derive(Debug, Clone)]
pub struct InPackets<'a> {
    /// The bytes not yet yielded.
    data: &'a [u8],
    /// A terminating zero-length packet is still due.
    zero_length: bool,
}

impl<'a> Iterator for InPackets<'a> {
    type Item = &'a [u8];

    fn next(&mut self) -> Option<&'a [u8]> {
        if self.data.is_empty() {
            return core::mem::take(&mut self.zero_length).then_some(&[]);
        }
        let (packet, rest) = self.data.split_at(self.data.len().min(EP0_MAX_PACKET_SIZE));
        self.data = rest;
        Some(packet)
    }
}

// --- The device ------------------------------------------------------------

/// What an accepted host-to-device request asks of the caller, besides the
/// status stage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Accepted {
    /// Nothing further.
    Plain,
    /// SET_CONFIGURATION newly selected the configuration (C++
    /// `tud_mount_cb`).
    Mounted,
    /// SET_CONFIGURATION(0) left it (C++ `tud_umount_cb`).
    Unmounted,
    /// A download block was accepted: the ownership timeout starts over (the
    /// C++ `dfu_last_block_ms`).
    Block,
    /// DFU_DETACH: let the status stage drain, then reset (SPEC §6.1).
    Detach,
}

/// The DFU device above EP0: the standard requests and the DFU class requests
/// of one DFU interface, alt 0 `@CodeFlash` / alt 1 `@DataFlash` — the C++
/// bootloader's descriptor shape.
pub struct DfuDevice<'a> {
    machine: DfuMachine,
    /// Manufacturer and product names (R37).
    config: &'a DfuConfig,
    /// The provisioned unit serial: the serial-number string when not empty.
    serial: &'a UnitSerial,
    /// The chip's unique ID words: the serial-number string otherwise.
    unique_id: [u32; 4],
    /// SET_CONFIGURATION(1) seen since the last bus reset.
    configured: bool,
    /// A SETUP arrived since the last bus reset (TinyUSB's `connected`).
    connected: bool,
}

impl<'a> DfuDevice<'a> {
    /// A device in `dfuIDLE`, unconfigured, taking its names from `config`.
    /// Its serial-number string is `serial` when the board has one, else the
    /// chip's `unique_id` words (FSP `bsp_unique_id_t::unique_id_words`) as
    /// 32 hex digits.
    #[must_use]
    pub fn new(config: &'a DfuConfig, serial: &'a UnitSerial, unique_id: [u32; 4]) -> Self {
        Self {
            machine: DfuMachine::new(),
            config,
            serial,
            unique_id,
            configured: false,
            connected: false,
        }
    }

    /// USB bus reset = the host re-enumerated; a half-done session is void
    /// and gives flash up.
    pub fn bus_reset<S: DfuStorage>(&mut self, storage: &mut S) {
        self.machine.bus_reset(storage);
        self.configured = false;
        self.connected = false;
    }

    /// True once a SETUP arrived since the last bus reset. Suspend and resume
    /// count only then (TinyUSB's `connected`): the bus idles like a suspend
    /// while no host is attached.
    #[must_use]
    pub fn connected(&self) -> bool {
        self.connected
    }

    /// The machine's status code (diagnostics).
    #[must_use]
    pub fn status(&self) -> DfuStatus {
        self.machine.status()
    }

    /// Bytes accepted in the download in progress (diagnostics).
    #[must_use]
    pub fn received_len(&self) -> u32 {
        self.machine.received_len()
    }

    /// Decode a SETUP packet. `None` stalls: an interface request that does
    /// not address the DFU interface, or a host-to-device data stage longer
    /// than [`TRANSFER_SIZE`] (nothing this device serves). A DFU_DNLOAD
    /// that long also ends the download in `dfuERROR` / `errSTALLEDPKT`
    /// (DFU 1.1 §A.2: a request the device stalls puts it there), so the
    /// host's next GETSTATUS says why.
    ///
    /// Answer a request for which [`Setup::is_in`] holds with
    /// [`Self::control_in`]; receive the data stage of any other and pass it
    /// to [`Self::control_out`].
    pub fn setup<S: DfuStorage>(&mut self, storage: &mut S, raw: [u8; 8]) -> Option<Setup> {
        self.connected = true;
        let req = Setup::parse(raw);
        if req.request_type & RECIPIENT_MASK == RECIPIENT_INTERFACE
            && req.index != u16::from(DFU_INTERFACE)
        {
            return None;
        }
        if !req.is_in() && usize::from(req.length) > TRANSFER_SIZE {
            return self.refuse_data_stage(storage, &req);
        }
        Some(req)
    }

    /// Stall a host-to-device request whose data stage is not what this
    /// device takes. A DFU_DNLOAD's also ends the download in `dfuERROR` /
    /// `errSTALLEDPKT`.
    fn refuse_data_stage<S: DfuStorage, T>(&mut self, storage: &mut S, req: &Setup) -> Option<T> {
        if (req.request_type, req.request) == (CLASS_INTERFACE, DFU_DNLOAD) {
            self.machine.fail(storage, DfuStatus::ErrStalledPkt);
        }
        None
    }

    /// Answer a device-to-host request with data from `buf` or a descriptor;
    /// `None` stalls. Send the reply with [`in_packets`].
    pub fn control_in<'b, S: DfuStorage>(
        &mut self,
        storage: &mut S,
        req: &Setup,
        buf: &'b mut [u8; TRANSFER_SIZE],
    ) -> Option<&'b [u8]> {
        let len = match (req.request_type & !DIR_IN, req.request) {
            (STANDARD_DEVICE, REQ_GET_DESCRIPTOR) => return self.descriptor(req.value, buf),
            (STANDARD_DEVICE, REQ_GET_CONFIGURATION) => {
                buf[0] = if self.configured {
                    CONFIGURATION_VALUE
                } else {
                    0
                };
                1
            }
            // Bus-powered, no remote wakeup; nothing halted.
            (STANDARD_DEVICE | STANDARD_INTERFACE | STANDARD_ENDPOINT, REQ_GET_STATUS) => {
                buf[..2].fill(0);
                2
            }
            (STANDARD_INTERFACE, REQ_GET_INTERFACE) => {
                buf[0] = self.machine.alt() as u8;
                1
            }
            (CLASS_INTERFACE, DFU_GETSTATUS) => {
                // The manifest (commit check, then the commit) runs inside
                // this call when a download just completed.
                let status = self.machine.get_status(storage);
                buf[..status.len()].copy_from_slice(&status);
                status.len()
            }
            (CLASS_INTERFACE, DFU_GETSTATE) => {
                buf[0] = self.machine.get_state();
                1
            }
            (CLASS_INTERFACE, DFU_UPLOAD) => {
                let want = usize::from(req.length).min(buf.len());
                self.machine.upload(storage, &mut buf[..want])?
            }
            _ => return None,
        };
        buf.get(..len)
    }

    /// GET_DESCRIPTOR: `value` is the descriptor type (high byte) and index.
    fn descriptor<'b>(&self, value: u16, buf: &'b mut [u8; TRANSFER_SIZE]) -> Option<&'b [u8]> {
        let [index, descriptor_type] = value.to_le_bytes();
        match descriptor_type {
            DESC_DEVICE => Some(&DEVICE_DESCRIPTOR),
            DESC_CONFIGURATION => Some(&CONFIG_DESCRIPTOR),
            DESC_STRING => {
                let config = self.config;
                let fallback_serial;
                let text = match index {
                    0 => return Some(&LANG_ID_DESCRIPTOR),
                    STRING_SERIAL => match self.serial.as_bytes() {
                        [] => {
                            fallback_serial = unique_id_text(&self.unique_id);
                            &fallback_serial[..]
                        }
                        provisioned => provisioned,
                    },
                    STRING_MANUFACTURER => name_or(
                        &config.manufacturer,
                        config.manufacturer_len,
                        DEFAULT_MANUFACTURER,
                    ),
                    STRING_PRODUCT => name_or(&config.product, config.product_len, DEFAULT_PRODUCT),
                    STRING_CODE_FLASH => CODE_FLASH_LAYOUT.as_bytes(),
                    STRING_DATA_FLASH => DATA_FLASH_LAYOUT.as_bytes(),
                    _ => return None,
                };
                string_descriptor(buf, text)
            }
            _ => None,
        }
    }

    /// Act on a host-to-device request and its data stage; `None` stalls.
    ///
    /// `data` is the data stage as received (empty when the request has
    /// none). It must be the `wLength` bytes the SETUP announced: a stage the
    /// host ended early, with a short or zero-length packet, stalls, and for
    /// a DFU_DNLOAD ends the download in `dfuERROR` / `errSTALLEDPKT`. So
    /// only a DFU_DNLOAD with `wLength` 0 completes a download, as in
    /// TinyUSB, which keys both on `wLength` (`dfu_device.c`).
    pub fn control_out<S: DfuStorage>(
        &mut self,
        storage: &mut S,
        req: &Setup,
        data: &[u8],
    ) -> Option<Accepted> {
        if data.len() != usize::from(req.length) {
            return self.refuse_data_stage(storage, req);
        }
        let accepted = match (req.request_type, req.request) {
            // The controller latches the address itself at the status stage.
            (STANDARD_DEVICE, REQ_SET_ADDRESS) => (1..=127).contains(&req.value),
            (STANDARD_DEVICE, REQ_SET_CONFIGURATION) => {
                let configured = req.value == u16::from(CONFIGURATION_VALUE);
                if !configured && req.value != 0 {
                    return None;
                }
                // TinyUSB acts on a change only (`process_control_request`).
                if configured == self.configured {
                    return Some(Accepted::Plain);
                }
                self.configured = configured;
                // Every (re)enumeration ends a download (the C++
                // `tud_mount_cb` / `tud_umount_cb`).
                storage.release_flash();
                return Some(if configured {
                    Accepted::Mounted
                } else {
                    Accepted::Unmounted
                });
            }
            (STANDARD_INTERFACE, REQ_SET_INTERFACE) => match u8::try_from(req.value) {
                Ok(alt) if alt < DFU_ALT_COUNT => {
                    self.machine.set_alt(alt);
                    true
                }
                _ => false,
            },
            // One erase + one program per full chunk, inside the request,
            // like the C++'s `tud_dfu_download_cb`.
            (CLASS_INTERFACE, DFU_DNLOAD) => {
                let accepted = self.machine.dnload(storage, req.value, data);
                if accepted && !data.is_empty() {
                    return Some(Accepted::Block);
                }
                accepted
            }
            (CLASS_INTERFACE, DFU_CLRSTATUS) => self.machine.clr_status(),
            (CLASS_INTERFACE, DFU_ABORT) => self.machine.abort(storage),
            (CLASS_INTERFACE, DFU_DETACH) => return Some(Accepted::Detach),
            _ => false,
        };
        accepted.then_some(Accepted::Plain)
    }
}

// --- The state machine -----------------------------------------------------

/// Data-flash size: 8 KB (SPEC §1.2) — the `@DataFlash` upload clamp.
pub const DATA_FLASH_SIZE: u32 = 8 * 1024;

/// A storage operation failed. Deliberately detail-free: the machine
/// maps failures to DFU status codes by *which* operation failed;
/// implementations log the specifics themselves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StorageError;

/// Why [`DfuStorage::begin_update`] refused to start a download.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BeginError {
    /// The other update transport owns flash (reported as `errWRITE`). No
    /// flash access was made.
    Busy,
    /// The update marker could not be put in place (reported as `errERASE`).
    Flash,
}

/// Which memory the host is addressing = the interface alt setting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum DfuAlt {
    /// Alt 0 `@CodeFlash`: offset 0 = `APP_BASE`. Downloads and uploads
    /// both end with the 119-block app slot.
    CodeFlash = 0,
    /// Alt 1 `@DataFlash`: offset 0 = data-flash base. Upload only —
    /// downloads are rejected (`errTARGET`), as the C++
    /// `tud_dfu_download_cb` rejects them. An upload reads the data flash;
    /// the C++ `tud_dfu_upload_cb` ignores the alt setting and returns the
    /// app slot here too.
    DataFlash = 1,
}

/// Storage seam of `DfuMachine`. The firmware implements it over the shared
/// flash driver and memory-mapped reads (`tasks/usb_dfu.rs`); the host tests
/// over a fake.
///
/// Code flash is read through [`ImageRead`], at offsets from the code-flash
/// base. `erase_block` and `program` address the app slot only, from
/// `APP_BASE`: the machine never reaches the metadata block through them.
pub trait DfuStorage: ImageRead {
    /// Start a download, at its block 0 (the C++ `tud_dfu_download_cb`):
    /// give up any ownership a previous download left, take flash for this
    /// one, then leave the update-in-progress marker programmed and the
    /// record area blank (`image_meta::update_start_plan`; the C++
    /// `flash_mark_update_pending`) — before the first app-slot erase.
    ///
    /// # Errors
    /// [`BeginError::Busy`] while the other update transport owns flash,
    /// before any flash access; [`BeginError::Flash`] when the marker could
    /// not be put in place.
    fn begin_update(&mut self) -> Result<(), BeginError>;

    /// True while this download owns flash: [`Self::begin_update`]
    /// succeeded and nothing released it since. The machine erases,
    /// programs and commits only then.
    fn owns_flash(&self) -> bool;

    /// Give flash up, if this download owns it.
    fn release_flash(&mut self);

    /// Erase app-slot block `block` (< [`APP_BLOCK_COUNT`]).
    fn erase_block(&mut self, block: u32) -> Result<(), StorageError>;

    /// Program `data` at byte `offset` of the app slot, inside a block erased
    /// since it was last programmed, and read it back. `offset` and
    /// `data.len()` are multiples of the 8-byte write unit, `data` is
    /// non-empty and lives in RAM (the machine's window), and `offset` is
    /// never 0: the vector unit is programmed by [`Self::commit`] alone.
    fn program(&mut self, offset: u32, data: &[u8]) -> Result<(), StorageError>;

    /// Fill `buf` from byte `offset` of the data flash
    /// (`offset + buf.len()` ≤ [`DATA_FLASH_SIZE`]).
    fn read_data_flash(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), StorageError>;

    /// The commit: program `vector_unit` at `APP_BASE`, then the metadata
    /// record of an image of `image_size` bytes with payload CRC
    /// `image_crc32` — the record last (the C++ `dfu_commit_image` tail).
    /// `vector_unit` lives in RAM.
    fn commit(
        &mut self,
        vector_unit: &[u8; VECTOR_UNIT_LEN],
        image_size: u32,
        image_crc32: u32,
    ) -> Result<(), StorageError>;
}

/// DFU 1.1 device states (wire values, §A.2). Run-time (`app*`) states
/// don't exist — the bootloader IS DFU mode. `dfuDNBUSY` (4) and
/// `dfuMANIFEST` (7) are never entered (sync-completion shortcut, module
/// docs).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum DfuState {
    /// Idle, ready for DNLOAD/UPLOAD.
    DfuIdle = 2,
    /// A DNLOAD chunk is programmed; awaiting the GETSTATUS poll.
    DnloadSync = 3,
    /// Mid-download, ready for the next chunk (or DNLOAD(0) = complete).
    DnloadIdle = 5,
    /// Download complete; the GETSTATUS poll runs the manifest.
    ManifestSync = 6,
    /// Mid-upload.
    UploadIdle = 9,
    /// A guard or storage operation failed; see the status code.
    Error = 10,
}

/// DFU 1.1 status codes (§A.1) — the subset this machine reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum DfuStatus {
    /// No error.
    Ok = 0x00,
    /// Write to an unsupported target (download on `@DataFlash`).
    ErrTarget = 0x01,
    /// A block, the vector unit or the record failed to program; or a
    /// download started while the other update transport owns flash.
    ErrWrite = 0x03,
    /// A block erase failed, or the update marker could not be put in place.
    ErrErase = 0x04,
    /// Manifest: the image in flash does not have the CRC of the bytes
    /// received.
    ErrVerify = 0x07,
    /// A download block that is not the next one (repeated, skipped, after
    /// a short block, not starting at block 0), one that arrives after the
    /// download lost flash, or a write beyond the app slot (oversize image,
    /// SPEC §6.3).
    ErrAddress = 0x08,
    /// Manifest of a download that no longer owns flash.
    ErrNotDone = 0x09,
    /// Manifest: the image's size, initial SP or entry point is out of bounds.
    ErrFirmware = 0x0A,
    /// Request invalid in the current state (incl. the zero-length
    /// download guard).
    ErrStalledPkt = 0x0F,
}

/// The DFU-mode state machine. Owns the 2 KB transfer window (tail padding
/// to the 8-byte write unit), mirroring the C's `aucbuffer[PROGRAM_BLOCK_SIZE]`.
pub(crate) struct DfuMachine {
    state: DfuState,
    status: DfuStatus,
    alt: DfuAlt,
    /// Bytes accepted this download — the manifest's `image_size`.
    received_len: u32,
    /// CRC-32 over the bytes accepted this download (the C++
    /// `dfu_received_crc`) — the manifest's `image_crc32`.
    received_crc: Crc32,
    /// The image's first write unit, held back until the manifest's commit
    /// (the C++ `dfu_vector_unit`).
    vector_unit: [u8; VECTOR_UNIT_LEN],
    upload_offset: u32,
    window: [u8; TRANSFER_SIZE],
}

impl DfuMachine {
    /// A machine in `dfuIDLE` on alt 0.
    pub(crate) fn new() -> Self {
        Self {
            state: DfuState::DfuIdle,
            status: DfuStatus::Ok,
            alt: DfuAlt::CodeFlash,
            received_len: 0,
            received_crc: Crc32::new(),
            vector_unit: [0xFF; VECTOR_UNIT_LEN],
            upload_offset: 0,
            window: [0xFF; TRANSFER_SIZE],
        }
    }

    /// Current status code.
    pub(crate) fn status(&self) -> DfuStatus {
        self.status
    }

    /// Bytes accepted in the download in progress (diagnostics).
    pub(crate) fn received_len(&self) -> u32 {
        self.received_len
    }

    /// The alt setting in force, as GET_INTERFACE reports it.
    #[must_use]
    pub(crate) fn alt(&self) -> DfuAlt {
        self.alt
    }

    /// SET_INTERFACE: select the addressed memory. Alt numbers beyond
    /// the two we declared can't reach us (the request handler validates).
    pub(crate) fn set_alt(&mut self, alt: u8) {
        self.alt = match alt {
            0 => DfuAlt::CodeFlash,
            _ => DfuAlt::DataFlash,
        };
    }

    /// USB bus reset: the host re-enumerated; void any session.
    pub(crate) fn bus_reset<S: DfuStorage>(&mut self, storage: &mut S) {
        storage.release_flash();
        *self = Self::new();
    }

    /// DFU_DNLOAD. `block` is the request's wValue, the block number; `data`
    /// its data stage (`wLength` bytes; empty = "download complete"). Returns
    /// whether to ACK (`true`) or stall (`false` — the host then reads the
    /// code via GETSTATUS).
    pub(crate) fn dnload<S: DfuStorage>(
        &mut self,
        storage: &mut S,
        block: u16,
        data: &[u8],
    ) -> bool {
        match self.state {
            // SPEC §6.3 guard: a zero-length download (no data phase at all)
            // is an error, never a manifest.
            DfuState::DfuIdle if data.is_empty() => self.fail(storage, DfuStatus::ErrStalledPkt),
            DfuState::DnloadIdle if data.is_empty() => {
                // Download complete; manifest on the GETSTATUS poll.
                self.state = DfuState::ManifestSync;
                true
            }
            DfuState::DfuIdle | DfuState::DnloadIdle => self.write_chunk(storage, block, data),
            _ => self.fail(storage, DfuStatus::ErrStalledPkt),
        }
    }

    /// One DNLOAD chunk: guards, tail padding, erase + program (the C++
    /// `tud_dfu_download_cb`).
    fn write_chunk<S: DfuStorage>(&mut self, storage: &mut S, block: u16, data: &[u8]) -> bool {
        if self.alt != DfuAlt::CodeFlash {
            return self.fail(storage, DfuStatus::ErrTarget);
        }
        if data.len() > TRANSFER_SIZE {
            // Host exceeded its own advertised wTransferSize.
            return self.fail(storage, DfuStatus::ErrStalledPkt);
        }
        if block == 0 {
            // Block 0 always starts a new download. Flash ownership, then
            // the marker, before any app byte changes: until the marker is
            // in place the board still boots, or parks, as before.
            match storage.begin_update() {
                Ok(()) => {}
                Err(BeginError::Busy) => return self.fail(storage, DfuStatus::ErrWrite),
                Err(BeginError::Flash) => return self.fail(storage, DfuStatus::ErrErase),
            }
            self.received_len = 0;
            self.received_crc = Crc32::new();
        }
        // Lossless: ≤ TRANSFER_SIZE (2048), checked above.
        let len = data.len() as u32;
        let offset = self.received_len;
        // Not this download's flash (no block 0 yet, or ownership ended);
        // out of order, repeated, after a short block (the stream no longer
        // maps onto erase blocks), or past the 119-block app slot — the
        // SPEC §6.3 oversize guard, which also fences the metadata block off
        // from downloads. `offset` ≤ `APP_SLOT_SIZE` always.
        if !storage.owns_flash()
            || offset != u32::from(block) * FLASH_BLOCK_SIZE
            || len > APP_SLOT_SIZE - offset
        {
            return self.fail(storage, DfuStatus::ErrAddress);
        }

        // Pad the tail to the 8-byte write unit with 0xFF (the erased-
        // flash value, C parity). padded ≤ TRANSFER_SIZE because the
        // window is a whole multiple of the write unit.
        let unit = FLASH_WRITE_UNIT as usize; // lossless: 8
        let padded = data.len().div_ceil(unit) * unit;
        self.window[..data.len()].copy_from_slice(data);
        self.window[data.len()..padded].fill(0xFF);

        if storage.erase_block(u32::from(block)).is_err() {
            return self.fail(storage, DfuStatus::ErrErase);
        }
        // The first block leaves its vector unit erased and keeps it for
        // the commit (the C++ `dfu_program_block`): the SP word reads erased
        // until then.
        // The vector unit is the image's first `MIN_IMAGE_SIZE` bytes.
        let (held_back, program_at) = if offset == 0 {
            (VECTOR_UNIT_LEN, MIN_IMAGE_SIZE)
        } else {
            (0, offset)
        };
        let (head, body) = self.window[..padded].split_at(held_back);
        if let Ok(unit) = head.try_into() {
            self.vector_unit = unit;
        }
        if !body.is_empty() && storage.program(program_at, body).is_err() {
            return self.fail(storage, DfuStatus::ErrWrite);
        }
        self.received_crc.update(data);
        self.received_len = offset + len;
        self.state = DfuState::DnloadSync;
        true
    }

    /// DFU_GETSTATUS: the 6-byte `{bStatus, bwPollTimeout[3], bState,
    /// iString}` reply. Drives the SYNC-state transitions; bwPollTimeout
    /// is always 0 (flash work already completed inside the request).
    pub(crate) fn get_status<S: DfuStorage>(&mut self, storage: &mut S) -> [u8; 6] {
        match self.state {
            DfuState::DnloadSync => {
                // The chunk was programmed synchronously in dnload().
                self.state = DfuState::DnloadIdle;
            }
            DfuState::ManifestSync => {
                // The manifest runs here, synchronously (blocking
                // exception: one CRC read-back pass over the image).
                let status = self.manifest(storage);
                // The download is over either way (the C++
                // `tud_dfu_manifest_cb`).
                storage.release_flash();
                match status {
                    // bitManifestationTolerant: straight back to idle.
                    DfuStatus::Ok => self.state = DfuState::DfuIdle,
                    status => {
                        self.fail(storage, status);
                    }
                }
            }
            _ => {}
        }
        [self.status as u8, 0, 0, 0, self.state as u8, 0]
    }

    /// DFU_GETSTATE: the 1-byte state reply.
    pub(crate) fn get_state(&self) -> u8 {
        self.state as u8
    }

    /// DFU_CLRSTATUS: leave `dfuERROR`. Invalid elsewhere (stall).
    pub(crate) fn clr_status(&mut self) -> bool {
        if self.state == DfuState::Error {
            self.state = DfuState::DfuIdle;
            self.status = DfuStatus::Ok;
            true
        } else {
            false
        }
    }

    /// DFU_ABORT: discard any transfer in progress, give flash up and
    /// return to `dfuIDLE`; the marker stays, so an unfinished download
    /// parks. Invalid in `dfuERROR` (stall; CLRSTATUS is the exit).
    pub(crate) fn abort<S: DfuStorage>(&mut self, storage: &mut S) -> bool {
        if self.state == DfuState::Error {
            return false;
        }
        storage.release_flash();
        self.state = DfuState::DfuIdle;
        self.received_len = 0;
        self.upload_offset = 0;
        true
    }

    /// DFU_UPLOAD: fill `buf` from the current alt's region — for
    /// `@CodeFlash` the app slot as flash holds it, the C++
    /// `tud_dfu_upload_cb`'s extent: the vector unit reads erased while an
    /// update is staged, and the metadata block is not served. Returns
    /// `Some(count)` to reply with `count` bytes (`count < buf.len()`
    /// is the short frame that ends the upload) or `None` to stall.
    pub(crate) fn upload<S: DfuStorage>(
        &mut self,
        storage: &mut S,
        buf: &mut [u8],
    ) -> Option<usize> {
        match self.state {
            DfuState::DfuIdle => {
                self.upload_offset = 0;
                self.state = DfuState::UploadIdle;
            }
            DfuState::UploadIdle => {}
            _ => {
                self.fail(storage, DfuStatus::ErrStalledPkt);
                return None;
            }
        }
        let region_size = match self.alt {
            DfuAlt::CodeFlash => APP_SLOT_SIZE,
            DfuAlt::DataFlash => DATA_FLASH_SIZE,
        };
        // Clamp at the region end; the short frame ends the upload.
        let remaining = region_size.saturating_sub(self.upload_offset);
        // Lossless: usize is ≥ 32 bits on target and host.
        let want = buf.len().min(remaining as usize);
        let got = if want == 0 {
            0
        } else {
            let chunk = &mut buf[..want];
            let read = match self.alt {
                DfuAlt::CodeFlash => storage.read(APP_BASE + self.upload_offset, chunk).is_ok(),
                DfuAlt::DataFlash => storage.read_data_flash(self.upload_offset, chunk).is_ok(),
            };
            if !read {
                self.fail(storage, DfuStatus::ErrStalledPkt);
                return None;
            }
            want
        };
        // Lossless: got ≤ want ≤ remaining (a u32).
        self.upload_offset = self.upload_offset.saturating_add(got as u32);
        if got < buf.len() {
            self.state = DfuState::DfuIdle;
        }
        Some(got)
    }

    /// The manifest (the C++ `dfu_commit_image`): the commit check on what
    /// flash holds, then the commit. Returns the DFU status to report;
    /// anything but `Ok` committed nothing, or — `errWRITE` — left the
    /// commit unfinished, which parks the board just the same.
    fn manifest<S: DfuStorage>(&mut self, storage: &mut S) -> DfuStatus {
        if !storage.owns_flash() {
            return DfuStatus::ErrNotDone; // the download already ended
        }
        let image_crc = self.received_crc.clone().finalize();
        match check_staged(storage, &self.vector_unit, self.received_len, image_crc) {
            Ok(()) => {}
            Err(ImageError::PayloadCrc) => return DfuStatus::ErrVerify,
            Err(_) => return DfuStatus::ErrFirmware,
        }
        // Power loss from here: marker set, no record — the board parks.
        if storage
            .commit(&self.vector_unit, self.received_len, image_crc)
            .is_err()
        {
            return DfuStatus::ErrWrite;
        }
        DfuStatus::Ok
    }

    /// Enter `dfuERROR` with `status` (keeping the *first* failure's
    /// code if already there), give flash up (the C++ `dfu_session_fail`)
    /// and report "stall".
    fn fail<S: DfuStorage>(&mut self, storage: &mut S, status: DfuStatus) -> bool {
        storage.release_flash();
        if self.state != DfuState::Error {
            self.status = status;
        }
        self.state = DfuState::Error;
        false
    }
}

impl Default for DfuMachine {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::crc32::crc32;
    use crate::image_meta::{
        app_bootable, update_start_plan, MetadataRecord, ReadError, UpdateStart, IMAGE_META_MAGIC,
        METADATA_LEN, PENDING_MARKER, PENDING_MARKER_ADDR,
    };
    use crate::memory_map::{METADATA_ADDR, SRAM_END};
    use std::vec::Vec;

    impl DfuMachine {
        /// The state as the typed enum; `get_state` is its wire form.
        fn state(&self) -> DfuState {
            self.state
        }
    }

    const BLOCK: usize = TRANSFER_SIZE;
    const APP: usize = APP_BASE as usize;
    const META: usize = METADATA_ADDR as usize;

    /// GETSTATUS byte offsets.
    const STATUS: usize = 0;
    const STATE: usize = 4;

    /// The whole code flash plus the data flash, with the driver's rules as
    /// assertions: erase before program, the write unit, and the areas the
    /// machine must never touch.
    struct FakeStorage {
        /// Code flash, addressed as [`ImageRead`] does. Starts zeroed, so an
        /// erased block (`0xFF`) is told from an untouched one.
        flash: Vec<u8>,
        data_flash: Vec<u8>,
        /// The download under test owns flash.
        owner: bool,
        /// The CAN transport owns flash.
        can_owns: bool,
        fail_begin: bool,
        fail_erase: bool,
        fail_program: bool,
        fail_read: bool,
        fail_commit: bool,
        /// The app-slot blocks the machine had erased, in order.
        erase_log: Vec<u32>,
        /// How often `begin_update` erased the metadata block.
        metadata_erases: u32,
    }

    impl FakeStorage {
        fn new() -> Self {
            Self {
                flash: vec![0u8; CODE_FLASH_SIZE as usize],
                data_flash: (0..DATA_FLASH_SIZE).map(|i| (i % 251) as u8).collect(),
                owner: false,
                can_owns: false,
                fail_begin: false,
                fail_erase: false,
                fail_program: false,
                fail_read: false,
                fail_commit: false,
                erase_log: Vec::new(),
                metadata_erases: 0,
            }
        }

        fn marker_present(&self) -> bool {
            let at = PENDING_MARKER_ADDR as usize;
            self.flash[at..at + PENDING_MARKER.len()] == PENDING_MARKER
        }

        /// `(image_size, image_crc32)` of the committed record, if any.
        fn record(&self) -> Option<(u32, u32)> {
            let bytes: [u8; METADATA_LEN] = self.flash[META..META + METADATA_LEN]
                .try_into()
                .expect("record length");
            let record = MetadataRecord::parse(&bytes);
            (record.magic == IMAGE_META_MAGIC).then_some((record.image_size, record.image_crc32))
        }

        /// The first `len` bytes of the app slot.
        fn app(&self, len: usize) -> &[u8] {
            &self.flash[APP..APP + len]
        }

        /// The boot decision's verdict on this flash.
        fn bootable(&self) -> bool {
            app_bootable(self).expect("readable")
        }

        fn write(&mut self, at: usize, data: &[u8]) {
            assert!(
                self.flash[at..at + data.len()].iter().all(|&b| b == 0xFF),
                "program into flash that is not erased"
            );
            self.flash[at..at + data.len()].copy_from_slice(data);
        }
    }

    impl ImageRead for FakeStorage {
        fn read(&self, offset: u32, buf: &mut [u8]) -> Result<(), ReadError> {
            let offset = offset as usize;
            if self.fail_read || offset + buf.len() > self.flash.len() {
                return Err(ReadError::OutOfBounds);
            }
            buf.copy_from_slice(&self.flash[offset..offset + buf.len()]);
            Ok(())
        }
    }

    impl DfuStorage for FakeStorage {
        /// What the firmware does (`can_update::mark_update_pending`): the
        /// erases `update_start_plan` asks for, then the marker.
        fn begin_update(&mut self) -> Result<(), BeginError> {
            self.owner = false;
            if self.can_owns {
                return Err(BeginError::Busy);
            }
            self.owner = true;
            if self.fail_begin {
                return Err(BeginError::Flash);
            }
            let plan = update_start_plan(self).map_err(|_| BeginError::Flash)?;
            if plan == UpdateStart::MarkerInPlace {
                return Ok(());
            }
            if plan == UpdateStart::EraseAppThenMetadata {
                self.flash[APP..APP + BLOCK].fill(0xFF);
            }
            self.flash[META..].fill(0xFF);
            self.metadata_erases += 1;
            self.write(PENDING_MARKER_ADDR as usize, &PENDING_MARKER);
            Ok(())
        }

        fn owns_flash(&self) -> bool {
            self.owner
        }

        fn release_flash(&mut self) {
            self.owner = false;
        }

        fn erase_block(&mut self, block: u32) -> Result<(), StorageError> {
            assert!(self.owner, "erase without owning flash");
            if self.fail_erase {
                return Err(StorageError);
            }
            assert!(
                block < APP_BLOCK_COUNT,
                "machine must never erase the metadata block"
            );
            assert!(self.marker_present(), "app-slot erase before the marker");
            self.erase_log.push(block);
            let start = APP + block as usize * BLOCK;
            self.flash[start..start + BLOCK].fill(0xFF);
            Ok(())
        }

        fn program(&mut self, offset: u32, data: &[u8]) -> Result<(), StorageError> {
            assert!(self.owner, "program without owning flash");
            if self.fail_program {
                return Err(StorageError);
            }
            let offset = offset as usize;
            assert!(
                offset >= VECTOR_UNIT_LEN,
                "the vector unit is programmed by the commit alone"
            );
            assert!(
                offset + data.len() <= APP_SLOT_SIZE as usize,
                "machine must never program the metadata block"
            );
            assert!(!data.is_empty());
            assert_eq!(offset % 8, 0, "machine must program at a write unit");
            assert_eq!(data.len() % 8, 0, "machine must pad to the write unit");
            self.write(APP + offset, data);
            Ok(())
        }

        fn read_data_flash(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), StorageError> {
            let offset = offset as usize;
            assert!(
                offset + buf.len() <= self.data_flash.len(),
                "machine read past the data flash"
            );
            buf.copy_from_slice(&self.data_flash[offset..offset + buf.len()]);
            Ok(())
        }

        fn commit(
            &mut self,
            vector_unit: &[u8; VECTOR_UNIT_LEN],
            image_size: u32,
            image_crc32: u32,
        ) -> Result<(), StorageError> {
            assert!(self.owner, "commit without owning flash");
            if self.fail_commit {
                return Err(StorageError);
            }
            assert!(self.marker_present(), "commit without the marker");
            self.write(APP, vector_unit);
            let record = MetadataRecord::for_image(image_size, image_crc32).to_bytes();
            self.write(META, &record);
            Ok(())
        }
    }

    /// An image of `len` bytes that passes the commit check: initial SP at
    /// the top of SRAM, entry right behind the vector unit.
    fn image_with_vectors(len: usize, sp: u32, entry: u32) -> Vec<u8> {
        let mut image: Vec<u8> = (0..len).map(|i| (i % 253) as u8).collect();
        image[..4].copy_from_slice(&sp.to_le_bytes());
        image[4..8].copy_from_slice(&entry.to_le_bytes());
        image
    }

    fn valid_image(len: usize) -> Vec<u8> {
        image_with_vectors(len, SRAM_END, (APP_BASE + 8) | 1)
    }

    /// Drive one full chunked download (no manifest) asserting the
    /// SYNC→IDLE GETSTATUS handshake on every chunk.
    fn download(m: &mut DfuMachine, st: &mut FakeStorage, image: &[u8]) {
        for (block, chunk) in image.chunks(BLOCK).enumerate() {
            assert!(m.dnload(st, block as u16, chunk), "chunk rejected");
            assert_eq!(m.state(), DfuState::DnloadSync);
            let s = m.get_status(st);
            assert_eq!(s[STATUS], DfuStatus::Ok as u8);
            assert_eq!(s[STATE], DfuState::DnloadIdle as u8);
        }
    }

    /// Complete a download: DNLOAD(0) + the manifest GETSTATUS.
    fn manifest(m: &mut DfuMachine, st: &mut FakeStorage) -> [u8; 6] {
        assert!(m.dnload(st, 0, &[]));
        assert_eq!(m.state(), DfuState::ManifestSync);
        m.get_status(st)
    }

    /// A manifest that must fail with `status`, committing nothing.
    fn assert_manifest_fails(m: &mut DfuMachine, st: &mut FakeStorage, status: DfuStatus) {
        let s = manifest(m, st);
        assert_eq!(s[STATUS], status as u8);
        assert_eq!(s[STATE], DfuState::Error as u8);
        assert_eq!(st.record(), None);
        assert_eq!(st.app(VECTOR_UNIT_LEN), [0xFF; VECTOR_UNIT_LEN]);
        assert!(st.marker_present());
        assert!(!st.bootable());
    }

    mod download {
        use super::*;

        /// A download with a short last block: the tail is padded to the write
        /// unit, and the manifest commits the size and CRC of the bytes received.
        #[test]
        fn pads_tail_and_commits() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            let image = valid_image(2 * BLOCK + 100);
            download(&mut m, &mut st, &image);
            // Until the manifest the vector unit stays erased: nothing boots.
            assert_eq!(st.app(VECTOR_UNIT_LEN), [0xFF; VECTOR_UNIT_LEN]);
            assert!(!st.bootable());
            let s = manifest(&mut m, &mut st);
            assert_eq!(s[STATUS], DfuStatus::Ok as u8);
            assert_eq!(s[STATE], DfuState::DfuIdle as u8);
            // The record = (received length, CRC-32 of exactly those bytes).
            assert_eq!(st.record(), Some((image.len() as u32, crc32(&image))));
            assert!(st.bootable());
            // Blocks erased in stream order; image bytes landed; tail padded
            // with 0xFF to the 8-byte write unit (100 → 104).
            assert_eq!(st.erase_log, vec![0, 1, 2]);
            assert_eq!(st.app(image.len()), &image[..]);
            assert_eq!(st.app(2 * BLOCK + 104)[2 * BLOCK + 100..], [0xFF; 4]);
        }

        /// DNLOAD(0) straight from `dfuIDLE` is `errSTALLEDPKT`, without flash
        /// access.
        #[test]
        fn zero_length_is_an_error() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            assert!(!m.dnload(&mut st, 0, &[]));
            assert_eq!(m.state(), DfuState::Error);
            let s = m.get_status(&mut st);
            assert_eq!(s[STATUS], DfuStatus::ErrStalledPkt as u8);
            assert_eq!(s[STATE], DfuState::Error as u8);
            assert_eq!(st.record(), None);
            assert!(!st.marker_present(), "no flash access at all");
        }

        /// A download that would run past the app slot is `errADDRESS`.
        #[test]
        fn stops_at_slot_end() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            // SPEC §6.3 oversize guard (strict form): a full app slot (119
            // blocks) is accepted; the chunk that would spill into the metadata
            // block is rejected without any storage call.
            let full = vec![0xAB; APP_SLOT_SIZE as usize];
            download(&mut m, &mut st, &full);
            assert!(!m.dnload(&mut st, APP_BLOCK_COUNT as u16, &[0u8; 8]));
            assert_eq!(m.status(), DfuStatus::ErrAddress);
            assert_eq!(m.state(), DfuState::Error);
            // The metadata block was never erased or programmed through the app
            // slot calls (the FakeStorage asserts back this up for every test).
            assert_eq!(st.erase_log.len() as u32, APP_BLOCK_COUNT);
            assert!(st.erase_log.iter().all(|&b| b < APP_BLOCK_COUNT));
            assert_eq!(st.record(), None);
        }

        /// A failed marker or block erase is `errERASE`, a failed program
        /// `errWRITE`.
        #[test]
        fn storage_failures_set_status() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            st.fail_begin = true;
            assert!(!m.dnload(&mut st, 0, &[0u8; BLOCK]));
            assert_eq!(m.status(), DfuStatus::ErrErase);
            assert!(st.erase_log.is_empty(), "no app erase without the marker");

            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            st.fail_erase = true;
            assert!(!m.dnload(&mut st, 0, &[0u8; BLOCK]));
            assert_eq!(m.status(), DfuStatus::ErrErase);

            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            st.fail_program = true;
            assert!(!m.dnload(&mut st, 0, &[0u8; BLOCK]));
            assert_eq!(m.status(), DfuStatus::ErrWrite);
        }

        /// The marker of an interrupted update is kept — its block is not erased
        /// a second time — so a retry never passes through a state the SP-word
        /// fallback would boot. The next update, over the committed image, does
        /// erase it: the record has to go.
        #[test]
        fn retry_keeps_the_marker() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &valid_image(BLOCK));
            assert!(m.abort(&mut st));
            assert_eq!(st.metadata_erases, 1);
            let image = valid_image(BLOCK + 16);
            download(&mut m, &mut st, &image);
            assert!(st.marker_present());
            assert_eq!(st.metadata_erases, 1, "the retry kept the marker's block");
            manifest(&mut m, &mut st);
            assert_eq!(st.record(), Some((image.len() as u32, crc32(&image))));
            assert!(st.bootable());

            download(&mut m, &mut st, &image);
            assert_eq!(st.metadata_erases, 2);
            assert_eq!(st.record(), None);
            assert!(st.marker_present() && !st.bootable());
        }

        /// A download on the `@DataFlash` alt is `errTARGET`, without flash access.
        #[test]
        fn data_flash_alt_is_refused() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            m.set_alt(1);
            assert!(!m.dnload(&mut st, 0, &[0u8; BLOCK]));
            assert_eq!(m.status(), DfuStatus::ErrTarget);
            assert!(!st.marker_present(), "no flash access at all");
        }

        /// A block that follows a short one is `errADDRESS`: the stream no longer
        /// maps onto erase blocks.
        #[test]
        fn block_after_short_one_fails() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &[0x55; 100]); // short (final-looking) chunk
            assert!(!m.dnload(&mut st, 1, &[0x66; BLOCK])); // ...followed by more data
            assert_eq!(m.status(), DfuStatus::ErrAddress);
        }

        /// A block the host sends again (its ACK was lost) must not be
        /// appended as the next one.
        #[test]
        fn repeated_block_fails() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            let image = valid_image(3 * BLOCK);
            download(&mut m, &mut st, &image[..2 * BLOCK]);
            assert!(!m.dnload(&mut st, 1, &image[BLOCK..2 * BLOCK]));
            assert_eq!(m.status(), DfuStatus::ErrAddress);
            assert_eq!(m.state(), DfuState::Error);
            assert_eq!(st.erase_log, vec![0, 1], "no flash access for the repeat");
        }

        /// A block number that skips one is `errADDRESS`, without flash access.
        #[test]
        fn skipped_block_fails() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            let image = valid_image(3 * BLOCK);
            download(&mut m, &mut st, &image[..BLOCK]);
            assert!(!m.dnload(&mut st, 2, &image[2 * BLOCK..]));
            assert_eq!(m.status(), DfuStatus::ErrAddress);
            assert_eq!(st.erase_log, vec![0]);
        }

        #[test]
        fn must_start_at_block_zero() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            assert!(!m.dnload(&mut st, 1, &[0u8; BLOCK]));
            assert_eq!(m.status(), DfuStatus::ErrAddress);
            assert!(!st.marker_present(), "no flash access at all");

            // Nor does a finished download accept a block that would follow it.
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            let image = valid_image(BLOCK);
            download(&mut m, &mut st, &image);
            manifest(&mut m, &mut st);
            assert!(!m.dnload(&mut st, 1, &[0u8; BLOCK]));
            assert_eq!(m.status(), DfuStatus::ErrAddress);
            assert_eq!(
                st.app(BLOCK),
                &image[..],
                "the committed image is untouched"
            );
        }

        /// Block 0 in the middle of a download starts over, as in the C++.
        #[test]
        fn block_zero_restarts() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &[0x33; 2 * BLOCK]);
            let image = valid_image(BLOCK + 40);
            download(&mut m, &mut st, &image);
            assert_eq!(st.erase_log, vec![0, 1, 0, 1]);
            manifest(&mut m, &mut st);
            assert_eq!(st.record(), Some((image.len() as u32, crc32(&image))));
            assert!(st.bootable());
        }
    }

    mod manifest {
        use super::*;

        /// An image of exactly the app slot's size is committed.
        #[test]
        fn commits_full_slot_image() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            let image = valid_image(APP_SLOT_SIZE as usize);
            download(&mut m, &mut st, &image);
            manifest(&mut m, &mut st);
            assert_eq!(st.record(), Some((APP_SLOT_SIZE, crc32(&image))));
            assert!(st.bootable());
        }

        /// A commit that fails to program reports `errWRITE` (the C++
        /// `dfu_commit_image`), and the board stays parked.
        #[test]
        fn commit_failure_is_write_error() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &valid_image(BLOCK));
            st.fail_commit = true;
            assert_manifest_fails(&mut m, &mut st, DfuStatus::ErrWrite);
        }

        #[test]
        fn rejects_bad_initial_sp() {
            for sp in [0x2000_0000, SRAM_END + 8, SRAM_END - 4, 0xFFFF_FFFF] {
                let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
                let image = image_with_vectors(BLOCK, sp, (APP_BASE + 8) | 1);
                download(&mut m, &mut st, &image);
                assert_manifest_fails(&mut m, &mut st, DfuStatus::ErrFirmware);
            }
        }

        #[test]
        fn rejects_bad_entry_point() {
            let len = BLOCK as u32;
            for entry in [
                APP_BASE + 8,         // no Thumb bit
                (APP_BASE + 4) | 1,   // inside the vector words
                (APP_BASE + len) | 1, // past the image
                0x0000_0101,          // in the bootloader
            ] {
                let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
                let image = image_with_vectors(BLOCK, SRAM_END, entry);
                download(&mut m, &mut st, &image);
                assert_manifest_fails(&mut m, &mut st, DfuStatus::ErrFirmware);
            }
        }

        /// An image shorter than its own vector unit fails the size check.
        #[test]
        fn rejects_undersized_image() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &valid_image(8)[..4]);
            assert_manifest_fails(&mut m, &mut st, DfuStatus::ErrFirmware);
        }

        /// Flash that does not hold the bytes received fails the commit check
        /// with `errVERIFY`.
        #[test]
        fn rejects_crc_mismatch() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &valid_image(2 * BLOCK));
            st.flash[APP + BLOCK + 5] ^= 0x10;
            assert_manifest_fails(&mut m, &mut st, DfuStatus::ErrVerify);
        }
    }

    mod state_requests {
        use super::*;

        /// CLRSTATUS is the way out of `dfuERROR` (ABORT is refused there), and the
        /// next download starts at block 0.
        #[test]
        fn clr_status_leaves_error() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            assert!(!m.dnload(&mut st, 0, &[])); // force dfuERROR
            assert!(!m.abort(&mut st), "ABORT is invalid in dfuERROR");
            assert!(m.clr_status());
            assert_eq!(m.state(), DfuState::DfuIdle);
            assert_eq!(m.status(), DfuStatus::Ok);
            download(&mut m, &mut st, &[0x22; BLOCK]);
            assert_eq!(st.erase_log, vec![0]);
        }

        /// ABORT returns to `dfuIDLE`; the next download starts over at block 0.
        #[test]
        fn abort_discards_the_download() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &[0x33; 2 * BLOCK]);
            assert!(m.abort(&mut st));
            assert_eq!(m.state(), DfuState::DfuIdle);
            let image = valid_image(BLOCK);
            download(&mut m, &mut st, &image);
            assert_eq!(st.erase_log, vec![0, 1, 0]); // restarted at block 0
            manifest(&mut m, &mut st);
            assert_eq!(st.record(), Some((BLOCK as u32, crc32(&image))));
        }

        /// A download cut off after its first block leaves the marker,
        /// an erased vector unit and no record — the board parks.
        #[test]
        fn abort_leaves_nothing_bootable() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            let image = valid_image(3 * BLOCK);
            download(&mut m, &mut st, &image[..BLOCK]);
            assert!(m.abort(&mut st));
            assert!(st.marker_present());
            assert_eq!(st.record(), None);
            assert_eq!(st.app(VECTOR_UNIT_LEN), [0xFF; VECTOR_UNIT_LEN]);
            assert_eq!(
                st.app(BLOCK)[VECTOR_UNIT_LEN..],
                image[VECTOR_UNIT_LEN..BLOCK]
            );
            assert!(!st.bootable());
        }

        /// A request the current state does not allow stalls into `dfuERROR`, and
        /// the first failure's status is kept.
        #[test]
        fn ill_timed_request_enters_error() {
            // DNLOAD while uploading.
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            let mut buf = [0u8; 64];
            m.upload(&mut st, &mut buf).expect("upload");
            assert_eq!(m.state(), DfuState::UploadIdle);
            assert!(!m.dnload(&mut st, 0, &[0u8; 8]));
            assert_eq!(m.state(), DfuState::Error);

            // UPLOAD mid-download; the first failure's code is kept.
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &[0x77; BLOCK]);
            assert!(m.upload(&mut st, &mut buf).is_none());
            assert_eq!(m.status(), DfuStatus::ErrStalledPkt);
            st.fail_erase = true;
            assert!(!m.dnload(&mut st, 1, &[0u8; 8]));
            assert_eq!(m.status(), DfuStatus::ErrStalledPkt); // first cause kept
        }

        /// A bus reset mid-download returns to `dfuIDLE` with status OK.
        #[test]
        fn bus_reset_returns_to_idle() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &[0x88; BLOCK]);
            m.bus_reset(&mut st);
            assert_eq!(m.state(), DfuState::DfuIdle);
            assert_eq!(m.status(), DfuStatus::Ok);
            assert_eq!(m.received_len(), 0);
        }

        /// In a stable state GETSTATUS and GETSTATE only report; CLRSTATUS outside
        /// `dfuERROR` stalls.
        #[test]
        fn get_status_only_reports() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            let s = m.get_status(&mut st);
            assert_eq!(s, [0, 0, 0, 0, DfuState::DfuIdle as u8, 0]);
            assert_eq!(m.get_state(), DfuState::DfuIdle as u8);
            assert!(!m.clr_status(), "CLRSTATUS outside dfuERROR stalls");
        }
    }

    mod upload {
        use super::*;

        /// The upload is the app slot, 119 blocks, and stops before the metadata
        /// block (the C++ `tud_dfu_upload_cb`).
        #[test]
        fn streams_slot_then_short_frame() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            for (i, byte) in st.flash.iter_mut().enumerate() {
                *byte = (i % 249) as u8;
            }
            let mut collected = Vec::new();
            let mut buf = [0u8; TRANSFER_SIZE];
            loop {
                let got = m.upload(&mut st, &mut buf).expect("upload stalled");
                collected.extend_from_slice(&buf[..got]);
                if got < buf.len() {
                    break;
                }
            }
            assert_eq!(collected, st.app(APP_SLOT_SIZE as usize));
            assert_eq!(collected.len(), 119 * BLOCK);
            assert_eq!(m.state(), DfuState::DfuIdle);
        }

        /// An upload returns what flash holds: while an update is staged, the
        /// vector unit reads erased and the rest of block 0 as downloaded.
        #[test]
        fn staged_vector_unit_reads_erased() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            let image = valid_image(BLOCK);
            download(&mut m, &mut st, &image);
            assert!(m.abort(&mut st));
            let mut buf = [0u8; TRANSFER_SIZE];
            assert_eq!(m.upload(&mut st, &mut buf), Some(BLOCK));
            assert_eq!(buf[..VECTOR_UNIT_LEN], [0xFF; VECTOR_UNIT_LEN]);
            assert_eq!(buf[VECTOR_UNIT_LEN..], image[VECTOR_UNIT_LEN..]);
        }

        /// The `@DataFlash` alt uploads the 8 KiB data flash and stops.
        #[test]
        fn data_flash_stops_at_end() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            m.set_alt(1);
            let mut collected = Vec::new();
            let mut buf = [0u8; TRANSFER_SIZE];
            loop {
                let got = m.upload(&mut st, &mut buf).expect("upload stalled");
                collected.extend_from_slice(&buf[..got]);
                if got < buf.len() {
                    break;
                }
            }
            assert_eq!(collected, st.data_flash);
        }

        /// A storage read failure stalls the upload into `dfuERROR`.
        #[test]
        fn read_failure_stalls() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            st.fail_read = true;
            assert!(m.upload(&mut st, &mut [0u8; 64]).is_none());
            assert_eq!(m.status(), DfuStatus::ErrStalledPkt);
        }
    }

    mod ownership {
        use super::*;

        /// Block 0 fails with `errWRITE`, before any flash access,
        /// while the CAN transport owns flash.
        #[test]
        fn refused_while_can_owns() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            st.can_owns = true;
            assert!(!m.dnload(&mut st, 0, &valid_image(BLOCK)));
            assert_eq!(m.status(), DfuStatus::ErrWrite);
            assert_eq!(m.state(), DfuState::Error);
            assert!(!st.owns_flash());
            assert!(!st.marker_present() && st.erase_log.is_empty());
        }

        /// The download owns flash from block 0 until its manifest has run.
        #[test]
        fn held_until_manifest() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            assert!(!st.owns_flash());
            download(&mut m, &mut st, &valid_image(2 * BLOCK));
            assert!(st.owns_flash());
            assert!(m.dnload(&mut st, 0, &[]));
            assert!(st.owns_flash(), "still owned until the manifest has run");
            m.get_status(&mut st);
            assert!(!st.owns_flash());
            assert!(st.bootable());
        }

        #[test]
        fn failed_manifest_releases() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &image_with_vectors(BLOCK, 0, 0));
            assert_manifest_fails(&mut m, &mut st, DfuStatus::ErrFirmware);
            assert!(!st.owns_flash());
        }

        #[test]
        fn abort_and_reset_release() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &valid_image(BLOCK));
            assert!(m.abort(&mut st));
            assert!(!st.owns_flash());

            download(&mut m, &mut st, &valid_image(BLOCK));
            m.bus_reset(&mut st);
            assert!(!st.owns_flash());
        }

        #[test]
        fn every_failure_releases() {
            // The marker could not be put in place.
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            st.fail_begin = true;
            assert!(!m.dnload(&mut st, 0, &[0u8; BLOCK]));
            assert!(!st.owns_flash());

            // A flash failure mid-download.
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &valid_image(BLOCK));
            st.fail_program = true;
            assert!(!m.dnload(&mut st, 1, &[0u8; BLOCK]));
            assert!(!st.owns_flash());

            // A block out of order.
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &valid_image(BLOCK));
            assert!(!m.dnload(&mut st, 5, &[0u8; BLOCK]));
            assert!(!st.owns_flash());

            // A request invalid mid-download.
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &valid_image(BLOCK));
            assert!(m.upload(&mut st, &mut [0u8; 64]).is_none());
            assert!(!st.owns_flash());
        }

        /// Once ownership ended (the caller's timeout, VBUS removal) the next
        /// block is `errADDRESS` and a manifest `errNOTDONE`, without flash
        /// access (the fake asserts ownership on every flash call).
        #[test]
        fn lost_ownership_stops_download() {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            let image = valid_image(2 * BLOCK);
            download(&mut m, &mut st, &image[..BLOCK]);
            st.release_flash();
            assert!(!m.dnload(&mut st, 1, &image[BLOCK..]));
            assert_eq!(m.status(), DfuStatus::ErrAddress);

            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &image);
            st.release_flash();
            assert_manifest_fails(&mut m, &mut st, DfuStatus::ErrNotDone);
        }
    }

    mod string_descriptor {
        use super::*;

        /// bLength is one byte, so 126 bytes of text is the most a
        /// string descriptor holds; longer text is refused, never wrapped.
        #[test]
        fn refuses_overlong_text() {
            let mut buf = [0u8; TRANSFER_SIZE];
            let longest = [b'a'; 126];
            let descriptor = string_descriptor(&mut buf, &longest).expect("fits");
            assert_eq!(descriptor.len(), 254);
            assert_eq!(descriptor[..4], [254, DESC_STRING, b'a', 0]);
            assert_eq!(string_descriptor(&mut buf, &[b'a'; 127]), None);
            assert_eq!(string_descriptor(&mut buf, &[b'a'; 2000]), None);
        }
    }

    mod in_packets {
        use super::super::*;

        /// (packet count, whether the last one is zero-length) for a reply of
        /// `reply` bytes to a request of `requested` bytes.
        fn shape(reply: usize, requested: u16) -> (usize, bool) {
            let data: Vec<u8> = (0..reply).map(|i| i as u8).collect();
            let packets: Vec<&[u8]> = in_packets(&data, requested).collect();
            let sent: Vec<u8> = packets.concat();
            assert_eq!(sent, &data[..reply.min(usize::from(requested))]);
            let (last, full) = packets.split_last().expect("at least one packet");
            assert!(full.iter().all(|p| p.len() == EP0_MAX_PACKET_SIZE));
            (packets.len(), last.is_empty())
        }

        #[test]
        fn cuts_reply_to_requested_length() {
            assert_eq!(shape(18, 8), (1, false));
            assert_eq!(shape(64, 8), (1, false));
            assert_eq!(shape(128, 8), (1, false));
            assert_eq!(shape(128, 64), (1, false));
        }

        /// A reply shorter than requested ends with its short packet.
        #[test]
        fn short_reply_is_one_packet() {
            assert_eq!(shape(18, 64), (1, false));
            assert_eq!(shape(18, 255), (1, false));
        }

        /// A reply of exactly the requested length needs no zero-length packet.
        #[test]
        fn exact_length_adds_no_packet() {
            assert_eq!(shape(64, 64), (1, false));
        }

        /// A reply of whole packets, shorter than requested, ends with a
        /// zero-length packet.
        #[test]
        fn whole_packets_add_zero_packet() {
            assert_eq!(shape(64, 255), (2, true));
            assert_eq!(shape(128, 255), (3, true));
        }

        #[test]
        fn empty_reply_is_zero_packet() {
            assert_eq!(shape(0, 64), (1, true));
        }

        /// A request for 0 bytes has no data stage at all.
        #[test]
        fn zero_length_request_sends_nothing() {
            assert_eq!(in_packets(&[1, 2, 3], 0).count(), 0);
        }
    }

    mod device {
        use super::super::*;
        use super::FakeStorage;

        const IN: u8 = 0x80;

        /// A unique ID with a leading zero digit, zero words and digits above 9.
        const UNIQUE_ID: [u32; 4] = [0x0123_ABCD, 0, 0xFFFF_FFFF, 0x89EF_4567];

        /// A device without a provisioned unit serial.
        fn new_device(config: &DfuConfig) -> DfuDevice<'_> {
            DfuDevice::new(config, &UnitSerial::NONE, UNIQUE_ID)
        }

        /// The unit serial a board provisioned with `text` reports.
        fn unit_serial(text: &[u8]) -> UnitSerial {
            crate::serial_record::parse(&crate::serial_record::build_record(text))
                .expect("valid record")
        }

        fn setup_bytes(request_type: u8, request: u8, value: u16, index: u16, len: u16) -> [u8; 8] {
            let (v, i, l) = (value.to_le_bytes(), index.to_le_bytes(), len.to_le_bytes());
            [request_type, request, v[0], v[1], i[0], i[1], l[0], l[1]]
        }

        /// Run one request without host data; `Some(reply)` when it is served
        /// (the reply is empty for host-to-device requests), `None` on a stall.
        fn request(device: &mut DfuDevice, st: &mut FakeStorage, raw: [u8; 8]) -> Option<Vec<u8>> {
            let req = device.setup(st, raw)?;
            if req.is_in() {
                let mut buf = [0u8; TRANSFER_SIZE];
                let reply = device.control_in(st, &req, &mut buf)?;
                Some(in_packets(reply, req.length).collect::<Vec<_>>().concat())
            } else {
                device.control_out(st, &req, &[]).map(|_| Vec::new())
            }
        }

        fn string(device: &mut DfuDevice, index: u8) -> Option<String> {
            let raw = setup_bytes(
                IN,
                REQ_GET_DESCRIPTOR,
                0x0300 | u16::from(index),
                0x0409,
                255,
            );
            let reply = request(device, &mut FakeStorage::new(), raw)?;
            assert_eq!(usize::from(reply[0]), reply.len());
            assert_eq!(reply[1], DESC_STRING);
            let units: Vec<u16> = reply[2..]
                .as_chunks::<2>()
                .0
                .iter()
                .map(|&unit| u16::from_le_bytes(unit))
                .collect();
            Some(String::from_utf16(&units).expect("UTF-16"))
        }

        #[test]
        fn setup_decodes_little_endian_fields() {
            let req = Setup::parse([0xA1, 0x03, 0x34, 0x12, 0x78, 0x56, 0x06, 0x00]);
            assert_eq!(
                req,
                Setup {
                    request_type: 0xA1,
                    request: 0x03,
                    value: 0x1234,
                    index: 0x5678,
                    length: 6,
                }
            );
            assert!(req.is_in());
            assert!(!Setup::parse([0x21, 1, 0, 0, 0, 0, 0, 8]).is_in());
        }

        #[test]
        fn serves_standard_and_class_requests() {
            let config = DfuConfig::default();
            let served = [
                setup_bytes(IN, REQ_GET_DESCRIPTOR, 0x0100, 0, 18),
                setup_bytes(IN, REQ_GET_DESCRIPTOR, 0x0200, 0, 255),
                setup_bytes(IN, REQ_GET_CONFIGURATION, 0, 0, 1),
                setup_bytes(IN, REQ_GET_STATUS, 0, 0, 2),
                setup_bytes(IN | 1, REQ_GET_STATUS, 0, 0, 2),
                setup_bytes(IN | 2, REQ_GET_STATUS, 0, 0, 2),
                setup_bytes(IN | 1, REQ_GET_INTERFACE, 0, 0, 1),
                setup_bytes(0, REQ_SET_ADDRESS, 5, 0, 0),
                setup_bytes(0, REQ_SET_CONFIGURATION, 1, 0, 0),
                setup_bytes(0, REQ_SET_CONFIGURATION, 0, 0, 0),
                setup_bytes(1, REQ_SET_INTERFACE, 1, 0, 0),
                setup_bytes(IN | 0x21, DFU_GETSTATUS, 0, 0, 6),
                setup_bytes(IN | 0x21, DFU_GETSTATE, 0, 0, 1),
                setup_bytes(IN | 0x21, DFU_UPLOAD, 0, 0, 64),
                setup_bytes(0x21, DFU_ABORT, 0, 0, 0),
                setup_bytes(0x21, DFU_DETACH, 1000, 0, 0),
            ];
            for raw in served {
                let mut device = new_device(&config);
                assert!(
                    request(&mut device, &mut FakeStorage::new(), raw).is_some(),
                    "{raw:02x?} stalled"
                );
            }
        }

        #[test]
        fn stalls_everything_else() {
            let config = DfuConfig::default();
            let stalled = [
                // Descriptors a full-speed USB 2.00 device does not have.
                setup_bytes(IN, REQ_GET_DESCRIPTOR, 0x0600, 0, 10), // device qualifier
                setup_bytes(IN, REQ_GET_DESCRIPTOR, 0x0F00, 0, 5),  // BOS
                setup_bytes(IN, REQ_GET_DESCRIPTOR, 0x0306, 0x0409, 255), // string 6
                // Standard requests outside the served subset.
                setup_bytes(0, 1, 1, 0, 0),       // CLEAR_FEATURE
                setup_bytes(0, 3, 1, 0, 0),       // SET_FEATURE
                setup_bytes(0, 7, 0x0100, 0, 18), // SET_DESCRIPTOR
                setup_bytes(IN | 2, 12, 0, 0, 2), // SYNCH_FRAME
                setup_bytes(0, REQ_SET_ADDRESS, 0, 0, 0),
                setup_bytes(0, REQ_SET_ADDRESS, 128, 0, 0),
                setup_bytes(0, REQ_SET_CONFIGURATION, 2, 0, 0),
                setup_bytes(1, REQ_SET_INTERFACE, 2, 0, 0),
                // Right request, wrong recipient or direction.
                setup_bytes(IN, REQ_GET_INTERFACE, 0, 0, 1),
                setup_bytes(1, REQ_SET_CONFIGURATION, 1, 0, 0),
                setup_bytes(IN | 0x20, DFU_GETSTATUS, 0, 0, 6), // class, device
                setup_bytes(0x21, DFU_GETSTATUS, 0, 0, 0),
                setup_bytes(IN | 0x21, DFU_DNLOAD, 0, 0, 8),
                // Another interface.
                setup_bytes(IN | 0x21, DFU_GETSTATUS, 0, 1, 6),
                setup_bytes(IN | 1, REQ_GET_INTERFACE, 0, 1, 1),
                // Vendor requests, unknown class requests.
                setup_bytes(IN | 0x40, 0, 0, 0, 8),
                setup_bytes(IN | 0x21, 7, 0, 0, 1),
                // DFU requests invalid in dfuIDLE.
                setup_bytes(0x21, DFU_CLRSTATUS, 0, 0, 0),
                setup_bytes(0x21, DFU_DNLOAD, 0, 0, 0),
            ];
            for raw in stalled {
                let mut device = new_device(&config);
                assert!(
                    request(&mut device, &mut FakeStorage::new(), raw).is_none(),
                    "{raw:02x?} served"
                );
            }
        }

        /// The device descriptor is the C++ bootloader's, byte for byte.
        #[test]
        fn device_descriptor_matches_cpp() {
            let config = DfuConfig::default();
            let mut device = new_device(&config);
            let raw = setup_bytes(IN, REQ_GET_DESCRIPTOR, 0x0100, 0, 64);
            let reply = request(&mut device, &mut FakeStorage::new(), raw).expect("served");
            assert_eq!(
                reply,
                [18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x41, 0x23, 0x69, 0x03, 0x00, 0x01, 1, 2, 3, 1]
            );
        }

        /// The configuration descriptor: one DFU interface with two alt settings
        /// and the functional descriptor.
        #[test]
        fn configuration_declares_two_alts() {
            let config = DfuConfig::default();
            let mut device = new_device(&config);
            let raw = setup_bytes(IN, REQ_GET_DESCRIPTOR, 0x0200, 0, 255);
            let reply = request(&mut device, &mut FakeStorage::new(), raw).expect("served");
            assert_eq!(reply.len(), 36);
            assert_eq!(&reply[..9], [9, 2, 36, 0, 1, 1, 0, 0x80, 50]);
            assert_eq!(&reply[9..18], [9, 4, 0, 0, 0, 0xFE, 1, 2, 4]);
            assert_eq!(&reply[18..27], [9, 4, 0, 1, 0, 0xFE, 1, 2, 5]);
            // bmAttributes, wDetachTimeOut 1000, wTransferSize 2048, and
            // bcdDFUVersion as TinyUSB's `TUD_DFU_DESCRIPTOR` emits it.
            assert_eq!(
                &reply[27..],
                [9, 0x21, 0x07, 0xE8, 0x03, 0x00, 0x08, 0x01, 0x01]
            );
        }

        /// The language ID, the default manufacturer and product names, and the
        /// two memory-layout strings.
        #[test]
        fn strings_default_names_and_layouts() {
            let config = DfuConfig::default();
            let mut device = new_device(&config);
            let raw = setup_bytes(IN, REQ_GET_DESCRIPTOR, 0x0300, 0, 255);
            let lang = request(&mut device, &mut FakeStorage::new(), raw).expect("served");
            assert_eq!(lang, [4, 3, 0x09, 0x04]);
            assert_eq!(string(&mut device, 1).as_deref(), Some("Arduino"));
            assert_eq!(string(&mut device, 2).as_deref(), Some("UNO R4 Minima DFU"));
            assert_eq!(
                string(&mut device, 4).as_deref(),
                Some("@CodeFlash /0x00000000/8*2Ka,119*2Kg,1*2Ka")
            );
            assert_eq!(
                string(&mut device, 5).as_deref(),
                Some("@DataFlash /0x08000000/8*1Kg")
            );
            assert_eq!(string(&mut device, 6), None);
            assert_eq!(string(&mut device, 0xEE), None);
        }

        /// Without a provisioned serial, string 3 is the unique ID, word 0
        /// first, eight upper-case hex digits per word (the C++ `idString`):
        /// 66 bytes, so more than one EP0 packet.
        #[test]
        fn serial_is_unique_id_hex() {
            let config = DfuConfig::default();
            let mut device = new_device(&config);
            assert_eq!(
                string(&mut device, 3).as_deref(),
                Some("0123ABCD00000000FFFFFFFF89EF4567")
            );
            let mut other = DfuDevice::new(&config, &UnitSerial::NONE, [1, 2, 3, 4]);
            assert_eq!(
                string(&mut other, 3).as_deref(),
                Some("00000001000000020000000300000004")
            );
            // A valid record with serial length 0 is no serial either.
            let empty = unit_serial(b"");
            let mut device = DfuDevice::new(&config, &empty, UNIQUE_ID);
            assert_eq!(
                string(&mut device, 3).as_deref(),
                Some("0123ABCD00000000FFFFFFFF89EF4567")
            );
        }

        /// A provisioned unit serial is string 3, in place of the unique ID;
        /// the device descriptor's iSerialNumber names that string.
        #[test]
        fn serial_is_provisioned_serial() {
            let config = DfuConfig::default();
            for text in ["A7-000-IDU", "A7-1000-IDU", "A7-999999-ODU"] {
                let serial = unit_serial(text.as_bytes());
                let mut device = DfuDevice::new(&config, &serial, UNIQUE_ID);
                assert_eq!(string(&mut device, 3).as_deref(), Some(text));
            }
            // The longest serial: 32 characters, a 66-byte descriptor.
            let longest = "S".repeat(32);
            let serial = unit_serial(longest.as_bytes());
            let mut device = DfuDevice::new(&config, &serial, UNIQUE_ID);
            assert_eq!(string(&mut device, 3), Some(longest));
            assert_eq!(DEVICE_DESCRIPTOR[16], STRING_SERIAL);
        }

        /// The config block's names replace the default ones.
        #[test]
        fn strings_use_config_names() {
            let mut config = DfuConfig::default();
            config.manufacturer[..4].copy_from_slice(b"Acme");
            config.manufacturer_len = 4;
            config.product = [b'x'; dfu_config::NAME_LEN];
            config.product_len = 32;
            let mut device = new_device(&config);
            assert_eq!(string(&mut device, 1).as_deref(), Some("Acme"));
            assert_eq!(string(&mut device, 2), Some("x".repeat(32)));
        }

        #[test]
        fn configuration_and_interface_read_back() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (new_device(&config), FakeStorage::new());
            let get_config = setup_bytes(IN, REQ_GET_CONFIGURATION, 0, 0, 1);
            let get_alt = setup_bytes(IN | 1, REQ_GET_INTERFACE, 0, 0, 1);
            assert_eq!(request(&mut device, &mut st, get_config), Some(vec![0]));

            let req = device
                .setup(&mut st, setup_bytes(0, REQ_SET_CONFIGURATION, 1, 0, 0))
                .expect("decoded");
            assert_eq!(
                device.control_out(&mut st, &req, &[]),
                Some(Accepted::Mounted)
            );
            assert_eq!(request(&mut device, &mut st, get_config), Some(vec![1]));

            let set_alt = setup_bytes(1, REQ_SET_INTERFACE, 1, 0, 0);
            assert!(request(&mut device, &mut st, set_alt).is_some());
            assert_eq!(request(&mut device, &mut st, get_alt), Some(vec![1]));

            device.bus_reset(&mut st);
            assert!(!device.connected());
            assert_eq!(request(&mut device, &mut st, get_config), Some(vec![0]));
            assert!(device.connected());
            assert_eq!(request(&mut device, &mut st, get_alt), Some(vec![0]));
        }

        #[test]
        fn download_and_status_through_requests() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (new_device(&config), FakeStorage::new());
            let req = device
                .setup(&mut st, setup_bytes(0x21, DFU_DNLOAD, 0, 0, 16))
                .expect("decoded");
            assert_eq!(
                device.control_out(&mut st, &req, &[0xA5; 16]),
                Some(Accepted::Block)
            );
            assert_eq!(device.received_len(), 16);
            let get_status = setup_bytes(IN | 0x21, DFU_GETSTATUS, 0, 0, 6);
            assert_eq!(
                request(&mut device, &mut st, get_status),
                Some(vec![0, 0, 0, 0, DfuState::DnloadIdle as u8, 0])
            );
            let get_state = setup_bytes(IN | 0x21, DFU_GETSTATE, 0, 0, 1);
            assert_eq!(
                request(&mut device, &mut st, get_state),
                Some(vec![DfuState::DnloadIdle as u8])
            );
        }

        /// Every (re)enumeration ends a download (the C++ `tud_mount_cb` and
        /// `tud_umount_cb`), and only a change of configuration counts.
        #[test]
        fn configuration_change_releases_flash() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (new_device(&config), FakeStorage::new());
            let set_configuration = |device: &mut DfuDevice, st: &mut FakeStorage, value| {
                let req = device
                    .setup(st, setup_bytes(0, REQ_SET_CONFIGURATION, value, 0, 0))
                    .expect("decoded");
                device.control_out(st, &req, &[])
            };
            assert_eq!(
                set_configuration(&mut device, &mut st, 0),
                Some(Accepted::Plain)
            );
            assert_eq!(
                set_configuration(&mut device, &mut st, 1),
                Some(Accepted::Mounted)
            );

            st.owner = true;
            assert_eq!(
                set_configuration(&mut device, &mut st, 1),
                Some(Accepted::Plain)
            );
            assert!(
                st.owns_flash(),
                "the same configuration again changes nothing"
            );
            assert_eq!(
                set_configuration(&mut device, &mut st, 0),
                Some(Accepted::Unmounted)
            );
            assert!(!st.owns_flash());

            st.owner = true;
            assert_eq!(
                set_configuration(&mut device, &mut st, 1),
                Some(Accepted::Mounted)
            );
            assert!(!st.owns_flash());

            st.owner = true;
            device.bus_reset(&mut st);
            assert!(!st.owns_flash());
        }

        /// DFU_DETACH is handed to the caller, which resets.
        #[test]
        fn detach_reaches_the_caller() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (new_device(&config), FakeStorage::new());
            let req = device
                .setup(&mut st, setup_bytes(0x21, DFU_DETACH, 1000, 0, 0))
                .expect("decoded");
            assert_eq!(
                device.control_out(&mut st, &req, &[]),
                Some(Accepted::Detach)
            );
        }

        /// A DNLOAD longer than wTransferSize is stalled, and
        /// the download it belonged to ends in `dfuERROR`.
        #[test]
        fn oversized_download_stalls_into_error() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (new_device(&config), FakeStorage::new());
            let get_status = setup_bytes(IN | 0x21, DFU_GETSTATUS, 0, 0, 6);
            assert!(device
                .setup(&mut st, setup_bytes(0x21, DFU_DNLOAD, 0, 0, 2048))
                .is_some());
            assert_eq!(
                request(&mut device, &mut st, get_status),
                Some(vec![0, 0, 0, 0, DfuState::DfuIdle as u8, 0])
            );

            st.owner = true;
            assert!(device
                .setup(&mut st, setup_bytes(0x21, DFU_DNLOAD, 0, 0, 2049))
                .is_none());
            assert!(!st.owns_flash());
            assert_eq!(
                request(&mut device, &mut st, get_status),
                Some(vec![
                    DfuStatus::ErrStalledPkt as u8,
                    0,
                    0,
                    0,
                    DfuState::Error as u8,
                    0
                ])
            );
        }

        /// A DNLOAD announced with `wLength` > 0 whose data stage the host
        /// ended early is neither a short block nor the end of the download.
        #[test]
        fn short_data_stage_fails_download() {
            let config = DfuConfig::default();
            let dnload = |block, len| setup_bytes(0x21, DFU_DNLOAD, block, 0, len);
            let get_status = setup_bytes(IN | 0x21, DFU_GETSTATUS, 0, 0, 6);
            let stalled_pkt = vec![
                DfuStatus::ErrStalledPkt as u8,
                0,
                0,
                0,
                DfuState::Error as u8,
                0,
            ];
            let block = [0xA5; TRANSFER_SIZE];

            // A short packet in block 0's data stage: nothing is written.
            let (mut device, mut st) = (new_device(&config), FakeStorage::new());
            let req = device.setup(&mut st, dnload(0, 2048)).expect("decoded");
            assert_eq!(device.control_out(&mut st, &req, &block[..100]), None);
            assert!(st.erase_log.is_empty() && !st.marker_present());
            assert_eq!(
                request(&mut device, &mut st, get_status),
                Some(stalled_pkt.clone())
            );

            // A zero-length packet mid-download: not the manifest.
            let (mut device, mut st) = (new_device(&config), FakeStorage::new());
            let req = device.setup(&mut st, dnload(0, 2048)).expect("decoded");
            assert_eq!(
                device.control_out(&mut st, &req, &block),
                Some(Accepted::Block)
            );
            assert!(request(&mut device, &mut st, get_status).is_some());
            let req = device.setup(&mut st, dnload(1, 2048)).expect("decoded");
            assert_eq!(device.control_out(&mut st, &req, &[]), None);
            assert!(!st.owns_flash());
            assert_eq!(request(&mut device, &mut st, get_status), Some(stalled_pkt));
            assert_eq!(st.record(), None);
        }

        /// `wLength` 0 is what completes a download: the next GETSTATUS runs
        /// the manifest.
        #[test]
        fn zero_wlength_reaches_manifest() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (new_device(&config), FakeStorage::new());
            let image = super::valid_image(64);
            let get_status = setup_bytes(IN | 0x21, DFU_GETSTATUS, 0, 0, 6);
            let get_state = setup_bytes(IN | 0x21, DFU_GETSTATE, 0, 0, 1);
            let req = device
                .setup(&mut st, setup_bytes(0x21, DFU_DNLOAD, 0, 0, 64))
                .expect("decoded");
            assert_eq!(
                device.control_out(&mut st, &req, &image),
                Some(Accepted::Block)
            );
            assert!(request(&mut device, &mut st, get_status).is_some());
            let complete = setup_bytes(0x21, DFU_DNLOAD, 1, 0, 0);
            assert_eq!(request(&mut device, &mut st, complete), Some(Vec::new()));
            assert_eq!(
                request(&mut device, &mut st, get_state),
                Some(vec![DfuState::ManifestSync as u8])
            );
            assert_eq!(
                request(&mut device, &mut st, get_status),
                Some(vec![0, 0, 0, 0, DfuState::DfuIdle as u8, 0])
            );
            assert!(st.bootable());
        }

        /// Any other request with a data stage shorter than announced is
        /// stalled without touching the DFU state.
        #[test]
        fn other_short_data_stage_stalls() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (new_device(&config), FakeStorage::new());
            let req = device
                .setup(&mut st, setup_bytes(0x21, DFU_ABORT, 0, 0, 8))
                .expect("decoded");
            assert_eq!(device.control_out(&mut st, &req, &[0; 4]), None);
            assert_eq!(
                device.control_out(&mut st, &req, &[0; 8]),
                Some(Accepted::Plain)
            );
            let get_status = setup_bytes(IN | 0x21, DFU_GETSTATUS, 0, 0, 6);
            assert_eq!(
                request(&mut device, &mut st, get_status),
                Some(vec![0, 0, 0, 0, DfuState::DfuIdle as u8, 0])
            );
        }

        /// Any other host-to-device request with a data stage that long is
        /// stalled without touching the DFU state.
        #[test]
        fn other_oversized_data_stage_stalls() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (new_device(&config), FakeStorage::new());
            assert!(device
                .setup(&mut st, setup_bytes(0x21, DFU_ABORT, 0, 0, 2049))
                .is_none());
            let get_state = setup_bytes(IN | 0x21, DFU_GETSTATE, 0, 0, 1);
            assert_eq!(
                request(&mut device, &mut st, get_state),
                Some(vec![DfuState::DfuIdle as u8])
            );
        }
    }
}
