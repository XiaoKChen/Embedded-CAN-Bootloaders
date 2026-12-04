//! USB DFU 1.1 device logic for parked mode: SETUP decode, descriptors, requests, state machine.
//!
//! Everything about the bootloader's USB DFU device that needs no hardware (SPEC §6.1–6.3,
//! R36–R38). The firmware's `tasks/usb_dfu.rs` moves EP0 packets and flash blocks; this module
//! decides what they mean. It is the counterpart of the C++ bootloader's `usb_descriptors.c`,
//! the `tud_dfu_*` callbacks of its `main.c`, and the parts of TinyUSB's device stack and DFU
//! class those sit on.
//!
//! Owns:        the USB identity and descriptors (VID/PID, the memory-layout strings), the
//!              standard-request subset below, the DFU class requests ([`DfuDevice`]), the DFU
//!              state machine ([`DfuMachine`]), the storage seam it drives ([`DfuStorage`]) and
//!              the control-IN packetisation rule ([`in_packets`]).
//! Not here:    moving EP0 packets (`bootloader/src/drivers/usbfs.rs`); flash access, the LED
//!              and the DETACH reset (`bootloader/src/tasks/usb_dfu.rs`); reading the config
//!              block (`dfu_config`, `bootloader/src/main.rs`).
//! Invariants:  downloads clamp at the 119-block app slot (SPEC §6.3 oversize guard); the
//!              metadata block is written only by the manifest (R38). No request panics on any
//!              SETUP bytes.
//! Errors:      a request this device does not serve is answered `None`, and the caller stalls
//!              EP0; [`DfuMachine`] reports [`StorageError`] through DFU status codes.
//!              The types derive plain `Debug` only, as the rest of this crate does; the
//!              firmware logs their wire values.
//! Depends on:  `crc32`, `dfu_config`, `memory_map`.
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
//! # DFU state chart
//!
//! DFU 1.1 §A.2 with a sync-completion shortcut: flash work finishes inside the request, so
//! `dfuDNBUSY`/`dfuMANIFEST` are never entered and every GETSTATUS answers with bwPollTimeout
//! = 0.
//!
//! ```text
//! dfuIDLE --DNLOAD(len>0: erase+program block)--> dfuDNLOAD-SYNC
//!   dfuDNLOAD-SYNC --GETSTATUS--> dfuDNLOAD-IDLE
//!   dfuDNLOAD-IDLE --DNLOAD(len>0)--> dfuDNLOAD-SYNC          (next block)
//!   dfuDNLOAD-IDLE --DNLOAD(len=0)--> dfuMANIFEST-SYNC
//!   dfuMANIFEST-SYNC --GETSTATUS: manifest (R38)--> dfuIDLE   (manifestation-tolerant)
//! dfuIDLE --UPLOAD--> dfuUPLOAD-IDLE --short frame--> dfuIDLE
//! any --guard/storage failure--> dfuERROR --CLRSTATUS--> dfuIDLE
//! any (device level) --DETACH--> the caller drains and resets (SPEC §6.1)
//! ```
//!
//! Guards owned by the machine (SPEC §6.3 / R38):
//!
//! - zero-length download (DNLOAD(0) straight from dfuIDLE) → `dfuERROR`;
//! - writes beyond `APP_SLOT_SIZE` (119 blocks) → `errADDRESS`, which also keeps the metadata
//!   block out of `erase_block` / `program_block` reach entirely;
//! - metadata written **only** on a successful manifest of a `0 < len ≤ APP_SLOT_SIZE` image,
//!   with the CRC-32 recomputed from flash; read-back/flash failures *skip* the write-back (the
//!   image boots via the stock SP-check fallback — degraded validation, never a brick).

use crate::crc32::Crc32;
use crate::dfu_config::{self, DfuConfig};
use crate::memory_map::{
    APP_BLOCK_COUNT, APP_SLOT_SIZE, BOOT_SIZE, CODE_FLASH_SIZE, FLASH_BLOCK_SIZE, FLASH_WRITE_UNIT,
};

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
/// - `1*2Ka` read-only block = the metadata block: uploads read through it, and only the
///   machine's manifest writes it (R38);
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
    APP_BLOCK_COUNT == 119 && WRITABLE_BLOCKS == 119 + 1,
    "CODE_FLASH_LAYOUT '119*2Kg,1*2Ka' desynced from the app slot + metadata block"
);
const _: () = assert!(
    (8 + 119 + 1) * FLASH_BLOCK_SIZE == CODE_FLASH_SIZE,
    "CODE_FLASH_LAYOUT block counts must tile the code flash exactly"
);

/// String-descriptor indices. 1–3 are the device's (3, the serial number, is
/// not provided); the layout strings sit at 4 and 5 as in the C++ descriptors.
const STRING_MANUFACTURER: u8 = 1;
const STRING_PRODUCT: u8 = 2;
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

/// bcdDFUVersion 1.1.
const DFU_VERSION_BCD: u16 = 0x0110;

/// Device descriptor: the C++ bootloader's USB identity — bDeviceClass 0 (one
/// function, no IAD), EP0 64 B, one configuration, no serial-number string.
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
        0, // iSerialNumber: none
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
/// `text` is at most 127 bytes (every caller's is under 50).
fn string_descriptor<'a>(buf: &'a mut [u8; TRANSFER_SIZE], text: &[u8]) -> &'a [u8] {
    let (header, units) = buf.split_at_mut(2);
    for (unit, &byte) in units.chunks_exact_mut(2).zip(text) {
        unit[0] = byte;
        unit[1] = 0;
    }
    let len = 2 + 2 * text.len();
    header[0] = len as u8; // lossless: text.len() ≤ 127
    header[1] = DESC_STRING;
    &buf[..len]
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
    /// SET_CONFIGURATION selected the configuration (C++ `tud_mount_cb`).
    Mounted,
    /// SET_CONFIGURATION(0) (C++ `tud_umount_cb`).
    Unmounted,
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
    /// SET_CONFIGURATION(1) seen since the last bus reset.
    configured: bool,
    /// The DFU interface's current alt setting.
    alt: u8,
    /// A SETUP arrived since the last bus reset (TinyUSB's `connected`).
    connected: bool,
}

impl<'a> DfuDevice<'a> {
    /// A device in `dfuIDLE`, unconfigured, taking its names from `config`.
    #[must_use]
    pub fn new(config: &'a DfuConfig) -> Self {
        Self {
            machine: DfuMachine::new(),
            config,
            configured: false,
            alt: 0,
            connected: false,
        }
    }

    /// USB bus reset = the host re-enumerated; a half-done session is void.
    pub fn bus_reset(&mut self) {
        self.machine.bus_reset();
        self.configured = false;
        self.alt = 0;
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
    /// than [`TRANSFER_SIZE`] (nothing this device serves).
    ///
    /// Answer a request for which [`Setup::is_in`] holds with
    /// [`Self::control_in`]; receive the data stage of any other and pass it
    /// to [`Self::control_out`].
    pub fn setup(&mut self, raw: [u8; 8]) -> Option<Setup> {
        self.connected = true;
        let req = Setup::parse(raw);
        if req.request_type & RECIPIENT_MASK == RECIPIENT_INTERFACE
            && req.index != u16::from(DFU_INTERFACE)
        {
            return None;
        }
        if !req.is_in() && usize::from(req.length) > TRANSFER_SIZE {
            return None;
        }
        Some(req)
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
                buf[0] = self.alt;
                1
            }
            (CLASS_INTERFACE, DFU_GETSTATUS) => {
                // Manifestation (metadata write-back, R38) runs inside this
                // call when a download just completed.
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
                let text = match index {
                    0 => return Some(&LANG_ID_DESCRIPTOR),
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
                Some(string_descriptor(buf, text))
            }
            _ => None,
        }
    }

    /// Act on a host-to-device request and its data stage (`data` is empty
    /// when the request has none); `None` stalls.
    pub fn control_out<S: DfuStorage>(
        &mut self,
        storage: &mut S,
        req: &Setup,
        data: &[u8],
    ) -> Option<Accepted> {
        let accepted = match (req.request_type, req.request) {
            // The controller latches the address itself at the status stage.
            (STANDARD_DEVICE, REQ_SET_ADDRESS) => (1..=127).contains(&req.value),
            (STANDARD_DEVICE, REQ_SET_CONFIGURATION) => {
                let configured = req.value == u16::from(CONFIGURATION_VALUE);
                if !configured && req.value != 0 {
                    return None;
                }
                self.configured = configured;
                return Some(if configured {
                    Accepted::Mounted
                } else {
                    Accepted::Unmounted
                });
            }
            (STANDARD_INTERFACE, REQ_SET_INTERFACE) => match u8::try_from(req.value) {
                Ok(alt) if alt < DFU_ALT_COUNT => {
                    self.alt = alt;
                    self.machine.set_alt(alt);
                    true
                }
                _ => false,
            },
            // One erase + one program per full chunk, inside the request,
            // like the C++'s `tud_dfu_download_cb`.
            (CLASS_INTERFACE, DFU_DNLOAD) => self.machine.dnload(storage, data),
            (CLASS_INTERFACE, DFU_CLRSTATUS) => self.machine.clr_status(),
            (CLASS_INTERFACE, DFU_ABORT) => self.machine.abort(),
            (CLASS_INTERFACE, DFU_DETACH) => return Some(Accepted::Detach),
            _ => false,
        };
        accepted.then_some(Accepted::Plain)
    }
}

// --- The state machine -----------------------------------------------------

/// The `119*2Kg,1*2Ka` region of the layout string: the 119 app blocks
/// plus the metadata block. This is the *descriptor/upload* extent only —
/// downloads clamp at [`APP_SLOT_SIZE`] (the SPEC §6.3 oversize guard),
/// so the metadata block is readable over DFU but written exclusively by
/// [`DfuStorage::write_metadata`] at manifest (R38).
pub const WRITABLE_BLOCKS: u32 = APP_BLOCK_COUNT + 1;

/// Byte size of the `@CodeFlash` upload region (offset 0 = `APP_BASE`).
pub const WRITABLE_SIZE: u32 = WRITABLE_BLOCKS * FLASH_BLOCK_SIZE;

/// Data-flash size: 8 KB (SPEC §1.2) — the `@DataFlash` upload clamp.
pub const DATA_FLASH_SIZE: u32 = 8 * 1024;

/// A storage operation failed. Deliberately detail-free: the machine
/// maps failures to DFU status codes by *which* operation failed;
/// implementations log the specifics themselves.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StorageError;

/// Which memory the host is addressing = the interface alt setting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DfuAlt {
    /// Alt 0 `@CodeFlash`: offset 0 = `APP_BASE`. Downloads clamp at
    /// the 119-block app slot; uploads span the full 120-block window.
    CodeFlash,
    /// Alt 1 `@DataFlash`: offset 0 = data-flash base. Upload only —
    /// downloads are rejected (`errTARGET`). Deviation from the C, which
    /// mis-routed alt-1 writes into code flash through a Zephyr macro
    /// default; that bug is not replicated.
    DataFlash,
}

/// Storage seam of [`DfuMachine`]. The firmware implements it over the shared
/// flash driver and memory-mapped reads (`tasks/usb_dfu.rs`); the host tests
/// over a fake.
///
/// Addressing: `block` counts 2 KB app-slot blocks from `APP_BASE` —
/// always < [`APP_BLOCK_COUNT`]; the machine never erases or programs
/// the metadata block through these (only [`Self::write_metadata`]
/// touches it). `read` offsets are bytes from the region base
/// (`APP_BASE` / data-flash base), never past the region size.
pub trait DfuStorage {
    /// Erase app-slot block `block`.
    fn erase_block(&mut self, block: u32) -> Result<(), StorageError>;

    /// Program `data` at the start of freshly-erased block `block`.
    /// `data` is non-empty, a multiple of the 8-byte write unit,
    /// ≤ [`TRANSFER_SIZE`], and lives in RAM (the machine's window).
    fn program_block(&mut self, block: u32, data: &[u8]) -> Result<(), StorageError>;

    /// Fill `buf` from `offset` within `alt`'s region, returning how
    /// many bytes were read (short reads only at a region end).
    fn read(&mut self, alt: DfuAlt, offset: u32, buf: &mut [u8]) -> Result<usize, StorageError>;

    /// R38 commit point: write a fresh metadata record for an image of
    /// `image_size` bytes with payload CRC `image_crc32`. The
    /// implementation MUST erase the metadata block before programming —
    /// stale metadata describing a previous image must never survive a
    /// new download (a valid-looking record with a mismatched payload
    /// CRC would park the board on the next boot, R10/R11).
    fn write_metadata(&mut self, image_size: u32, image_crc32: u32) -> Result<(), StorageError>;
}

/// DFU 1.1 device states (wire values, §A.2). Run-time (`app*`) states
/// don't exist — the bootloader IS DFU mode. `dfuDNBUSY` (4) and
/// `dfuMANIFEST` (7) are never entered (sync-completion shortcut, module
/// docs).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum DfuState {
    /// Idle, ready for DNLOAD/UPLOAD.
    DfuIdle = 2,
    /// A DNLOAD chunk is programmed; awaiting the GETSTATUS poll.
    DnloadSync = 3,
    /// Mid-download, ready for the next chunk (or DNLOAD(0) = complete).
    DnloadIdle = 5,
    /// Download complete; the GETSTATUS poll runs manifestation (R38).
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
    /// Block program failed.
    ErrWrite = 0x03,
    /// Block erase failed.
    ErrErase = 0x04,
    /// Write beyond the app slot (oversize image, SPEC §6.3) or a
    /// misaligned mid-stream chunk.
    ErrAddress = 0x08,
    /// Request invalid in the current state (incl. the zero-length
    /// download guard).
    ErrStalledPkt = 0x0F,
}

/// The DFU-mode state machine. Owns the 2 KB transfer window (tail
/// padding to the 8-byte write unit + manifest CRC read-back reuse it),
/// mirroring the C's `aucbuffer[PROGRAM_BLOCK_SIZE]`.
pub struct DfuMachine {
    state: DfuState,
    status: DfuStatus,
    alt: DfuAlt,
    /// Bytes accepted this download — the manifest's `image_size` (R38).
    received_len: u32,
    upload_offset: u32,
    window: [u8; TRANSFER_SIZE],
}

impl DfuMachine {
    /// A machine in `dfuIDLE` on alt 0.
    pub fn new() -> Self {
        Self {
            state: DfuState::DfuIdle,
            status: DfuStatus::Ok,
            alt: DfuAlt::CodeFlash,
            received_len: 0,
            upload_offset: 0,
            window: [0xFF; TRANSFER_SIZE],
        }
    }

    /// Current state as the typed enum; [`Self::get_state`] is the `u8`
    /// wire form GETSTATE answers with.
    pub fn state(&self) -> DfuState {
        self.state
    }

    /// Current status code.
    pub fn status(&self) -> DfuStatus {
        self.status
    }

    /// Bytes accepted in the download in progress (diagnostics).
    pub fn received_len(&self) -> u32 {
        self.received_len
    }

    /// SET_INTERFACE: select the addressed memory. Alt numbers beyond
    /// the two we declared can't reach us (the request handler validates).
    pub fn set_alt(&mut self, alt: u8) {
        self.alt = match alt {
            0 => DfuAlt::CodeFlash,
            _ => DfuAlt::DataFlash,
        };
    }

    /// USB bus reset: the host re-enumerated; void any session.
    pub fn bus_reset(&mut self) {
        *self = Self::new();
    }

    /// DFU_DNLOAD. `data` is the request's data stage (`wLength` bytes;
    /// empty = "download complete"). Returns whether to ACK (`true`) or
    /// stall (`false` — the host then reads the code via GETSTATUS).
    pub fn dnload<S: DfuStorage>(&mut self, storage: &mut S, data: &[u8]) -> bool {
        match self.state {
            DfuState::DfuIdle => {
                if data.is_empty() {
                    // SPEC §6.3 guard: a zero-length download (no data
                    // phase at all) is an error, never a manifest.
                    return self.fail(DfuStatus::ErrStalledPkt);
                }
                self.received_len = 0;
                self.write_chunk(storage, data)
            }
            DfuState::DnloadIdle => {
                if data.is_empty() {
                    // Download complete; manifest on the GETSTATUS poll.
                    self.state = DfuState::ManifestSync;
                    true
                } else {
                    self.write_chunk(storage, data)
                }
            }
            _ => self.fail(DfuStatus::ErrStalledPkt),
        }
    }

    /// One DNLOAD chunk: guards, tail padding, erase + program.
    fn write_chunk<S: DfuStorage>(&mut self, storage: &mut S, data: &[u8]) -> bool {
        if self.alt != DfuAlt::CodeFlash {
            return self.fail(DfuStatus::ErrTarget);
        }
        if data.len() > TRANSFER_SIZE {
            // Host exceeded its own advertised wTransferSize.
            return self.fail(DfuStatus::ErrStalledPkt);
        }
        // Lossless: ≤ TRANSFER_SIZE (2048), checked above.
        let len = data.len() as u32;
        if !self.received_len.is_multiple_of(FLASH_BLOCK_SIZE) {
            // An earlier short (non-final) chunk left us mid-block; the
            // stream no longer maps onto erase blocks.
            return self.fail(DfuStatus::ErrAddress);
        }
        let end = self.received_len.saturating_add(len);
        if end > APP_SLOT_SIZE {
            // SPEC §6.3 oversize guard (strict form, plan U2.2): the
            // image would outgrow the 119-block app slot. Rejecting the
            // chunk also fences the metadata block off from downloads.
            return self.fail(DfuStatus::ErrAddress);
        }
        let block = self.received_len / FLASH_BLOCK_SIZE;

        // Pad the tail to the 8-byte write unit with 0xFF (the erased-
        // flash value, C parity). padded ≤ TRANSFER_SIZE because the
        // window is a whole multiple of the write unit.
        let unit = FLASH_WRITE_UNIT as usize; // lossless: 8
        let padded = data.len().div_ceil(unit) * unit;
        self.window[..data.len()].copy_from_slice(data);
        self.window[data.len()..padded].fill(0xFF);

        if storage.erase_block(block).is_err() {
            return self.fail(DfuStatus::ErrErase);
        }
        if storage
            .program_block(block, &self.window[..padded])
            .is_err()
        {
            return self.fail(DfuStatus::ErrWrite);
        }
        self.received_len = end;
        self.state = DfuState::DnloadSync;
        true
    }

    /// DFU_GETSTATUS: the 6-byte `{bStatus, bwPollTimeout[3], bState,
    /// iString}` reply. Drives the SYNC-state transitions; bwPollTimeout
    /// is always 0 (flash work already completed inside the request).
    pub fn get_status<S: DfuStorage>(&mut self, storage: &mut S) -> [u8; 6] {
        match self.state {
            DfuState::DnloadSync => {
                // The chunk was programmed synchronously in dnload().
                self.state = DfuState::DnloadIdle;
            }
            DfuState::ManifestSync => {
                // Manifestation runs here, synchronously (blocking
                // exception: one CRC read-back pass over the image).
                self.manifest(storage);
                // bitManifestationTolerant: straight back to idle.
                self.state = DfuState::DfuIdle;
            }
            _ => {}
        }
        [self.status as u8, 0, 0, 0, self.state as u8, 0]
    }

    /// DFU_GETSTATE: the 1-byte state reply.
    pub fn get_state(&self) -> u8 {
        self.state as u8
    }

    /// DFU_CLRSTATUS: leave `dfuERROR`. Invalid elsewhere (stall).
    pub fn clr_status(&mut self) -> bool {
        if self.state == DfuState::Error {
            self.state = DfuState::DfuIdle;
            self.status = DfuStatus::Ok;
            true
        } else {
            false
        }
    }

    /// DFU_ABORT: discard any transfer in progress and return to
    /// `dfuIDLE`. Invalid in `dfuERROR` (stall; CLRSTATUS is the exit).
    pub fn abort(&mut self) -> bool {
        if self.state == DfuState::Error {
            return false;
        }
        self.state = DfuState::DfuIdle;
        self.received_len = 0;
        self.upload_offset = 0;
        true
    }

    /// DFU_UPLOAD: fill `buf` from the current alt's region. Returns
    /// `Some(count)` to reply with `count` bytes (`count < buf.len()`
    /// is the short frame that ends the upload) or `None` to stall.
    pub fn upload<S: DfuStorage>(&mut self, storage: &mut S, buf: &mut [u8]) -> Option<usize> {
        match self.state {
            DfuState::DfuIdle => {
                self.upload_offset = 0;
                self.state = DfuState::UploadIdle;
            }
            DfuState::UploadIdle => {}
            _ => {
                self.fail(DfuStatus::ErrStalledPkt);
                return None;
            }
        }
        let region_size = match self.alt {
            DfuAlt::CodeFlash => WRITABLE_SIZE,
            DfuAlt::DataFlash => DATA_FLASH_SIZE,
        };
        // Clamp at the region end (the C read unbounded past flash —
        // that bug is not replicated); the short frame ends the upload.
        let remaining = region_size.saturating_sub(self.upload_offset);
        // Lossless: usize is ≥ 32 bits on target and host.
        let want = buf.len().min(remaining as usize);
        let got = if want == 0 {
            0
        } else {
            match storage.read(self.alt, self.upload_offset, &mut buf[..want]) {
                Ok(got) => got.min(want),
                Err(StorageError) => {
                    self.fail(DfuStatus::ErrStalledPkt);
                    return None;
                }
            }
        };
        // Lossless: got ≤ want ≤ remaining (a u32).
        self.upload_offset = self.upload_offset.saturating_add(got as u32);
        if got < buf.len() {
            self.state = DfuState::DfuIdle;
        }
        Some(got)
    }

    /// Manifestation (R38 / SPEC §6.3): recompute the image CRC-32 from
    /// flash and commit a fresh metadata record — or skip, leaving the
    /// image on the stock SP-check fallback. Every early return is a
    /// documented skip; manifestation itself never errors the session.
    fn manifest<S: DfuStorage>(&mut self, storage: &mut S) {
        let image_len = self.received_len;
        // SPEC §6.3 guards, defence in depth: both are unreachable by
        // construction — DNLOAD(0) from dfuIDLE already errored the
        // zero-length case, and write_chunk's oversize guard bounds
        // received_len ≤ APP_SLOT_SIZE. Kept so manifest() is safe even
        // if the request plumbing above it ever changes.
        if image_len == 0 || image_len > APP_SLOT_SIZE {
            return;
        }
        let mut crc = Crc32::new();
        let mut offset = 0u32;
        while offset < image_len {
            let take = (image_len - offset).min(FLASH_BLOCK_SIZE);
            // Lossless: take ≤ FLASH_BLOCK_SIZE (2048).
            let chunk = &mut self.window[..take as usize];
            let Ok(got) = storage.read(DfuAlt::CodeFlash, offset, chunk) else {
                return; // R38: any flash error ⇒ skip the write-back.
            };
            if got != chunk.len() {
                return; // Short read inside the image: skip.
            }
            crc.update(chunk);
            offset += take;
        }
        // R38 commit: only here, with the recomputed CRC. A write
        // failure is a documented skip (SP fallback), not a DFU error.
        let _ = storage.write_metadata(image_len, crc.finalize());
    }

    /// Enter `dfuERROR` with `status` (keeping the *first* failure's
    /// code if already there) and report "stall".
    fn fail(&mut self, status: DfuStatus) -> bool {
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
    use crate::memory_map::{APP_BLOCK_COUNT, APP_SLOT_SIZE};
    use std::vec::Vec;

    const BLOCK: usize = TRANSFER_SIZE;

    /// GETSTATUS byte offsets.
    const STATUS: usize = 0;
    const STATE: usize = 4;

    struct FakeStorage {
        image: Vec<u8>,
        data_flash: Vec<u8>,
        erased: Vec<bool>,
        metadata: Option<(u32, u32)>,
        fail_erase: bool,
        fail_program: bool,
        fail_read: bool,
        fail_metadata: bool,
        erase_log: Vec<u32>,
    }

    impl FakeStorage {
        fn new() -> Self {
            Self {
                image: vec![0u8; WRITABLE_SIZE as usize],
                data_flash: (0..DATA_FLASH_SIZE).map(|i| (i % 251) as u8).collect(),
                erased: vec![false; WRITABLE_BLOCKS as usize],
                metadata: None,
                fail_erase: false,
                fail_program: false,
                fail_read: false,
                fail_metadata: false,
                erase_log: Vec::new(),
            }
        }
    }

    impl DfuStorage for FakeStorage {
        fn erase_block(&mut self, block: u32) -> Result<(), StorageError> {
            if self.fail_erase {
                return Err(StorageError);
            }
            assert!(
                block < APP_BLOCK_COUNT,
                "machine must never erase the metadata block"
            );
            self.erase_log.push(block);
            self.erased[block as usize] = true;
            let start = block as usize * BLOCK;
            self.image[start..start + BLOCK].fill(0xFF);
            Ok(())
        }

        fn program_block(&mut self, block: u32, data: &[u8]) -> Result<(), StorageError> {
            if self.fail_program {
                return Err(StorageError);
            }
            assert!(
                block < APP_BLOCK_COUNT,
                "machine must never program the metadata block"
            );
            assert!(self.erased[block as usize], "program before erase");
            assert!(!data.is_empty() && data.len() <= BLOCK);
            assert_eq!(data.len() % 8, 0, "machine must pad to the write unit");
            let start = block as usize * BLOCK;
            self.image[start..start + data.len()].copy_from_slice(data);
            Ok(())
        }

        fn read(
            &mut self,
            alt: DfuAlt,
            offset: u32,
            buf: &mut [u8],
        ) -> Result<usize, StorageError> {
            if self.fail_read {
                return Err(StorageError);
            }
            let region: &[u8] = match alt {
                DfuAlt::CodeFlash => &self.image,
                DfuAlt::DataFlash => &self.data_flash,
            };
            let offset = offset as usize;
            assert!(
                offset + buf.len() <= region.len(),
                "machine read past the region"
            );
            buf.copy_from_slice(&region[offset..offset + buf.len()]);
            Ok(buf.len())
        }

        fn write_metadata(
            &mut self,
            image_size: u32,
            image_crc32: u32,
        ) -> Result<(), StorageError> {
            if self.fail_metadata {
                return Err(StorageError);
            }
            self.metadata = Some((image_size, image_crc32));
            Ok(())
        }
    }

    /// Drive one full chunked download (no manifest) asserting the
    /// SYNC→IDLE GETSTATUS handshake on every chunk.
    fn download(m: &mut DfuMachine, st: &mut FakeStorage, image: &[u8]) {
        for chunk in image.chunks(BLOCK) {
            assert!(m.dnload(st, chunk), "chunk rejected");
            assert_eq!(m.state(), DfuState::DnloadSync);
            let s = m.get_status(st);
            assert_eq!(s[STATUS], DfuStatus::Ok as u8);
            assert_eq!(s[STATE], DfuState::DnloadIdle as u8);
        }
    }

    /// Complete a download: DNLOAD(0) + the manifest GETSTATUS.
    fn manifest(m: &mut DfuMachine, st: &mut FakeStorage) -> [u8; 6] {
        assert!(m.dnload(st, &[]));
        assert_eq!(m.state(), DfuState::ManifestSync);
        m.get_status(st)
    }

    #[test]
    fn happy_download_pads_tail_and_commits_metadata_with_crc() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        let image: Vec<u8> = (0..2 * BLOCK + 100).map(|i| (i % 253) as u8).collect();
        download(&mut m, &mut st, &image);
        let s = manifest(&mut m, &mut st);
        assert_eq!(s[STATUS], DfuStatus::Ok as u8);
        assert_eq!(s[STATE], DfuState::DfuIdle as u8);
        // R38: metadata = (received length, CRC-32 of exactly those bytes).
        assert_eq!(st.metadata, Some((image.len() as u32, crc32(&image))));
        // Blocks erased in stream order; image bytes landed; tail padded
        // with 0xFF to the 8-byte write unit (100 → 104).
        assert_eq!(st.erase_log, vec![0, 1, 2]);
        assert_eq!(&st.image[..image.len()], &image[..]);
        assert_eq!(&st.image[2 * BLOCK + 100..2 * BLOCK + 104], &[0xFF; 4]);
    }

    #[test]
    fn zero_length_download_from_idle_is_an_error() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        assert!(!m.dnload(&mut st, &[]));
        assert_eq!(m.state(), DfuState::Error);
        let s = m.get_status(&mut st);
        assert_eq!(s[STATUS], DfuStatus::ErrStalledPkt as u8);
        assert_eq!(s[STATE], DfuState::Error as u8);
        assert_eq!(st.metadata, None);
    }

    #[test]
    fn oversize_download_rejected_at_the_app_slot_boundary() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        // SPEC §6.3 oversize guard (strict form): a full app slot (119
        // blocks) is accepted; the chunk that would spill into the metadata
        // block is rejected without any storage call.
        let full = vec![0xAB; APP_SLOT_SIZE as usize];
        download(&mut m, &mut st, &full);
        assert!(!m.dnload(&mut st, &[0u8; 8]));
        assert_eq!(m.status(), DfuStatus::ErrAddress);
        assert_eq!(m.state(), DfuState::Error);
        // The metadata block was never erased or programmed (the FakeStorage
        // asserts back this up for every test); only app blocks were touched.
        assert_eq!(st.erase_log.len() as u32, APP_BLOCK_COUNT);
        assert!(st.erase_log.iter().all(|&b| b < APP_BLOCK_COUNT));
        assert_eq!(st.metadata, None);
    }

    #[test]
    fn manifest_commits_an_image_of_exactly_app_slot_size() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        let image = vec![0xC3; APP_SLOT_SIZE as usize];
        download(&mut m, &mut st, &image);
        manifest(&mut m, &mut st);
        assert_eq!(st.metadata, Some((APP_SLOT_SIZE, crc32(&image))));
    }

    #[test]
    fn storage_failures_map_to_dfu_status_codes() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        st.fail_erase = true;
        assert!(!m.dnload(&mut st, &[0u8; BLOCK]));
        assert_eq!(m.status(), DfuStatus::ErrErase);

        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        st.fail_program = true;
        assert!(!m.dnload(&mut st, &[0u8; BLOCK]));
        assert_eq!(m.status(), DfuStatus::ErrWrite);
    }

    #[test]
    fn manifest_flash_failures_skip_the_write_back_without_erroring() {
        for fail_read in [true, false] {
            let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
            download(&mut m, &mut st, &[0x11; BLOCK]);
            st.fail_read = fail_read;
            st.fail_metadata = !fail_read;
            let s = manifest(&mut m, &mut st);
            // R38: degraded to the SP fallback, never a DFU error.
            assert_eq!(s[STATUS], DfuStatus::Ok as u8);
            assert_eq!(s[STATE], DfuState::DfuIdle as u8);
            assert_eq!(st.metadata, None);
        }
    }

    #[test]
    fn clr_status_recovers_and_a_fresh_download_restarts_at_block_zero() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        assert!(!m.dnload(&mut st, &[])); // force dfuERROR
        assert!(!m.abort(), "ABORT is invalid in dfuERROR");
        assert!(m.clr_status());
        assert_eq!(m.state(), DfuState::DfuIdle);
        assert_eq!(m.status(), DfuStatus::Ok);
        download(&mut m, &mut st, &[0x22; BLOCK]);
        assert_eq!(st.erase_log, vec![0]);
    }

    #[test]
    fn abort_discards_the_download_and_the_next_one_restarts() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        download(&mut m, &mut st, &[0x33; 2 * BLOCK]);
        assert!(m.abort());
        assert_eq!(m.state(), DfuState::DfuIdle);
        download(&mut m, &mut st, &[0x44; BLOCK]);
        assert_eq!(st.erase_log, vec![0, 1, 0]); // restarted at block 0
        manifest(&mut m, &mut st);
        assert_eq!(st.metadata, Some((BLOCK as u32, crc32(&[0x44; BLOCK]))));
    }

    #[test]
    fn upload_streams_code_flash_and_short_frames_at_the_window_end() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        for (i, byte) in st.image.iter_mut().enumerate() {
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
        assert_eq!(collected, st.image); // exactly the writable window
        assert_eq!(m.state(), DfuState::DfuIdle);
    }

    #[test]
    fn upload_on_the_dataflash_alt_clamps_at_8_kib() {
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

    #[test]
    fn download_on_the_dataflash_alt_is_rejected() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        m.set_alt(1);
        assert!(!m.dnload(&mut st, &[0u8; BLOCK]));
        assert_eq!(m.status(), DfuStatus::ErrTarget);
    }

    #[test]
    fn data_after_a_short_mid_stream_chunk_is_an_address_error() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        download(&mut m, &mut st, &[0x55; 100]); // short (final-looking) chunk
        assert!(!m.dnload(&mut st, &[0x66; BLOCK])); // ...followed by more data
        assert_eq!(m.status(), DfuStatus::ErrAddress);
    }

    #[test]
    fn requests_invalid_in_the_current_state_stall_into_error() {
        // DNLOAD while uploading.
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        let mut buf = [0u8; 64];
        m.upload(&mut st, &mut buf).expect("upload");
        assert_eq!(m.state(), DfuState::UploadIdle);
        assert!(!m.dnload(&mut st, &[0u8; 8]));
        assert_eq!(m.state(), DfuState::Error);

        // UPLOAD mid-download; the first failure's code is kept.
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        download(&mut m, &mut st, &[0x77; BLOCK]);
        assert!(m.upload(&mut st, &mut buf).is_none());
        assert_eq!(m.status(), DfuStatus::ErrStalledPkt);
        st.fail_erase = true;
        assert!(!m.dnload(&mut st, &[0u8; 8]));
        assert_eq!(m.status(), DfuStatus::ErrStalledPkt); // first cause kept
    }

    #[test]
    fn bus_reset_returns_to_idle_from_anywhere() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        download(&mut m, &mut st, &[0x88; BLOCK]);
        m.bus_reset();
        assert_eq!(m.state(), DfuState::DfuIdle);
        assert_eq!(m.status(), DfuStatus::Ok);
        assert_eq!(m.received_len(), 0);
    }

    #[test]
    fn get_status_reports_without_side_effects_in_stable_states() {
        let (mut m, mut st) = (DfuMachine::new(), FakeStorage::new());
        let s = m.get_status(&mut st);
        assert_eq!(s, [0, 0, 0, 0, DfuState::DfuIdle as u8, 0]);
        assert_eq!(m.get_state(), DfuState::DfuIdle as u8);
        assert!(!m.clr_status(), "CLRSTATUS outside dfuERROR stalls");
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

        #[test]
        fn short_reply_ends_with_short_packet() {
            assert_eq!(shape(18, 64), (1, false));
            assert_eq!(shape(18, 255), (1, false));
        }

        #[test]
        fn exact_length_needs_no_zero_packet() {
            assert_eq!(shape(64, 64), (1, false));
        }

        #[test]
        fn whole_packets_below_requested_add_zero_packet() {
            assert_eq!(shape(64, 255), (2, true));
            assert_eq!(shape(128, 255), (3, true));
        }

        #[test]
        fn empty_reply_is_one_zero_packet() {
            assert_eq!(shape(0, 64), (1, true));
        }

        #[test]
        fn zero_length_request_has_no_data_stage() {
            assert_eq!(in_packets(&[1, 2, 3], 0).count(), 0);
        }
    }

    mod device {
        use super::super::*;
        use super::FakeStorage;

        const IN: u8 = 0x80;

        fn setup_bytes(request_type: u8, request: u8, value: u16, index: u16, len: u16) -> [u8; 8] {
            let (v, i, l) = (value.to_le_bytes(), index.to_le_bytes(), len.to_le_bytes());
            [request_type, request, v[0], v[1], i[0], i[1], l[0], l[1]]
        }

        /// Run one request without host data; `Some(reply)` when it is served
        /// (the reply is empty for host-to-device requests), `None` on a stall.
        fn request(device: &mut DfuDevice, st: &mut FakeStorage, raw: [u8; 8]) -> Option<Vec<u8>> {
            let req = device.setup(raw)?;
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
                .chunks_exact(2)
                .map(|unit| u16::from_le_bytes([unit[0], unit[1]]))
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
        fn serves_the_standard_and_class_requests() {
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
                let mut device = DfuDevice::new(&config);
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
                let mut device = DfuDevice::new(&config);
                assert!(
                    request(&mut device, &mut FakeStorage::new(), raw).is_none(),
                    "{raw:02x?} served"
                );
            }
        }

        #[test]
        fn device_descriptor_is_the_cpp_identity() {
            let config = DfuConfig::default();
            let mut device = DfuDevice::new(&config);
            let raw = setup_bytes(IN, REQ_GET_DESCRIPTOR, 0x0100, 0, 64);
            let reply = request(&mut device, &mut FakeStorage::new(), raw).expect("served");
            assert_eq!(
                reply,
                [18, 1, 0x00, 0x02, 0, 0, 0, 64, 0x41, 0x23, 0x69, 0x03, 0x00, 0x01, 1, 2, 0, 1]
            );
        }

        #[test]
        fn configuration_descriptor_declares_two_alt_settings() {
            let config = DfuConfig::default();
            let mut device = DfuDevice::new(&config);
            let raw = setup_bytes(IN, REQ_GET_DESCRIPTOR, 0x0200, 0, 255);
            let reply = request(&mut device, &mut FakeStorage::new(), raw).expect("served");
            assert_eq!(reply.len(), 36);
            assert_eq!(&reply[..9], [9, 2, 36, 0, 1, 1, 0, 0x80, 50]);
            assert_eq!(&reply[9..18], [9, 4, 0, 0, 0, 0xFE, 1, 2, 4]);
            assert_eq!(&reply[18..27], [9, 4, 0, 1, 0, 0xFE, 1, 2, 5]);
            // bmAttributes, wDetachTimeOut 1000, wTransferSize 2048, bcdDFUVersion.
            assert_eq!(&reply[27..34], [9, 0x21, 0x07, 0xE8, 0x03, 0x00, 0x08]);
        }

        #[test]
        fn string_descriptors_default_names_and_layouts() {
            let config = DfuConfig::default();
            let mut device = DfuDevice::new(&config);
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

        #[test]
        fn string_descriptors_use_config_block_names() {
            let mut config = DfuConfig::default();
            config.manufacturer[..4].copy_from_slice(b"Acme");
            config.manufacturer_len = 4;
            config.product = [b'x'; dfu_config::NAME_LEN];
            config.product_len = 32;
            let mut device = DfuDevice::new(&config);
            assert_eq!(string(&mut device, 1).as_deref(), Some("Acme"));
            assert_eq!(string(&mut device, 2), Some("x".repeat(32)));
        }

        #[test]
        fn configuration_and_interface_read_back() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (DfuDevice::new(&config), FakeStorage::new());
            let get_config = setup_bytes(IN, REQ_GET_CONFIGURATION, 0, 0, 1);
            let get_alt = setup_bytes(IN | 1, REQ_GET_INTERFACE, 0, 0, 1);
            assert_eq!(request(&mut device, &mut st, get_config), Some(vec![0]));

            let req = device
                .setup(setup_bytes(0, REQ_SET_CONFIGURATION, 1, 0, 0))
                .expect("decoded");
            assert_eq!(
                device.control_out(&mut st, &req, &[]),
                Some(Accepted::Mounted)
            );
            assert_eq!(request(&mut device, &mut st, get_config), Some(vec![1]));

            let set_alt = setup_bytes(1, REQ_SET_INTERFACE, 1, 0, 0);
            assert!(request(&mut device, &mut st, set_alt).is_some());
            assert_eq!(request(&mut device, &mut st, get_alt), Some(vec![1]));

            device.bus_reset();
            assert!(!device.connected());
            assert_eq!(request(&mut device, &mut st, get_config), Some(vec![0]));
            assert!(device.connected());
            assert_eq!(request(&mut device, &mut st, get_alt), Some(vec![0]));

            let req = device
                .setup(setup_bytes(0, REQ_SET_CONFIGURATION, 0, 0, 0))
                .expect("decoded");
            assert_eq!(
                device.control_out(&mut st, &req, &[]),
                Some(Accepted::Unmounted)
            );
        }

        #[test]
        fn download_and_status_through_requests() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (DfuDevice::new(&config), FakeStorage::new());
            let req = device
                .setup(setup_bytes(0x21, DFU_DNLOAD, 0, 0, 16))
                .expect("decoded");
            assert_eq!(
                device.control_out(&mut st, &req, &[0xA5; 16]),
                Some(Accepted::Plain)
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

        #[test]
        fn detach_is_reported_to_the_caller() {
            let config = DfuConfig::default();
            let (mut device, mut st) = (DfuDevice::new(&config), FakeStorage::new());
            let req = device
                .setup(setup_bytes(0x21, DFU_DETACH, 1000, 0, 0))
                .expect("decoded");
            assert_eq!(
                device.control_out(&mut st, &req, &[]),
                Some(Accepted::Detach)
            );
        }

        #[test]
        fn out_data_stage_longer_than_transfer_size_stalls() {
            let config = DfuConfig::default();
            let mut device = DfuDevice::new(&config);
            assert!(device
                .setup(setup_bytes(0x21, DFU_DNLOAD, 0, 0, 2048))
                .is_some());
            assert!(device
                .setup(setup_bytes(0x21, DFU_DNLOAD, 0, 0, 2049))
                .is_none());
        }
    }
}
