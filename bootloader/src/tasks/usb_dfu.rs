//! USB DFU 1.1 device task for parked mode: EP0 transfers and flash behind `boot_logic::dfu`.
//!
//! SPEC §6.1–6.3, R36–R38. The bootloader **is** DFU mode — there is no run-time (appIDLE) half.
//! DFU needs only the default control pipe, so the bootloader serves the standard and DFU
//! requests itself instead of pulling in a general USB device stack: `boot_logic::dfu` decides
//! what every request means (and is host-tested), `drivers::usbfs` moves the packets, and this
//! module is the adapter between them and the flash driver.
//!
//! Owns:        the control-transfer sequencing on EP0 (SETUP, data stage, status stage), the
//!              flash-backed [`DfuStorage`] implementation, the LED interval changes and the
//!              DETACH → drain → reset flow (SPEC §6.1).
//! Not here:    descriptors, request decoding and the DFU state machine (`boot_logic::dfu`);
//!              the USBFS register layer (`drivers/usbfs.rs`); flash sequencing
//!              (`drivers/flash_lp.rs`); the CAN session (`tasks/can_update.rs`); spawning
//!              (`main.rs`).
//! Invariants:  the DFU config block is never re-read here (R37 — `main` loads it once).
//! Concurrency: flash is the shared `FlashMutex`; flash work runs inline in the control request.
//!              No device-side timeouts by design: the device is a server parked on host
//!              commands, and the host owns every retry/timeout budget. The only exits are the
//!              DETACH reset and an external reset.
//! Errors:      a request `boot_logic::dfu` does not serve stalls EP0; flash failures reach the
//!              host as DFU status codes.
//! Depends on:  `drivers::usbfs`, `boot_logic`, `flash_read`, `drivers::flash_lp`, `tasks::led`
//!              (the blink interval).
//! See also:    `crates/boot-logic/src/dfu.rs`; `drivers/usbfs.rs`; `tasks/can_update.rs`;
//!              docs/plan.md §4, §6; SPEC §6.
//!
//! # Blocking exceptions (docs/plan.md §4 class)
//!
//! Flash work runs inline in the control request, exactly like the C++ TinyUSB callbacks:
//!
//! - each full DNLOAD chunk = one block erase + one block program (the same
//!   bounded, IRQ-masked FACI sessions `can_update` uses; R39 granularity);
//! - the manifest CRC pass reads back the whole image once (≤ ~0.27 s for a
//!   full slot at 48 MHz, once per completed download).

use boot_logic::dfu::{
    self, Accepted, DfuAlt, DfuDevice, DfuStorage, StorageError, TRANSFER_SIZE, USB_PID, USB_VID,
};
use boot_logic::dfu_config::DfuConfig;
use boot_logic::image_meta::{ImageRead, MetadataRecord};
use boot_logic::memory_map::{APP_BASE, FLASH_BLOCK_SIZE, METADATA_ADDR};
use embassy_time::{Duration, Timer};

use crate::drivers::flash_lp::DATA_FLASH_BASE;
use crate::drivers::usbfs::{Event, Usbfs, EP0_MAX_PACKET_SIZE};
use crate::flash_read::CodeFlashReader;
use crate::tasks::led;

const _: () = assert!(
    EP0_MAX_PACKET_SIZE == dfu::EP0_MAX_PACKET_SIZE,
    "the controller's DCP packet size must be the descriptors' bMaxPacketSize0"
);

/// How long USB stays up after DFU_DETACH before the system reset — lets the
/// status stage complete and flushes RTT (C++ parity: "drain USB 100 ms →
/// NVIC_SystemReset", SPEC §6.1).
const DETACH_DRAIN: Duration = Duration::from_millis(100);

/// The DFU device and what it acts on.
struct Device {
    dfu: DfuDevice<'static>,
    storage: FlashDfuStorage,
    /// DFU_DETACH accepted: drain and reset.
    detach: bool,
}

/// Serve one control transfer: decode the SETUP, run the data stage, answer.
/// A transfer the host abandons just ends — the event that ended it is next.
async fn serve_setup(
    usb: &mut Usbfs,
    device: &mut Device,
    buf: &mut [u8; TRANSFER_SIZE],
    raw: [u8; 8],
) {
    let Some(req) = device.dfu.setup(raw) else {
        usb.reject();
        return;
    };

    if req.is_in() {
        let Some(reply) = device.dfu.control_in(&mut device.storage, &req, buf) else {
            usb.reject();
            return;
        };
        let mut packets = dfu::in_packets(reply, req.length).peekable();
        while let Some(packet) = packets.next() {
            if usb.data_in(packet, packets.peek().is_none()).await.is_err() {
                return;
            }
        }
        return;
    }

    let Some(stage) = buf.get_mut(..usize::from(req.length)) else {
        // Unreachable: `setup` stalls a data stage longer than the buffer.
        usb.reject();
        return;
    };
    let mut received = 0;
    for packet in stage.chunks_mut(EP0_MAX_PACKET_SIZE) {
        let Ok(len) = usb.data_out(packet, received == 0).await else {
            return;
        };
        received += len;
        if len < packet.len() {
            break; // short packet: the host sent less than wLength
        }
    }
    let Some(accepted) = device
        .dfu
        .control_out(&mut device.storage, &req, &buf[..received])
    else {
        warn!(
            "usb_dfu: request {=u8:#x} rejected ({=usize} B at {=u32} B in, status {=u8})",
            req.request,
            received,
            device.dfu.received_len(),
            device.dfu.status() as u8
        );
        usb.reject();
        return;
    };
    match accepted {
        Accepted::Plain => {}
        // C++ parity: `tud_mount_cb` / `tud_umount_cb`.
        Accepted::Mounted => led::set_blink_interval(led::BLINK_MOUNTED_MS),
        Accepted::Unmounted => led::set_blink_interval(led::BLINK_NOT_MOUNTED_MS),
        Accepted::Detach => {
            // SPEC §6.1 detach→reset: the task drains, then resets.
            info!("usb_dfu: DETACH — reset scheduled");
            device.detach = true;
        }
    }
    usb.accept();
}

// --- Flash storage -----------------------------------------------------------

/// [`DfuStorage`] over the shared [`crate::FlashMutex`] + memory-mapped code
/// flash — the seam `boot_logic::dfu`'s machine drives.
///
/// Guard-span discipline (docs/plan.md §4): every method acquires with
/// `try_lock`, does at most **one** block op (R39), and releases — never held
/// across an await (these are synchronous `fn`s called from the request
/// handlers). On one cooperative executor `try_lock` is total; a failure
/// would mean a guard was held across an await, so it is logged and fails
/// closed (the machine maps it to a DFU status code).
pub struct FlashDfuStorage {
    flash: &'static crate::FlashMutex,
}

impl FlashDfuStorage {
    /// Storage over the shared flash driver.
    pub fn new(flash: &'static crate::FlashMutex) -> Self {
        Self { flash }
    }
}

impl DfuStorage for FlashDfuStorage {
    fn erase_block(&mut self, block: u32) -> Result<(), StorageError> {
        // `block` < APP_BLOCK_COUNT (the machine guarantees it); offset from
        // APP_BASE. R39: exactly one 2 KB block erase per call.
        let addr = APP_BASE + block * FLASH_BLOCK_SIZE;
        let Ok(mut flash) = self.flash.try_lock() else {
            error!("usb_dfu: flash busy on erase (unreachable on one executor)");
            return Err(StorageError);
        };
        flash.erase_block(addr).map_err(|err| {
            error!("usb_dfu: erase {=u32:#x} failed ({})", addr, err);
            StorageError
        })
    }

    fn program_block(&mut self, block: u32, data: &[u8]) -> Result<(), StorageError> {
        // R39: one block program per call. `data` is in RAM (the machine's
        // window) and a multiple of the 8-byte write unit, satisfying the
        // flash driver's source-in-RAM + write-unit requirements.
        let addr = APP_BASE + block * FLASH_BLOCK_SIZE;
        let Ok(mut flash) = self.flash.try_lock() else {
            error!("usb_dfu: flash busy on program (unreachable on one executor)");
            return Err(StorageError);
        };
        flash.program_verified(addr, data).map_err(|err| {
            error!("usb_dfu: program block {=u32} failed ({})", block, err);
            StorageError
        })
    }

    fn read(&mut self, alt: DfuAlt, offset: u32, buf: &mut [u8]) -> Result<usize, StorageError> {
        let n = buf.len();
        match alt {
            // Code flash is memory-mapped and always readable — no mutex, no
            // P/E. `offset` is bytes from APP_BASE (the @CodeFlash region).
            DfuAlt::CodeFlash => CodeFlashReader
                .read(APP_BASE + offset, buf)
                .map(|()| n)
                .map_err(|_| StorageError),
            // Data flash needs the driver (the R34 gate). If unproven, the
            // read is refused → the upload short-frames out (fail-safe).
            DfuAlt::DataFlash => {
                let Ok(flash) = self.flash.try_lock() else {
                    error!("usb_dfu: flash busy on data-flash read (unreachable)");
                    return Err(StorageError);
                };
                flash
                    .read_data_flash(DATA_FLASH_BASE + offset, buf)
                    .map(|()| n)
                    .map_err(|_| StorageError)
            }
        }
    }

    fn write_metadata(&mut self, image_size: u32, image_crc32: u32) -> Result<(), StorageError> {
        // R38 commit: erase the metadata block THEN program the fresh record,
        // so stale metadata describing a previous image never survives a new
        // download (the trait contract). Two block ops back-to-back, both
        // synchronous, both released before returning.
        let record = MetadataRecord::for_image(image_size, image_crc32).to_bytes();
        let Ok(mut flash) = self.flash.try_lock() else {
            error!("usb_dfu: flash busy on metadata write (unreachable)");
            return Err(StorageError);
        };
        flash.erase_block(METADATA_ADDR).map_err(|err| {
            error!("usb_dfu: metadata erase failed ({})", err);
            StorageError
        })?;
        flash
            .program_verified(METADATA_ADDR, &record)
            .map_err(|err| {
                error!("usb_dfu: metadata write failed ({})", err);
                StorageError
            })
    }
}

// --- The task ----------------------------------------------------------------

/// The parked-mode USB DFU task: serve the bus until a DETACH-triggered
/// system reset.
///
/// `usbfs` requires `usb_rail::power_up_transceiver_rail()` to have already
/// run — `main::run_update_mode` does it pre-executor for both update tasks.
/// `config` is the shared [`DfuConfig`]; the USB manufacturer/product strings
/// come from it (R37), never re-read from data flash.
///
/// The machine's 2 KB window and the 2 KB control buffer live in this task's
/// future, a static pool slot — SRAM, as the flash driver's source-in-RAM
/// requirement needs.
#[embassy_executor::task]
pub async fn run(
    usbfs: ra4m1::USBFS,
    flash: &'static crate::FlashMutex,
    config: &'static DfuConfig,
) {
    let mut usb = Usbfs::new(usbfs);
    let mut device = Device {
        dfu: DfuDevice::new(config),
        storage: FlashDfuStorage::new(flash),
        detach: false,
    };
    let mut buf = [0u8; TRANSFER_SIZE];

    // Attach without waiting for a VBUS edge: the interrupt that reports one
    // is armed by `enable` itself.
    usb.enable();
    info!(
        "usb_dfu: enumerating (VID {=u16:#x} PID {=u16:#x})",
        USB_VID, USB_PID
    );

    loop {
        match usb.next_event().await {
            Event::Setup(raw) => {
                serve_setup(&mut usb, &mut device, &mut buf, raw).await;
                if device.detach {
                    // The DETACH status stage completes in hardware; then
                    // reset into the boot decision, which validates and boots
                    // the downloaded image (mirrors R13: never a direct jump
                    // out of update mode).
                    Timer::after(DETACH_DRAIN).await;
                    info!("usb_dfu: DETACH drained — system reset");
                    cortex_m::peripheral::SCB::sys_reset();
                }
            }
            Event::Reset => device.dfu.bus_reset(),
            Event::PowerDetected => usb.enable(),
            Event::PowerRemoved => {
                usb.disable();
                // C++ parity: `tud_umount_cb`.
                led::set_blink_interval(led::BLINK_NOT_MOUNTED_MS);
            }
            // C++ parity: `tud_suspend_cb` / `tud_resume_cb`.
            Event::Suspend if device.dfu.connected() => {
                led::set_blink_interval(led::BLINK_SUSPENDED_MS);
            }
            Event::Resume if device.dfu.connected() => {
                led::set_blink_interval(led::BLINK_MOUNTED_MS);
            }
            Event::Suspend | Event::Resume => {}
        }
    }
}
