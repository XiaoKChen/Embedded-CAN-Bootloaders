//! USB DFU 1.1 device task for parked mode: EP0 transfers and flash behind `boot_logic::dfu`.
//!
//! SPEC §6.1–6.3, R36–R38. The bootloader **is** DFU mode — there is no run-time (appIDLE) half.
//! DFU needs only the default control pipe, so the bootloader serves the standard and DFU
//! requests itself instead of pulling in a general USB device stack: `boot_logic::dfu` decides
//! what every request means (and is host-tested), `drivers::usbfs` moves the packets, and this
//! module is the adapter between them and the flash driver.
//!
//! Owns:        the control-transfer sequencing on EP0 (SETUP, data stage, status stage), the
//!              flash-backed [`DfuStorage`] implementation, the DFU side of the flash-owner
//!              latch (`crate::FLASH_OWNER`) with its idle timeout, the LED interval changes
//!              and the DETACH → drain → reset flow (SPEC §6.1).
//! Not here:    descriptors, request decoding and the DFU state machine (`boot_logic::dfu`);
//!              the USBFS register layer (`drivers/usbfs.rs`); what the serial-number string
//!              is made of — the load of the unit serial record (`main.rs`) and the read of the
//!              chip's unique ID (`board.rs`); flash sequencing
//!              (`drivers/flash_lp.rs`); the CAN session (`tasks/can_update.rs`); spawning
//!              (`main.rs`).
//! Invariants:  the DFU config block and the unit serial record are never read here (R37 —
//!              `main` loads each once), so the strings do not change while enumerated. A
//!              download goes through the flash sequences the CAN path uses
//!              (`can_update::mark_update_pending`, `can_update::commit_image`), so a reset at
//!              any instant leaves the old image intact or the board parked.
//! Concurrency: flash is the shared `FlashMutex`; flash work runs inline in the control request.
//!              Across awaits a download keeps flash through `crate::FLASH_OWNER`
//!              (`FlashOwner::Dfu`), taken at block 0 and given up by `boot_logic::dfu` at the
//!              manifest, abort, any failure, bus reset and configuration change, and by this
//!              task when VBUS goes or no block was accepted for `FLASH_OWNER_IDLE_TIMEOUT`.
//!              That and the DETACH drain are the device-side deadlines: otherwise the device
//!              is a server parked on host commands. The only exits are the DETACH reset and
//!              an external reset.
//! Errors:      a request `boot_logic::dfu` does not serve stalls EP0; flash failures reach the
//!              host as DFU status codes.
//! Depends on:  `drivers::usbfs`, `boot_logic`, `flash_read`, `drivers::flash_lp`,
//!              `tasks::can_update` (the two flash sequences named above), `tasks::led` (the
//!              blink interval), and `main.rs` for `FLASH_OWNER`, its idle timeout and
//!              `FlashMutex`.
//! See also:    `crates/boot-logic/src/dfu.rs`; `drivers/usbfs.rs`; `tasks/can_update.rs`;
//!              docs/plan.md §4, §6; SPEC §6.
//!
//! # Blocking exceptions (docs/plan.md §4 class)
//!
//! Flash work runs inline in the control request, exactly like the C++ TinyUSB callbacks:
//!
//! - the first DNLOAD chunk puts the update-in-progress marker in place first
//!   (`can_update::mark_update_pending`: about 0.3 s at most, once per download);
//! - each full DNLOAD chunk = one block erase + one block program (the same
//!   bounded, IRQ-masked FACI sessions `can_update` uses; R39 granularity);
//! - the manifest's commit check reads back the whole image once (≤ ~0.27 s for a
//!   full slot at 48 MHz, once per completed download), then programs the vector
//!   unit and the record.

use boot_logic::dfu::{
    self, Accepted, BeginError, DfuDevice, DfuStorage, StorageError, TRANSFER_SIZE, USB_PID,
    USB_VID,
};
use boot_logic::image_meta::{ImageRead, ReadError, VECTOR_UNIT_LEN};
use boot_logic::memory_map::{APP_BASE, FLASH_BLOCK_SIZE};
use embassy_time::{with_deadline, Duration, Instant};

use crate::drivers::flash_lp::{FlashError, FlashLp, DATA_FLASH_BASE, DATA_FLASH_SIZE};
use crate::drivers::usbfs::{Event, Usbfs, EP0_MAX_PACKET_SIZE};
use crate::flash_read::CodeFlashReader;
use crate::tasks::can_update::{commit_image, mark_update_pending};
use crate::tasks::led;
use crate::{FlashOwner, Provisioned, FLASH_OWNER, FLASH_OWNER_IDLE_TIMEOUT};

const _: () = assert!(
    EP0_MAX_PACKET_SIZE == dfu::EP0_MAX_PACKET_SIZE,
    "the controller's DCP packet size must be the descriptors' bMaxPacketSize0"
);
const _: () = assert!(
    DATA_FLASH_SIZE == dfu::DATA_FLASH_SIZE,
    "the data flash DFU uploads must be the whole area the flash driver reads"
);

/// How long USB stays served after DFU_DETACH before the system reset — lets
/// the status stage complete and flushes RTT (C++ parity: `tud_task` for
/// `DFU_DETACH_DRAIN_MS`, then `NVIC_SystemReset`; SPEC §6.1).
const DETACH_DRAIN: Duration = Duration::from_millis(100);

/// The DFU device and what it acts on.
struct Device {
    dfu: DfuDevice<'static>,
    storage: FlashDfuStorage,
    /// When the last download block was accepted (the C++
    /// `dfu_last_block_ms`): the flash-owner idle timeout counts from here.
    last_block: Instant,
    /// When to reset: [`DETACH_DRAIN`] after an accepted DFU_DETACH, never
    /// (`Instant::MAX`) before one.
    reset_at: Instant,
}

/// Serve one control transfer: decode the SETUP, run the data stage, answer.
/// A transfer the host abandons just ends — the event that ended it is next.
async fn serve_setup(
    usb: &mut Usbfs,
    device: &mut Device,
    buf: &mut [u8; TRANSFER_SIZE],
    raw: [u8; 8],
) {
    let Some(req) = device.dfu.setup(&mut device.storage, raw) else {
        usb.reject();
        return;
    };

    if req.is_in() {
        let Some(reply) = device.dfu.control_in(&mut device.storage, &req, buf) else {
            usb.reject();
            return;
        };
        for packet in dfu::in_packets(reply, req.length) {
            if usb.data_in(packet).await.is_err() {
                return;
            }
        }
        usb.accept(true);
        return;
    }

    let Some(stage) = buf.get_mut(..usize::from(req.length)) else {
        // Unreachable: `setup` stalls a data stage longer than the buffer.
        usb.reject();
        return;
    };
    let mut received = 0;
    for packet in stage.chunks_mut(EP0_MAX_PACKET_SIZE) {
        let Ok(len) = usb.data_out(packet).await else {
            return;
        };
        received += len;
        if len < packet.len() {
            // Short packet: the host sent less than wLength, which
            // `control_out` stalls.
            break;
        }
    }
    let accepted = buf
        .get(..received)
        .and_then(|data| device.dfu.control_out(&mut device.storage, &req, data));
    let Some(accepted) = accepted else {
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
        Accepted::Block => device.last_block = Instant::now(),
        // C++ parity: `tud_mount_cb` / `tud_umount_cb`.
        Accepted::Mounted => led::set_blink_interval(led::BLINK_MOUNTED_MS),
        Accepted::Unmounted => led::set_blink_interval(led::BLINK_NOT_MOUNTED_MS),
        Accepted::Detach => {
            // SPEC §6.1 detach→reset: the task drains, then resets.
            info!("usb_dfu: DETACH — reset scheduled");
            device.reset_at = Instant::now() + DETACH_DRAIN;
        }
    }
    usb.accept(false);
}

// --- Flash storage -----------------------------------------------------------

/// [`DfuStorage`] over the shared [`crate::FlashMutex`] + memory-mapped code
/// flash — the seam `boot_logic::dfu`'s machine drives.
///
/// Guard-span discipline (docs/plan.md §4): every method acquires with
/// `try_lock`, runs one flash sequence, and releases — never held across an
/// await (these are synchronous `fn`s called from the request handlers). On
/// one cooperative executor `try_lock` is total; a failure would mean a guard
/// was held across an await, so it fails closed (the machine maps it to a DFU
/// status code).
struct FlashDfuStorage {
    flash: &'static crate::FlashMutex,
}

impl FlashDfuStorage {
    /// Storage over the shared flash driver.
    fn new(flash: &'static crate::FlashMutex) -> Self {
        Self { flash }
    }

    /// Run one flash sequence under the mutex, logging what failed.
    fn with_flash(
        &mut self,
        sequence: impl FnOnce(&mut FlashLp) -> Result<(), FlashError>,
    ) -> Result<(), StorageError> {
        let Ok(mut flash) = self.flash.try_lock() else {
            error!("usb_dfu: flash busy (unreachable on one executor)");
            return Err(StorageError);
        };
        sequence(&mut flash).map_err(|err| {
            error!("usb_dfu: flash operation failed ({})", err);
            StorageError
        })
    }
}

impl ImageRead for FlashDfuStorage {
    /// Code flash is memory-mapped and always readable — no mutex, no P/E.
    fn read(&self, offset: u32, buf: &mut [u8]) -> Result<(), ReadError> {
        CodeFlashReader.read(offset, buf)
    }
}

impl DfuStorage for FlashDfuStorage {
    fn begin_update(&mut self) -> Result<(), BeginError> {
        // The C++ `tud_dfu_download_cb` block 0: a new download drops what
        // an earlier one held, then is refused while a CAN session owns flash.
        FLASH_OWNER.release(FlashOwner::Dfu);
        if !FLASH_OWNER.try_take(FlashOwner::Dfu) {
            return Err(BeginError::Busy);
        }
        // Blocking: see `mark_update_pending` (about 0.3 s at most).
        self.with_flash(mark_update_pending)
            .map_err(|StorageError| BeginError::Flash)
    }

    fn owns_flash(&self) -> bool {
        FLASH_OWNER.held_by(FlashOwner::Dfu)
    }

    // Called from every failure path of the machine: one copy, not one per
    // call site (size).
    #[inline(never)]
    fn release_flash(&mut self) {
        FLASH_OWNER.release(FlashOwner::Dfu);
    }

    fn erase_block(&mut self, block: u32) -> Result<(), StorageError> {
        // `block` < APP_BLOCK_COUNT (the machine guarantees it). R39: exactly
        // one 2 KB block erase per call.
        self.with_flash(|flash| flash.erase_block(APP_BASE + block * FLASH_BLOCK_SIZE))
    }

    fn program(&mut self, offset: u32, data: &[u8]) -> Result<(), StorageError> {
        // R39: at most one block per call. `data` is in RAM (the machine's
        // window) and a multiple of the 8-byte write unit, as is `offset`:
        // the flash driver's source-in-RAM and write-unit requirements.
        self.with_flash(|flash| flash.program_verified(APP_BASE + offset, data))
    }

    fn read_data_flash(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), StorageError> {
        // Data flash needs the driver (the R34 gate). If unproven, the read
        // is refused and the upload stalls (fail-safe).
        self.with_flash(|flash| flash.read_data_flash(DATA_FLASH_BASE + offset, buf))
    }

    fn commit(
        &mut self,
        vector_unit: &[u8; VECTOR_UNIT_LEN],
        image_size: u32,
        image_crc32: u32,
    ) -> Result<(), StorageError> {
        // `vector_unit` is the machine's copy, in this task's future: SRAM.
        self.with_flash(|flash| commit_image(flash, vector_unit, image_size, image_crc32))
    }
}

// --- The task ----------------------------------------------------------------

/// The parked-mode USB DFU task: serve the bus until a DETACH-triggered
/// system reset.
///
/// `usbfs` requires `usb_rail::power_up_transceiver_rail()` to have already
/// run — `main::run_update_mode` does it pre-executor for both update tasks.
/// `provisioned` is the shared [`Provisioned`]; the USB manufacturer/product
/// strings come from its config (R37), never re-read from data flash. The
/// serial-number string is its unit serial when the board has one; otherwise
/// the chip's unique ID, as the C++ bootloader's: `id0`..`id3` are its four
/// words (`board::unique_id`). They are four arguments because an array
/// argument makes the spawn build this task's whole 4 KB future on the stack
/// and copy it into the pool, where scalars are written in place.
///
/// The machine's 2 KB window and the 2 KB control buffer live in this task's
/// future, a static pool slot — SRAM, as the flash driver's source-in-RAM
/// requirement needs.
#[embassy_executor::task]
pub async fn run(
    usbfs: ra4m1::USBFS,
    id0: u32,
    id1: u32,
    id2: u32,
    id3: u32,
    flash: &'static crate::FlashMutex,
    provisioned: &'static Provisioned,
) {
    let mut usb = Usbfs::new(usbfs);
    let mut device = Device {
        dfu: DfuDevice::new(
            &provisioned.config,
            &provisioned.serial,
            [id0, id1, id2, id3],
        ),
        storage: FlashDfuStorage::new(flash),
        last_block: Instant::MIN,
        reset_at: Instant::MAX,
    };
    let mut buf = [0u8; TRANSFER_SIZE];

    // Attaches now if VBUS is present; the interrupt handler follows VBUS
    // from here on.
    usb.enable();
    info!(
        "usb_dfu: enumerating (VID {=u16:#x} PID {=u16:#x})",
        USB_VID, USB_PID
    );

    loop {
        // What bounds the wait for the host:
        //
        // - after DFU_DETACH, the reset. Until then USB is served as before,
        //   as the C++ keeps calling `tud_task`: the DETACH status stage
        //   completes, and so does whatever the host still sends;
        // - during a download, the flash-owner idle timeout (the C++
        //   `flash_ownership_timeouts`): a download that goes silent must not
        //   lock the CAN transport out until a reset. Nothing is erased; the
        //   marker keeps the board parked until an update completes.
        //
        // Dropping the step at one of its awaits leaves at most an unfinished
        // control transfer, which the host's next SETUP replaces; flash work
        // has no await inside.
        let idle_deadline = if device.storage.owns_flash() {
            device.last_block + FLASH_OWNER_IDLE_TIMEOUT
        } else {
            Instant::MAX
        };
        // With neither, both are `Instant::MAX`, which never comes.
        let reset_due = device.reset_at <= idle_deadline;
        let deadline = if reset_due {
            device.reset_at
        } else {
            idle_deadline
        };
        if with_deadline(deadline, serve_event(&mut usb, &mut device, &mut buf))
            .await
            .is_ok()
        {
            continue;
        }
        if reset_due {
            // Reset into the boot decision, which validates and boots the
            // downloaded image (mirrors R13: never a direct jump out of
            // update mode).
            info!("usb_dfu: DETACH drained — system reset");
            cortex_m::peripheral::SCB::sys_reset();
        }
        warn!("usb_dfu: download stalled — flash released");
        device.storage.release_flash();
    }
}

/// Serve the next bus event or control transfer.
async fn serve_event(usb: &mut Usbfs, device: &mut Device, buf: &mut [u8; TRANSFER_SIZE]) {
    match usb.next_event().await {
        Event::Setup(raw) => serve_setup(usb, device, buf, raw).await,
        Event::Reset => device.dfu.bus_reset(&mut device.storage),
        // A download cut off by unplug never completes. No LED change: the
        // C++ stack gets no event for VBUS removal (TinyUSB's RUSB2 driver
        // only drops the pull-up), so its LED follows the suspend and the
        // mount that come after.
        Event::PowerRemoved => device.storage.release_flash(),
        // C++ parity: `tud_suspend_cb` / `tud_resume_cb`, which TinyUSB calls
        // only between a SETUP and the next bus reset.
        Event::Suspend if device.dfu.connected() => {
            led::set_blink_interval(led::BLINK_SUSPENDED_MS);
        }
        Event::Resume if device.dfu.connected() => {
            led::set_blink_interval(led::BLINK_MOUNTED_MS);
        }
        Event::Suspend | Event::Resume => {}
    }
}
