//! CAN update protocol session task: drives `boot_logic::protocol` effects against flash and CAN0.
//!
//! The bootloader is a **server** (U1.4, docs/plan.md §4/§6): it parks awaiting host commands
//! by design, executing the protocol engine's effects against the flash-LP and CAN0 drivers.
//! Session awaits carry NO timeout; the host owns every retry/timeout budget (SPEC §4.8). The
//! only exits are the GO reset (R13) and an external reset. One clock does run: in parked mode
//! a session that owns flash and sees no activity for `FLASH_OWNER_IDLE_TIMEOUT` is dropped, so
//! a host that walked away does not lock USB DFU out (the C++ `flash_ownership_timeouts`).
//! Which frames are activity is the engine's decision (`Output::activity`): every protocol
//! frame but SERIAL, so a master polling serials cannot hold the session open.
//!
//! Owns:        the CAN session loop: CAN0 bring-up (250 kbit/s, RX-filtered to the effective
//!              cmd ID), RX polling cadence, ERASE chunking, and the terminal resets. Also
//!              the two flash sequences that both update transports call, this task and
//!              `tasks::usb_dfu`: [`mark_update_pending`] and [`commit_image`].
//! Not here:    rail power-up and config load (`main::run_update_mode`, once, pre-executor); the
//!              protocol state machine (`boot_logic::protocol`); the CAN register driver
//!              (`drivers/can0.rs`); the flash sequencer (`drivers/flash_lp.rs`).
//! Invariants:  entry order is load-bearing (SPEC §2.3): the task receives a powered rail and
//!              the loaded [`Provisioned`] (config and unit serial), and never reads data flash
//!              itself, so INFO and SERIAL answer the same throughout a session. No app-slot block
//!              is erased before the update-in-progress marker is in place, the app blocks are
//!              erased first block first, and the image's vector unit and then its record are
//!              programmed only at the commit — so a reset at any instant leaves the old image
//!              intact or the board parked (`boot_logic::image_meta`). No failure path
//!              dead-loops (R35).
//! Concurrency: flash is the shared [`crate::FlashMutex`] (U2.3): every erase/program acquires
//!              with `try_lock`, does one synchronous block op, and releases — the guard is
//!              never held across an await, so `try_lock` always succeeds on this one
//!              executor. During ERASE the task yields to the executor once after every step
//!              (`yield_now`), so `usb_dfu` and `led` are polled between block erases (R39);
//!              each block erase itself, a window program, the VERIFY CRC over the whole
//!              image (about 0.3 s for a full slot), the commit and the five transmissions
//!              of an INFO or SERIAL reply (`Session::send_burst`) block the executor for
//!              their duration. After such a reply the task waits out one whole RX tick
//!              before it takes the next frame, so a stream of queries cannot keep the
//!              other tasks from running. Across those awaits the session keeps flash through
//!              `crate::FLASH_OWNER`, which this task holds exactly while
//!              `Engine::owns_flash()`; while USB DFU holds it the engine refuses
//!              SIZE/ERASE/DATA/VERIFY. RX is ticker-paced polling (see [`CAN_RX_POLL`]); flash
//!              P/E and the bounded CAN TX poll are the plan's two documented blocking
//!              exceptions.
//! Errors:      CAN init failure: CAN-only mode resets back into the boot decision; parked mode
//!              retries every `CAN_REINIT_INTERVAL` while USB DFU and the LED keep running
//!              (R35, the C++ parked loop).
//! Depends on:  `boot_logic`, `drivers::can0`, `drivers::flash_lp`, `flash_read`, and
//!              `main.rs` for `FlashMutex`, `Provisioned`, `FLASH_OWNER` and its idle timeout.
//! See also:    `main.rs`; `tasks/usb_dfu.rs`; docs/plan.md §4; SPEC §2.3.
//!
//! RX drains the 4-deep hardware FIFO each tick — loss-proof at 250 kbit/s — up to and
//! including a frame that starts an ERASE or is answered with an INFO or SERIAL reply (the next
//! frame is taken a tick after the reply). ERASE then runs one step per task-loop iteration with
//! a yield after each (R21/R39), and no frame is taken until it has finished: frames arriving
//! mid-ERASE wait in the FIFO exactly as they did in the C bootloader, whose `handle_erase`
//! finishes the erase inside the handler (the host stop-and-waits on the ERASE ACK).

use boot_logic::dfu_config;
use boot_logic::image_meta::{
    staged_crc, update_start_plan, MetadataRecord, UpdateStart, PENDING_MARKER,
    PENDING_MARKER_ADDR, PENDING_MARKER_LEN, VECTOR_UNIT_LEN,
};
use boot_logic::memory_map::{APP_BASE, APP_BLOCK_COUNT, FLASH_BLOCK_SIZE, METADATA_ADDR};
use boot_logic::protocol::{
    build_info_reply, build_serial_reply, Effect, Engine, Event, Output, INFO_REPLY_FRAMES,
};
use boot_logic::serial_record::UnitSerial;
use embassy_time::{Duration, Instant, Ticker, Timer};
use embedded_can::StandardId;

use crate::drivers::can0::{Bitrate, Can0, CanError, Frame};
use crate::drivers::flash_lp::{FlashError, FlashLp};
use crate::flash_read::CodeFlashReader;
use crate::{FlashMutex, FlashOwner, Provisioned, FLASH_OWNER, FLASH_OWNER_IDLE_TIMEOUT};

/// RX poll cadence. Sized for 250 kbit/s + the 4-deep hardware FIFO: a
/// DLC-8 frame occupies ≥ ~444 µs of wire time, so draining the whole FIFO
/// every 500 µs can never lose frames (docs/plan.md §4 — the named
/// deviation from interrupt-driven RX).
const CAN_RX_POLL: Duration = Duration::from_micros(500);

/// Steps of one ERASE: [`mark_update_pending`] first, then the 119 app-slot
/// blocks from the first one up (R21, `memory_map` values).
const ERASE_STEPS: u32 = 1 + APP_BLOCK_COUNT;

/// The first word of an erased code-flash block.
const ERASED_WORD: [u8; 4] = [0xFF; 4];

/// How often parked mode retries a failed CAN0 bring-up (the C++
/// `CAN_REINIT_INTERVAL_MS`).
const CAN_REINIT_INTERVAL: Duration = Duration::from_secs(1);

/// Awaited before terminal resets so the probe-rs host drains the RTT
/// buffer and the last log line survives.
const RTT_FLUSH_DELAY: Duration = Duration::from_millis(50);

/// How the bootloader entered update mode (SPEC §2.1) — decided by the boot
/// decision in `main.rs` and fixed for the life of the task.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum EntryMode {
    /// `VBTBKR[4]` CAN magic: CAN is the only transport; a board that
    /// cannot bring CAN up is useless here → reset on init failure (R35).
    CanOnly,
    /// Double-tap magic or no valid app: recovery mode. A CAN bring-up
    /// failure is retried while USB DFU and the LED keep running; never a
    /// dead board (R35).
    Parked,
}

/// Outcome of processing one engine [`Output`] chain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SessionExit {
    /// Keep serving.
    Continue,
    /// GO accepted: caller deinits CAN (R32) and resets (R13).
    Reset,
}

/// Session state the effect executor needs alongside the CAN driver. The
/// protocol window buffer is the [`Engine`]'s own 2 KB array; the engine
/// lives inside this task's future (a static task-pool slot), so the buffer
/// sits in SRAM — satisfying the flash driver's source-in-RAM requirement.
struct Session {
    engine: Engine,
    /// The shared flash driver (U2.3): locked per block op, never across an
    /// await (see the module docs / `crate::FlashMutex`).
    flash: &'static FlashMutex,
    /// Effective boot→host reply ID (replies + INFO frames), ≤ 0x7FF (R17).
    reply_id: StandardId,
    /// INFO product name (R25): non-empty only when the data-flash gate
    /// proved readability AND the config block parsed valid.
    info_name: [u8; dfu_config::NAME_LEN],
    info_name_len: u8,
    /// The board's unit serial, which SERIAL reports; empty when it has none.
    serial: &'static UnitSerial,
    /// ERASE progress: `Some(n)` = next step (0 = [`mark_update_pending`],
    /// 1..=119 = app block n−1); `None` = no erase in flight (R21 chunking).
    erase_next: Option<u32>,
}

/// Leave the update-in-progress marker programmed and the record area blank
/// (the C++ `flash_mark_update_pending`) — the first flash step of every
/// update, CAN ERASE and USB DFU block 0 alike.
///
/// No app-slot block may be erased unless this returned `Ok`: until then a
/// reset still boots the old app, or parks. `update_start_plan` keeps the
/// marker of an interrupted update, and has the `APP_BASE` block erased first
/// when the slot is not bootable, so that no prefix of these steps hands a
/// partial image to the SP-word fallback.
///
/// Blocking: at most two block erases and one program, after the boot
/// decision's payload CRC when no marker is in place yet (about 0.3 s for a
/// full slot).
///
/// # Errors
/// The [`FlashError`] of the erase or program that failed;
/// [`FlashError::VerifyMismatch`] when the `APP_BASE` word does not read
/// erased after its erase, or the marker does not read back.
pub fn mark_update_pending(flash: &mut FlashLp) -> Result<(), FlashError> {
    // `CodeFlashReader` fails only on a range outside code flash.
    let plan = update_start_plan(&CodeFlashReader).map_err(|_| FlashError::OutOfBounds)?;
    if plan == UpdateStart::MarkerInPlace {
        return Ok(());
    }
    if plan == UpdateStart::EraseAppThenMetadata {
        flash.erase_block(APP_BASE)?;
        // The SP-word fallback reads only the first word: it must read
        // erased before the marker's block may be erased.
        flash.verify(APP_BASE, &ERASED_WORD)?;
    }
    flash.erase_block(METADATA_ADDR)?;
    // The source must be in RAM: code flash is not readable while it is in
    // P/E mode, and the constant itself lives there (the C++ fills a
    // non-const stack array). A volatile write is a store the compiler has to
    // make to this stack slot, so the address passed on cannot be folded back
    // into the constant's.
    let mut marker = [0; PENDING_MARKER_LEN];
    // SAFETY: `marker` is a live local with no other borrow.
    unsafe { core::ptr::from_mut(&mut marker).write_volatile(PENDING_MARKER) };
    flash.program_verified(PENDING_MARKER_ADDR, &marker)
}

/// The commit of an update (SPEC §4.6, R15; the tail of the C++
/// `handle_verify` and `dfu_commit_image`): program the image's vector unit
/// at `APP_BASE`, then the 16-byte metadata record — the record last.
///
/// Call it only after the commit check passed (`image_meta::check_vectors`
/// and the payload CRC over the vector unit followed by flash). A reset
/// between the two programs leaves the marker and no record: the board
/// parks. `vector_unit` must lie in SRAM (it is read while code flash is in
/// P/E mode).
///
/// # Errors
/// The [`FlashError`] of the program or read-back that failed. Either area
/// may then be partly written, and needs an erase before the next attempt.
pub fn commit_image(
    flash: &mut FlashLp,
    vector_unit: &[u8; VECTOR_UNIT_LEN],
    image_size: u32,
    image_crc: u32,
) -> Result<(), FlashError> {
    flash.program_verified(APP_BASE, vector_unit)?;
    let record = MetadataRecord::for_image(image_size, image_crc).to_bytes();
    flash.program_verified(METADATA_ADDR, &record)
}

#[embassy_executor::task]
pub async fn run(mode: EntryMode, flash: &'static FlashMutex, provisioned: &'static Provisioned) {
    info!("can_update: entry ({})", mode);
    let config = &provisioned.config;

    // Rail (R33), config and unit serial (R34) were brought up by
    // `main::run_update_mode` and handed in (U2.3) — shared with `usb_dfu`,
    // never re-read here.

    // CAN0 at the protocol bitrate, exact-match RX filter (R16/R29).
    // dfu_config guarantees IDs ≤ 0x7FF, so `new` cannot fail here.
    let cmd_id = StandardId::new(config.cmd_id).unwrap_or(StandardId::ZERO);
    let reply_id = StandardId::new(config.reply_id).unwrap_or(StandardId::ZERO);
    let mut can = loop {
        match Can0::init(Bitrate::Kbit250, cmd_id) {
            Ok(can) => break can,
            Err(err) => match mode {
                EntryMode::CanOnly => {
                    // R35: reset back into the normal boot decision.
                    error!(
                        "can_update: CAN init failed ({}) in CAN-only mode — resetting",
                        err
                    );
                    Timer::after(RTT_FLUSH_DELAY).await;
                    cortex_m::peripheral::SCB::sys_reset();
                }
                EntryMode::Parked => {
                    // R35: USB DFU and the LED keep running; CAN comes back
                    // as soon as a bring-up succeeds (C++ parked loop).
                    warn!("can_update: CAN init failed ({}) — retrying", err);
                    Timer::after(CAN_REINIT_INTERVAL).await;
                }
            },
        }
    };

    let mut session = Session {
        engine: Engine::new(config.cmd_id),
        flash,
        reply_id,
        info_name: config.product,
        info_name_len: config.product_len,
        serial: &provisioned.serial,
        erase_next: None,
    };

    info!("can_update: serving at 250 kbit/s (RX poll 500 us)");

    // No timeout on any await below BY DESIGN: the device is the server and
    // parks forever awaiting commands; the host owns retries (plan §4).
    let mut ticker = Ticker::every(CAN_RX_POLL);
    // When the last frame that counts as session activity had been handled.
    let mut last_frame = Instant::now();
    'serve: loop {
        ticker.next().await;

        // One erase step per loop iteration (R21/R39). RX is deliberately
        // NOT drained mid-ERASE (C parity): frames wait in the 4-deep FIFO
        // until the erase completes.
        if session.erase_next.is_some() {
            if let Some(out) = session.erase_step() {
                // Skip the ticker backlog the seconds-long erase built up.
                ticker.reset();
                // The ERASE frame has been handled only now.
                last_frame = Instant::now();
                if session.handle_output(&mut can, out).await == SessionExit::Reset {
                    break 'serve;
                }
            }
            // The ticker await above does not suspend while the ticker is
            // behind, which it is after every block erase: this is the
            // yield that lets `usb_dfu` and `led` run between steps. CAN
            // holds `FLASH_OWNER` throughout, so a DFU block 0 that gets in
            // here is refused.
            yield_now().await;
            continue 'serve;
        }

        // Drain the FIFO each tick (loss-proof: module docs).
        loop {
            match can.try_receive() {
                Ok(Some(frame)) => {
                    let out = session.engine.handle(Event::Frame {
                        id: frame.id().as_raw(),
                        data: frame.data(),
                        flash_locked: FLASH_OWNER.held_by(FlashOwner::Dfu),
                    });
                    let reply_burst =
                        matches!(out.effect, Some(Effect::SendInfo | Effect::SendSerial));
                    if session.handle_output(&mut can, out).await == SessionExit::Reset {
                        break 'serve;
                    }
                    // App traffic on the command ID is not session activity,
                    // and neither is a SERIAL query: the engine says which
                    // frame is.
                    if out.activity {
                        last_frame = Instant::now();
                    }
                    // The five transmissions blocked the executor, and more
                    // queries may be waiting. Leave the drain: the idle check
                    // below runs, and the ticker — restarted, since a ticker
                    // that is behind does not suspend — gives `usb_dfu` and
                    // `led` a whole tick before the next reply.
                    if reply_burst {
                        ticker.reset();
                        break;
                    }
                    // An ERASE is queued: take no further frame until it has
                    // finished. A HELLO handled now would end the session,
                    // and with it the hold on `FLASH_OWNER`, while the erase
                    // steps still ran.
                    if session.erase_next.is_some() {
                        break;
                    }
                }
                Ok(None) => break,
                Err(CanError::BusOff) => {
                    // R31: the driver already re-initialized itself; keep
                    // serving — never proceed with a half-programmed slot,
                    // never reset out of update mode on bus errors.
                    warn!("can_update: bus-off — re-initialized, still serving");
                    break;
                }
                Err(err) => {
                    warn!("can_update: rx error ({}) — still serving", err);
                    break;
                }
            }
        }

        // Parked mode shares flash with USB DFU: a host that walked away
        // must not hold it until a reset (C++ `flash_ownership_timeouts`).
        // Nothing is erased; the marker keeps the board parked. Every pass
        // that drains RX ends here; the ERASE steps above do not, as an
        // erase in flight is no idle session.
        if mode == EntryMode::Parked
            && session.engine.owns_flash()
            && last_frame.elapsed() >= FLASH_OWNER_IDLE_TIMEOUT
        {
            warn!("can_update: session idle — flash ownership released");
            session.engine.end_session();
            session.sync_flash_owner();
        }
    }

    // GO accepted (SPEC §4.6): the ACK already went out in handle_output.
    // Deinit CAN (R32: module-stop + pins to reset state), then a clean
    // system reset re-enters the boot decision, which validates and boots
    // the new image (R13 — never a direct jump from update mode).
    info!("can_update: GO — deinit CAN and reset");
    can.deinit();
    Timer::after(RTT_FLUSH_DELAY).await;
    cortex_m::peripheral::SCB::sys_reset();
}

impl Session {
    /// Process one engine [`Output`]: transmit the reply (if any), perform
    /// the effect (if any), and feed completions back until the chain ends.
    /// Matches the engine's contract: effects complete before more frames
    /// are drained, so `ERR_STATE`-while-pending is unreachable in practice.
    async fn handle_output(&mut self, can: &mut Can0, mut out: Output) -> SessionExit {
        loop {
            // Every engine step ends up here before the next await.
            self.sync_flash_owner();
            if let Some(reply) = out.reply {
                self.send_reply(can, &reply);
            }
            let Some(effect) = out.effect else {
                return SessionExit::Continue;
            };
            out = match effect {
                Effect::EraseAll => {
                    // Deferred: erase_step() runs one step per task-loop
                    // iteration (R21) and feeds EraseDone when finished; the
                    // RX drain stops until then.
                    info!("can_update: ERASE start (marker, then the app slot)");
                    self.erase_next = Some(0);
                    return SessionExit::Continue;
                }
                Effect::Program { offset } => {
                    let ok = self.program_window(offset);
                    self.engine.handle(Event::ProgramDone(ok))
                }
                Effect::ComputeCrc { len } => {
                    // Blocking: the whole image is hashed in one piece, as
                    // the USB DFU manifest does (`image_meta::check_staged`).
                    match staged_crc(&CodeFlashReader, self.engine.vector_unit(), len) {
                        Ok(crc) => self.engine.handle(Event::CrcResult(crc)),
                        Err(_) => {
                            // Unreachable: the engine bounds `len` to the
                            // app slot, which lies inside code flash. Fail
                            // closed anyway: the session is dropped with
                            // nothing committed, and the host's VERIFY
                            // times out.
                            error!("can_update: flash read failed during VERIFY CRC");
                            self.engine.end_session();
                            self.sync_flash_owner();
                            return SessionExit::Continue;
                        }
                    }
                }
                Effect::Commit {
                    image_size,
                    image_crc,
                } => {
                    let ok = self.commit(image_size, image_crc);
                    self.engine.handle(Event::CommitDone(ok))
                }
                Effect::SendInfo => {
                    let len = usize::from(self.info_name_len).min(dfu_config::NAME_LEN);
                    self.send_burst(can, &build_info_reply(&self.info_name[..len]));
                    return SessionExit::Continue;
                }
                Effect::SendSerial => {
                    self.send_burst(can, &build_serial_reply(self.serial.as_bytes()));
                    return SessionExit::Continue;
                }
                Effect::Reset => return SessionExit::Reset,
            };
        }
    }

    /// Hold [`FLASH_OWNER`] exactly while the session owns flash (the C++
    /// `can_update_owns_flash`). Called after every engine step, before any
    /// await, so `usb_dfu` never sees a session that owns flash without the
    /// latch.
    fn sync_flash_owner(&self) {
        if self.engine.owns_flash() {
            // Always granted: the engine refuses SIZE while DFU holds the
            // latch, and DFU cannot take it while this task does.
            let _granted = FLASH_OWNER.try_take(FlashOwner::Can);
        } else {
            FLASH_OWNER.release(FlashOwner::Can);
        }
    }

    /// One R21 erase chunk: put the marker in place, then erase the next
    /// app block (first block first), returning the engine's output when
    /// the sequence finishes or fails. `None` = more steps remain (or
    /// nothing in flight).
    fn erase_step(&mut self) -> Option<Output> {
        let step = self.erase_next?;
        // Acquire → one step → release. `try_lock` is total here: guards
        // are never held across an await, so no other task holds it.
        let result = {
            let Ok(mut flash) = self.flash.try_lock() else {
                self.erase_next = None;
                error!("can_update: flash busy during erase (unreachable on one executor)");
                return Some(self.engine.handle(Event::EraseDone(false)));
            };
            match step.checked_sub(1) {
                None => mark_update_pending(&mut flash),
                Some(block) => flash.erase_block(APP_BASE + block * FLASH_BLOCK_SIZE),
            }
        };
        match result {
            Ok(()) => {
                let next = step + 1;
                if next == ERASE_STEPS {
                    self.erase_next = None;
                    info!("can_update: ERASE complete");
                    Some(self.engine.handle(Event::EraseDone(true)))
                } else {
                    self.erase_next = Some(next);
                    None
                }
            }
            Err(err) => {
                self.erase_next = None;
                error!("can_update: erase step {=u32} failed ({})", step, err);
                Some(self.engine.handle(Event::EraseDone(false)))
            }
        }
    }

    /// Program + read-back-verify the engine's tail-padded window at
    /// `APP_BASE + offset` (R22; block 0 starts after its vector unit). One
    /// IRQ-masked RAM-resident critical section — safe because the windowed
    /// protocol guarantees no frame arrives mid-program (mid-window frames
    /// are unACKed; SPEC §9.1.4).
    fn program_window(&mut self, offset: u32) -> bool {
        let addr = APP_BASE + offset;
        let Ok(mut flash) = self.flash.try_lock() else {
            error!("can_update: flash busy during program (unreachable on one executor)");
            return false;
        };
        // engine.window() lives in this task's static future = SRAM, per
        // the driver's source-in-RAM requirement.
        match flash.program_verified(addr, self.engine.window()) {
            Ok(()) => true,
            Err(err) => {
                error!("can_update: program at {=u32:#x} failed ({})", addr, err);
                false
            }
        }
    }

    /// Commit point (SPEC §4.6, R15): [`commit_image`] with the vector unit
    /// the engine held back. The engine lives in this task's static future,
    /// so the unit is in SRAM.
    fn commit(&mut self, image_size: u32, image_crc: u32) -> bool {
        let Ok(mut flash) = self.flash.try_lock() else {
            error!("can_update: flash busy during commit (unreachable)");
            return false;
        };
        match commit_image(&mut flash, self.engine.vector_unit(), image_size, image_crc) {
            Ok(()) => true,
            Err(err) => {
                error!("can_update: commit failed ({})", err);
                false
            }
        }
    }

    /// Transmit one reply frame on the effective reply ID. Loss is tolerated
    /// by design at every point: the host retries idempotent commands and
    /// HELLO restarts the session from any phase (SPEC §9.1.8).
    fn send_reply(&self, can: &mut Can0, payload: &[u8; 8]) {
        // Infallible: an 8-byte payload always fits a CAN 2.0 data frame.
        let Some(frame) = Frame::standard(self.reply_id, payload) else {
            return;
        };
        if let Err(err) = can.send(&frame) {
            warn!("can_update: reply tx failed ({}) — host retries", err);
        }
    }

    /// A 5-frame INFO or SERIAL reply (SPEC §4.7, R25): header + 32-byte
    /// 0x00-padded text, sent back-to-back. The first frame that fails ends
    /// the burst.
    ///
    /// Blocking: each transmission polls until the frame is on the bus or
    /// the driver's poll bound runs out (`drivers/can0.rs`
    /// `TX_TIMEOUT_POLLS`). That bound is ≥ ~208 ms per frame by the
    /// driver's own floor, and nearer 0.5 s by an instruction-count
    /// estimate — so up to ~2.5 s for a burst whose frames each go out late.
    /// Both figures are estimates, not measurements. On a quiet bus a burst
    /// takes its five frame times, about 2.5 ms.
    ///
    /// No frame is received meanwhile, and the hardware RX FIFO holds four:
    /// which is why the engine never asks for a SERIAL reply while DATA
    /// frames may be on the bus (`boot_logic::protocol`, "Identity queries").
    fn send_burst(&self, can: &mut Can0, frames: &[[u8; 8]; INFO_REPLY_FRAMES]) {
        for payload in frames {
            let Some(frame) = Frame::standard(self.reply_id, payload) else {
                return;
            };
            if let Err(err) = can.send(&frame) {
                warn!("can_update: INFO/SERIAL tx failed ({}) — host retries", err);
                return;
            }
        }
    }
}

/// One-poll yield back to the executor (`embassy_futures::yield_now`'s
/// shape, hand-rolled because embassy-futures is not among this crate's
/// frozen dependencies): wakes itself immediately, so the task resumes on
/// the next executor pass, after the other tasks that are ready (`usb_dfu`,
/// the LED blink) have run.
fn yield_now() -> impl core::future::Future<Output = ()> {
    let mut yielded = false;
    core::future::poll_fn(move |cx| {
        if yielded {
            core::task::Poll::Ready(())
        } else {
            yielded = true;
            cx.waker().wake_by_ref();
            core::task::Poll::Pending
        }
    })
}
