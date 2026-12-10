//! Bootloader entry point: the SPEC §2 boot decision, the `boot5` jump sequence, task spawning.
//!
//! The boot decision runs as plain blocking code BEFORE the executor exists (docs/plan.md §4):
//! the app-boot path never pays executor startup and the jump sequence never has to tear an
//! executor down. The executor comes up only for the two update modes (U1.3–U1.5), and once
//! started it only ever dies by reset — GO exits via `NVIC_SystemReset` (R13).
//!
//! Owns:        the boot decision (double-tap and CAN-update magics, the 500 ms double-tap
//!              window, app validation), the jump sequence to `APP_BASE` (R12), the thread-mode
//!              `EXECUTOR`, the shared `FLASH` driver, the one instance of its owner latch
//!              ([`FLASH_OWNER`]), `PROVISIONED` — the config and the unit serial — with its
//!              one load from data flash, and per-mode task spawning.
//! Not here:    clock bring-up and peripheral singletons (`board.rs`); the transceiver-rail
//!              power-up (`drivers/usb_rail.rs`); the CAN, USB DFU and LED task bodies
//!              (`tasks/`); image validation logic and the owner latch's rules (`boot_logic`).
//! Invariants:  the boot decision and `jump_to_app` run pre-executor and never return into the
//!              bootloader; the application is entered in the state the C++ bootloader's
//!              `boot5` leaves (interrupts masked — see `jump_to_app`); the config block and
//!              the unit serial record are read exactly once, in one read behind the data-flash
//!              gate (R34/R37), and never again during a session; `NoopRawMutex` is sound
//!              because one thread-mode executor runs everything and no ISR touches the flash
//!              driver.
//! Concurrency: one thread-mode executor; the flash driver is shared behind [`FlashMutex`] and
//!              guards are never held across an await. [`FLASH_OWNER`] gives one update
//!              transport at a time the whole erase → program → commit sequence.
//! Errors:      validation or flash-read failure fails CLOSED into parked mode (never a dead
//!              board); spawn failures are init errors and panic. In a release build a panic
//!              resets: directly in the lean flavor; in the `defmt` flavor `panic-probe` logs
//!              it and raises a `HardFault`, which `fault.rs` turns into the reset (as it does
//!              for every other fault and unhandled exception, in both flavors).
//! Depends on:  `boot_logic` (pure decisions), `ra4m1_embassy` (clocks, time driver, VBTBKR),
//!              `board`, `drivers`, `tasks`.
//! See also:    `board.rs`; `tasks/can_update.rs`; `tasks/usb_dfu.rs`; docs/plan.md §4; SPEC §2.
//!
//! Task spawn wiring (docs/plan.md §4):
//!
//! | Mode | Tasks |
//! |------|-------|
//! | CAN-only (`VBTBKR[4]` magic) | `can_update` |
//! | Parked (double-tap magic / no valid app) | `can_update` + `usb_dfu` + `led` blink |
//!
//! Parked mode (U2.3) runs USB DFU, the CAN engine, and the LED blink at once, sharing one
//! flash driver behind [`FlashMutex`]; CAN-only mode stays CAN-only, exactly as M1 (SPEC §2.3
//! vs §2.5).

#![no_std]
#![no_main]

// Debug flavor (`--features defmt`): RTT transport + panic-probe, which logs
// the panic and ends in `udf` — a HardFault. `fault.rs` resets from there.
#[cfg(feature = "defmt")]
use defmt_rtt as _; // defmt transport over RTT
#[cfg(feature = "defmt")]
use panic_probe as _; // panic = defmt log, then HardFault

// Lean flavor (default, no defmt): no logger exists, so panic-probe can't be
// used (it needs a defmt sink). Reset on panic instead — release firmware never
// loops silently (rules/embassy.md). Kept minimal: no formatting, just a reset.
#[cfg(not(feature = "defmt"))]
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}

// Logging shim: `info!`/`warn!`/`debug!`/`error!`/`trace!` forward to defmt in
// the debug flavor and no-op (consuming args) in the lean flavor.
#[macro_use]
mod fmt;

use boot_logic::dfu_config::{self, DfuConfig};
pub use boot_logic::flash_owner::FlashOwner;
use boot_logic::flash_owner::FlashOwnerLatch;
use boot_logic::image_meta;
use boot_logic::memory_map::APP_BASE;
use boot_logic::protocol::IDLE_TIMEOUT_MS;
use boot_logic::serial_record::{self, UnitSerial};
use cortex_m::peripheral::scb::SystemHandler;
use cortex_m::peripheral::syst::SystClkSource;
use cortex_m_rt::entry;
use embassy_executor::Executor;
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::Duration;
use ra4m1_embassy::{clocks, time_driver, vbtbkr};
use static_cell::StaticCell;

use crate::drivers::flash_lp::{self, FlashLp};
use crate::drivers::usb_rail;
use crate::flash_read::CodeFlashReader;
use crate::tasks::can_update::{self, EntryMode};
use crate::tasks::{led, usb_dfu};

mod board;
mod drivers;
mod fault;
mod flash_read;
mod mem;
mod ofs;
mod tasks;

/// Stock double-tap / DFU-detach handoff magic in `VBTBKR[0..4]`
/// (SPEC §1.4). Both magics live here rather than in `boot-logic` because
/// they parameterize only this boot decision — nothing pure consumes them.
const DOUBLE_TAP_MAGIC: u32 = 0x0773_8135;
/// App-requested CAN-update handoff magic in `VBTBKR[4..8]` (SPEC §1.4).
const CAN_UPDATE_MAGIC: u32 = 0xB007_CAFE;

/// SPEC §2 step 3 (R9): the double-tap window, in SysTick periods of 1 ms —
/// the C++ waits until its millisecond tick reads 500.
const DOUBLE_TAP_WINDOW_MS: u32 = 500;

/// SysTick reload value for a 1 ms period on the processor clock (ICLK).
const SYSTICK_RELOAD_1MS: u32 = clocks::ICLK_HZ / 1000 - 1;

/// NVIC enable/pending words the jump sequence clears: all 240 lines the
/// architecture allows, as the C++ `boot5` loop over CMSIS `NVIC->ICER[8]`
/// does (the RA4M1 implements 32, in word 0).
const NVIC_WORDS: usize = 240usize.div_ceil(32);

/// SysTick exception priority at the jump: the lowest of the 16 levels, as
/// CMSIS `SysTick_Config` leaves it in the C++ bootloader.
const SYSTICK_PRIORITY_LOWEST: u8 = 0xF0;

/// Thread-mode executor (the only one — nothing here has a hard latency
/// requirement, docs/plan.md §4). Task memory in embassy-executor 0.10 is a
/// compiler-sized static pool per `#[task]` fn — there is no `task-arena-size`
/// feature to tune (that was the pre-0.7 model the plan predated). Sizing is
/// therefore the per-task `pool_size`: `can_update`, `usb_dfu`, and `led` are
/// each single-instance, so all keep the default `pool_size = 1`. Three tasks
/// in parked mode, one in CAN-only.
static EXECUTOR: StaticCell<Executor> = StaticCell::new();

/// The shared flash driver type. `NoopRawMutex` is correct because the whole
/// bootloader runs on one thread-mode executor and **no ISR touches the flash
/// driver** — a `CriticalSectionRawMutex` would only add PRIMASK cost for no
/// safety (rules/embassy.md). Guards are never held across an await (flash
/// P/E is a synchronous critical section), so both `can_update` and `usb_dfu`
/// acquire with `try_lock`, which under a single cooperative executor always
/// succeeds: the only holder is a task between acquire and release, and the
/// executor never switches tasks there (no await in that span).
pub type FlashMutex = Mutex<NoopRawMutex, FlashLp>;

/// The one flash driver, shared by `can_update` and `usb_dfu` in parked mode
/// (docs/plan.md §4). Initialized once via `StaticCell` at update-mode entry.
static FLASH: StaticCell<FlashMutex> = StaticCell::new();

/// Flash-owner latch between the two update transports of parked mode (the
/// C++ `dfu_owns_flash` / `can_update_owns_flash` pair); the latch itself is
/// `boot_logic::flash_owner`.
///
/// [`FlashMutex`] serializes single block operations only; both tasks yield
/// between blocks. This latch gives one transport the whole erase → program
/// → commit sequence, so their writes never interleave and neither commits
/// an image the other wrote into. A reset releases it.
///
/// The contract, per transport:
///
/// - **CAN** holds it exactly while `Engine::owns_flash()`: from an accepted
///   SIZE until the session is back in `Idle` or `Greeted` (HELLO, a flash
///   failure, the ownership timeout). While DFU holds it, SIZE, ERASE, DATA
///   and VERIFY are NAKed `ERR_STATE`.
/// - **USB DFU** owns flash from download block 0: `release(Dfu)` (block 0
///   always starts a new download), then `try_take(Dfu)`, and a refusal
///   fails the download with `errWRITE` before any flash access. Every
///   later block and the manifest commit require `held_by(Dfu)`. It
///   releases at manifest (passed or failed), abort, any download failure,
///   a USB reset, any change of configuration, VBUS removal, and its
///   ownership timeout.
///
/// A transport that goes silent must not lock the other out until a reset:
/// each releases after [`FLASH_OWNER_IDLE_TIMEOUT`] without a frame that
/// counts as session activity (CAN: any protocol frame except SERIAL) or an
/// accepted block (DFU). Nothing is erased then; the update-in-progress
/// marker keeps the board parked until an update completes.
pub static FLASH_OWNER: FlashOwnerLatch = FlashOwnerLatch::new();

/// How long a silent transport keeps [`FLASH_OWNER`]: `boot_logic`'s
/// [`IDLE_TIMEOUT_MS`] (the C++ `CAN_UPDATE_IDLE_TIMEOUT_MS`), the value its
/// host tests run the CAN idle rule on.
pub const FLASH_OWNER_IDLE_TIMEOUT: Duration = Duration::from_millis(IDLE_TIMEOUT_MS);

/// What the board was provisioned with at flash time.
pub struct Provisioned {
    /// USB names + CAN IDs, from the DFU config block; the compiled defaults
    /// when the block is absent, invalid or unreadable.
    pub config: DfuConfig,
    /// The unit serial, from its record; empty when the record is absent,
    /// invalid or unreadable. `can_update` answers SERIAL with it and
    /// `usb_dfu` makes it the USB serial-number string.
    pub serial: UnitSerial,
}

/// The one [`Provisioned`], loaded once behind the data-flash gate (R34) and
/// shared by both update tasks so the DFU config block at `DFU_CONFIG_ADDR`
/// and the unit serial record `SERIAL_RECORD_OFFSET` above it are read
/// **exactly once** (R37 — never twice).
static PROVISIONED: StaticCell<Provisioned> = StaticCell::new();

/// Where the unit serial record starts in the bytes [`load_provisioned`] reads
/// from the config base — the record's offset from that base — and how many
/// bytes that read takes: through the record's end.
// Lossless: an offset inside one 1 KB data-flash block (const-asserted in
// `boot_logic::memory_map`).
const SERIAL_RECORD_AT: usize = serial_record::SERIAL_RECORD_OFFSET as usize;
const CONFIG_AREA_LEN: usize = SERIAL_RECORD_AT + serial_record::SERIAL_RECORD_LEN;

#[entry]
fn main() -> ! {
    let board = board::init();
    info!("bootloader: HOCO 48 MHz up (ICLK 48 / PCLKA 48 / PCLKB 24 / FCLK 24)");

    // SPEC §2 step 1 (R6): double-tap / DFU magic → clear → parked mode.
    if vbtbkr::read_word(&board.system, vbtbkr::DOUBLE_TAP_WORD_OFFSET) == DOUBLE_TAP_MAGIC {
        vbtbkr::clear_word(&board.system, vbtbkr::DOUBLE_TAP_WORD_OFFSET);
        info!("boot: double-tap magic — entering parked mode");
        run_update_mode(board, EntryMode::Parked);
    }

    // SPEC §2 step 2 (R7): app-requested CAN magic → clear → CAN-only mode.
    if vbtbkr::read_word(&board.system, vbtbkr::CAN_UPDATE_WORD_OFFSET) == CAN_UPDATE_MAGIC {
        vbtbkr::clear_word(&board.system, vbtbkr::CAN_UPDATE_WORD_OFFSET);
        info!("boot: CAN-update magic — entering CAN-only update mode");
        run_update_mode(board, EntryMode::CanOnly);
    }

    // SPEC §2 step 3 (R9), in the C++ `main`'s order: a reset other than
    // power-on arms the magic; then EVERY boot waits out the 500 ms window
    // and clears the word. A second reset tap inside the window finds the
    // magic still set and re-enters step 1 on the next boot. The busy-wait
    // is the documented pre-executor exception (docs/plan.md §4): no
    // executor exists yet, so there is nothing to starve.
    if board.system.rstsr0.read().porf().bit_is_clear() {
        vbtbkr::write_word(
            &board.system,
            vbtbkr::DOUBLE_TAP_WORD_OFFSET,
            DOUBLE_TAP_MAGIC,
        );
    }
    wait_double_tap_window();
    vbtbkr::clear_word(&board.system, vbtbkr::DOUBLE_TAP_WORD_OFFSET);

    // SPEC §2 step 4 (R10/R11): full metadata validation with the stock
    // SP-word fallback only when there is neither a record nor the
    // update-in-progress marker. Read failures, an interrupted update and
    // every other validation failure fail CLOSED into the parked bootloader
    // (LED blinking, CAN listening) — never a dead board.
    //
    // The debug flavor never evaluates the slot: its own code lies at
    // `APP_BASE` (`memory.x`), and must not be read as an application's
    // vector table. It always parks.
    if cfg!(feature = "defmt") {
        warn!("boot: debug flavor overlaps the app slot — parking, no app is booted");
    } else {
        match image_meta::app_bootable(&CodeFlashReader) {
            Ok(true) => jump_to_app(board), // SPEC §2 step 5: valid → jump
            Ok(false) => warn!("boot: no valid app — parking (fail closed)"),
            Err(_) => warn!("boot: flash read failed during validation — parking (fail closed)"),
        }
    }
    run_update_mode(board, EntryMode::Parked)
}

/// Bring the shared resources up, then hand control to the executor forever
/// (it WFE-sleeps between wakes; once started it only ever dies by reset,
/// docs/plan.md §4). Spawns per the mode table in the module docs.
///
/// The rail power-up, flash-driver take, and config load all happen here —
/// once, pre-executor — so both update tasks share them deterministically:
///
/// - **Rail first (SPEC §5.3, R33):** on custom boards the CAN transceiver
///   *and* the USBFS device both hang off VCC_USB. Powering it here (not
///   inside a task) guarantees a live rail before either `can_update`'s CAN
///   init or `usb_dfu`'s `Usbfs::enable` runs — no fragile spawn-order
///   dependency. `usb_rail` uses cycle-counted delays (no `embassy-time`), so
///   it is a legal pre-executor blocking one-shot (docs/plan.md §4).
/// - **Config once (R34/R37):** the data-flash gate + config-block read run
///   once; `can_update` takes its CAN IDs and `usb_dfu` its USB name strings
///   from the same `DfuConfig`, so the block is never read twice. The unit
///   serial record is read in the same pass, for both tasks
///   ([`Provisioned`]).
fn run_update_mode(board: board::Board, mode: EntryMode) -> ! {
    // Stage 1 (R33): power the transceiver/USB rail BEFORE any CAN or USB
    // register access — an unpowered rail makes the CAN controller deaf/mute
    // (SPEC §9.1.1). One-shot ~5 ms blocking bring-up (documented exception).
    usb_rail::power_up_transceiver_rail();
    info!("boot: transceiver/USB rail powered");

    // Stage 2 (R34): the one flash driver, and the per-device config and unit
    // serial loaded once behind the data-flash gate (shared by both tasks —
    // never re-read).
    let mut flash =
        FlashLp::take().expect("FlashLp::take: driver already taken — run_update_mode re-entered");
    let provisioned: &'static Provisioned = PROVISIONED.init(load_provisioned(&mut flash));
    info!(
        "boot: config cmd_id={=u16:#x} reply_id={=u16:#x} name_len={=u8} serial={=[u8]:a}",
        provisioned.config.cmd_id,
        provisioned.config.reply_id,
        provisioned.config.product_len,
        provisioned.serial.as_bytes()
    );
    let flash: &'static FlashMutex = FLASH.init(Mutex::new(flash));

    time_driver::init();
    let executor = EXECUTOR.init(Executor::new());
    executor.run(move |spawner| {
        // Spawn failures are init errors — fail loudly (rules/embassy.md).
        // In embassy-executor 0.10 the task-pool claim is the fallible step.
        spawner.spawn(
            can_update::run(mode, flash, provisioned)
                .expect("can_update pool empty: spawned twice"),
        );
        if mode == EntryMode::Parked {
            // USB DFU + LED blink are parked-mode only (SPEC §2.3 vs §2.5): the
            // C++ bootloader's CAN-only path runs neither. Both share the flash
            // mutex; `usb_dfu` also shares the config strings and the serial.
            let [id0, id1, id2, id3] = board::unique_id();
            spawner.spawn(
                usb_dfu::run(board.usbfs, id0, id1, id2, id3, flash, provisioned)
                    .expect("usb_dfu pool empty: spawned twice"),
            );
            spawner
                .spawn(led::blink(board.pfs, board.pmisc).expect("led pool empty: spawned twice"));
        }
    })
}

/// Busy-wait the 500 ms double-tap window on SysTick, as the C++ times it
/// (`while (board_millis() < 500)`): 500 periods of 1 ms on the processor
/// clock, counted by polling COUNTFLAG — no interrupt, so nothing depends on
/// how fast this loop runs from flash.
///
/// Leaves SysTick stopped with its interrupt off. `jump_to_app` then zeroes
/// its registers; update mode never uses it.
fn wait_double_tap_window() {
    // SAFETY: transient core-singleton acquisition before the executor
    // exists; nothing else uses SysTick (the time base is GPT320).
    let mut syst = unsafe { cortex_m::Peripherals::steal() }.SYST;
    syst.set_clock_source(SystClkSource::Core);
    syst.set_reload(SYSTICK_RELOAD_1MS);
    syst.clear_current();
    syst.enable_counter();
    for _ in 0..DOUBLE_TAP_WINDOW_MS {
        while !syst.has_wrapped() {}
    }
    syst.disable_counter();
}

/// Data-flash gate + config-block and unit-serial-record load (R34/R40), run
/// once at update-mode entry so `can_update` and `usb_dfu` share one
/// [`DfuConfig`] and one [`UnitSerial`]. The ONLY proof of data-flash
/// readability is the gate; unproven/unreadable/invalid all collapse to the
/// compiled defaults (IDs `0x79E`/`0x79F`, empty names) and to no serial, and
/// the board keeps serving — never a locked core (SPEC §2.4, §9.1.2).
///
/// One read takes both, from the config base through the record's end; they
/// lie in one data-flash block. The two are then parsed independently: a
/// board may hold a valid record with any config block, or none.
fn load_provisioned(flash: &mut FlashLp) -> Provisioned {
    let mut area = [0u8; CONFIG_AREA_LEN];
    let area = if !flash.data_flash_enable() {
        warn!("boot: data flash unproven (R34) — compiled config defaults, no serial");
        None
    } else {
        info!("boot: data-flash gate passed");
        match flash.read_data_flash(dfu_config::DFU_CONFIG_ADDR, &mut area) {
            Ok(()) => Some(&area[..]),
            Err(err) => {
                warn!(
                    "boot: config read failed ({}) — compiled defaults, no serial",
                    err
                );
                None
            }
        }
    };
    Provisioned {
        config: dfu_config::effective_config(area),
        serial: serial_record::effective_serial(area.and_then(|area| area.get(SERIAL_RECORD_AT..))),
    }
}

/// SPEC §2.2 app entry (R12): the C++ bootloader's `boot5`, step for step,
/// so an application finds the same core and chip state behind either
/// bootloader.
///
/// What the application inherits (the contract; README § "One application
/// image for both bootloaders" states it for app authors):
///
/// - interrupts masked (PRIMASK set) — the application enables them;
/// - `VTOR` = `APP_BASE`, `CONTROL` = 0 (privileged thread mode on MSP, no
///   FP context), MSP = its first vector word;
/// - SysTick stopped and not pending, every NVIC line disabled and not
///   pending;
/// - HOCO 48 MHz clock tree, high-speed operating mode, UCLK on HOCO, the
///   flash cache on, the battery-backup domain valid (`board::init` and
///   below);
/// - USBFS module-stopped with its pins routed to it, the LED pin an output
///   driving low, the MSP monitor off.
///
/// Steps the C++ original performs that need **no code** on this path:
///
/// - **CAN deinit:** CAN only ever comes up inside the update modes, which
///   exit exclusively via `NVIC_SystemReset` after `Can0::deinit`
///   (R13/R32) — this function is unreachable with CAN initialized.
/// - **Time-driver stop (the plan §4 R12 extension):** `time_driver::init`
///   is called only by `run_update_mode`, never on the jump path, so GPT320
///   is still module-stopped and IEL0 masked here — the "stop the
///   time-driver counter" requirement holds by construction (see
///   `time_driver.rs`'s lifecycle contract). No stop API was needed.
fn jump_to_app(board: board::Board) -> ! {
    info!("boot: valid app — jumping to {=u32:#x}", APP_BASE);

    // IRQs off first, and for good: the application re-enables them itself.
    cortex_m::interrupt::disable();

    // SAFETY: transient PAC/core singleton re-acquisition on the one-way
    // path out of the bootloader; nothing else runs (pre-executor).
    let p = unsafe { ra4m1::Peripherals::steal() };
    let cp = unsafe { cortex_m::Peripherals::steal() };

    // Chip state the C++ bootloader's start-up leaves behind and this one
    // does not need for itself: the flash cache (the end of FSP's clock
    // init). The USB pin functions are already set (`board::init`).
    flash_lp::enable_flash_cache();

    // Module-stop USBFS under the PRC1 unlock. The C++ also stops USBHS,
    // which does not exist on the RA4M1 — there is no register to write for
    // that half. On this path the rail power-up never ran, so this
    // re-asserts the reset state.
    // SAFETY: documented PRCR key writes (R01UM0007, Register Write
    // Protection); MSTPCRB RMW cannot race with IRQs off.
    board
        .system
        .prcr
        .write(|w| unsafe { w.bits(board::PRCR_UNLOCK_LPM) });
    p.MSTP.mstpcrb.modify(|_, w| w.mstpb11()._1());
    // SAFETY: PRCR re-lock (key only).
    board
        .system
        .prcr
        .write(|w| unsafe { w.bits(board::PRCR_LOCK) });

    // Disable MSP monitoring (`R_MPU_SPMON->SP[0].CTL = 0`).
    // SAFETY: whole-register 0 = monitor disabled (R01UM0007, Stack Pointer
    // Monitor); this project never enables it.
    p.SPMON.mspmpuctl.write(|w| unsafe { w.bits(0) });

    // SysTick stopped, cleared and not pending. This bootloader runs it
    // only to time the double-tap window, without its interrupt, and stops
    // it there (its time base is GPT320); the C++ one runs it as its
    // millisecond tick and leaves its exception at the lowest priority
    // (`SysTick_Config`), so that is set here too.
    // SAFETY: plain register writes — 0 stops the counter and its interrupt;
    // the priority byte is the SysTick handler's own.
    unsafe {
        cp.SYST.csr.write(0);
        cp.SYST.rvr.write(0);
        cp.SYST.cvr.write(0);
    }
    cortex_m::peripheral::SCB::clear_pendst();
    let mut scb = cp.SCB;
    // SAFETY: interrupts are masked, so no priority-based critical section
    // can be broken by the change.
    unsafe { scb.set_priority(SystemHandler::SysTick, SYSTICK_PRIORITY_LOWEST) };

    // NVIC teardown: disable + clear-pending every line before handing the
    // vector table to the app. Nothing is enabled on this path — the
    // executor never started — so this re-asserts reset state.
    // SAFETY: whole-register writes; write-1-to-clear for both registers.
    for (icer, icpr) in cp.NVIC.icer.iter().zip(&cp.NVIC.icpr).take(NVIC_WORDS) {
        unsafe {
            icer.write(u32::MAX);
            icpr.write(u32::MAX);
        }
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();

    // VTOR → the app's vector table: the BOOTLOADER sets it, the app need
    // not (R5 policy).
    // SAFETY: APP_BASE is erase-block (2 KB) aligned (const-asserted in
    // `memory_map`), which covers the vector-table alignment VTOR requires;
    // the barriers order the retarget before the jump.
    unsafe { scb.vtor.write(APP_BASE) };
    cortex_m::asm::dsb();
    cortex_m::asm::isb();

    // SAFETY: the only caller is the boot decision, after `app_bootable`
    // returned true, which means one of two things. With a valid record,
    // validation proved the SP word is an aligned address inside SRAM and
    // the reset vector a Thumb address inside the CRC-checked image
    // (SPEC §3.3 steps 4–6). With no record and no update-in-progress
    // marker — the stock fallback, for an image flashed over SWD into an
    // erased metadata block — only the SP word's top byte (0x20) was
    // checked and the reset vector is taken on trust, as the stock
    // bootloader does; an update can never leave flash in that state,
    // because the marker and the erased SP word both park it until its
    // commit (`boot_logic::image_meta`). Both vector words are in registers
    // before MSP moves, and CONTROL, MSP and the branch are one asm block,
    // so nothing uses the old stack in between. CONTROL = 0 selects MSP in
    // privileged thread mode and clears FPCA (no lazy FP context carried
    // into the app).
    unsafe {
        let vectors = APP_BASE as *const u32;
        let initial_sp = vectors.read_volatile();
        let reset_vector = vectors.add(1).read_volatile();
        core::arch::asm!(
            "msr CONTROL, {zero}",
            "isb",
            "msr MSP, {sp}",
            "bx {entry}",
            zero = in(reg) 0u32,
            sp = in(reg) initial_sp,
            entry = in(reg) reset_vector,
            options(noreturn, nomem, nostack),
        )
    }
}
