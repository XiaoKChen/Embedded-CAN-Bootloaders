//! EP0-only register layer for the RA4M1's USBFS full-speed device controller.
//!
//! USB DFU 1.1 is control-transfer-only, so this driver serves the default control pipe (DCP)
//! and nothing else: bus events, SETUP packets, the IN/OUT data stages and the status stage. The
//! register recipes are a port of TinyUSB's RUSB2 device-controller driver
//! (`vendor/tinyusb/src/portable/renesas/rusb2/dcd_rusb2.c` on the C/C++ branch), which runs on
//! this chip in the C++ bootloader; register and bit names follow the `ra4m1` 0.2 PAC and
//! R01UM0007 (RA4M1 HW manual) §28.
//!
//! Owns:        the USBFS device controller once a [`Usbfs`] is built, the `IEL1` ICU/NVIC slot
//!              and its `#[no_mangle]` handler, and the ISR-to-task state (`STATE`).
//! Not here:    the standard and DFU request handling (`tasks/usb_dfu.rs`,
//!              `boot_logic::dfu`); the USB clock and the USB pin functions (`board::init`,
//!              on every boot path); module-stop release, SCKE ordering and the USB LDO
//!              (`usb_rail.rs`); every pipe other than the DCP (not built: the C++
//!              bootloader's descriptors declare no endpoint either).
//! Invariants:  `usb_rail::power_up_transceiver_rail` runs before [`Usbfs::enable`], and
//!              `board::init` has routed P407 to USB_VBUS (VBUS detection reads that pin); this
//!              driver never touches MSTPCRB or VDCEN. [`Usbfs::enable`] runs once: after it the
//!              interrupt sources and the NVIC line stay armed for good, and only the D+
//!              pull-up follows VBUS. INTSTS0/BRDYSTS/BEMPSTS are write-0-to-clear (see below).
//!              One task owns the [`Usbfs`] and awaits one of its futures at a time.
//! Concurrency: the ISR stays minimal (rules/embassy.md): it acknowledges the status bits,
//!              makes the D+ pull-up follow VBUS, records the events in `STATE.flags` (a
//!              lock-free `AtomicU16`) and wakes the one waiting task; FIFO data moves in the
//!              async methods. Waker storage uses
//!              `cortex_m::interrupt::{free, Mutex}` (single-core PRIMASK). USB runs at NVIC
//!              priority 0xC0, above the time driver's 0xF0.
//! Errors:      a data stage the host gave up on reports [`Abandoned`]; bounded hardware
//!              handshakes fall through on timeout instead of wedging.
//! Depends on:  the `ra4m1` PAC; `board::init` and `drivers::usb_rail` (must have run).
//! See also:    `tasks/usb_dfu.rs`; `usb_rail.rs`; `board.rs`; docs/plan.md §4, §5.3;
//!              `memory.x` (`.boot_low`: the functions marked `.text.boot_low` here link into
//!              the flash below the option bytes, and the link fails if they outgrow it).
//!
//! # Register-recipe map (TinyUSB DCD → this file)
//!
//! | TinyUSB routine | Here | R01UM0007 §28 registers |
//! |---|---|---|
//! | `dcd_init` (FS path) | [`Usbfs::enable`] | SYSCFG, PHYSLEW, DPUSR0R_FS, DCPMAXP, INTENB0, BRDYENB/BEMPENB |
//! | `dcd_connect` / `dcd_disconnect` | [`follow_vbus`] | INTSTS0.VBSTS, SYSCFG.DPRPU |
//! | `dcd_int_handler` | [`on_interrupt`] | INTSTS0, BRDYSTS, BEMPSTS |
//! | `process_setup_packet` | [`Usbfs::next_event`] | USBREQ/VAL/INDX/LENG, CFIFOCTR, INTSTS0.VALID |
//! | `process_pipe0_xfer` (IN) + `pipe0_xfer_in` | [`Usbfs::data_in`] | CFIFOSEL, CFIFO, CFIFOCTR, DCPCTR |
//! | `process_pipe0_xfer` (OUT) + `pipe0_xfer_out` | [`Usbfs::data_out`] | CFIFOSEL, CFIFOL, CFIFOCTR, DCPCTR |
//! | `process_pipe0_xfer` (zero length: the status stage) | [`Usbfs::accept`] | CFIFOSEL, DCPCTR.CCPL |
//! | `dcd_edpt_stall` (EP0) | [`Usbfs::reject`] | DCPCTR.PID |
//! | `process_bus_reset` (DCP part) | [`Usbfs::next_event`] (on [`Event::Reset`]) | CFIFOCTR |
//!
//! # Write-0-to-clear status registers (gotcha, inverse of the usual W1C)
//!
//! INTSTS0/BRDYSTS/BEMPSTS clear by writing **0** to the bits to clear and
//! **1** to the bits to preserve (R01UM0007 §28; TinyUSB comment: "don't
//! write 0 to already-cleared bits"). The ISR therefore writes
//! `!handled | preserve` as a whole-register raw value — a typed per-bit
//! writer cannot express W0C, so these are the only raw `.bits()` status
//! writes, each documented at the call site.
//!
//! # Power-up ordering (compatible with `usb_rail`, never duplicated)
//!
//! `board::init` starts the USB clock (UCLK) on every boot path; no USBFS
//! operational register is reachable without it.
//! [`usb_rail::power_up_transceiver_rail`](crate::drivers::usb_rail) must then run
//! **before** this driver: it releases USBFS module-stop (MSTPCRB.MSTPB11),
//! sets SYSCFG.SCKE, and turns on the USB LDO (USBMC.VDCEN). Parked mode
//! always runs it before CAN init (SPEC §5.3, R33). This driver re-asserts
//! SCKE (idempotent — it gates USBFS register access) and then performs only
//! the *device-mode* bring-up (DPRPU/DCFM/DRPD/USBE, PHY cross-point, DCPMAXP,
//! interrupt enables, NVIC/ICU).
//!
//! # Interrupt: ICU/NVIC slot (docs/plan.md §4 priority table)
//!
//! One ICU event is routed: **USBFS INT = 0x033** (51, the combined USBFS
//! interrupt — VBUS/device-state/control/BRDY/BEMP/resume; FSP
//! `ELC_EVENT_USBFS_INT` for RA4M1) → **NVIC line IEL1 / ICU.IELSR1** at
//! priority **0xC0** (level 12 of 15). IEL0 is the time driver at 0xF0
//! (lowest); USB above it means bus events preempt millisecond timer
//! housekeeping with no priority inversion, and nothing preempts USB. The
//! strong `#[no_mangle] IEL1` below overrides `ra4m1-embassy`'s weak
//! `PROVIDE(IEL1 = DefaultHandler)` for that vector slot.

use core::cell::Cell;
use core::future::poll_fn;
use core::ptr;
use core::sync::atomic::{AtomicU16, Ordering};
use core::task::{Poll, Waker};

use cortex_m::interrupt::Mutex;

// ---------------------------------------------------------------------------
// ICU / NVIC (see the module header priority table)
// ---------------------------------------------------------------------------

/// The NVIC line / ICU slot this driver owns.
const USB_IRQ: ra4m1::Interrupt = ra4m1::Interrupt::IEL1;
/// `USB_IRQ` as an `ICU.IELSR[n]` index.
const USB_IELSR_SLOT: usize = 1;
/// NVIC priority byte: level 12 of 15 (4 implemented priority bits,
/// left-aligned) — above the time driver's 0xF0, below any future
/// hard-latency line.
const USB_IRQ_PRIORITY: u8 = 0xC0;
/// IELSR value selecting the combined **USBFS INT** event (0x033 = 51,
/// FSP `ELC_EVENT_USBFS_INT` for RA4M1) with IR and DTCE clear (R01UM0007,
/// ICU chapter, IELSR field layout — same encoding the time driver uses for
/// GPT0 CCMPA).
const IELSR_USBFS_INT: u32 = 0x033;

// ---------------------------------------------------------------------------
// Register bit masks — ported verbatim from rusb2_type.h, cross-checked
// against the `ra4m1` PAC (R01UM0007 §28). Whole-register raw writes use
// these; single-bit config uses the PAC's typed field writers.
// ---------------------------------------------------------------------------

// INTSTS0 (Interrupt Status Register 0)
const INTSTS0_VBINT: u16 = 0x8000; // VBUS input change
const INTSTS0_RESM: u16 = 0x4000; // resume
const INTSTS0_SOFR: u16 = 0x2000; // SOF received
const INTSTS0_DVST: u16 = 0x1000; // device-state transition
const INTSTS0_CTRT: u16 = 0x0800; // control-transfer stage transition
const INTSTS0_BEMP: u16 = 0x0400; // buffer empty
const INTSTS0_BRDY: u16 = 0x0100; // buffer ready
const INTSTS0_VBSTS: u16 = 0x0080; // VBUS level (read)
const INTSTS0_DVSQ: u16 = 0x0070; // device-state field
const INTSTS0_VALID: u16 = 0x0008; // USB request (SETUP) received
/// The status bits [`on_interrupt`] acknowledges (W0C). BRDY/BEMP are
/// acknowledged in their own per-pipe status registers instead.
const INTSTS0_HANDLED: u16 =
    INTSTS0_VBINT | INTSTS0_RESM | INTSTS0_SOFR | INTSTS0_DVST | INTSTS0_CTRT;

// INTSTS0.DVSQ device states (field already masked, values in place)
const DVSQ_DEF: u16 = 0x0010; // default (post bus-reset)
const DVSQ_ADDR: u16 = 0x0020; // addressed (hardware set the address)
const DVSQ_SUSP0: u16 = 0x0040; // suspend variants 0..3

// CFIFOCTR
const FIFOCTR_BVAL: u16 = 0x8000; // buffer valid (commit written data)
const FIFOCTR_BCLR: u16 = 0x4000; // buffer clear
const FIFOCTR_DTLN: u16 = 0x0FFF; // received byte count

// CFIFOSEL
const FIFOSEL_ISEL_WRITE: u16 = 0x0020; // FIFO write direction (device TX/IN)
const FIFOSEL_MBW_8BIT: u16 = 0x0000; // access width 8-bit
const FIFOSEL_MBW_16BIT: u16 = 0x0400; // access width 16-bit

// DCPCTR PID responses + control bits
const PID_BUF: u16 = 0x0001;
const PID_STALL: u16 = 0x0002;
const PID_MASK: u16 = 0x0003;
const CTR_CCPL: u16 = 0x0004; // control-transfer end enable (status stage)
const CTR_BSTS: u16 = 0x8000; // buffer status (read)

/// BRDYSTS/BEMPSTS bit of the DCP (pipe 0).
const PIPE0: u16 = 0x0001;
/// The pipe bits of BRDYSTS/BEMPSTS (pipes 0..=9); bits 15:10 are reserved
/// and written as 0 (TinyUSB `dcd_rusb2.c`: `0x3FF ^ bit`).
const PIPE_STATUS_BITS: u16 = 0x03FF;

/// EP0 (DCP) max packet size for full-speed control (USB 2.0); also the
/// device descriptor's `bMaxPacketSize0`.
pub const EP0_MAX_PACKET_SIZE: usize = 64;

/// Bounded spin count for the hardware handshakes the RUSB2 FIFO/direction
/// switches require (CFIFOSEL ISEL settling, DCP buffer status, SCKE
/// read-back). They settle within a few register reads; TinyUSB busy-waits
/// unbounded on them, and a bound keeps the driver from wedging on a
/// peripheral fault (matches `usb_rail`/`can0`'s cycle-counted bounds). The
/// bound itself is long — 10 000 register polls, about 2 ms at 48 MHz, with
/// the executor blocked — and is reached only when the condition never comes
/// true. Not a protocol wait, so it is not a no-blocking-rule violation.
const HANDSHAKE_SPINS: u32 = 10_000;

/// How often [`Usbfs::next_event`] reads the request registers before it
/// serves what it has. One repeat is all a bus can cause: a read takes under
/// a microsecond, and two SETUP transactions are more than ten apart at full
/// speed. If the bound is ever reached VALID and the SETUP flag are still
/// set, so the newest request is served by the next call.
const SETUP_READ_ATTEMPTS: u32 = 4;

// ---------------------------------------------------------------------------
// Shared ISR ↔ task state
// ---------------------------------------------------------------------------

// Bus events, lowest bit first in the order [`Usbfs::next_event`] reports
// them. A bit set cannot say when its event arrived, so [`on_interrupt`]
// keeps the set consistent with the order of arrival instead:
//
// - of suspend and resume only the later one stays latched;
// - a bus reset drops the control-pipe events latched before it, and
//   suspend/resume are not latched behind a pending reset (TinyUSB skips them
//   once a reset disconnected the device) — so a suspend or resume still
//   latched came before the reset, a SETUP still latched came after it;
// - VBUS coming back drops a latched VBUS-off.
const F_RESUME: u16 = 1 << 0;
const F_SUSPEND: u16 = 1 << 1;
const F_RESET: u16 = 1 << 2;
const F_VBUS_OFF: u16 = 1 << 3;
const F_BUS_EVENTS: u16 = F_RESUME | F_SUSPEND | F_RESET | F_VBUS_OFF;
// Control-pipe (EP0/DCP) events.
const F_SETUP: u16 = 1 << 5; // SETUP packet received
const F_EP0_BRDY: u16 = 1 << 6; // DCP OUT data received
const F_EP0_BEMP: u16 = 1 << 7; // DCP IN packet sent
const F_EP0: u16 = F_SETUP | F_EP0_BRDY | F_EP0_BEMP;

/// What ends a data stage early: the host started a new control transfer,
/// reset the bus, stopped talking (suspend), or went away (VBUS). Each stays
/// latched for [`Usbfs::next_event`], so the task acts on it — a host that
/// vanishes mid-stage does not leave it waiting on a packet.
const F_ABANDON: u16 = F_SETUP | F_RESET | F_SUSPEND | F_VBUS_OFF;

/// A single [`Waker`] slot guarded by the cortex-m PRIMASK critical section.
struct WakerCell {
    waker: Mutex<Cell<Option<Waker>>>,
}

impl WakerCell {
    const fn new() -> Self {
        Self {
            waker: Mutex::new(Cell::new(None)),
        }
    }

    /// Store `w` so the next [`Self::wake`] resumes it (idempotent for the
    /// same task's waker).
    fn register(&self, w: &Waker) {
        cortex_m::interrupt::free(|cs| {
            let slot = self.waker.borrow(cs);
            match slot.take() {
                Some(existing) if existing.will_wake(w) => slot.set(Some(existing)),
                _ => slot.set(Some(w.clone())),
            }
        });
    }

    /// Wake and clear the stored waker (called from the ISR). The waker is
    /// taken inside the critical section and woken outside it so the wake
    /// (which may run executor bookkeeping) does not hold PRIMASK.
    fn wake(&self) {
        let w = cortex_m::interrupt::free(|cs| self.waker.borrow(cs).take());
        if let Some(w) = w {
            w.wake();
        }
    }
}

/// Module-global driver state, referenced by the free-function ISR and every
/// async method. There is exactly one USBFS controller, so a single static
/// is the natural owner (mirrors the time driver's `DRIVER`).
struct State {
    /// The one task serving USB (it awaits one [`Usbfs`] future at a time).
    waker: WakerCell,
    /// Pending `F_*` event flags, maintained by [`on_interrupt`] and consumed
    /// by the async methods. Lock-free: the RA4M1 (Cortex-M4) has native
    /// atomics. The task only ever clears bits, atomically.
    flags: AtomicU16,
}

static STATE: State = State {
    waker: WakerCell::new(),
    flags: AtomicU16::new(0),
};

/// Atomically clear `bits` in the pending flags, returning whether any were set.
fn take_flags(bits: u16) -> bool {
    (STATE.flags.fetch_and(!bits, Ordering::AcqRel) & bits) != 0
}

/// Borrow the USBFS register block. Access is via the PAC's own shared-`&`
/// MMIO model (the register block is a memory-mapped struct); this driver is
/// the peripheral's sole owner from [`Usbfs::new`] onward, and the owned
/// `ra4m1::USBFS` token in [`Usbfs`] enforces the one-driver invariant.
#[inline]
fn regs() -> &'static ra4m1::usbfs::RegisterBlock {
    // SAFETY: USBFS::PTR is the fixed 0x4009_0000 base; a shared reference to
    // the register block aliases only through volatile PAC accessors, which
    // is how svd2rust models all MMIO. Single-core, single owner.
    unsafe { &*ra4m1::USBFS::PTR }
}

// ---------------------------------------------------------------------------
// The ISR (NVIC line IEL1) — minimal: snapshot, W0C-clear, record, wake.
// ---------------------------------------------------------------------------

/// Body of the USBFS interrupt. Port of TinyUSB `dcd_int_handler`, mapped to
/// waker/flag signalling. No FIFO copies here (rules/embassy.md).
fn on_interrupt() {
    let usb = regs();
    let is0 = usb.intsts0.read().bits();

    // Acknowledge the top-level status bits we handle. W0C: 0 clears, 1
    // preserves; force VALID=1 so the SETUP flag survives for `next_event`
    // (TinyUSB: "clear active bits except VALID"). R01UM0007 §28, INTSTS0.
    let handled = is0 & INTSTS0_HANDLED;
    // SAFETY: whole-register raw write of the documented W0C acknowledge
    // value; no typed writer can express write-0-to-clear.
    usb.intsts0
        .write(|w| unsafe { w.bits(!handled | INTSTS0_VALID) });

    // The task cannot run inside this handler, so a plain load … store pair
    // updates the set in the order the events are decoded (TinyUSB's).
    let before = STATE.flags.load(Ordering::Acquire);
    let mut flags = before;
    // TinyUSB's device core skips suspend/resume once a bus reset has
    // disconnected the device (usbd.c `dcd_event_handler`).
    let resumed = |flags: u16| {
        if flags & F_RESET != 0 {
            flags
        } else {
            (flags & !F_SUSPEND) | F_RESUME
        }
    };

    if is0 & INTSTS0_VBINT != 0 {
        // The pull-up follows the live VBUS level, here in the handler (the
        // `dcd_int_handler` VBINT arm).
        if follow_vbus(usb) {
            flags &= !F_VBUS_OFF;
        } else {
            flags |= F_VBUS_OFF;
        }
    }
    if is0 & INTSTS0_RESM != 0 {
        flags = resumed(flags);
        // Bus activity is back — disarm the SOF-based suspend-exit probe
        // (TinyUSB `dcd_int_handler` RESM path, dcd_rusb2.c ~L953-955). This
        // stack never requests class SOF, so SOFE is only ever the probe armed
        // in the DVST/SUSPEND arm below; clear it here so we don't take a 1 kHz
        // SOF interrupt forever.
        usb.intenb0.modify(|_, w| w.sofe()._0());
    }
    // SOF received while the suspend-exit probe is armed. The RUSB2 leaves the
    // suspended state on the first SOF, and TinyUSB's device core turns that
    // SOF into the resume event ("USBD will exit suspended mode when SOF
    // event is received", dcd_rusb2.c ~L959-966; usbd.c `dcd_event_handler`,
    // DCD_EVENT_SOF). One SOF is enough, so disarm the probe. SOFR is already
    // W0C-acknowledged in the INTSTS0 write above.
    if is0 & INTSTS0_SOFR != 0 && usb.intenb0.read().sofe().is_1() {
        flags = resumed(flags);
        usb.intenb0.modify(|_, w| w.sofe()._0());
    }
    if is0 & INTSTS0_DVST != 0 {
        match is0 & INTSTS0_DVSQ {
            // A bus reset voids the control transfer in progress.
            DVSQ_DEF => flags = (flags & !F_EP0) | F_RESET,
            // Addressed state: hardware latched USBADDR at the SET_ADDRESS
            // status stage — nothing for software to do.
            DVSQ_ADDR => {}
            // Suspend variants are DVSQ >= SUSP0 with bit4 (default) clear.
            s if s >= DVSQ_SUSP0 => {
                if flags & F_RESET == 0 {
                    flags = (flags & !F_RESUME) | F_SUSPEND;
                }
                // Arm the SOF-based suspend-exit probe (TinyUSB
                // `dcd_int_handler` SUSPEND path, dcd_rusb2.c ~L984-987).
                // ROOT CAUSE of the "ISR goes silent after the first
                // suspend/resume" bug (bench 2026-07-17): while the RUSB2 is in
                // the suspended device state its state-transition detection is
                // gated, so without a SOF interrupt to bring it back out it
                // never re-detects the host's bus reset — the reset DVST
                // (DVSQ=Default) and SETUP CTRT are never generated and the
                // NVIC line stays quiet. Enabling SOFE lets the first
                // post-resume SOF (host frame marker, every 1 ms) fire an
                // interrupt that exits the suspended state; the RESM/SOF arms
                // above then disarm the probe.
                usb.intenb0.modify(|_, w| w.sofe()._1());
            }
            _ => {}
        }
    }
    // A SETUP packet is waiting in the request registers.
    if is0 & INTSTS0_CTRT != 0 && is0 & INTSTS0_VALID != 0 {
        flags |= F_SETUP;
    }
    if is0 & INTSTS0_BEMP != 0 {
        let s = usb.bempsts.read().bits();
        // SAFETY: W0C — clear only the bits just read (0), preserve the rest
        // (1), so a bit latched between the read and this write survives;
        // 0 to the reserved bits. R01UM0007 §28, BEMPSTS.
        usb.bempsts
            .write(|w| unsafe { w.bits(!s & PIPE_STATUS_BITS) });
        if s & PIPE0 != 0 {
            flags |= F_EP0_BEMP;
        }
    }
    if is0 & INTSTS0_BRDY != 0 {
        let enb = usb.brdyenb.read().bits();
        let s = usb.brdysts.read().bits() & enb;
        // SAFETY: W0C — clear only the fired-and-enabled bits (0), preserve
        // the rest (1); 0 to the reserved bits. R01UM0007 §28, BRDYSTS.
        usb.brdysts
            .write(|w| unsafe { w.bits(!s & PIPE_STATUS_BITS) });
        if s & PIPE0 != 0 {
            flags |= F_EP0_BRDY;
        }
    }

    STATE.flags.store(flags, Ordering::Release);
    if flags & !before != 0 {
        STATE.waker.wake();
    }
}

/// USBFS interrupt vector (NVIC line IEL1). Strong `#[no_mangle]` definition
/// overriding `device.x`'s weak `PROVIDE(IEL1 = DefaultHandler)` — pulled
/// into the link by `time_driver::__INTERRUPTS[1]`, which references `IEL1`.
#[no_mangle]
#[link_section = ".text.boot_low"]
extern "C" fn IEL1() {
    // Clear the ICU IELSR IR request flag AT ENTRY, before servicing the
    // peripheral. The USBFS combined event is high-rate/level-like (SOF every
    // 1 ms, plus DVST/CTRT), so a new event routinely arrives WHILE the handler
    // runs. Clearing IR at entry means that mid-ISR event re-latches IR after
    // this clear → the NVIC re-pends → the handler runs again for it. Clearing
    // IR at *exit* (the earlier attempt) instead wiped the just-latched request
    // for an event that arrived during servicing, wedging delivery: observed on
    // silicon as INTSTS0=0x3819 (DVST+CTRT+SETUP pending) with INTENB0=0xdd00
    // (enabled) yet the ISR never re-firing. This is the RA/FSP ordering
    // (R_BSP_IrqStatusClear at ISR entry). R01UM0007 ICU chapter.
    // SAFETY: IELSR slot 1 is this driver's own (configured in `enable`).
    let icu = unsafe { &*ra4m1::ICU::PTR };
    icu.ielsr[USB_IELSR_SLOT].modify(|_, w| w.ir()._0());
    let _ = icu.ielsr[USB_IELSR_SLOT].read(); // read-back so the clear lands
    on_interrupt();
}

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

/// Spin (bounded) until `cond` holds. Used only for the RUSB2 FIFO/direction
/// hardware handshakes (see [`HANDSHAKE_SPINS`]); a timeout falls through.
#[inline]
fn spin_until(mut cond: impl FnMut() -> bool) {
    for _ in 0..HANDSHAKE_SPINS {
        if cond() {
            return;
        }
    }
}

/// Raw whole-register write of a `PID`/`CCPL` value to DCPCTR. TinyUSB writes
/// DCPCTR as a whole word; the read-only status bits ignore writes.
#[inline]
fn dcpctr_write(val: u16) {
    // SAFETY: documented whole-register control write (R01UM0007 §28, DCPCTR).
    regs().dcpctr.write(|w| unsafe { w.bits(val) });
}

/// The D+ pull-up follows VBUS: TinyUSB's `dcd_connect` when VBUS is present,
/// `dcd_disconnect` when it is not. Nothing but SYSCFG.DPRPU changes — the
/// interrupt sources and the NVIC line stay armed, so the next VBUS change is
/// seen. Returns whether VBUS is present.
///
/// Called from [`on_interrupt`], and from [`Usbfs::enable`] with interrupts
/// masked: the SYSCFG read-modify-write must not be interleaved.
#[link_section = ".text.boot_low"]
#[inline(never)]
fn follow_vbus(usb: &ra4m1::usbfs::RegisterBlock) -> bool {
    let present = usb.intsts0.read().bits() & INTSTS0_VBSTS != 0;
    usb.syscfg.modify(|_, w| w.dprpu().bit(present));
    present
}

/// Full-speed PHY cross-point + transceiver settings from the proven FS
/// recipe (TinyUSB `dcd_init`). PHYSLEW (0x4009_00F0) and DPUSR0R_FS
/// (0x4009_0400) sit outside the `ra4m1` PAC's USBFS register block, so this
/// is the driver's only raw absolute-address MMIO (R01UM0007 §28, PHY Cross
/// Point Adjustment Register / Deep-Standby USB Transceiver Control Register;
/// offsets from the R7FA4M1AB CMSIS header).
fn phy_init_fs() {
    const PHYSLEW: *mut u32 = 0x4009_00F0 as *mut u32;
    const DPUSR0R_FS: *mut u32 = 0x4009_0400 as *mut u32;
    /// SLEWR00 | SLEWF00 — the FS cross-point slew value the recipe sets.
    const PHYSLEW_FS: u32 = 0x5;
    /// DPUSR0R_FS.FIXPHY0 (bit 4): clear so the transceiver output is module-
    /// controlled (not fixed).
    const DPUSR0R_FS_FIXPHY0: u32 = 1 << 4;

    // These originally HardFaulted (imprecise BusFault) — but ONLY because the
    // USB clock (UCLK) was unconfigured, leaving this register domain unclocked
    // (fixed 2026-07-17 via clocks::init_usb_clock_48mhz). With UCLK up they are
    // reachable, and DPUSR0R_FS.FIXPHY0=0 is REQUIRED: it puts the transceiver
    // output under USB-module control, so DPRPU actually drives D+ onto the bus.
    // Without it the host never detects the device (it goes powered→suspend,
    // never reset — observed on silicon). R01UM0007 §28.
    // SAFETY: fixed-address 32-bit MMIO to two documented USBFS-region
    // registers the PAC omits; single owner, no aliasing, no ISR contention.
    unsafe {
        ptr::write_volatile(PHYSLEW, PHYSLEW_FS);
        let d = ptr::read_volatile(DPUSR0R_FS) & !DPUSR0R_FS_FIXPHY0;
        ptr::write_volatile(DPUSR0R_FS, d);
    }
}

// ---------------------------------------------------------------------------
// The driver
// ---------------------------------------------------------------------------

/// What [`Usbfs::next_event`] reports to the task serving USB.
pub enum Event {
    /// Bus reset: the host (re-)enumerates; the control FIFO is already cleared.
    Reset,
    /// Bus idle for 3 ms.
    Suspend,
    /// Bus activity after a suspend.
    Resume,
    /// VBUS went away; the controller has already detached from the bus, and
    /// attaches again by itself when VBUS returns.
    PowerRemoved,
    /// A SETUP packet: the 8 request bytes (USB 2.0 §9.3), acknowledged in
    /// the controller. Run its data stage, if any, with [`Usbfs::data_in`]
    /// or [`Usbfs::data_out`], then [`Usbfs::accept`] it — or
    /// [`Usbfs::reject`] it.
    Setup([u8; 8]),
}

/// The host started a new control transfer, reset or suspended the bus, or
/// VBUS went, before the data stage finished; that event is waiting in
/// [`Usbfs::next_event`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Abandoned;

/// The RA4M1 USBFS device controller, serving EP0 only. Constructed with the
/// PAC `USBFS` singleton (same ownership pattern as `can0::Can0`);
/// [`Usbfs::new`] is free — hardware bring-up happens in [`Usbfs::enable`].
///
/// `usb_rail::power_up_transceiver_rail()` MUST have run first (module header).
pub struct Usbfs {
    _usb: ra4m1::USBFS,
}

impl Usbfs {
    /// Take ownership of the USBFS peripheral without touching hardware.
    pub fn new(usb: ra4m1::USBFS) -> Self {
        Self { _usb: usb }
    }

    /// Bring the device controller up, and attach to the bus if VBUS is
    /// present. Port of TinyUSB `dcd_init` (FS path). Call once: from here on
    /// the interrupt handler attaches and detaches as VBUS comes and goes.
    pub fn enable(&mut self) {
        let usb = regs();

        // SCKE gates USBFS register access; re-assert idempotently (the rail
        // set it) and confirm before touching the rest. R01UM0007 §28 SYSCFG.
        usb.syscfg.modify(|_, w| w.scke()._1());
        spin_until(|| usb.syscfg.read().scke().is_1());

        // Device-controller mode, pull-down off, module enabled.
        usb.syscfg
            .modify(|_, w| w.drpd()._0().dcfm()._0().usbe()._1());

        // Full-speed PHY cross-point + transceiver-output settings the proven
        // FS recipe applies. These registers are beyond the `ra4m1` PAC's
        // USBFS block, so raw MMIO in one named place (rules/embedded.md).
        phy_init_fs();

        // Default control pipe (DCP): 64-byte max packet, device-address
        // select 0. R01UM0007 §28 DCPMAXP (MXPS field).
        // SAFETY: whole-register write; MXPS=64, DEVSEL=0.
        usb.dcpmaxp
            .write(|w| unsafe { w.bits(EP0_MAX_PACKET_SIZE as u16) });

        // Route USBFS INT → IEL1 before any source is armed, as FSP links
        // its events before `dcd_init` runs: the ICU then latches a request
        // for every status bit that sets from here on. The write also clears
        // IR, and the NVIC line is still masked (R01UM0007 ICU chapter:
        // IELSR only changes with the IRQ disabled).
        // SAFETY: whole-register IELSR write of the documented event value;
        // slot 1 is this driver's own.
        let icu = unsafe { &*ra4m1::ICU::PTR };
        icu.ielsr[USB_IELSR_SLOT].write(|w| unsafe { w.bits(IELSR_USBFS_INT) });
        let _ = icu.ielsr[USB_IELSR_SLOT].read(); // read-back so the write lands

        // Enable the interrupt sources the ISR handles (INTENB0), plus the
        // DCP's BRDY/BEMP so control data/completion interrupts fire.
        // SAFETY: INTSTS0 whole-register clear (W0C: 0 everywhere) before
        // arming, so no stale event fires on enable. A status bit that sets
        // between this clear and the INTENB0 write is not lost: arming its
        // source raises the request in the ICU slot linked above, and the
        // handler runs for it once the NVIC line is unmasked below.
        usb.intsts0.write(|w| unsafe { w.bits(0) });
        usb.intenb0.write(|w| {
            w.vbse()
                ._1()
                .rsme()
                ._1()
                .dvse()
                ._1()
                .ctre()
                ._1()
                .bempe()
                ._1()
                .brdye()
                ._1()
        });
        usb.bempenb.write(|w| w.pipe0bempe()._1());
        usb.brdyenb.write(|w| w.pipe0brdye()._1());

        // Last: the NVIC line.
        // SAFETY: priority-set + unmask of this driver's own, just-configured
        // vector. Critical sections are PRIMASK-based, so NVIC unmasking
        // cannot break them.
        unsafe {
            let mut cp = cortex_m::Peripherals::steal();
            cp.NVIC.set_priority(USB_IRQ, USB_IRQ_PRIORITY);
            cortex_m::peripheral::NVIC::unmask(USB_IRQ);
        }

        // `dcd_init`'s tail: connect now if VBUS is already there. Later
        // changes arrive as VBINT. Masked against the handler, which writes
        // the same SYSCFG bit.
        let attached = cortex_m::interrupt::free(|_| follow_vbus(usb));
        debug!(
            "usbfs: device enabled, USB INT on IEL1, VBUS {=bool}",
            attached
        );
    }

    /// Wait for the next bus event or SETUP packet. Bus events come first:
    /// resume or suspend, reset, then VBUS removal — the order they arrived
    /// in when several are waiting (see the `F_*` flags).
    pub async fn next_event(&mut self) -> Event {
        poll_fn(|cx| {
            STATE.waker.register(cx.waker());
            let usb = regs();
            let bus = STATE.flags.load(Ordering::Acquire) & F_BUS_EVENTS;
            if bus != 0 {
                let flag = bus.isolate_lowest_one();
                take_flags(flag);
                return Poll::Ready(match flag {
                    F_RESET => {
                        // Port of `process_bus_reset`'s DCP part.
                        // SAFETY: BCLR is a write-only control bit; a
                        // whole-register write clears the control FIFO
                        // (R01UM0007 §28 CFIFOCTR).
                        usb.cfifoctr.write(|w| unsafe { w.bits(FIFOCTR_BCLR) });
                        Event::Reset
                    }
                    F_RESUME => Event::Resume,
                    F_SUSPEND => Event::Suspend,
                    _ => Event::PowerRemoved,
                });
            }
            if !take_flags(F_SETUP) {
                return Poll::Pending;
            }
            // Clear any stale control-FIFO content (process_setup_packet).
            // SAFETY: BCLR write-only control bit.
            usb.cfifoctr.write(|w| unsafe { w.bits(FIFOCTR_BCLR) });
            // The 8 setup bytes live in the request registers, little-endian.
            // The host may give a request up and send the next at any time,
            // so VALID is acknowledged before the read and the read repeated
            // while a newer SETUP has set it again: the four words then
            // belong to one request, the latest. TinyUSB reads first and
            // acknowledges after, which can mix two requests.
            let mut words = [0; 4];
            for _ in 0..SETUP_READ_ATTEMPTS {
                // SAFETY: documented whole-register W0C write: 0 to VALID,
                // 1 to every other bit.
                usb.intsts0.write(|w| unsafe { w.bits(!INTSTS0_VALID) });
                // A SETUP latched up to here is in the registers by now, so
                // this read serves it: dropping its flag keeps it from being
                // served a second time. One that arrives later sets VALID
                // and its flag again. A fresh SETUP also voids any
                // half-finished data stage from before.
                take_flags(F_EP0);
                words = [
                    usb.usbreq.read().bits(),
                    usb.usbval.read().bits(),
                    usb.usbindx.read().bits(),
                    usb.usbleng.read().bits(),
                ];
                if usb.intsts0.read().bits() & INTSTS0_VALID == 0 {
                    break;
                }
            }
            let mut pkt = [0u8; 8];
            for (pair, word) in pkt.as_chunks_mut::<2>().0.iter_mut().zip(words) {
                *pair = word.to_le_bytes();
            }
            Poll::Ready(Event::Setup(pkt))
        })
        .await
    }

    /// Receive one packet of an OUT data stage into `buf`, returning its
    /// length; shorter than [`EP0_MAX_PACKET_SIZE`] ends the stage. Port of
    /// `process_pipe0_xfer` (OUT) and `pipe0_xfer_out`, which TinyUSB runs
    /// once per EP0 packet.
    ///
    /// # Errors
    ///
    /// [`Abandoned`] when the host gives the stage up.
    pub async fn data_out(&mut self, buf: &mut [u8]) -> Result<usize, Abandoned> {
        let usb = regs();
        select_cfifo(false);
        dcpctr_write(PID_BUF);
        wait_ep0(F_EP0_BRDY).await?;

        let dtln = usize::from(usb.cfifoctr.read().bits() & FIFOCTR_DTLN);
        let len = dtln.min(buf.len());
        for slot in buf.iter_mut().take(len) {
            *slot = usb.cfifol().read().bits();
        }
        // A full packet read to its end hands the buffer back by itself; only
        // a short one is cleared. A clear after a full packet could discard
        // the next packet, which may already be in the buffer.
        if len < EP0_MAX_PACKET_SIZE {
            // SAFETY: BCLR write-only control bit.
            usb.cfifoctr.write(|w| unsafe { w.bits(FIFOCTR_BCLR) });
        }
        Ok(len)
    }

    /// Send one packet (`data.len()` ≤ [`EP0_MAX_PACKET_SIZE`]) of an IN data
    /// stage. Port of `process_pipe0_xfer` (IN) and `pipe0_xfer_in`, which
    /// TinyUSB runs once per EP0 packet.
    ///
    /// A zero-length packet is committed with BVAL like any short packet.
    /// TinyUSB's own zero-length IN path sets CCPL instead; R01UM0007 §28
    /// defines CCPL as the status-stage enable, so it is kept to
    /// [`Self::accept`].
    ///
    /// # Errors
    ///
    /// [`Abandoned`] when the host gives the stage up.
    pub async fn data_in(&mut self, data: &[u8]) -> Result<(), Abandoned> {
        let usb = regs();
        // The write direction first: BSTS reports the buffer of the selected
        // direction (R01UM0007 §28, DCPCTR.BSTS), and it is already free —
        // after the SETUP for the first packet, after the previous BEMP for
        // the next. TinyUSB asserts it; here a fault falls through.
        select_cfifo(true);
        spin_until(|| usb.dcpctr.read().bits() & CTR_BSTS != 0);

        // 16-bit writes, then a trailing byte for an odd length.
        let (pairs, tail) = data.as_chunks::<2>();
        for pair in pairs {
            let word = u16::from_le_bytes(*pair);
            // SAFETY: FIFO data port; any 16-bit value is valid.
            usb.cfifo().write(|w| unsafe { w.bits(word) });
        }
        if let [tail] = tail {
            // SAFETY: 8-bit FIFO data port (CFIFOL).
            usb.cfifol().write(|w| unsafe { w.bits(*tail) });
        }

        // Commit a short/zero packet with BVAL so the controller transmits it.
        if data.len() < EP0_MAX_PACKET_SIZE {
            // SAFETY: BVAL is a write-only control bit.
            usb.cfifoctr.write(|w| unsafe { w.bits(FIFOCTR_BVAL) });
        }

        // Hand the buffer to the controller.
        dcpctr_write(PID_BUF);

        // Until the packet has been transmitted (BEMP).
        wait_ep0(F_EP0_BEMP).await
    }

    /// Complete a control transfer: the status stage, which the hardware
    /// then finishes by itself. Port of `process_pipe0_xfer`'s zero-length
    /// path as TinyUSB's `_status_stage_xact` calls it: the FIFO is turned to
    /// the status stage's direction — OUT after a device-to-host request
    /// (`after_in`), IN otherwise — and only then is CCPL set.
    ///
    /// The controller also latches the address of a SET_ADDRESS here
    /// (TinyUSB's `dcd_set_address` is likewise empty).
    pub fn accept(&mut self, after_in: bool) {
        select_cfifo(!after_in);
        dcpctr_write(CTR_CCPL | PID_BUF);
    }

    /// Protocol stall on EP0 (`dcd_edpt_stall`); the next SETUP clears it.
    pub fn reject(&mut self) {
        let cur = regs().dcpctr.read().bits() & PID_MASK;
        dcpctr_write(cur | PID_STALL);
        dcpctr_write(PID_STALL);
    }
}

/// Select the control FIFO's direction — writing (device-to-host) with 16-bit
/// access, or reading with 8-bit access — and wait for the switch to take
/// (`process_pipe0_xfer`'s head).
fn select_cfifo(write: bool) {
    let usb = regs();
    let (select, isel) = if write {
        (FIFOSEL_ISEL_WRITE | FIFOSEL_MBW_16BIT, FIFOSEL_ISEL_WRITE)
    } else {
        (FIFOSEL_MBW_8BIT, 0)
    };
    // SAFETY: documented CFIFOSEL control write.
    usb.cfifosel.write(|w| unsafe { w.bits(select) });
    spin_until(|| usb.cfifosel.read().bits() & FIFOSEL_ISEL_WRITE == isel);
}

/// Wait for the DCP event `flag`, or for the host to give the stage up.
async fn wait_ep0(flag: u16) -> Result<(), Abandoned> {
    poll_fn(|cx| {
        STATE.waker.register(cx.waker());
        // Leave the abandoning event latched for `next_event`.
        if STATE.flags.load(Ordering::Acquire) & F_ABANDON != 0 {
            return Poll::Ready(Err(Abandoned));
        }
        if take_flags(flag) {
            return Poll::Ready(Ok(()));
        }
        Poll::Pending
    })
    .await
}
