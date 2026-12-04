//! Board seam: the one module that names concrete chip peripherals.
//!
//! No Embassy HAL exists for the RA4M1, so the "HAL" here is the `ra4m1-embassy` crate over the
//! raw PAC singletons (shape per `.claude/template/embedded/board.rs`). `init()` acquires the PAC
//! peripherals exactly once, brings the clock tree up, and splits what `main` and the tasks
//! need into [`Board`].
//!
//! Owns:        the single `Peripherals::steal()` of the PAC singletons, the pin choices (the
//!              on-board LED, the USB FS pins), the chip state every boot path starts from
//!              — which is also what an application inherits at the jump
//!              (`main::jump_to_app`) — and the read of the chip's unique ID
//!              ([`unique_id`]).
//! Not here:    peripherals the drivers bring up themselves (CAN0, USBFS's rail registers, the
//!              flash sequencer); they are acquired inside those drivers under their own
//!              documented ownership rules (`drivers/`).
//! Invariants:  `init()` runs exactly once, from `main`, before any other peripheral access.
//!              It leaves the backup domain, the operating mode, the clocks, the LED pin and
//!              the USB pin functions as the C++ bootloader's start-up does (FSP `SystemInit` +
//!              TinyUSB `board_init`),
//!              so both bootloaders hand an application the same state. The part is in
//!              high-speed operating mode before ICLK exceeds the low-voltage mode's limit.
//! Depends on:  `ra4m1_embassy` (clocks, pin-function helpers) and the `ra4m1` PAC.
//! See also:    `main.rs` (consumes `system` for the boot decision), `tasks/led.rs` (takes the
//!              PFS pieces at spawn time).
//!
//! FSP references are to renesas/fsp at the commit the C++ bootloader builds against
//! (`docs/build.md` on the C/C++ branch): `ra/fsp/src/bsp/cmsis/Device/RENESAS/Source/system.c`
//! and `ra/fsp/src/bsp/mcu/all/bsp_clocks.c`, with the UNO R4 configuration in TinyUSB's
//! `hw/bsp/ra/boards/uno_r4/`.

use ra4m1_embassy::{clocks, pfs};

/// UNO R4 Minima built-in LED "L": D13 = P111. Driven low here; in parked
/// mode `tasks::led` blinks it (SPEC §2.5).
pub const LED_PORT: u8 = 1;
pub const LED_PIN: u8 = 11;

/// The USB FS pins as (port, pin): VBUS on P407, D+ and D− on P914/P915
/// (TinyUSB `boards/uno_r4/board.h`, `board_pin_cfg`).
const USB_PINS: [(u8, u8); 3] = [(4, 7), (9, 14), (9, 15)];
/// PmnPFS.PSEL value of the USBFS function (FSP `IOPORT_PERIPHERAL_USB_FS`).
const PSEL_USB_FS: u8 = 0x13;

/// PRCR key with PRC0 (clock registers) and PRC1 (operating-mode and
/// battery-backup registers) — FSP's `BSP_PRV_PRCR_UNLOCK` — the key with
/// PRC1 alone, and the bare key that re-locks everything (R01UM0007,
/// Register Write Protection).
const PRCR_UNLOCK_CLOCKS_AND_LPM: u16 = 0xA503;
pub const PRCR_UNLOCK_LPM: u16 = 0xA502;
pub const PRCR_LOCK: u16 = 0xA500;

/// Address of the factory-programmed word that holds the address of the
/// chip's information table, and the unique ID's offset in that table (FSP
/// `ra4m1/bsp_feature.h`: `BSP_FEATURE_BSP_UNIQUE_ID_POINTER`,
/// `BSP_FEATURE_BSP_UNIQUE_ID_OFFSET`).
const UNIQUE_ID_TABLE_POINTER: usize = 0x407F_B19C;
const UNIQUE_ID_OFFSET: u32 = 0x14;
/// The unique ID is four 32-bit words (FSP `bsp_unique_id_t`).
const UNIQUE_ID_WORDS: usize = 4;
const UNIQUE_ID_LEN: u32 = 4 * UNIQUE_ID_WORDS as u32;
/// What a word of unprogrammed flash reads.
const ERASED_WORD: u32 = u32::MAX;

/// Everything `main` needs after bring-up, split once at boot.
pub struct Board {
    /// SYSTEM block: VBTBKR handoff words, reset/clock status registers.
    pub system: ra4m1::SYSTEM,
    /// Pin-function blocks, owned by the LED task after spawn. CAN0's
    /// driver uses its own transient, documented PFS access for P102/P103
    /// only (see `drivers::can0::init_hw`'s SAFETY note).
    pub pfs: ra4m1::PFS,
    pub pmisc: ra4m1::PMISC,
    /// USBFS controller singleton — handed to `tasks::usb_dfu` in parked
    /// mode. The rail it needs is powered by
    /// `usb_rail::power_up_transceiver_rail` before the task starts;
    /// CAN-only mode drops it unused.
    pub usbfs: ra4m1::USBFS,
}

/// Bring the board up: clocks to HOCO 48 MHz, the USB clock on HOCO, the LED
/// pin an output driving low, the USB FS pins on USBFS. Call exactly once
/// from `main`.
pub fn init() -> Board {
    // SAFETY: sole acquisition of the PAC singletons — called exactly once,
    // from `#[entry]`, before any other peripheral access exists. (The
    // checked `Peripherals::take()` is not compiled in because the PAC's
    // `critical-section` feature is disabled — Cargo.toml is frozen per
    // docs/plan.md §6.)
    let p = unsafe { ra4m1::Peripherals::steal() };

    prepare_for_48mhz(&p.SYSTEM);
    clocks::init_hoco_48mhz(&p.SYSTEM);
    // UCLK source = HOCO on every boot path, as FSP's clock init does for
    // the C++ bootloader (`BSP_CFG_UCK_SOURCE`, uno_r4 `bsp_clock_cfg.h`):
    // an application finds USBCKCR already selecting a running clock. It
    // must also precede any USBFS operational-register access
    // (`usb_rail`, `usbfs`) — the reset default is the disabled PLL.
    clocks::init_usb_clock_48mhz(&p.SYSTEM);

    // LED off: P111 an output driving low, as the C++ bootloader's
    // `board_init` leaves it (TinyUSB `hw/bsp/ra/family.c`). It stays off in
    // CAN-only mode and across an app jump; the parked-mode task blinks it.
    pfs::set_gpio_output(&p.PFS, &p.PMISC, LED_PORT, LED_PIN, false);

    // The USB FS pins to USBFS on every boot path, as `board_init` does
    // (TinyUSB `boards/uno_r4/board.h`, `board_pin_cfg`): the USB DFU device
    // detects VBUS on P407, and an application inherits the same pin
    // functions at the jump.
    for (port, pin) in USB_PINS {
        pfs::set_peripheral_function(&p.PFS, &p.PMISC, port, pin, PSEL_USB_FS);
    }

    Board {
        system: p.SYSTEM,
        pfs: p.PFS,
        pmisc: p.PMISC,
        usbfs: p.USBFS,
    }
}

/// The chip's unique ID words, read as FSP's `R_BSP_UniqueIdGet` reads them
/// for the C++ bootloader's USB serial-number string: the word at
/// [`UNIQUE_ID_TABLE_POINTER`] is the address of a table whose offset
/// [`UNIQUE_ID_OFFSET`] is the 16-byte ID.
///
/// All zero when that word is not a usable table address (erased, not
/// word-aligned, or so high that the ID would wrap the address space): parked
/// mode must come up on any chip, and a fault here would reset it forever.
pub fn unique_id() -> [u32; UNIQUE_ID_WORDS] {
    // SAFETY: a volatile read of one word of the chip's flash information
    // area, which is mapped and readable in every operating mode and never
    // written by this program; the address is a multiple of 4.
    let table = unsafe { (UNIQUE_ID_TABLE_POINTER as *const u32).read_volatile() };
    let id_fits = table
        .checked_add(UNIQUE_ID_OFFSET + UNIQUE_ID_LEN)
        .is_some();
    if table == ERASED_WORD || !table.is_multiple_of(4) || !id_fits {
        return [0; UNIQUE_ID_WORDS];
    }
    let word = |index: u32| {
        // SAFETY: the address is word-aligned (`table` and the offset both
        // are) and the four words end below the top of the address space
        // (checked above). That the factory-programmed table address is
        // mapped is the chip's guarantee, the one FSP's `R_BSP_UniqueIdGet`
        // relies on for the same four reads; a volatile read of it aliases
        // no Rust object.
        unsafe { ((table + UNIQUE_ID_OFFSET + 4 * index) as *const u32).read_volatile() }
    };
    [word(0), word(1), word(2), word(3)]
}

/// What FSP's start-up does before it raises the clock, in its order
/// (`SystemInit`, then the head of `bsp_clock_init`):
///
/// 1. Make the battery-backup domain valid (`VBTCR1.BPWSWSTP`, then wait for
///    `VBTSR.VBTRVLD`). The VBTBKR handoff words live there, and FSP notes
///    that SOSCCR cannot be accessed before it.
/// 2. Stop the sub-clock oscillator: the board has no 32 kHz crystal
///    (`BSP_CLOCK_CFG_SUBCLOCK_POPULATED` 0).
/// 3. Leave low-voltage operating mode, the reset state (`OPCCR` = 0x02),
///    for high-speed mode. Low-voltage mode allows 4 MHz at most; the flash
///    wait cycle `init_hoco_48mhz` sets and the flash driver's P/E sequences
///    both require high-speed mode.
///
/// Step 3 exists twice on purpose. The pinned `ra4m1-embassy`'s
/// `init_hoco_48mhz`, which runs next, makes the same switch itself and in
/// FSP's way: it waits for a running HOCO to be stable before it writes
/// `OPCCR`, and it writes `SCKDIVCR` bits 18:16 as FSP does. Its waits have
/// no limit, though, and the ones here do: a flag that never settles ends in
/// a reset ([`spin_until`]) instead of a hang with both watchdogs off. So
/// this function switches first, and the crate's switch then finds
/// high-speed mode selected and returns without writing `OPCCR`. The crate's
/// own waits still run after these and fall through at once, because each
/// flag has already been seen settled here. For the HOCO flag that relies on
/// the option bytes starting the HOCO at reset (`ofs.rs`): were it stopped,
/// the wait here would be skipped and the crate's would be the only one.
fn prepare_for_48mhz(system: &ra4m1::SYSTEM) {
    // SAFETY: whole-register PRCR write of the documented key + PRC0/PRC1;
    // re-locked at the end of this function.
    system
        .prcr
        .write(|w| unsafe { w.bits(PRCR_UNLOCK_CLOCKS_AND_LPM) });

    system.vbtcr1.write(|w| w.bpwswstp()._1());
    spin_until(|| system.vbtsr.read().vbtrvld().is_1());

    system.sosccr.write(|w| w.sostp()._1());

    if system.opccr.read().bits() != 0 {
        // The HOCO must be stable before OPCM changes (FSP
        // `BSP_FEATURE_CGC_HOCOSF_BEFORE_OPCCR`); the option bytes start it
        // at reset (`ofs.rs`).
        if system.hococr.read().hcstp().is_0() {
            spin_until(|| system.oscsf.read().hocosf().is_1());
        }
        spin_until(|| system.opccr.read().opcmtsf().is_0());
        // SAFETY: whole-register 0 = OPCM high-speed mode (R01UM0007, OPCCR).
        system.opccr.write(|w| unsafe { w.bits(0) });
        spin_until(|| system.opccr.read().opcmtsf().is_0());
    }

    // SAFETY: PRCR re-lock (key only).
    system.prcr.write(|w| unsafe { w.bits(PRCR_LOCK) });
}

/// How often [`spin_until`] polls a start-up flag before it gives up. The
/// core still runs at 500 kHz here (MOCO 8 MHz / 16, the reset setting:
/// `init_hoco_48mhz` comes after), so this is a second or two — far longer
/// than a flag takes to settle on a working part.
const SETTLE_SPINS: u32 = 100_000;

/// Spin until `settled` holds; reset the chip if it never does.
///
/// FSP's start-up waits on the same flags without a limit. Here both
/// watchdogs are off (`ofs.rs`), so a flag that never sets would hang the
/// board before the boot decision, with nothing to end the wait. Going on
/// after a timeout would be worse than either: the part would run at 48 MHz
/// in the wrong operating mode, or use the backup domain before it is valid.
/// The reset runs the start-up again from the top — a retry.
fn spin_until(mut settled: impl FnMut() -> bool) {
    for _ in 0..SETTLE_SPINS {
        if settled() {
            return;
        }
    }
    cortex_m::peripheral::SCB::sys_reset()
}
