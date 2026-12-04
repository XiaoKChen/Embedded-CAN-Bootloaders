//! Parked-mode status LED: a GPIO blink on the board LED whose interval follows the USB state.
//!
//! Spawned ONLY in parked mode (SPEC §2.5): the C++ bootloader's CAN-only path
//! (`run_can_update_mode`) never touches the LED — only its parked loop runs
//! `led_blinking_task`. `main.rs` mirrors that split. The UNO R4 Minima build of the C++
//! bootloader blinks a plain GPIO (`Makefile.minima` defines no `LED_FADE_PWM_*`, so the GPT
//! driver is not linked into its 16 KB region); this task does the same.
//!
//! Owns:        the PFS/PMISC singletons from spawn onward, the LED pin's level once the task
//!              runs, and the blink interval.
//! Not here:    when the task is spawned (`main.rs`); the LED pin choice and its level before
//!              the task starts (`board.rs`); who changes the interval (`tasks/usb_dfu.rs`);
//!              CAN0's own transient PFS access for P102/P103 (`drivers/can0.rs`).
//! Concurrency: single task on the thread-mode executor; it never yields mid-PFS-sequence, so
//!              the PWPR protocol never interleaves with CAN0's PFS access. The interval is one
//!              atomic word written by `usb_dfu` on the same executor.
//! Depends on:  `embassy_time`, `ra4m1_embassy::pfs`, `board` (the pin).
//! See also:    `main.rs`; `board.rs`; SPEC §2.5.

use core::sync::atomic::{AtomicU16, Ordering};

use embassy_time::{Duration, Timer};
use ra4m1_embassy::pfs;

use crate::board::{LED_PIN, LED_PORT};

/// Toggle interval with no USB host: the usual parked state on a CAN-only
/// node (C++ `BLINK_NOT_MOUNTED`).
pub const BLINK_NOT_MOUNTED_MS: u16 = 250;
/// Toggle interval once a USB host configured the device (C++ `BLINK_MOUNTED`).
pub const BLINK_MOUNTED_MS: u16 = 1000;
/// Toggle interval while the USB bus is suspended (C++ `BLINK_SUSPENDED`).
pub const BLINK_SUSPENDED_MS: u16 = 2500;

static BLINK_INTERVAL_MS: AtomicU16 = AtomicU16::new(BLINK_NOT_MOUNTED_MS);

/// Change the toggle interval; it applies from the next toggle on.
pub fn set_blink_interval(interval_ms: u16) {
    BLINK_INTERVAL_MS.store(interval_ms, Ordering::Relaxed);
}

/// Blink the LED forever. Owns the PFS/PMISC singletons outright (narrowest
/// primitive: move); `drivers::can0` touches only P102/P103 through its own
/// documented transient PFS access.
#[embassy_executor::task]
pub async fn blink(pfs_reg: ra4m1::PFS, pmisc: ra4m1::PMISC) {
    let mut lit = false;
    loop {
        let interval_ms = BLINK_INTERVAL_MS.load(Ordering::Relaxed);
        Timer::after(Duration::from_millis(u64::from(interval_ms))).await;
        lit = !lit;
        pfs::set_gpio_output(&pfs_reg, &pmisc, LED_PORT, LED_PIN, lit);
    }
}
