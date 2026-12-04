//! Device drivers for the bootloader's peripherals.
//!
//! Register-level against the `ra4m1` PAC (no Embassy HAL exists for RA, ECO §1), one module per
//! peripheral concern (rules/embedded.md). `usbfs.rs` is the EP0-only register layer for the
//! RA4M1 USBFS device controller that `tasks::usb_dfu` serves DFU on in parked mode.
//!
//! Not here:  task-level behaviour and protocols (`tasks/`).
//! See also:  `tasks/mod.rs`; `board.rs`.

pub mod can0;
pub mod flash_lp;
pub mod usb_rail;
pub mod usbfs;
