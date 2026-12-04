//! Embassy tasks, one module per independent activity.
//!
//! Parked mode runs all three: `can_update`, `usb_dfu` and `led`; CAN-only mode runs
//! `can_update` alone (`main.rs`). `usb_dfu` is the adapter between EP0, flash and the USB DFU
//! device logic, which lives in `boot_logic::dfu`.
//!
//! Not here:  register-level peripheral access (`drivers/`).
//! See also:  rules/embassy.md; `drivers/mod.rs`.

pub mod can_update;
pub mod led;
pub mod usb_dfu;
