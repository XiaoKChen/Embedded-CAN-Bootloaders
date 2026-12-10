//! Pure bootloader logic: memory map, CRC-32, image-metadata validation, the CAN update
//! protocol engine, DFU config-block and unit-serial-record parsing, the USB DFU device logic
//! and the flash-owner latch.
//!
//! Zero PAC/HAL/executor dependencies (docs/plan.md §3, rules/rust.md): `no_std` in firmware
//! builds and `std`-available under `cargo test`, so every module host-tests without hardware.
//!
//! Owns:        the crate's module tree.
//! Not here:    hardware access — callers reach flash only through the `ImageRead` trait (see
//!              `image_meta`), never through slices conjured at a fixed address (SPEC §9.1.7).
//! Depends on:  nothing outside `core`.
//! See also:    `bootloader/` (the firmware that consumes this crate).

#![cfg_attr(not(test), no_std)]

pub mod crc32;
pub mod dfu;
pub mod dfu_config;
pub mod flash_owner;
pub mod image_meta;
pub mod memory_map;
pub mod protocol;
pub mod serial_record;
