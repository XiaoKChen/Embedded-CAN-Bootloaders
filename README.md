# Arduino UNO R4 Minima — CAN + DFU Bootloader (Embassy rewrite)

A custom bootloader for the Arduino UNO R4 Minima (Renesas **RA4M1**, Cortex-M4F) that adds
**flash-over-CAN** and flash-time-configurable USB DFU identity/CAN-IDs on top of the stock
upload workflow. This branch (`version/embassy/ra4m1`) is a from-scratch rewrite of the bootloader in
Rust on the [Embassy](https://github.com/embassy-rs/embassy) async framework, running directly
against the `ra4m1` PAC (no Embassy HAL exists for RA yet). The original C bootloader (TinyUSB +
FSP) lives on `version/c-cpp/ra4m1` and is preserved as both prior art and the recovery/reference image.
The two bootloaders share one memory map and one application contract, so **one application image
runs under either bootloader** (see [Memory map](#memory-map)).

Full design record: [`docs/plan.md`](docs/plan.md) (locked decisions, workspace layout, milestone
plan) and [`docs/research/`](docs/research/) (behavior spec + ecosystem findings the plan is
built on).

## Status

| Milestone | State | Commit |
|---|---|---|
| **M0** — scaffolding & risk retirement | **Done** | [`6be6739`](../../commit/6be6739) |
| **M1** — CAN bootloader at parity (minus USB) | **Done** | [`2b0976a`](../../commit/2b0976a) |
| **M2** — USB DFU | **Done** | [`f9430fc`](../../commit/f9430fc) |
| **M2.5** — Renode emulation validation | **Done** — 4 suites green (12 cases then, 15 today) | [`b994c7e`](../../commit/b994c7e) |
| **M3** — LGPL-free application HAL | **Done** | [`57fdd8a`](../../commit/57fdd8a) |

**Current state (issue #51).** The bootloader fits the C++ bootloader's 16 KB region and uses its
memory map: bootloader at `0x0000`–`0x3FFF`, application slot at `0x4000`, metadata record in the
last flash block. The image-validity check, the state the application is entered in, and the
enter-bootloader handoff match the C++ bootloader, so an application image built for one runs under
the other. Issue #53 moved to an `ra4m1-embassy` whose vector table ends at `0xC0`, and put
bootloader code in the 832 B between it and the option bytes (see [Memory map](#memory-map)).
Issue #58 added the [unit serial](#unit-serial): the bootloader reads a per-board serial from
data flash and reports it over CAN and as the USB serial-number string. The lean `bootloader.bin`
is 15,236 B of the 16,384 B size gate, built with Rust 1.100 (14,668 B before issue #58).

**Unit serial on hardware, 2026-12-10.** The bootloader was flashed over SWD to an RA4M1 board
(ODU Air Sensor) that held a C++ application and a provisioned serial record. The flash read
back identical to `bootloader.hex`, the application booted, and after a 1200-baud touch the
board enumerated as `2341:0369` with the provisioned serial as its USB serial number on both alt
settings; `dfu-util -e` returned to the application. With the record's data-flash block erased,
the serial number was the 32-digit chip ID again. The CAN `SERIAL` query has not run on a real
bus: it is covered by the host tests (the CAN query in every session phase) and by scratch
Renode cases; the committed Renode suites have no case for it.

**First run on hardware, 2026-12-07.** The 16 KB bootloader was flashed over SWD to an RA4M1
board that held a C++ application at `0x4000` and an erased metadata block:

- The flash read back identical to `bootloader.bin`, the option bytes were unchanged, and the
  bootloader booted the application through the SP-word fallback.
- That run found the handoff words stored in the wrong byte order (issue #55, see
  [Entering the bootloader from the application](#one-application-image-for-both-bootloaders)):
  a magic written by C code with one 32-bit store was ignored. With the fix, traced with
  breakpoints on the board, a CAN-update magic written that way is consumed and enters CAN-only
  mode, and a double-tap magic written that way is consumed and enters parked mode.
- With the fix, the C++ application's own request worked end to end over USB: a 1200-baud touch
  on its CDC port (the Arduino core writes the double-tap word and resets) brought the board
  back as `2341:0369` with the configured product name, a 32-digit serial number and both alt
  settings, and it stayed listed for 25 s. `dfu-util -a0 -U` returned the 243,712 B slot,
  identical to an SWD read of the same range. `dfu-util -a0 -D` of the 98,524 B application
  ended in `dfuIDLE` with no error and read back identical, and `dfu-util -e` rebooted into the
  application. The image downloaded was the one already in the slot, so this run does not show
  that every block was rewritten.

**Not yet run on hardware:** a DFU download of a different image, the fault-injection and
interlock cases, a CAN update, and the physical double-tap. To fit 16 KB, issue #51 replaced
three things the older hardware results below were obtained with:

- **USB DFU.** A hand-written EP0-only USB device stack serves it: the register
  layer in `bootloader/src/drivers/usbfs.rs`, the transfers and flash in
  `bootloader/src/tasks/usb_dfu.rs`, the descriptors, requests and DFU state machine in
  `crates/boot-logic/src/dfu.rs`. `embassy-usb` is no longer linked into the bootloader, and the
  parked-mode LED is a GPIO blink instead of the GPT PWM fade. On one Windows host it has now
  enumerated with the chip's unique ID as the serial-number string and served an upload, a
  download through the manifest, and DFU_DETACH (the run above). Still unexercised: the D+
  pull-up following a VBUS change, suspend and resume, a download that fails or is interrupted,
  and the flash-owner latch shared with the CAN transport.
- **Start-up** now makes the battery-backup domain valid and switches the chip from its reset
  low-voltage operating mode to high-speed mode before it raises the clock, and routes the USB
  pins on every boot path (`bootloader/src/board.rs`). It ran on the board in the boot above.
- **The jump** enters the application with interrupts disabled and in the chip state listed under
  [One application image for both bootloaders](#one-application-image-for-both-bootloaders). One
  C++ application booted through it; the state it is entered in was not inspected.

Beyond the runs above, these paths are covered by the host tests, the CI gates and the Renode
suites only; Renode has no USBFS model.

Issue #53 added two changes. The clock bring-up is now `ra4m1-embassy`'s (v1.3.1 and later),
which writes `SCKDIVCR` bits 18:16 as FSP does and has its own operating-mode switch (it finds
the mode already set by `board.rs`); it ran in the boot above. And the CAN0 bring-up and transmit
routines and the USB interrupt handler now execute from `0xC0`–`0x3FF`, below the option bytes,
where the C++ bootloader also runs code. The USB interrupt handler ran from there in the DFU
run above; no CAN frame has passed through the CAN routines on silicon yet.

A suggested bench order, each step relying on the ones before it:

1. **Enumeration.** `dfu-util -l` lists `2341:0369` with both alt settings and a serial number of
   32 hex digits, or the [unit serial](#unit-serial) on a board provisioned with one.
2. **Bus events.** Unplug and replug the cable; suspend and resume the host port.
3. **Download.** A small image, then one that fills all 119 blocks, each through the manifest and
   `dfu-util -e` (detach, reset, boot).
4. **Upload.** `dfu-util -a0 -U` returns the 243,712 B application slot and ends.
5. **Fault injection.** Pull the cable after block 0: the board parks. Download an image with a
   bad initial SP: the manifest reports `errFIRMWARE` and the board parks.
6. **Interlock.** A DFU download started during a CAN session fails with `errWRITE`; the SIZE
   of a CAN session started during a DFU download is NAKed `ERR_STATE`; an owner that goes
   silent for 20 s lets the other transport in.
7. **CAN.** The full flow with the unmodified `can_flash.py`.
8. **Unit serial.** On a board with a serial record, and on one without: the SERIAL query's five
   reply frames, and its silence while a CAN transfer runs. A parked CAN session that owns flash
   still times out after 20 s while SERIAL queries keep coming, and USB DFU and the LED keep
   running under a stream of INFO or SERIAL queries.

The milestone notes below are dated records of how the work got here. Their hardware results
describe the firmware of their date (the `embassy-usb` DFU stack, the LED-fade task, the
32 KB / `0x8000` map), not the current image, and the sizes they quote were measured against that
earlier map.

**M0** stood up the Cargo workspace, retired the hardware-bring-up risks as spikes (clocks, OFS
option bytes, VBTBKR handoff, executor + a custom GPT320 `embassy-time` driver — see
[`docs/bench/m0-spikes.md`](docs/bench/m0-spikes.md)), and landed the pure `boot-logic` crate
(memory map, CRC32, image metadata, CAN Update Protocol v1 engine, DFU config parsing) with 88
host tests.

**M1** brought the CAN bootloader to feature parity with the C original, USB excepted: a
raw-MMIO flash-LP driver (RAM-resident program/erase, data-flash read gate), a polled-FIFO CAN0
driver, the boot decision + app-jump sequence, the `can_update` protocol task, the parked-mode LED
fade, a demo app linked at the app-slot base (`0x8000` at the time, `0x4000` since issue #51), and
a hardened CI (fmt, clippy, host tests, size gate, OFS byte-check, release artifacts).

Software gates are all green, and M1 passed its first hardware smoke test (2026-07-17):
flashed via an ESP-Prog-2 probe running custom `esp-usb-bridge` firmware (CMSIS-DAP over SWD) —
`probe-rs run` builds, flashes, and streams `defmt`-over-RTT logs in one command. On target: HOCO
48 MHz clock tree up (ICLK 48 / PCLKA 48 / PCLKB 24 / FCLK 24), boot decision parks fail-closed
with no valid app present, the GPT ch3 PWM LED fade runs, the USB-transceiver rail powers up, the
data-flash read gate passes, the DFU config block reads clean from data flash (provisioned CAN
IDs honored), and CAN0 serves at 250 kbit/s with a 500 µs RX poll ticker draining the FIFO.
`bootloader.bin` was 16,964 B at that point (CAN only, against the 32,768 B gate of the time), and
the OFS0/OFS1/Security-MPU option bytes are byte-identical to the stock dump. All 88 host tests
passed.

Remaining M1 exit criteria — full end-to-end `can_flash.py` flashing over CAN, double-tap
re-entry, and a power-loss spot check — need a CAN host adapter on the bench and are tracked in
[`docs/bench/m0-spikes.md`](docs/bench/m0-spikes.md) / `docs/plan.md` §6.

**M2** (as built in July 2026; issue #51 has since replaced this USB stack and the LED-fade task,
see *Not yet run on hardware* above) built USB DFU device mode across three units: U2.1 ([`ec6f73c`](../../commit/ec6f73c))
implements the RA4M1 USBFS `embassy-usb-driver` from scratch (no prior art — even the community
`ra4-hal` left USB unimplemented); U2.2 ([`1beeaab`](../../commit/1beeaab)) is a hand-rolled DFU
1.1 class on `embassy-usb` (VID `0x2341`/PID `0x0369`, `@CodeFlash`/`@DataFlash` alt settings,
strings sourced from the provisioned config block); U2.3 ([`1b87646`](../../commit/1b87646))
combines `usb_dfu` + `can_update` + the LED-fade task in parked mode, sharing the flash driver
behind a `Mutex<NoopRawMutex>` (one erase/program block per acquire, never held across an await,
so USB and CAN both stay live between blocks). `bootloader.bin` was 31,564 B with the full USB
stack linked (against the 32,768 B gate of the time); all 88 host tests, fmt, clippy, and the OFS
byte-check stayed green.

M2 passed its first hardware bring-up (2026-07-17, IDU Articulation board via ESP-Prog-2 SWD +
defmt-RTT): the device enumerates on a real RA4M1 as a DFU device (`2341:0369`, Status OK) with
the provisioned product string, after six real bugs surfaced and were fixed
([`f9430fc`](../../commit/f9430fc)) — an `embassy-usb` `enable()`/`PowerDetected` deadlock, the
USB operational clock defaulting to an unpowered PLL instead of HOCO, the PHY transceiver needing
re-init once the clock was fixed, an ICU interrupt-clear-at-exit race that wedged delivery under
the USBFS combined IRQ's SOF rate, and SOF-based suspend/resume ported from TinyUSB. **Enumeration is hardware-confirmed, and
(2026-07-20) so is the full `dfu-util` flashing path end-to-end**: `dfu-util -D` programs the app
slot and commits the CRC/metadata record, and `dfu-util -e` (DFU_DETACH) drives the bootloader's
`sys_reset` → validate → boot handoff — a DFU-uploaded app boots and runs. (The end-to-end CAN
`can_flash.py` run still needs its CAN host adapter on the bench — see the M1 remaining exit
criteria above.) Every result in this paragraph is for the `embassy-usb` build of its date. The
EP0-only DFU stack that replaced it in issue #51 has not enumerated or flashed on hardware.

**M3** delivered the from-scratch, MIT/Apache-2.0 RA4M1 application HAL (`crates/ra4m1-hal`,
[`docs/plan-m3-hal.md`](docs/plan-m3-hal.md)) — for *applications* on this chip, not the
bootloader, replacing the LGPL-3.0 community `ra4-hal`/`ra4m1-ctpac`. It layers on the existing
`ra4m1-embassy` clocks/PFS/time-driver base, and the bootloader **never** depends on it (verified —
its size gate is untouched). A spike ([`docs/research/ra4m1-pac-coverage.md`](docs/research/ra4m1-pac-coverage.md))
confirmed every peripheral is fully typed in the `ra4m1` PAC, so all drivers are PAC-based (no raw
MMIO). Implemented: GPIO, a clock-query API for every domain, GPT timers/PWM (ch1–7; ch0 stays the
time driver), UART/SCI, SPI, I2C (RIIC), ADC14, and DAC12 — each exposing `embedded-hal` 1.0
blocking **and** `embedded-hal-async`/`embedded-io-async` traits, with a runnable example under
`crates/ra4m1-hal/examples/`. Async drivers wake via `embassy-sync` `AtomicWaker`. Chip-fact
BENCH-VERIFY items in the drivers (ICU event numbers, pin/PSEL mappings) are FSP/datasheet-derived
and still need silicon confirmation.

**M2.5** brought up the [Renode](https://github.com/renode/renode) emulator as a hardware-free test
harness ([`docs/plan-m2.5-renode.md`](docs/plan-m2.5-renode.md), [`renode/`](renode/)) and grew it
to **full per-peripheral coverage** — **12 cases across 4 Robot suites, all green on Renode
v1.16.1**. A custom GPT compare-match model (the one piece Renode's stock RA4M1 platform lacks) lets
the Embassy executor run off `embassy-time`; custom C# models then cover DAC12, ADC14, SPI, I2C/RIIC
(with a mock slave), FACI-LP flash program/erase, and CAN0 (frame-level via `CANHub`), while UART/SCI
rides Renode's stock model and VBTBKR is proven to survive a CPU reset. The suites are
`smoke`/`analog`/`serial`/`bootloader`; a negative control confirms the smoke cases **fail** on the
stock GPT model, so a green run is meaningful. It's headless, deterministic, and CI-runnable. Renode
validates register/protocol *logic* only — flash P/E timing and the RAM-residency fetch-stall hazard,
CAN bit-timing, USB/DFU, real UART baud/framing, and clock tolerance stay HIL-bench-only, and the
drivers' ICU event numbers and SCI2 line settings remain BENCH-VERIFY items. Emulation complements,
never replaces, the bench. Issue #51 added a 13th case to the `bootloader` suite: the lean
bootloader hands off to an application at `0x4000` with interrupts masked, and the application
runs on the interrupts it enables itself. Issue #55 replaced the plain memory that stood in for
VBTBKR with a model that has the chip's byte order for a 32-bit access, and added two cases (15
in all): both handoff words, written with one 32-bit store as a C/C++ program writes them, keep
the bootloader from booting the application in the slot, and the double-tap word the bootloader
arms reads as the magic through a 32-bit load.

**USB-CDC serial (2026-07-20).** The RA4M1 USBFS driver — originally the DFU-only one inside the
bootloader — was extended with **bulk endpoints** and promoted into `ra4m1-embassy` as a shared,
feature-gated `usb` module (an `embassy-usb-driver` implementation; the consuming binary binds the
`IEL1` vector to `usb::on_interrupt`). The `demo-app` drives it with `embassy-usb`'s CDC-ACM class to
enumerate a **USB virtual COM port** and stream a counter line every second. Hardware-confirmed: a
DFU-uploaded demo app enumerates as `2341:0370` "USB Serial Device (COMx)" and prints over the port.
The demo app carries **no boot-to-bootloader trigger pin** — manual DFU entry is the stock UNO R4
Minima **double-tap reset** (bootloader-side, SPEC §2). At that date the bootloader's own DFU
`usbfs.rs` was left untouched, to be rebased onto the shared module later. That did not happen:
issue #51 rewrote it as the EP0-only register layer of the bootloader's own device stack, which
does not use the shared `embassy-usb-driver` module.

## Memory map

The map is the C++ bootloader's (`src/boot/memory_map.h` on `version/c-cpp/ra4m1`), adopted in
issue #51 and enforced by `boot-logic::memory_map`'s const-asserts. It replaces the 32 KB /
`0x8000` map of `docs/plan.md` §1.

| Region | Address range | Size | 2 KB blocks |
|---|---|---|---|
| Bootloader | `0x0000_0000`–`0x0000_3FFF` | 16 KB (`BOOT_SIZE`) | 8 |
| Application slot | `0x0000_4000`–`0x0003_F7FF` | 243,712 B (`APP_SLOT_SIZE`) | 119 |
| Image metadata block | `0x0003_F800`–`0x0003_FFFF` | 2 KB (`METADATA_ADDR`) | 1 |

OFS0/OFS1 option bytes and the Security-MPU words sit at flash `0x400`–`0x43F` inside the
bootloader region, byte-identical to stock. Every application (the demo app included) links at
`0x4000`, which is also the stock Arduino UNO R4 Minima sketch offset.

Inside the bootloader region ([`bootloader/memory.x`](bootloader/memory.x)):

| Section | Address range | Holds |
|---|---|---|
| `.vector_table` | `0x0000`–`0x00BF` | initial SP, reset, 14 exceptions and the RA4M1's 32 interrupt vectors |
| `.boot_low` | from `0x00C0`, at most up to `0x03FF` (832 B available) | the functions marked `#[link_section = ".text.boot_low"]`: the CAN0 bring-up and transmit routines, the USB interrupt handler. The link fails if they outgrow the hole, as with the C++ bootloader's `BOOT_LOW_FLASH`. |
| `.ofs` | `0x0400`–`0x043F` | the option bytes |
| `.text` and the rest | from `0x0440` | everything else |

**Migrating a board that ran the earlier 32 KB Rust bootloader.** Erase the whole chip before
flashing this one, or at least erase `0x4000`–`0x7FFF` and the metadata block
(`0x3F800`–`0x3FFFF`). The earlier bootloader occupied `0x0000`–`0x7FFF`. A flashing tool that
erases only the sectors it writes replaces the first 16 KB with the new image and leaves
the old bootloader's code in `0x4000`–`0x7FFF`, which is now the start of the application slot.
With no valid metadata record and no update-in-progress marker, the stock SP-word fallback reads
that leftover code as an application vector table and may jump into it. A metadata record left
from the old map describes an image at `0x8000`, so it must go too.

### One application image for both bootloaders

An application built for the C++ bootloader runs unchanged under this one, and the reverse. Both
bootloaders keep the same contract:

- **Link address.** The vector table sits at `0x4000`; the image is at most 243,712 B.
- **Validity.** A 16-byte little-endian record at `0x0003_F800`: magic `0xB007D00D`, `image_size`,
  `image_crc32`, and `header_crc32` over the first 12 bytes. `image_size` is in [8, 243,712]; the
  initial SP is 8-byte aligned and inside `(0x2000_0000, 0x2000_8000]`; the reset vector has the
  Thumb bit set and points inside the image, past the two vector words; the CRC-32 covers
  `[0x4000, 0x4000 + image_size)`.
- **Boot decision** (`image_meta::app_bootable`, the C++ `boot_decide`). Next to the record, at
  `0x0003_F810`, sits the 8-byte update-in-progress marker: `0xB007F1A5` and its complement.

  | Metadata block | Decision |
  |---|---|
  | Record valid | Boot. The marker is not looked at. |
  | Record present (magic and header CRC good), a later check fails | Park in the bootloader. |
  | No record (wrong magic or header CRC), marker set | Park: an update was interrupted. The SP-word fallback is not tried. |
  | No record, no marker | Boot if the SP word at `0x4000` reads `0x20xx_xxxx` (the stock fallback), else park. This is how an image flashed over SWD into an erased metadata block starts. |
- **State at entry** (`board::init` in `bootloader/src/board.rs`, which runs on every boot path,
  then `jump_to_app` in `bootloader/src/main.rs`; the C++ start-up and `boot5`):
  - *Core.* Interrupts disabled (PRIMASK set), every NVIC line disabled and not pending, SysTick
    stopped and not pending with its exception at the lowest priority, VTOR at `0x4000`,
    CONTROL = 0 (privileged thread mode on the main stack, no floating-point context), MSP loaded
    from the image's first word.
  - *Clocks and power.* The HOCO 48 MHz clock tree (ICLK 48 / PCLKA 48 / PCLKB 24 / FCLK 24 MHz),
    the USB clock on HOCO, high-speed operating mode, the flash cache enabled, the battery-backup
    domain valid.
  - *Peripherals.* The USB FS pins (P407, P914, P915) routed to USBFS since start-up, USBFS
    itself module-stopped, the LED pin (P111) an output driving low, the main-stack monitor off.

  The application enables interrupts itself: `demo-app` and the `ra4m1-hal` examples do it as the
  first statement of `main`.
- **Entering the bootloader from the application.** Write `0xB007CAFE` to `VBTBKR[4..8]` under
  the PRCR unlock, then system-reset. `VBTBKR[0..4]` stays reserved for the double-tap magic
  `0x07738135`. Write each word with one 32-bit store, as the C++ applications and the Arduino
  core do (`*(volatile uint32_t *)&R_SYSTEM->VBTBKR[4] = 0xB007CAFE`). On the chip that store
  puts the most significant byte in the lowest byte register, so `VBTBKR[4..8]` then holds
  `B0 07 CA FE` and `VBTBKR[0..4]` holds `07 73 81 35`; code that writes the byte registers one
  at a time must use that order. `ra4m1-embassy`'s `vbtbkr::write_word` does so since v1.3.2;
  up to v1.3.1 it used the opposite order. So a Rust application built on v1.3.1 or earlier
  (directly or through an `ra4m1-hal` that pins such a version) is not recognised by this
  bootloader or by the C++ one until it is rebuilt on v1.3.2 or later: its request is ignored
  and the word stays in the register. A Rust application rebuilt that way is in turn not
  recognised by an Embassy bootloader from before issue #55.

Two pieces of residual chip state differ on purpose. Both are left over from the C++
bootloader's FSP start-up and are no part of the contract. They are harmless to an application
that configures its own ICU event links and its own stack monitor before it relies on either,
as FSP-based start-up code does (the Arduino core included):

- **ICU event links.** The C++/FSP start-up leaves ICU `IELSR0`–`IELSR3` linked to the USBFS
  events. This bootloader leaves them at their reset value, unlinked.
- **Stack-monitor registers.** The C++/FSP start-up leaves the main-stack monitor's registers
  programmed (`MSPMPUOAD`, `MSPMPUSA`, `MSPMPUEA`, and `NMIER.SPEEN`). This bootloader leaves them
  at their reset values. Both bootloaders hand over with the monitor itself disabled.

### Unit serial

A board carries a per-board unit serial such as `A7-000-IDU`, `A7-1000-IDU` or `A7-999999-ODU`.
It is provisioned when the board is flashed: the flasher writes a record into data flash, next
to the DFU config block. The bootloader only ever reads it. The record, the CAN query and the
USB string below are one contract (issue #58), the same on every bootloader variant, the C++
bootloader included.

**The record** is 44 bytes, little-endian, at `0x4010_1D00`: the config base `0x4010_1C00` (the
address of the DFU config block) plus `0x100`, inside the same 1 KB data-flash block. The DFU
config block at the config base is unchanged.

| Offset | Field | Value |
|---|---|---|
| `0x00` | `u32` magic | `0xDF5E71A1` |
| `0x04` | `u8` version | `1` |
| `0x05` | `u8` serial_len | 0 to 32; 0 means no serial |
| `0x06` | `u16` reserved | `0xFFFF`; ignored on read |
| `0x08` | `char[32]` serial | printable ASCII, `0xFF` past serial_len, not NUL-terminated |
| `0x28` | `u32` crc32 | CRC-32/IEEE (`zlib.crc32`) over bytes `0x00`–`0x27` |

- The record is valid when the magic, version 1, a serial_len of at most 32 and the CRC all
  hold, and every one of the serial_len serial bytes is printable ASCII, `0x20`–`0x7E`.
  Anything else means the board has no serial.
- The character rule keeps control characters out of the CAN reply and the USB string. A space
  and punctuation are allowed, and the naming pattern is not enforced.
- It does not depend on the DFU config block: a board may hold a valid record with a v1 block, a
  v2 block or none.
- The bootloader reads it once, on entering an update mode, in the same read as the config
  block and behind the same data-flash read gate (`load_provisioned` in
  `bootloader/src/main.rs`). If data flash cannot be read, the board has no serial and the
  config falls back to its defaults. The path that boots an application does not read it.

**Over CAN: SERIAL, command `0x0B`.** The request goes to the board's command ID with DLC 8:
`0B FF FF FF FF FF FF FF`, under the same fill rule as INFO. The reply is five DLC-8 frames on
the reply ID:

| Frame | Bytes |
|---|---|
| 0 | `79 0B <serial_len> 01 FF FF FF FF` (`01` is the protocol version) |
| 1–4 | the 32-byte serial field, `0x00`-padded past serial_len |

- A board without a serial still replies, with serial_len 0 and 32 zero bytes. A bootloader
  from before issue #58 does not reply at all.
- **One answering board per ID pair.** The four text frames carry no sequence number and no
  checksum, and nothing but their order ties them to the header frame. A serial read over CAN
  is therefore trustworthy only when exactly one board answers on that pair of command and
  reply IDs, which takes a v2 config block that gives each board its own IDs. Two boards on the
  default `0x79E`/`0x79F` both answer, and their frames interleave and collide. A host must
  discard a reply in which a second `79 0B` header frame appears.
- **No reply while a transfer is in flight.** Between the ERASE of an update session and the
  ACK of its VERIFY, a SERIAL query draws no reply; a host takes the silence for "serial
  unknown". The bootloader sends the five reply frames without taking a received frame in
  between, and its hardware receive FIFO holds four, so a reply there could cost DATA frames of
  the window on the bus. Before ERASE and after the VERIFY ACK, a session is answered like an
  idle board. INFO is answered throughout, as before.
- **How long the silence lasts.** It ends with the transfer: at the VERIFY ACK, at a HELLO
  (which restarts the session) or at a reset. In parked mode it also ends when the 20 s idle
  timeout drops a session whose host walked away, so a host there can ask again later. In
  CAN-only mode (entered through the CAN-update magic) no timeout runs: a board whose host
  abandoned a transfer, or whose VERIFY was NAKed `ERR_CRC`, answers INFO but stays silent to
  SERIAL until a HELLO or a reset, however long the host waits.
- SERIAL changes neither the session's phase nor which transport owns flash.
- **SERIAL is not session activity.** Unlike INFO, it does not restart the 20 s after which a
  silent session loses flash. A master that polls serials therefore cannot keep alive a session
  its host walked away from.
- `0x08`, `0x09` and `0x0A` are commands of the ESP32 bootloaders (APP_INFO, ENTER_UPDATER,
  EXIT_UPDATER). This bootloader does not answer them.

**Over USB.** When the board has a serial, it is the DFU device's serial-number string
(`iSerialNumber`), so `dfu-util -S A7-000-IDU` selects the board. Without one the string is
the chip's unique ID as 32 hex digits, as before. Windows ignores a USB serial number that
contains a comma, so the provisioning tool (the ESP-Prog-2 flasher) rejects a serial with one.
The record contract itself still accepts any printable ASCII, the comma included, and the
bootloader passes such a serial on unchanged.

**From an application.** The record is the application's to read as well:

1. Enable data-flash reads: set `DFLCTL.DFLEN` (bit 0 of the byte register at `0x407E_C090`)
   and wait at least 6 µs (tDSTOP). While they are disabled the area reads as zeros.
2. Read 44 bytes at `0x4010_1D00`.
3. Check the magic, the version, serial_len ≤ 32, the CRC-32 and that every serial byte is
   printable ASCII before using the serial. A Rust application can hand the bytes to
   `boot_logic::serial_record::parse`.

### An update over CAN or USB DFU, step by step

Both transports follow the C++ bootloader's sequence and run the same two flash routines for its
first and last step (`mark_update_pending` and `commit_image` in
`bootloader/src/tasks/can_update.rs`), so that a reset at any instant leaves the old application
bootable or the board parked in the bootloader, and never a partial image running:

1. **The marker goes in before the application slot changes.** The metadata block is erased and
   the update-in-progress marker programmed (a marker left by an interrupted update is kept as
   it is). If the slot was not bootable, the block at `0x4000` is erased first and read back, so
   the SP-word fallback finds no SP word.
2. **The image is programmed without its first 8 bytes.** The initial SP and the reset vector
   stay in the bootloader's RAM, so the SP word in flash reads erased over a partial image.
3. **The commit check** runs the boot-time size, SP and reset-vector checks on the 8 bytes held
   in RAM, then the CRC-32 over those bytes followed by flash. A failure writes nothing: the
   marker stays and the board parks until an update completes.
4. **The commit** programs the 8 bytes at `0x4000`, then the record: the record is written last.

One transport owns flash from its first step to its last. In parked mode, where both run, a
flash-owner latch refuses the other one meanwhile, and an owner that sees no session activity
(CAN: any protocol frame except SERIAL) or accepts no block (DFU) for 20 s loses it without
anything being erased.

**Over CAN** (CAN Update Protocol v1, `can_flash.py`):

- Only protocol frames are answered. A command frame's unused bytes must carry the `0xFF` fill;
  any other frame on the command ID is taken for application traffic and ignored.
- **SIZE** below 8 bytes (the two vector words) or above the slot's 243,712 B is refused with
  `ERR_SIZE`. An accepted SIZE takes flash; while a DFU download owns it, SIZE, ERASE, DATA and
  VERIFY are NAKed `ERR_STATE`.
- **ERASE** does step 1, then erases the 119 application blocks from the first one up.
- **DATA** does step 2.
- **VERIFY** does step 3 against the CRC-32 the host sent, and on a match step 4. A failure is
  answered `ERR_CRC`.

**Over USB DFU** (`dfu-util -a0 -D <file>`):

- **DNLOAD block 0** takes flash and does step 1. While a CAN session owns flash it fails with
  `errWRITE` before any flash access.
- **Every DNLOAD** carries one 2 KB flash block, which is erased, programmed (step 2 for the
  first) and read back before the request completes. `wValue` is the block number: blocks must
  arrive in order and full-size except the last, and stay inside the 119-block slot, or the
  download ends with `errADDRESS`. A download to alt 1 (`@DataFlash`) ends with `errTARGET`.
- **The manifest** (the GETSTATUS after the zero-length DNLOAD) does step 3 and, when it passes,
  step 4. The host sends no CRC: the bootloader keeps one over the bytes as they arrive and
  step 3 compares it with what flash holds. A size, SP or reset-vector failure is `errFIRMWARE`,
  a CRC mismatch `errVERIFY`, a failed commit `errWRITE`.
- **The download ends**, and gives flash up, at the manifest (passed or failed), DFU_ABORT, any
  failure, a USB bus reset, a change of configuration, VBUS removal, or the 20 s timeout. A
  later block or manifest without ownership is refused (`errADDRESS`, `errNOTDONE`).
- **DFU_DETACH** (`dfu-util -e`) resets the board 100 ms later into the boot decision, which
  validates the new image before it boots it.
- **UPLOAD** returns the 119-block application slot as flash holds it on alt 0 (the metadata
  block is not served) and the 8 KB data flash on alt 1.

### Known remaining differences from the C++ bootloader

The application contract above is the same under both bootloaders. This list covers the
bootloaders' own behaviour: how an update runs over CAN and USB, and what the chip is left in. An
application image is not affected by any of it; a host tool or a recovery procedure written
against the C++ bootloader can be.

- **No CAN idle reset in CAN-only mode.** The C++ bootloader resets out of CAN update mode after
  20 s without an accepted protocol frame. This bootloader stays in CAN-only update mode until GO
  or a reset.
- **SERIAL silence has no time limit in CAN-only mode.** A consequence of the item above. A
  board that entered through the CAN-update magic and whose host abandoned a transfer after
  ERASE, or whose VERIFY was NAKed `ERR_CRC`, answers INFO but not SERIAL until a HELLO or a
  reset (see [Unit serial](#unit-serial)). The C++ bootloader's idle reset ends that state after
  20 s. In parked mode this bootloader's 20 s idle timeout ends it too.
- **One re-ACK for a resent final DATA window.** When the host resends a final window of more
  than 256 frames after a lost ACK, this bootloader acknowledges it once, at its end. The C++
  bootloader matches the sequence number modulo 256 and so acknowledges it twice. Windows of up
  to 256 frames are answered identically.
- **Start-up waits end in a reset.** The waits for the battery-backup, HOCO and operating-mode
  flags are bounded; if a flag never sets, the bootloader resets and tries again. The C++
  bootloader's FSP start-up waits without limit.
- **DFU `wTransferSize` is 2048, not 64.** The C++ bootloader's DFU functional descriptor
  advertises 64-byte transfers; this one advertises 2048 (one flash block per download request).
  Plain `dfu-util -a0 -D <file>` reads the descriptor and works with both. A host script that pins
  the C++ value with `-t 64` fails here.
- **DFU flash work finishes inside the request.** A block is erased and programmed before its
  DNLOAD completes, so a failed block stalls that DNLOAD, and `dfuDNBUSY` and `dfuMANIFEST` are
  never reported. The C++ bootloader ACKs the DNLOAD, does the flash work after the following
  GETSTATUS (which reports `dfuDNBUSY`, or `dfuMANIFEST` for the manifest) and reports a failure
  on a later GETSTATUS. `bwPollTimeout` is 0 in both.
- **DFU state machine is stricter than TinyUSB's.**
  - A zero-length DNLOAD from `dfuIDLE` stalls and enters `dfuERROR`; TinyUSB accepts it, and the
    C++ manifest then reports `errNOTDONE`.
  - A DNLOAD or UPLOAD in a state that does not allow it, a DNLOAD longer than
    `wTransferSize`, or a DNLOAD whose data stage is shorter than its `wLength`, stalls and
    enters `dfuERROR` with `errSTALLEDPKT`. TinyUSB stalls such a DNLOAD without changing state
    and serves an UPLOAD in any state.
  - CLRSTATUS outside `dfuERROR` and ABORT inside it stall; TinyUSB accepts both in any state.
  - SET_INTERFACE does not reset the DFU state; TinyUSB's does.
- **DFU upload.** UPLOAD streams the region from its start and ignores `wValue`; the C++
  bootloader reads at block number × length on every request. Alt 1 uploads the 8 KB data flash;
  the C++ bootloader returns the application slot on either alt setting.
- **USB standard requests.** SET_CONFIGURATION with a value of 2 or more, SET_INTERFACE with an
  alt setting of 2 or more, and SET_FEATURE / CLEAR_FEATURE (remote wakeup, endpoint halt)
  stall; TinyUSB accepts them.
- **When a DFU download gives flash up.** Here also at a USB bus reset and when VBUS goes; the
  C++ bootloader's stack reports neither, so it releases at the next enumeration or after its
  20 s timeout. When the 20 s timeout fires here, a control transfer in flight at that moment is
  cut off, and the host's next SETUP starts a new one.
- **Residual chip state at the jump.** The ICU `IELSR0`–`IELSR3` links and the stack-monitor
  registers, as listed under
  [One application image for both bootloaders](#one-application-image-for-both-bootloaders).

## Repo layout

```
crates/
  boot-logic/       pure logic (no_std, zero HAL/PAC/executor deps, host-testable):
                     memory map, CRC32, image metadata, CAN Update Protocol v1 engine,
                     USB DFU device logic, DFU config and unit-serial-record parsing
  ra4m1-embassy/     shared chip runtime: clock bring-up, custom embassy-time driver
                     (GPT320), VBTBKR backup-register access, PFS pin-function writes,
                     and the RA4M1 USBFS embassy-usb-driver (`usb` feature)
  ra4m1-hal/         from-scratch MIT/Apache application HAL (M3): GPIO, clocks,
                     GPT/PWM, UART, SPI, I2C, ADC, DAC — embedded-hal 1.0 + async;
                     examples/ per peripheral; bootloader never depends on it
bootloader/          the bootloader binary crate: boot decision, drivers (flash-LP,
                     CAN0, USB rail, USBFS), tasks (can_update, usb_dfu, led)
demo-app/            Embassy app linked at 0x4000: USB-CDC serial (virtual COM port) +
                     RTT heartbeat, used to exercise the DFU/CAN update path
renode/              Renode emulation harness (M2.5, done): custom C# peripheral
                     models + 4 Robot suites (smoke/analog/serial/bootloader),
                     15 cases green on Renode v1.16.1
scripts/             build-out.sh / build-out.ps1 — export .elf/.bin/.hex into out/
docs/
  plan.md                        implementation plan — locked decisions, milestones
  plan-m2.5-renode.md            M2.5 Renode emulation plan
  plan-m3-hal.md                 M3 application-HAL plan
  research/          behavior spec, ecosystem findings, PAC-coverage audit
  bench/             on-hardware bench checklists (m0-spikes.md)
  README.md          docs index
```

## Build & flash

Toolchain is pinned via [`rust-toolchain.toml`](rust-toolchain.toml) (stable, with the
`thumbv7em-none-eabihf` target and `llvm-tools`); `rustup show` picks it up automatically.

The bootloader takes `ra4m1-embassy` from the private GitHub repo
`Embedded-Embassy/ra4m1-embassy` as a git dependency pinned by `rev` (v1.3.2) in
[`bootloader/Cargo.toml`](bootloader/Cargo.toml) (the in-tree `crates/ra4m1-embassy` is a separate,
older copy that serves `demo-app` and `ra4m1-hal`). Cargo fetches it with the git CLI over SSH
(`git-fetch-with-cli` in [`.cargo/config.toml`](.cargo/config.toml)), so a build needs read
access to that repo through the `github-XiaoKChen` host alias in `~/.ssh/config`.

```sh
# Build the bootloader (lean) on its own, then everything else. A single
# workspace-wide build fails to link the lean bootloader: cargo unifies features,
# so demo-app's defmt-enabled embassy deps would pull in defmt without a logger.
cargo build --release -p bootloader
cargo build --release --workspace --exclude boot-logic --exclude bootloader

# Host tests for the pure-logic crate (target triple can't run the test harness — see
# .cargo/config.toml for why the explicit --target is required)
cargo test -p boot-logic --target "$(rustc -vV | sed -n 's/host: //p')"

# Build, flash, and stream defmt-RTT logs in one command (probe-rs runner, chip R7FA4M1AB).
# Debug flavor: bring-up only, it does not fit the 16 KB region (see the flavors below).
cargo run --release -p bootloader --features defmt
```

Any CMSIS-DAP/SWD probe works with the `probe-rs` runner above. The M1 hardware smoke test used
an ESP-Prog-2 running custom `esp-usb-bridge` firmware (CMSIS-DAP over SWD) as a low-cost probe.
The runner flashes through the custom target [`targets/ra4m1.yaml`](targets/ra4m1.yaml), which
carries the official Renesas flash algorithm; probe-rs's built-in RA4M1 target corrupts the OFS
option bytes.

### Build flavors: lean (default) vs debug (`defmt`)

`defmt` is an optional bootloader feature, **off by default**. The debug flavor adds diagnostic
logging and no longer fits the bootloader region, so it is a bench build that neither boots an
application nor completes an update:

| Flavor | Command | `bootloader.bin` | Logging | Panic |
|--------|---------|------------------|---------|-------|
| **Lean** (shipped) | `cargo build --release -p bootloader` | **15,236 B** | none: defmt is absent from the graph | reset (`SCB::sys_reset`) |
| **Debug** (bring-up only) | `cargo build --release -p bootloader --features defmt` | 22,752 B, larger than the 16 KB region | `defmt` over RTT | `panic-probe` (log, then reset) |

Both sizes are for Rust 1.100.1. Rust 1.100.0 gives the same lean image and a 22,708 B debug
image.

Only the lean build fits the 16,384 B (`0x4000`) bootloader region, and only it is size-gated (CI
and `scripts/build-out.*`). The debug image links into `0x0000`–`0x7FFF`, over the start of the
application slot. It never boots an application: its boot decision does not read the slot,
because its own code lies at `0x4000`, and always parks. Its flash driver refuses to erase or
program below `0x8000`, so an update is refused at its first erase there instead of erasing the
code that performs it. Use it to bring the bootloader up over SWD and to watch the paths that
stop short of an update, never as a release image. The
`-Tdefmt.x` link argument is emitted from each binary's `build.rs`, not `.cargo/config.toml`,
because `defmt.x` only exists when the `defmt` crate is in the graph. The bootloader emits it
only under its `defmt` feature, and `demo-app` (always defmt) emits it unconditionally.

An earlier lean build (the `embassy-usb` DFU stack on the 32 KB / `0x8000` map, before issue #51)
was flashed on silicon (UNO R4 Minima via an ESP-Prog SWD probe and pyOCD). It booted a valid
application, served a USB-DFU download, and re-entered DFU on a double-tap reset. The current
lean image was flashed on 2026-12-07: it booted an application and served a DFU upload and
download. A CAN update and the physical double-tap have not run on it; see
[Status](#status).

## Emulation (Renode) — run the suites

The M2.5 harness in [`renode/`](renode/) boots the real `ra4m1-hal` example ELFs and the bootloader
ELF in the [Renode](https://github.com/renode/renode) emulator — **no hardware needed** — and proves
the drivers, the boot flow, and the CAN/flash protocols work against register-level models. It's a
test-time tool only; Renode is never linked into firmware. **15 cases across 4 suites**
(`smoke`/`analog`/`serial`/`bootloader`) pass on the pinned Renode **v1.16.1**. Full details, and the
Windows/WSL local-run recipe, are in [`renode/README.md`](renode/README.md).

**Prerequisites:** Renode **v1.16.1** (pinned). `renode-test` needs `robotframework` + `psutil` on
its Python. The custom C# models compile at runtime — no Renode rebuild.

```sh
# 1. Build the ELFs the suites boot
cargo build --release --target thumbv7em-none-eabihf -p ra4m1-hal --examples
cargo build --release --target thumbv7em-none-eabihf -p bootloader   # lean: flash/CAN/VBTBKR cases
cargo build --release --target thumbv7em-none-eabihf -p bootloader --features defmt \
  --target-dir target/defmt                                          # debug: the RTT log-line case

# 2. Automated pass/fail (all four Robot suites)
<renode-install>/renode-test renode/smoke.robot renode/analog.robot renode/serial.robot renode/bootloader.robot
#   → all 15 cases ... status OK
```

> **Path caveat:** Renode's monitor can't tokenize paths with spaces/parentheses, so `renode-test`
> won't run from a checkout under a path like `…/Work ( Normal Corporation )/…`. Run it from a
> space-free path (or in CI, which uses a clean checkout). The suites themselves are path-clean —
> see [`renode/README.md`](renode/README.md) for the exact copy-out steps.

The smoke suite asserts behaviours that **fail** on Renode's stock GPT model and **pass** with the
custom `Ra4m1Gpt320` model (a negative control), so a green run is meaningful. Renode validates
driver *logic* only — see the honesty boundaries in [`renode/README.md`](renode/README.md).

## CI

`.github/workflows/ci.yml` runs on pushes to `version/embassy/ra4m1`, on pull requests that target
it, on **`embassy-ra4m1-v*` tag pushes (releases)** and on manual `workflow_dispatch`:

- every job that runs cargo first wires the `DEPLOY_KEY_RA4M1_EMBASSY` deploy key so cargo can
  fetch the private `ra4m1-embassy` git dependency (a pull request from a fork gets no secrets, so
  its run fails at this step)
- `cargo fmt --all -- --check`
- `cargo clippy -- -D warnings` (firmware members on the target triple, the bootloader again with
  `--features defmt`, `boot-logic` on the host)
- `cargo test -p boot-logic` (host)
- `cargo build --release` for `thumbv7em-none-eabihf`, then a hard **16,384 B** size gate on the
  lean `bootloader.bin` (the job fails above it) and a byte-check of the OFS0/OFS1/Security-MPU
  option bytes against the stock dump (brick-risk region — any mismatch fails the build)
- a **`renode` job** (`needs: firmware-build`) that runs the four Robot suites in the pinned
  `antmicro/renode:1.16.1` container — the hardware-free integration gate (see
  [`renode/README.md`](renode/README.md))
- Build artifacts (`.bin`/`.elf`/`.hex`) are uploaded

Pushing an `embassy-ra4m1-v*` tag additionally publishes a GitHub Release with those artifacts and
auto-generated notes, once every job above has passed. The tags carry a variant prefix because other branches of this repo release
other bootloaders; the release is titled after this branch: `embassy-ra4m1-v0.1.0-alpha.2` →
`embassy/ra4m1 v0.1.0-alpha.2` (the repo-wide `<lang>/<target> vX.Y.Z` naming), and a `-alpha`/`-beta`/`-rc` suffix marks the release as a pre-release. To cut one:

```sh
git tag embassy-ra4m1-v0.1.0-alpha.2
git push origin embassy-ra4m1-v0.1.0-alpha.2
```

`v0.1.0-alpha.1` was cut before this scheme and used the old plain `v*` tag.

## Further reading

- [`docs/plan.md`](docs/plan.md) — the implementation plan: locked architectural decisions,
  stack choices, workspace layout, concurrency architecture, and the milestone/unit breakdown.
  Its 32 KB / `0x8000` memory map was superseded by issue #51.
- [`docs/plan-m2.5-renode.md`](docs/plan-m2.5-renode.md) — plan for M2.5, hardware-free
  validation of the release ELFs in the Renode emulator.
- [`docs/plan-m3-hal.md`](docs/plan-m3-hal.md) — plan for M3, a from-scratch MIT/Apache-2.0
  RA4M1 HAL for applications (not the bootloader), replacing the LGPL community options.
- [`docs/research/ra4m1-pac-coverage.md`](docs/research/ra4m1-pac-coverage.md) — the PAC-coverage
  audit (spike S-B): which RA4M1 peripheral blocks the `ra4m1` PAC exposes (all typed).
- [`renode/README.md`](renode/README.md) — the Renode emulation harness: the custom GPT model, the
  smoke test, and how to run it.
- [`docs/research/master-feature-spec.md`](docs/research/master-feature-spec.md) — the
  implementation-independent behavior spec (what the C bootloader does, and every hardware
  constant it relies on).
- [`docs/research/embassy-ra4m1-ecosystem.md`](docs/research/embassy-ra4m1-ecosystem.md) —
  ecosystem findings (PAC choice, prior art, Embassy crate versions).
- [`docs/bench/m0-spikes.md`](docs/bench/m0-spikes.md) — on-hardware bench checklist for the M0
  bring-up spikes.
