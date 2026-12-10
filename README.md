# Arduino UNO R4 Minima — CAN + DFU Bootloader

A fork of Arduino's stock TinyUSB **USB DFU** bootloader for the UNO R4 Minima
(Renesas **RA4M1**, Cortex-M4F), extended with six added features while keeping
the stock USB-DFU upload workflow, USB PID, and memory map unchanged:

1. **Flash-over-CAN** — program an application `.bin` over classic CAN 2.0B on
   **D4 (CTX0) / D5 (CRX0)**, using a small polled CAN0 driver and a windowed,
   CRC32-checked update protocol (**CAN Update Protocol v1**).
2. **Flash-time-configurable USB DFU names** — the DFU manufacturer/product
   strings are read at boot from a config block in data flash (written by the
   ESP-Prog-2 flasher), falling back to the compiled defaults when unset.
3. **Per-device CAN IDs** — each board's bootloader can be assigned its own CAN
   update ID pair (in that same config block), so multiple boards can sit in
   bootloader mode on one bus simultaneously and be addressed individually.
   Unprovisioned boards default to `0x79E` (host→boot) / `0x79F` (boot→host).
   Config reads are guarded fail-safe: if data flash isn't readable (e.g.
   after a software reset leaves the FACI in a bad state), the board still
   parks and serves CAN on the default IDs rather than faulting.
4. **Recovery from an interrupted flash** — if a CAN or USB DFU update stops
   partway (cable pulled, host crash, power loss), the board comes up parked
   in the bootloader with USB DFU and CAN both running, instead of booting
   the half-written image or hanging. An "update in progress" marker is
   written before the old image is erased, the app's first 8 bytes (stack
   pointer + reset vector) stay erased until the image is committed, and CAN
   update mode resets after 20 s without an update frame (before ERASE the
   old app boots again). Bench-tested on the ODU Superheat (PRs #33, #41).
5. **Checked USB DFU** — DFU downloads run as a checked session: blocks must
   arrive in order (64 bytes each, except the last), every erase and write is
   read back, and the image record is written only if the CRC of what was
   received matches flash. Anything else ends the download with a DFU error
   status and leaves the board parked. USB DFU and CAN never write flash at
   the same time.
6. **Unit serial** — each board can carry a serial text such as `A7-000-IDU`
   in a record of its own in data flash (written by the ESP-Prog-2 flasher,
   `0x100` above the config block). The bootloader reports it as the USB DFU
   serial-number string and over CAN (the `SERIAL` query, `0x0B`), and the
   application can read the same record. A board without one reports its
   chip ID over USB, as before. Bench-tested over USB on the ODU Air Sensor
   (PR #60): the serial with a record, the chip ID without one. The CAN
   query has not run on a real bus yet.

> Full project map: **[PROJECT.md](PROJECT.md)**. Build & flash guide:
> **[docs/build.md](docs/build.md)**. Design/decision record:
> **[docs/research/r4-minima-can-bootloader.md](docs/research/r4-minima-can-bootloader.md)**.

---

## Hardware / Peripherals

- **MCU / board:** Renesas RA4M1 (R7FA4M1AB) on the Arduino UNO R4 Minima, 5 V logic.
- **CAN:** the RA4M1's single classic **CAN0** channel — **D4 = P103 = CTX0**,
  **D5 = P102 = CRX0**. The board has **no on-board transceiver**: an external
  **5 V** CAN transceiver (TJA1050 / MCP2551 / MCP2562 / TCAN332) is required,
  with 120 Ω termination at both bus ends.
- **Transceiver power (custom boards):** CAN update mode switches on the
  RA4M1's internal **USB regulator (`USBMC.VDCEN`)** at entry, because custom
  boards may power the transceiver/level-shifter path from the USB `VUSB`
  rail. Without this, a board entering CAN mode via the app handoff (where
  USB is never initialized) sits deaf on the bus — operate mode, TEC frozen
  at 0, no bus-idle ever seen. Harmless on boards that don't use that rail.
- **Bus:** classic CAN 2.0B, 11-bit IDs, **250 kbit/s** (500 k also supported).
  The CAN clock comes from the on-chip HOCO oscillator; the bit timing (16 tq,
  75 % sample point, SJW 4 tq) tolerates about 0.98 % clock error per node.
- **Status LED (D13 / P111):** blinks while the board is parked in the
  bootloader: every 250 ms with no USB host (the usual state on a CAN-only
  node), 1 s when USB is mounted, 2.5 s when suspended. It is a plain GPIO
  blink, not the stock bootloader's fade (that saves ~680 B of the 16 KB
  region). The CAN-only update mode does not drive the LED.

## CAN Update Protocol v1

Two fixed CAN IDs per device (default `0x79E` host→boot / `0x79F` boot→host, or
the per-device pair from the config block). 8-byte frames:

```
HELLO → SIZE → ERASE → DATA windows → VERIFY → GO
```

Each 2 KB flash block is one ACK-paced DATA window (342 frames); the image is
CRC32-validated (IEEE/zlib) and a metadata block is written last so power loss
never bricks the device: an update interrupted after `ERASE` leaves the board
parked in DFU + CAN (see feature 4 and `docs/build.md`). `INFO (0x07)` returns the board's product name so a
parked board can be identified over CAN.

The bootloader answers only protocol frames: on its command ID, DLC 8, command
byte `0x01`–`0x07` and `0xFF` in every unused byte (DATA only during a
transfer). Other traffic on that ID, such as the app protocol's polls when a
board's update ID equals its app request ID, gets no reply and does not keep
CAN update mode alive. A lost ACK is handled by re-ACKing an exact repeat of
SIZE, ERASE, VERIFY or the final DATA window. The pure-logic engine
(`src/boot/can_update.c`) is host-tested; `tools/can-flash/` is the host side.

## Build & Flash

Built by compiling the pure-logic `src/boot/` core into the vendored
`arduino-renesas-bootloader` fork (behind the `CAN_LOADER` and `DFU_CUSTOM_NAME`
Makefile flags). See **[docs/build.md](docs/build.md)** for the exact toolchain
(gcc 14.2.1 xPack, GNU Make + POSIX sh, the space-free-path `subst`), the size
gate, and the flashing/unbrick procedures (rfp-cli ROM boot mode, pyOCD/SWD).

```sh
# Firmware (from the vendored fork, via CMake wrapper or direct Make — see docs/build.md)
cmake --build build-host --target bootloader

# Host tests (pure-logic core: crc32, image_validate, can_update, dfu_config)
cmake -S tests -B build-host && cmake --build build-host && ctest --test-dir build-host --output-on-failure

# Flash the built bootloader to a board (SWD)
pyocd flash -e chip -a 0x0 -t r7fa4m1ab vendor/arduino-renesas-bootloader/_build/uno_r4/arduino-renesas-bootloader.hex
```

Language standards: **C11** (firmware), C++17 reserved for Arduino-framework
targets. CPU flags: `-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb`.

## Flashing an application over CAN

Host tool: `tools/can-flash/can_flash.py` (uv-runnable; TUI on bare invocation,
CLI with flags). Requires an external 5 V transceiver on D4/D5.

```sh
# Interactive TUI
uv run tools/can-flash/can_flash.py

# Headless: reboot a running app into the bootloader, then flash
uv run tools/can-flash/can_flash.py firmware.bin --interface socketcan --channel can0 --enter-bootloader

# Discover all boards parked in the bootloader (per-device IDs)
uv run tools/can-flash/can_flash.py --scan
```

A device enters CAN update mode when the application writes the magic
`0xB007CAFE` to `VBTBKR[4]` and resets (or when no valid app is present). The
full no-touch cycle — `--enter-bootloader` → INFO discovery on the per-device
IDs → flash → GO back into the app — is bench-verified end-to-end. The
sibling **AIRFORM-PKG `airform-tui-can-flasher`** provides the same flow as a
pure-bash Debian package for ARM/Linux hosts.

## Releases & CI

Prebuilt bootloader binaries (`.hex`/`.bin`/`.elf`) are published on the
**[Releases](https://github.com/XiaoKChen/Embedded-CAN-Bootloaders/releases)**
page — grab `bootloader-uno_r4-<version>.hex` and flash it over SWD (see above).

Builds are automated by GitHub Actions
(`.github/workflows/release.yml`, which calls `scripts/ci-build.sh`):

- **Every push / PR to `version/c-cpp/ra4m1`** builds the firmware on Linux with the pinned
  xPack **gcc 14.2.1** toolchain, fetches the `.gitignore`d CMSIS_5/FSP deps,
  and enforces the 16,384-byte size gate — the build artifacts are attached to
  the run.
- **Pushing a `c-cpp-ra4m1-v*` tag** additionally publishes a GitHub Release with the
  version-named `.hex`/`.bin`/`.elf` (the prefix is stripped, so tag
  `c-cpp-ra4m1-v1.3.0` yields `bootloader-uno_r4-v1.3.0.*`) and auto-generated
  notes. The release is titled `c-cpp/ra4m1 vX.Y.Z`: every line in this repo
  names its releases `<lang>/<target> vX.Y.Z` after its `version/<lang>/<target>`
  branch. Releases up to `v1.0.2` used the old plain `v*` tags.

The release tag is the bootloader's only version number. Do not bump the DFU
descriptor's `bcdDevice` (`usb_descriptors.c`) to match it: Arduino's Windows
DFU driver matches `VID_2341&PID_0369&Rev_0100` only, so any other value leaves
the bootloader without a driver on Windows (Device Manager code 28).

```sh
# Cut a release: tag and push — CI builds and publishes it.
git tag c-cpp-ra4m1-v1.3.0 && git push origin c-cpp-ra4m1-v1.3.0
```

The bootloader firmware has no embedded version field; "version" here is the
release tag and the artifact filenames.

## Repo Layout

```
.
├── src/boot/     pure-logic core (host-testable): memory_map, image/dfu-config
│                 validation, crc32, CAN Update Protocol v1 state machine
├── src/drivers/  polled register-level RA4M1 CAN0 driver (D4/D5)
├── tests/        Unity/CTest host tests for the pure-logic core
├── tools/        python-can host flasher (can-flash/)
├── docs/         build/flash guide, research doc, reference artifacts (stock hex, .ld)
├── scripts/      ci-build.sh — Linux dep-fetch + Make build used by CI
├── .github/      GitHub Actions build + tag-driven release workflow
├── vendor/       vendored third-party (arduino-renesas-bootloader fork, tinyusb, FSP, CMSIS_5)
└── CMakeLists.txt  root wrapper: `bootloader` target (wraps Make) + host tests
```

## Dependencies

Vendored under `vendor/` (no external package manager): the
`arduino-renesas-bootloader` fork (where `src/` is integrated), tinyusb 0.17.0,
Renesas FSP, ARM CMSIS_5, and standalone RA4M1 device headers. CMSIS_5 and FSP
are `.gitignore`d and fetched per `docs/build.md`. The host flasher depends on
`python-can`, `can-isotp`, and `textual` (see `tools/can-flash/requirements.txt`).
