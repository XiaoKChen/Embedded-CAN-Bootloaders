# Building & Flashing the UNO R4 Minima DFU+CAN Bootloader

The bootloader is the stock Arduino UNO R4 bootloader (USB DFU, TinyUSB)
forked in-tree with one added feature: flash-over-CAN on D4/D5, per
`docs/research/r4-minima-can-bootloader.md`. USB DFU behavior, USB PID and
the memory map are unchanged; the Arduino IDE upload workflow keeps working.

## Vendored components (exact versions)

| Component | Path | Version |
|---|---|---|
| arduino-renesas-bootloader | `vendor/arduino-renesas-bootloader/` | commit `581a59d0d9aa8e9ad21a43d62ea6fd063bc5fe19` (upstream `main`, 2026-05-12) + this repo's CAN integration (edits to `src/main.c`, `Makefile.minima`) |
| tinyusb | `vendor/tinyusb/` | tag `0.17.0` (`5217cee5de4cd555018da90f9f1bcc87fb1c1d3a`) with the fork's `0001-fix-arduino-bootloaders.patch` applied |
| renesas/fsp (tinyusb dep) | `vendor/tinyusb/hw/mcu/renesas/fsp/` | `d52e5a6a59b7c638da860c2bb309b6e78e752ff8` (pin from tinyusb `tools/get_deps.py`) |
| ARM CMSIS_5 (tinyusb dep) | `vendor/tinyusb/lib/CMSIS_5/` | `20285262657d1b482d132d20d755c8c330d55c1f` (same pin source) |
| RA4M1 device headers | `vendor/ra4m1-headers/` | self-contained set used ONLY by `src/drivers/can_polled.c` (one device-header source per translation unit) |

> **After cloning this repo you MUST fetch the tinyusb deps before building.**
> `vendor/tinyusb/lib/CMSIS_5/` and `vendor/tinyusb/hw/mcu/renesas/fsp/` are
> `.gitignore`d (they are ~280 MB of mostly-unused upstream source). The
> patched tinyusb core *is* committed; only the two deps need restoring:

```sh
cd vendor/tinyusb
# deps (equivalent to `python3 tools/get_deps.py ra`):
git -C hw/mcu/renesas/fsp init && git -C hw/mcu/renesas/fsp fetch --depth 1 \
    https://github.com/renesas/fsp.git d52e5a6a59b7c638da860c2bb309b6e78e752ff8 \
    && git -C hw/mcu/renesas/fsp checkout FETCH_HEAD
git -C lib/CMSIS_5 init && git -C lib/CMSIS_5 fetch --depth 1 \
    https://github.com/ARM-software/CMSIS_5.git 20285262657d1b482d132d20d755c8c330d55c1f \
    && git -C lib/CMSIS_5 checkout FETCH_HEAD
```

To re-vendor tinyusb itself from scratch (only needed if the committed core is
lost):

```sh
cd vendor
git clone --depth 1 --branch 0.17.0 https://github.com/hathach/tinyusb
cd tinyusb
patch -p1 < ../arduino-renesas-bootloader/0001-fix-arduino-bootloaders.patch
# then run the two dep-fetch commands above.
```

## Prerequisites

- **Cross toolchain:** GNU Arm Embedded **gcc 14.2.1** (xPack build). Download
  and extract to a **short path** (a deeply nested path makes gcc fail with
  `cannot execute 'cc1': CreateProcess: No such file or directory` on Windows):

  <https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/tag/v14.2.1-1.1>
  (`xpack-arm-none-eabi-gcc-14.2.1-1.1-win32-x64.zip`), e.g. to
  `C:\tools\gcc14\`. Point the build at it with `CROSS_COMPILE` (below), or put
  its `bin\` on `PATH`.

  The older Arduino-bundled gcc 7.2.1
  (`%LOCALAPPDATA%\Arduino15\packages\arduino\tools\arm-none-eabi-gcc\7-2017q4\bin`)
  still builds, but produces a ~648 B larger image and needs the
  `CFLAGS_SKIP` workaround noted below. Prefer gcc 14.
- **GNU make + POSIX sh** (the tinyusb build system is Make/sh based). On
  Windows, the xPack *windows-build-tools* bundle provides both
  (`make.exe`, busybox `sh.exe`):
  <https://github.com/xpack-dev-tools/windows-build-tools-xpack/releases>
- **A space-free checkout path.** GNU make cannot handle paths with spaces.
  If the repo lives at a spaced path (as here), map a drive letter:

  ```sh
  subst B: "C:\Users\XiaokangChen\Documents\Programming\Work ( Normal Corporation )\Arduino-Bootloader"
  ```

  and build from `B:\`. (Alternative: WSL with a Linux arm-none-eabi
  toolchain and a `~/arduino-bootloader` symlink — not the path used here.)

## Build (direct Make)

From Git Bash:

```sh
export PATH="/path/to/xpack-windows-build-tools/bin:$PATH"

cd /b/vendor/arduino-renesas-bootloader
make -f Makefile.minima BOARD=uno_r4 \
     TOP=../tinyusb CURRENT_PATH=. CMDEXE= \
     CROSS_COMPILE="C:/tools/gcc14/bin/arm-none-eabi-" \
     BOOTLOADER_SHELL="/path/to/xpack-windows-build-tools/bin/sh.exe" \
     -j8
```

Windows-specific arguments, all no-ops on a Linux host (where plain
`TINYUSB_ROOT=... make -f Makefile.minima` works):

- `CROSS_COMPILE=<abs path>/arm-none-eabi-` — selects the gcc 14 toolchain
  without putting it on `PATH`. Use a **short** install path (see
  Prerequisites re: the `cc1 CreateProcess` failure). Omit if the toolchain's
  `bin\` is already on `PATH`.
- `TOP=../tinyusb CURRENT_PATH=.` — keeps every path relative; absolute
  Windows paths ("`B:`") contain a colon, which breaks make target names.
- `CMDEXE=` + `BOOTLOADER_SHELL=<abs path to sh.exe>` — tinyusb's `make.mk`
  latches `SHELL := cmd.exe` when `PATH` contains a semicolon; the
  escaped-space `-D` defines require a POSIX sh. The path must be absolute,
  space-free, and set via `BOOTLOADER_SHELL` (a makefile-level assignment —
  GNU make on Windows ignores a command-line `SHELL` once cmd.exe is latched).
- `CFLAGS_SKIP="-Wcast-function-type"` — **gcc 7.x only** (it does not know
  this warning flag, which tinyusb adds for gcc >= 8). Do **not** pass it with
  gcc 14. The CMake wrapper passes it only when configured with
  `-DBOOTLOADER_CFLAGS_SKIP=-Wcast-function-type` (empty by default).

Artifacts land in `_build/uno_r4/`:
`arduino-renesas-bootloader.{elf,bin,hex}` + `.elf.map`.

### Size gate

The build fails if the `.bin` exceeds the 16 384-byte bootloader region
(8 × 2 KB blocks, `src/boot/memory_map.h` `BOOT_SIZE`). The link itself
fails first: the Minima's linker script `ra4m1_minima_boot.ld` (next to the
shared `ra4m1.ld`, which it includes) sets `FLASH_IMAGE_LENGTH = 0x4000`,
which bounds the FLASH region `fsp.ld` places the image in, and asserts that
this region is exactly `0x0000–0x3FFF`. The other UNO R4 Makefiles (WiFi,
Opta) link `ra4m1.ld` directly, unbounded: Opta's BOSSA + DFU bootloader
needs 32 KB. The 16 KB figure lives in three places (that value,
`BOOT_SIZE`, and the Makefile's `BOOT_REGION_LIMIT`); change them together.
Current output with gcc 14.2.1 (with the unit serial record):

```
SIZE GATE OK: 15500 / 16384 bytes
```

That leaves **884 B** of headroom. The other Makefile variants, which must
pass the same gate: `DFU_CUSTOM_NAME=0` 14 844 B, `CAN_LOADER=0` 12 516 B,
`CAN_LOADER=0 DFU_CUSTOM_NAME=0` 12 316 B, and `CAN_DIAG=1` 16 116 B (below).
Since #34 the build reclaims space it
used to waste or carry for nothing:

- **Low-flash gap:** functions marked `BOOT_LOW_FLASH`
  (`src/boot/memory_map.h`: `can_polled_init`, `can_polled_deinit`,
  `flash_lp_open_df_read_ready`, 656 B) sit between the vector table and the
  option bytes (`0x00C0–0x034F`), where the FSP linker script used to pad
  with `0xFF`. `can_polled_send` is marked too, but LTO inlines it into its
  only production caller, so it lands in ordinary `.text`; in the `CAN_DIAG`
  build it stays out of line and the gap fills to `0x03FB`. The linker script fails the link if that
  code ever reaches `0x400`; `0x043C–0x04FF` stays reserved padding.
- **No flash API table:** `g_flash` no longer points at the `r_flash_lp` API
  table, so the unused public entry points are not linked. Three unused RAM
  helpers (ID code, access window, startup-area swap, ~330 B) remain: the FSP
  marks every `.code_in_ram` function `used`.
- **GPIO LED:** the LED blinks as a plain GPIO instead of the GPT PWM fade,
  so the GPT driver is not linked.
- **No FSP version records:** `.version` is no longer `KEEP`ed.

The diagnostic build (`CAN_DIAG=1`, stage-marker CAN frames + a
self-bisecting boot staircase for CAN bring-up debugging, in
`vendor/arduino-renesas-bootloader/src/can_diag.{c,h}`) fits at 16 116 B,
268 B under the gate (it was 16 456 B and failed the gate before #34). Its
low-flash gap is full, so anything added to it lands in ordinary `.text`.
It is never shipped and
CI does not build it; unless both `CAN_LOADER=1` and `CAN_DIAG=1`,
`can_diag.c` is not compiled (and its body is guarded, since the other
boards' Makefiles compile every source in `src/`) and its hooks in
`main.c` are no-ops. For reference: the same source built with the old
gcc 7.2.1 was ~656 B larger (measured before #31), which is why gcc 14
is preferred. Arduino's shipped stock hex (gcc unknown) is a 12 424 B binary;
the CAN update path is the difference.

> **gcc 14 LTO note (Windows / xPack):** a *dirty* `_build/` left from a failed
> or interrupted link can make the xPack gcc-14 LTO plugin abort with
> `lto1.exe: internal compiler error: original not compressed with zstd`. Delete
> `_build/` and rebuild clean; the error does not reproduce from a clean tree.

The `.hex` file on disk is ~2.8× the `.bin` size (Intel HEX is ASCII text);
only the `.bin` figure is what the chip stores and what the size gate checks.

## Build (CMake wrapper)

```sh
cmake -B build-host \
      -DBOOTLOADER_SHELL=<abs path to sh.exe> \
      -DBOOTLOADER_SOURCE_DIR=B:/vendor/arduino-renesas-bootloader
cmake --build build-host --target bootloader     # firmware (wraps make)
cmake --build build-host                          # host test binaries
ctest --test-dir build-host -C Debug --output-on-failure
```

The `bootloader` target shells out to the Make build above (tinyusb is not
ported to CMake); the toolchain/make/sh must be on `PATH` when invoking it.

## Pre-flash check: option bytes (risk R4)

OFS0/OFS1 live at flash `0x400`/`0x404` (Security-MPU words follow through
`0x43F`) — inside the bootloader image. Wrong values can auto-start the IWDT
or lock the part. Before first flash, confirm bytes `0x400–0x43F` of the
built image match the stock bootloader (`docs/reference/dfu_minima.hex`):

```sh
od -A x -t x1 -j 0x400 -N 0x40 _build/uno_r4/arduino-renesas-bootloader.bin
```

Expected (verified identical to stock hex records `:10040000`–`:10043000`):

```
000400 ff ff ff ff df ce ff ff fc ff ff 00 ff ff ff 00
000410 fc ff ff 00 ff ff ff 00 fc ff ff 00 ff ff ff 00
000420 fc ff 0f 20 ff ff 0f 20 fc ff 7f 40 ff ff 7f 40
000430 fc ff 0d 40 ff ff 0d 40 ff ff ff ff ff ff ff ff
```

(OFS0 = `0xFFFFFFFF` — IWDT/WDT auto-start disabled; OFS1 = `0xFFFFCEDF`.)
These come from the fork's linker sections — do not edit them.

## Flashing

Replacing the bootloader is the only risky flash operation; the RA4M1's
mask-ROM boot and SWD always recover it (unbrickable at chip level as long
as the ID code stays `0xFF`, which this build keeps).

1. **ROM boot mode + rfp-cli (no probe needed):** short the **BOOT pad to
   GND**, reset/replug USB → "Renesas RA USB Boot" (USB CDC) enumerates.
   ```
   rfp-cli -device ra -port COMx -p _build/uno_r4/arduino-renesas-bootloader.hex
   ```
   Keep BOOT–GND shorted until programming starts.
2. **SWD + pyOCD** (CMSIS-DAP or J-Link on the SWD pads):
   ```
   pyocd flash -e sector -a 0x0 -t r7fa4m1ab _build/uno_r4/arduino-renesas-bootloader.hex
   ```
3. Stock USB DFU **cannot** replace the bootloader (its descriptor marks
   `0x0000–0x3FFF` read-only) — use 1 or 2.

### Flashing an application over SWD

An application flashed over SWD carries no metadata record. After **any**
DFU or CAN update the last flash block (`0x3F800`, the metadata record and
the update-in-progress marker) still holds that update's record; a sector
erase of the new image's range does not touch it, so the stale record no
longer matches the new image and the board **parks in the bootloader**
instead of booting it. Erase that block as well, so the stock SP-word check
decides (see the boot decision below):

```
pyocd erase -t r7fa4m1ab --sector 0x3F800
pyocd flash -e sector -t r7fa4m1ab <app>.hex
```

A chip erase also works (it erases the bootloader too; reflash it first).
Flashing the application over DFU or CAN instead writes a fresh record.

### Unbrick / restore factory bootloader

```
pyocd flash -e sector -a 0x0 -t r7fa4m1ab docs/reference/dfu_minima.hex
```

or the same hex via `rfp-cli` in ROM boot mode (path 1).

## CAN update path (what got integrated)

- Boot decision (`vendor/arduino-renesas-bootloader/src/main.c`, `CAN_LOADER`):
  1. `VBTBKR[0]` double-tap magic → USB DFU mode (stock, unchanged).
  2. `VBTBKR[4]` = `CAN_UPDATE_MAGIC` (`0xB007CAFE`, written by the app,
     PRC1-unlocked) → cleared → CAN-only update mode at 250 kbit/s on
     D4 (CTX0/P103) / D5 (CRX0/P102). External 5 V CAN transceiver required.
     **Idle timeout:** after `CAN_UPDATE_IDLE_TIMEOUT_MS` (20 s,
     `src/boot/boot_config.h`) with no accepted update-protocol frame on the
     command ID, the board resets. Accepted means DLC 8, command byte
     `0x01`–`0x07` or `0x0B` and `0xFF` in every unused byte
     (`can_update_accepts_frame`, `src/boot/can_update.h`), with two
     exceptions: INFO is answered in any phase but counts only once HELLO
     has started a session, and SERIAL never counts, in any phase. A host
     that only scans, or keeps asking for serials, cannot hold the board
     either. Other traffic on that ID
     gets no reply and does not count: a provisioned board's boot
     command ID equals its app request ID, so the master's periodic app polls
     (ISO-TP) also arrive there and would otherwise hold a stranded board in
     CAN-only mode. The `0xFF` padding is what tells the two apart, so the
     app protocol on that ID must not pad with `0xFF`: `{0x01, x, 0xFF ×6}`
     is a HELLO for any `x` (byte 1 is the version, not padding). The timer
     restarts after each handled frame; 20 s is
     above the hosts' ~8 s worst-case retry gap, and strictly above a
     host's ERASE retry (15 s ERASE timeout plus its retry gap, counted
     from its send), so that retry still lands before it. If the session
     never reached ERASE, the old app boots again. Once ERASE has started, the
     update-in-progress marker parks the board in DFU + CAN. The parked
     DFU + CAN loop itself never resets on idle (it only ends a stalled
     session's flash ownership, see below). If the CAN driver reports a failed
     bus-off recovery, CAN update mode resets the same way; the parked loop
     retries the CAN bring-up once per second.
  3. App validation (`boot_decide`, `src/boot/image_validate.h`): the CRC
     metadata record at `0x3F800` (see `src/boot/image_header.h`) is
     authoritative.
     - Valid record: the app boots.
     - Record present but the image fails any check: stay in the bootloader.
     - No valid record but the **update-in-progress marker** (8 bytes at
       `0x3F810`) present: an interrupted CAN or DFU update, so stay in the
       bootloader.
     - Neither record nor marker (an image flashed over SWD with the
       metadata block erased, see *Flashing an application over SWD*): the
       stock initial-SP check decides.
     - The record's checks include an 8-byte-aligned initial SP inside SRAM
       and an entry point inside the image's own bytes.

     Staying in the bootloader always means **both** DFU and CAN are alive.
- Protocol: `src/boot/can_update.h` (HELLO/SIZE/ERASE/DATA/VERIFY/GO; host tool
  in `tools/can-flash/`). Since #40:
  - frames that are not accepted protocol frames (see the idle timeout
    above), including the `0x79` reply marker, get no reply;
  - an exact repeat of the previous SIZE, ERASE (before any DATA) or VERIFY
    is ACKed again without redoing it, so a lost ACK no longer ends a
    session;
  - SIZE below 8 bytes NAKs `0x04`; VERIFY also checks the SP and entry
    words before it writes the record (NAK `0x03` otherwise);
  - a DATA or VERIFY flash failure (NAK `0x02`) ends the session: the host
    must restart from HELLO;
  - CAN and USB DFU never write flash at the same time: SIZE, ERASE, DATA
    and VERIFY NAK `0x05` while a DFU download is in progress, and a DFU
    download fails to start while a CAN session is past SIZE. A reset releases both; a stalled
    CAN session is also released by a new HELLO, a stalled DFU download by
    a new download, an abort, a USB unplug, or the next USB enumeration
    (tinyusb 0.17 reports no unmount on a bus reset, so a killed `dfu-util`
    with the cable still in is released when the host enumerates the
    board again). Either one is also released after
    `CAN_UPDATE_IDLE_TIMEOUT_MS` (20 s) without an accepted CAN frame or
    DFU block (a SERIAL query is not one: it never extends a session's
    hold on flash); nothing is erased then, the session just ends (CAN:
    back to IDLE, restart from HELLO) and the marker keeps the board parked.
- **Per-device CAN IDs.** The command/reply IDs default to `0x79E`/`0x79F` but
  are overridable per board so several parked boards can share one bus, each
  addressed individually. The effective IDs are read at CAN bring-up from the
  DFU config block (`dfu_config_can_ids`, `DFU_CONFIG_ADDR`): the host→boot ID
  becomes the driver's RX acceptance filter and the engine's match ID; every
  reply/INFO frame is transmitted on the boot→host ID. A command ID equal to
  the reply ID falls back to both defaults (the board would hear its own
  replies).
  - The config block now has two on-disk versions; the bootloader accepts both:
    - **v1** (version byte 1, 76 B, crc32 over `0x00..0x47`) — names only, no
      ID fields → default IDs. Unchanged; existing boards keep working.
    - **v2** (version byte 2, 80 B, crc32 over `0x00..0x4B`) — same name fields,
      plus `0x48` u16 `boot_cmd_id` (host→boot) and `0x4A` u16 `boot_reply_id`
      (boot→host), both 11-bit little-endian; crc32 at `0x4C`.
  - Fallback to `0x79E`/`0x79F` when the block is absent/invalid, is v1, or an
    ID field is not a valid 11-bit value (`0x000..0x7FF`; `0xFFFF`/out-of-range
    = unset), applied per ID field. A `DFU_CUSTOM_NAME=0` build has no config
    parser and always uses the defaults. The IDs are written by the ESP-Prog-2
    flasher when it provisions a v2 block.
  - **Data-flash read readiness (fail-safe).** Entering via the app's
    `NVIC_SystemReset()` (unlike a pin reset) can leave the data-flash/FACI
    state such that `R_FLASH_LP_Open` fails or skips the `DFLCTL.DFLEN`
    enable+settle. The bootloader checks the open/reset results and
    unconditionally re-asserts `DFLCTL.DFLEN` (+6 µs settle) before any read
    of the last data-flash block (the config block and the unit serial
    record); if data flash is still unreadable, no read is attempted and the
    board parks with the default IDs, an empty INFO name and no unit serial
    instead of faulting. A failed flash erase or program (CAN or DFU update)
    closes the gate again until the next reset, because it may leave the
    flash controller in P/E mode; INFO and the USB name strings then use the
    defaults. The unit serial does not change: it is read once, when the
    gate is first established at startup, into RAM (see
    [Unit serial record](#unit-serial-record)), so SERIAL and the USB serial
    string keep reporting it.
    (Previously this path could hard-fault into a CPU lockup —
    a board silent on every CAN ID after `/enter_bootloader`.)
  - **Transceiver rail power-up (board dependency).** CAN update mode enables
    the USBFS module, USB clock, and the internal USB regulator
    (`USBMC.VDCEN`, +5 ms soak) before CAN bring-up. Root cause found via a
    hardware bisect (`CAN_DIAG` staircase): custom boards can power the CAN
    transceiver/level-shifter path from the USB rail, and without VDCEN the
    controller reaches operate mode but never sees bus-idle (TEC stays 0) —
    a deaf, mute board. The USB-DFU path always initialized USB, which is why
    double-tap entry always worked. No USB stack is brought up — power only.
- **INFO (CMD `0x07`)** — identify a board parked in the bootloader (no valid
  app, or explicitly in CAN update mode). Unlike the update commands it is
  answered by the bootloader integration layer (`main.c` CAN service), not the
  pure engine, because its reply is **5 frames**. It does not touch the update
  session state. It is answered on the device's per-device IDs (below), so a
  host can identify each parked board by name on its own ID.
  - Host -> boot on the device's cmd ID (default `0x79E`):
    `[0x07, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]`.
  - Boot -> host on the device's reply ID (default `0x79F`), exactly 5 frames
    of DLC 8, in order:
    - Frame 0 (header):
      `[0x79, 0x07, name_len, protocol_version, 0xFF, 0xFF, 0xFF, 0xFF]`
      where `name_len` = product-name length (0..32) and `protocol_version`
      is the same version HELLO reports (`0x01`).
    - Frames 1..4: the **32-byte product-name field**, 8 bytes per frame in
      order (frame 1 = bytes 0..7 ... frame 4 = bytes 24..31), ASCII,
      **0x00-padded** beyond `name_len`.
  - Name source: `dfu_config_parse` of the config block (v1 76 B or v2 80 B) at
    `DFU_CONFIG_ADDR` (`0x40101C00`, data flash — read only once the
    data-flash gate above has proven it readable; the USB name strings use
    the same gate). Unproven window, block absent/invalid, or a build without
    `DFU_CUSTOM_NAME` -> `name_len = 0` and all 32 name bytes `0x00`.
  - Host helper: `python can_flash.py --info --interface <if> --channel <ch>`
    prints the reported product name and the serial (below).
- **SERIAL (CMD `0x0B`)** — read the board's unit serial text (see
  [Unit serial record](#unit-serial-record)). Like INFO it is answered by
  the integration layer on the per-device IDs, through the same reply
  encoder (`can_update_encode_text_reply`, `src/boot/can_update.h`,
  host-tested), without touching the update session or the flash-owner
  interlock. Two rules differ from INFO, and they are the same on every
  variant of this bootloader:
  - **Silent during a transfer.** While DATA is being received (session
    phase TRANSFER, from the ERASE ACK until the last DATA window is
    programmed) SERIAL gets **no reply**: the five blocking sends would
    make the bootloader miss DATA frames. A host treats the silence as
    "serial unknown" and asks before or after the transfer. In every other
    phase it is answered.
  - **Never session activity.** Answered or not, in any phase, SERIAL does
    not restart the CAN update mode idle timeout or the flash-ownership
    timeout. Asking for serials cannot keep a board in CAN update mode or
    keep a stalled session's hold on flash alive.
  - Host -> boot: `[0x0B, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]`.
  - Boot -> host, exactly 5 frames of DLC 8, framed like INFO's reply:
    `[0x79, 0x0B, serial_len, protocol_version, 0xFF, 0xFF, 0xFF, 0xFF]`
    (`protocol_version` = `0x01`), then the **32-byte serial field** in 4
    frames, printable ASCII (`0x20`–`0x7E`), `0x00`-padded beyond
    `serial_len`.
  - The serial is the one latched at startup: a board reports the same
    serial for the whole run, also after a failed flash erase or program
    has closed the data-flash read gate.
  - `serial_len = 0` (all 32 bytes `0x00`) means no serial: record absent or
    invalid (including a serial with a byte outside printable ASCII), a
    record with `serial_len` 0, data flash unreadable at startup, or a build
    without `DFU_CUSTOM_NAME`. The reply is still sent, so a host can tell
    "no serial" from a bootloader without the command: v1.2.0 ignores `0x0B`
    (no reply), v1.1.0 and older answer with a single NAK frame
    `[0x79, 0x0B, 0x05, 0x00, 0xFF ×4]` and no field frames. A host should
    treat anything but the full 5-frame reply with `protocol_version` `0x01`
    as "serial unknown".
  - **One board per ID pair.** The four field frames carry no sequence
    number and no checksum, so a serial read over CAN is only trustworthy
    when exactly one board answers on that command/reply ID pair. Two
    boards on the same pair (two unprovisioned boards on the default
    `0x79E`/`0x79F`, for instance) interleave their frames, and the host
    can assemble a text that neither sent. `can_flash.py` rejects what it
    can detect (a non-`0x00` byte beyond `serial_len`, a byte outside
    printable ASCII) and reports the serial as unknown, but a splice of two
    equally long serials is not detectable: give each board its own ID
    pair before relying on the serial. The same holds for INFO's name.
  - The opcode is `0x0B`, not the next free one, because the ESP32 line of
    this protocol already uses `0x08` (APP_INFO), `0x09` (ENTER_UPDATER) and
    `0x0A` (EXIT_UPDATER). This bootloader does not implement those: like
    any other unknown command byte they get no reply and do not count as
    activity.
  - Every other command, and INFO's reply, are unchanged.
- **USB DFU download** (`CAN_LOADER` builds; #40). Only alt 0
  (`@CodeFlash`) accepts downloads; alt 1 (`@DataFlash`) fails with
  `errTARGET` before any flash operation, and the descriptor advertises the
  metadata block (`0x3F800`) read-only. A download must start at
  block 0 and send full-size blocks in order, only the last may be short,
  and nothing may reach `0x3F800`; otherwise it fails with `errADDRESS`.
  Full-size means the descriptor's 64 B transfer size, the only one
  accepted: `dfu-util` raises a smaller `-t` (e.g. `-t 63`) to the 64 B
  control endpoint size by itself, and a host that does send shorter blocks
  fails at its second block.
  Every erase and write is checked and read back (`errERASE` / `errWRITE`).
  At manifest the bootloader programs the buffered tail and commits only if
  the CRC32 of the image (its first 8 bytes from RAM, see the vector unit
  below, the rest read back from flash) equals the CRC32 of the bytes
  received (`errVERIFY`) and the SP/entry words are valid (`errFIRMWARE`),
  so DFU-uploaded sketches are CRC-validated on later boots too (research
  §5.2, risk R7). Any failure leaves the marker: the board
  parks until an update completes. The flash driver stays open after a
  manifest, so a CAN or DFU update can follow without a reset. Uploads
  (`dfu-util -U`) stop at the end of the app slot.
- **Update-in-progress marker.** Both update paths put the marker
  (`IMAGE_PENDING_MAGIC` + its complement, its own 8-byte write unit at
  offset `0x10`) in place *before* the first app-slot erase: CAN in `ERASE`,
  USB DFU on download block 0. What that takes is decided by
  `update_start_plan` (`src/boot/image_validate.h`, host-tested):
  - Marker already set and record area blank (a retry after an interrupted
    update): nothing is erased, the marker stays.
  - Slot bootable now (valid record, or no record and a stock-valid SP
    word): erase the metadata block, program the marker.
  - Slot not bootable (a record that fails a check, a torn record, an erased
    slot): erase the app's first block at `0x4000` first and confirm its
    first word reads `0xFFFFFFFF`, then as above.

  The record at offset 0 is programmed last, into the same block without a
  second erase: CAN in `VERIFY`, DFU at manifest.
- **Deferred vector unit.** Both update paths program the app's first block
  from offset 8 and keep its first 8 bytes (initial SP + reset vector) in
  RAM. They are programmed (and read back) only at the commit, after the CRC
  and the SP/entry checks pass and right before the record. Until then the
  SP word at `0x4000` reads erased, so a half-written image fails the stock
  SP-word check even if the marker were lost (e.g. a marker program cut by
  power loss that later reads erased). If the marker cannot be
  put in place, the update is refused (CAN `ERASE` NAK, DFU `errERASE`)
  with the rest of the app slot untouched.
- Power loss at any instant never bricks the board, and the bootloader
  region is never self-written:
  - Before the marker is in place (including a torn marker write, which
    cannot match), the board does what it did before the update: the old,
    still intact app boots, or a slot that was not bootable parks (its
    first block was erased first, so the SP fallback finds no SP word).
  - From the marker until the record is written, the board parks in the
    bootloader. It never boots a half-written image, also when the update
    is retried after an interruption: the SP word stays erased until the
    image has passed its CRC.
  - During the commit (vector unit, then record), the board parks: the
    marker is set and the record is absent or torn.
  - Once the record is written, the new, CRC-validated image boots.

## Unit serial record

Each board can carry a serial text such as `A7-000-IDU`, `A7-1000-IDU` or
`A7-999999-ODU`, so host software, USB and the application can tell which
unit a board belongs to. It is provisioned at flash time in a record of its
own, the unit serial record (contract in `src/boot/serial_record.h`), at
`SERIAL_RECORD_ADDR` = `0x40101D00` (`src/boot/memory_map.h`): `0x100` above
the DFU config block (`DFU_CONFIG_ADDR` = `0x40101C00`), in the same 1 KB
data-flash erase block. The bootloader only reads the record, it never
writes it, and there is no runtime command that sets the serial.

The record is independent of the config block: a board may have a valid
record with a v1, a v2 or no config block, and the USB names and CAN IDs do
not depend on it. A bootloader that predates the record never looks at it,
so such a board keeps its names and CAN IDs and simply reports no serial
(USB: the chip ID; CAN: no SERIAL answer). The layout, the `0x100` offset,
the validity rule and the SERIAL query are the same on every variant of
this bootloader.

The bootloader reads the record **once per run**: when it has proven data
flash readable at startup (see *Data-flash read readiness* above), it
copies the record to RAM, validates the copy and keeps the serial. USB and
CAN both report that latched serial, so it cannot change while the
bootloader runs; a record written by a tool while the board sits in the
bootloader shows up after the next reset.

### Layout (v1, 44 bytes, little-endian)

| Offset | Type | Field |
|---|---|---|
| `0x00` | u32 | magic `0xDF5E71A1` |
| `0x04` | u8 | version = `1` |
| `0x05` | u8 | `serial_len` (0..32; 0 = no serial) |
| `0x06` | u16 | reserved = `0xFFFF` (ignored on read) |
| `0x08` | char[32] | serial (ASCII, `0xFF` past `serial_len`, not NUL-terminated) |
| `0x28` | u32 | crc32 (IEEE 802.3 / zlib) over `0x00..0x27` |

The record is valid only if the magic, the version, the length (≤ 32) and
the CRC hold **and** every one of the `serial_len` serial bytes is printable
ASCII (`0x20`–`0x7E`, space to tilde); anything else means the board has no
serial. A record with a control character or a byte above `0x7E` in its
serial is therefore not a serial with a bad character in it, it is no
serial: the text goes to terminals and to USB hosts as it is. Beyond that
the serial is free text: the `AX-XXX-IDU/ODU` pattern is not checked, and
space and punctuation are allowed. Keep it free of commas and unique per
board: Windows ignores a USB serial that contains a comma, and two attached
devices with the same VID/PID and serial conflict.

The record shares its erase block with the config block. A tool that has to
erase the block to rewrite one of them must write the other back.

### Where the serial shows up

- **USB.** With a serial provisioned, the DFU device's serial-number string
  (`iSerialNumber`, string index 3) is the serial text; `dfu-util -l` shows
  it and `dfu-util -S <serial>` selects the board. Without one (no valid
  record, `serial_len` 0, data flash unreadable at startup, or a build with
  `DFU_CUSTOM_NAME=0` or `CAN_LOADER=0`) the string is the 32-hex-digit chip
  ID, exactly as before. The string is the same for the whole run, so a
  `dfu-util -S <serial>` retry after a failed download still finds the
  board.
- **CAN.** The SERIAL query (CMD `0x0B`, above). `can_flash.py --info`
  prints it and `--scan` lists it in a `SERIAL` column (`-` = none
  provisioned, `?` = unknown: no usable SERIAL reply, e.g. an older
  bootloader or a transfer in progress).
- **Application.** No handoff is needed: the application reads the same
  record.

### Reading the serial from the application

1. Enable data-flash reads. Data flash is not readable after reset: until
   `DFLCTL.DFLEN` (`0x407EC090`) is set and has settled (tDSTOP, about
   6 µs), loads from `0x40100000..0x40101FFF` return zeros, which fails the
   magic check below. `R_FLASH_LP_Open()` sets it. Do not count on the
   bootloader having done so: on a normal boot it jumps to the application
   before it opens the flash driver.
2. Read the 44 bytes at `0x40101D00` and validate them the way
   `src/boot/serial_record.c` does: magic, version `1`, `serial_len` ≤ 32,
   the CRC32 over the first 40 bytes equal to the u32 at `0x28`, and every
   serial byte in `0x20`–`0x7E`. Never use the text without the CRC check.
   The two files
   `src/boot/serial_record.c` and `src/boot/crc32.c` are plain C with no
   hardware access and can be compiled into the application as they are:
   `len = serial_record_parse((const uint8_t *) 0x40101D00, &serial);`
3. `serial_len` bytes at `0x08` of the record (`0x40101D08`) are the serial
   (not NUL-terminated); a length of 0, or a record that fails validation,
   means the board has none.

The record survives re-flashing: it lives in data flash, which neither the
bootloader's CAN and USB DFU updates (code flash `0x4000..0x3FFFF` only; the
`@DataFlash` DFU alt refuses downloads) nor an SWD or ROM-boot flash of the
bootloader or the application with sector erase touches. A chip erase wipes
it, and so does an application that erases the last data-flash block itself
(`0x40101C00..0x40101FFF`): keep the application's own data-flash use out of
that block.
