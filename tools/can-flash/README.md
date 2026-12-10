# can-flash — CAN flashing tool for the ESP32-S3 CAN updater

Streams a `.bin` application image to the ESP32-S3 CAN (TWAI) updater (the
`factory` app built from `node_updater/` on this branch) over classic CAN 2.0B, using the CAN
Update Protocol v1 — the same protocol, byte for byte, as the UNO R4 Minima
(RA4M1) CAN bootloader on the `version/c-cpp/ra4m1` branch. Flash the app's
`build/<project>.bin` (the image ESP-IDF writes to an OTA slot), not a merged
or bootloader image.

## Requirements

- Python 3.9+
- `python-can >= 4.0` (`pip install -r requirements.txt`)
- `pyserial >= 3.0` — for serial adapters (`--interface slcan`, incl. the brain's SLCAN bridge)
- `can-isotp >= 2.0` — for the `--enter-bootloader` pre-step
- `textual >= 0.60` — for the interactive TUI
- A CAN adapter supported by python-can (SocketCAN, slcan/CANable,
  gs_usb/candleLight, PCAN, Kvaser, ...)

The tool declares its dependencies inline (PEP 723), so the simplest way to
run it — pulling `python-can`, `can-isotp`, and `textual` automatically — is:

```sh
uv run can_flash.py app.bin --interface slcan --channel COM5
```

## TUI vs headless CLI

The tool runs two ways from the same file:

- **Interactive TUI** — run it with **no arguments** (or pass `--tui`):

  ```sh
  uv run can_flash.py
  ```

  A Textual UI opens with inputs for the CAN **interface/channel/bitrate**
  (defaults `socketcan` / `can0` / `250000`), a firmware **`.bin` path** with a
  **Browse** file picker (directory tree filtered to `.bin`), board **RX/TX**
  IDs (defaults `0x07`/`0x08`) plus an **Enter bootloader first** toggle, a
  **Skip GO** toggle, an **Identify** button (queries a parked bootloader via
  CMD_INFO `0x07` and shows its product name, or "no reply"), and a **Flash**
  button that runs the full HELLO→SIZE→ERASE→DATA→VERIFY→GO flow on a background
  thread with a live progress bar and log. The engine is exactly the same
  `CanFlasher` / `flash_image` code path the CLI uses.

- **Headless CLI** — pass a firmware path and/or any flag and it runs exactly as
  documented below, printing to the terminal and exiting with a status code.

  ```sh
  uv run can_flash.py app.bin --interface slcan --channel COM5
  ```

## Wiring — an external 3.3 V transceiver is required

The ESP32-S3's TWAI controller drives logic-level pins only. Wire a **3.3 V**
CAN transceiver (e.g. **SN65HVD230**, **TCAN332**, **MCP2562** with VIO at
3.3 V) between the board and the bus:

| ESP32-S3 | Transceiver |
|----------|-------------|
| TWAI TX GPIO (menuconfig, default GPIO4) | TXD |
| TWAI RX GPIO (menuconfig, default GPIO5) | RXD |
| 3V3      | VCC (VIO) |
| GND      | GND (common ground with the adapter) |

Terminate the bus with **120 Ω** at both ends. Do not feed a 5 V-logic
transceiver's RXD straight into an ESP32-S3 pin.

## Entering CAN update mode

The updater accepts an update whenever it is running, which is when:

- the **application requests it**: it calls
  `can_updater_client_enter_updater()` (component
  `components/can_updater_client`), which selects the `factory` partition and
  restarts — see [writing-a-node-app.md](../../docs/guides/writing-a-node-app.md), or
- **no valid application** is selected (fresh board, or a rolled-back app) —
  the board then stays in the updater waiting for an upload.

Once entered, the board stays in the updater across resets until an image is
flashed (unlike the RA4M1, where a reset returns to the app).

### Parking a running ESP32-S3 node app (`--enter-updater`, `--app-info`)

A node app built on `examples/node_app` (its `can_service.c`) answers two
native single-frame commands on the node's **own** update IDs
(`--id-tx`/`--id-rx`, the same pair its updater uses; no ISO-TP, no Airform):

```sh
# which app is running? (project name + version from the ESP app descriptor)
uv run can_flash.py --app-info --interface slcan --channel COM5

# park the running app in its CAN updater, then flash
uv run can_flash.py app.bin --enter-updater --interface slcan --channel COM5

# just park it and exit (no firmware)
uv run can_flash.py --enter-updater --interface slcan --channel COM5
```

- `--enter-updater`: the app ACKs, then restarts (a clean `esp_restart`, not a
  Phase 3 crash) into its updater; the tool waits 1.5 s, then flashes. If the
  node is **already** in its updater, the updater NAKs the unknown command
  and the tool says so and flashes directly.
- `--app-info` prints the running app's project name and version, or reports
  that the node is parked (use `--info` there).
- Silence means neither: no node on those IDs, or an app without the CAN
  service (e.g. `examples/bench_app`). Use `u` on its console, or the brain's
  GPIO3 recovery, for those.

### Releasing a parked node (`--exit-updater`)

The inverse of `--enter-updater`, for a node a shared reset (or the recovery
counters) parked in its updater without erasing `otadata`. Run it only after
`--scan` or `--info` says the node is in its updater; a running app ignores it.

```sh
uv run can_flash.py --exit-updater --id-tx 0x07 --id-rx 0x08 --interface slcan --channel COM5
```

The updater clears its recovery counters, ACKs and restarts into the app its
`otadata` selects (it never writes `otadata`; an unconfirmed new image rolls
back to an older valid one). It is accepted in any session phase until GO has
activated a slot. It answers NAK `0x07` (nothing bootable: for example after
an app-requested entry, which erased `otadata`) or `0x02` (counters not
cleared) and stays parked; the tool reports the reason and exits non-zero. A
reply with arg `0x00` instead of `0x0A` means an updater from before
`c-cpp-esp32-v1.4.0`: the tool says it is too old (reinstall over USB). Each attempt
waits 2 s (the updater verifies its app first); with no reply the tool
re-probes APP_INFO for 5 s and reports "released (ACK lost)", "still in its
updater" or "absent". See
[EXIT_UPDATER](../../docs/reference/can-protocol.md#exit_updater-releasing-a-parked-node).

### Rebooting a running app remotely (`--enter-bootloader`)

If the board is running the **A7-IDU-Controller** app you don't have to
reset or park it by hand. Pass `--enter-bootloader` and the tool first
calls the app's Airform `/enter_bootloader` RPC over CAN; that handler
writes the `0xB007CAFE` handoff word and resets the MCU into the CAN
bootloader. The tool then waits ~2 s for the reboot and runs the normal
flash.

```sh
# reboot the running app into the bootloader, then flash
uv run can_flash.py app.bin --enter-bootloader --interface slcan --channel COM5

# just reboot into the bootloader and exit (no firmware)
uv run can_flash.py --enter-bootloader --interface slcan --channel COM5
```

Details:

- The RPC request is a `Uart_Packet` (`Uart_Communication` library) for the
  route path `/enter_bootloader`, sent as **standard ISO-TP 15765-2** (First
  Frame → the board's Flow Control → Consecutive Frames) because it exceeds a
  single 8-byte CAN frame.
- The board is addressed by its Airform board IDs: the host sends the request
  to CAN ID `--board-rx` (default `0x07`) and receives Flow Control on
  `--board-tx` (default `0x08`). These are the IDU Controller's `{RX, TX}` and
  are independent of the bootloader's own `--id-tx`/`--id-rx`.
- **No RPC response is expected** — the handler resets the MCU and never
  replies, so the tool only confirms the ISO-TP transfer completed (it got the
  Flow Control), then waits for the reboot. If no Flow Control arrives the tool
  errors out (wrong board IDs, or the app isn't running the route).
- This requires the target to be running the app **with the
  `/enter_bootloader` route** (A7-IDU-Controller) **and** the custom
  bootloader flashed. Without the route there is nothing to answer the RPC;
  without the custom bootloader the handoff magic is ignored on reset.

## Discovering multiple parked boards (`--scan`)

Boards no longer have to share the legacy bootloader IDs `0x79E`/`0x79F`. Each
board can be provisioned with its **own** `boot_cmd_id` (host→board) and
`boot_reply_id` (board→host); a board with no provisioned pair falls back to the
`0x79E`/`0x79F` default. This lets several boards sit parked in the bootloader on
one bus at the same time without colliding.

`--scan` finds every one of them. For each candidate cmd ID it sends the INFO
probe (CMD `0x07`) and listens **broadly** — on *any* reply arbitration ID, not
a single fixed one — because a board's reply ID is arbitrary. A valid answer is
the 5-frame INFO reply (header `{0x79, 0x07, name_len, ver, FF…}` + the 32-byte
product-name field); the tool records `(cmd_id → reply_id, name)`. Only one board
answers per cmd ID, so IDs are probed one at a time and never collide.

By default it probes the band `0x700..0x71F` **plus** the legacy `0x79E`
**plus** the known-device cmd IDs `0x01, 0x03, 0x05, 0x07, 0x09` (the
host→boot IDs the ESP-Prog-2 flasher provisions from the `airform-server-dev`
board table). Override the band with `--scan-from`/`--scan-to`; `0x79E` and the
known-device IDs are **always** included, so provisioned known boards are found
without touching `--scan-from`/`--scan-to`. The per-ID timeout is short, so a
full default scan takes only a few seconds.

```sh
# list every parked board on the bus
uv run can_flash.py --scan --interface slcan --channel COM5

# widen (or narrow) the probed cmd-ID band
uv run can_flash.py --scan --scan-from 0x700 --scan-to 0x73F --interface slcan --channel COM5
```

Output is a table of `NAME  CMD_ID → REPLY_ID  PROTO  SERIAL`. `SERIAL` is the
board's unit serial: each board found is asked once with SERIAL (CMD `0x0B`) on
its own pair. It shows `(none)` when no serial is provisioned and `(unknown)`
for an updater that predates the command, which is otherwise listed exactly as
before. Every updater answers at once (the serial, or the older updater's NAK),
so the scan takes no longer; only an updater that received DATA within the
last 2 s (a firmware transfer in progress or just abandoned) stays silent,
which costs one probe timeout and also shows `(unknown)`. Do not scan a bus
while another master is flashing on it: the queries collide with its DATA
frames. A reply is taken as a serial only when all five frames are DLC 8,
the length is at most 32, every serial byte is printable ASCII and the padding
is `0x00`; anything else is `(unknown)`, never an error. Device-supplied names
and serials never reach the terminal raw: the table and `--info` replace
characters outside printable ASCII with `?` (`--info` also quotes them), and
the TUI shows them as plain text, never as markup.
Then flash a specific board by passing its pair to a normal flash run:

```sh
uv run can_flash.py app.bin --id-tx 0x700 --id-rx 0x711 --interface slcan --channel COM5
```

### Multi-board workflow

1. **Assign per-board IDs** with the ESP-Prog-2 flasher when provisioning each
   board, so every board has a unique `boot_cmd_id`/`boot_reply_id` pair.
2. **Park the boards** in the bootloader (no valid app, the app's handoff magic,
   or `--enter-bootloader`) — several can be parked on the bus simultaneously.
3. **`--scan`** the bus to list all parked boards with their cmd/reply IDs.
4. **Flash each** board in turn with its own `--id-tx <cmd_id> --id-rx <reply_id>`.

> Real multi-board discovery needs actual CAN hardware; the `--selftest` scan
> check exercises the same code path against fake bootloaders on a virtual bus.

## Usage

```
python can_flash.py firmware.bin --interface slcan --channel COM5 --bitrate 250000
```

`--interface`, `--channel`, and `--bitrate` are passed straight through to
`can.Bus`. Default bitrate is 250000.

Per adapter type:

```sh
# SocketCAN (Linux)
sudo ip link set can0 up type can bitrate 250000
python can_flash.py app.bin --interface socketcan --channel can0

# slcan (CANable, USBtin, Lawicel; serial CDC device)
python can_flash.py app.bin --interface slcan --channel COM5            # Windows
python can_flash.py app.bin --interface slcan --channel /dev/ttyACM0    # Linux/macOS

# gs_usb / candleLight (on Linux these usually appear as SocketCAN instead)
python can_flash.py app.bin --interface gs_usb --channel 0
```

Options:

| Option | Default | Meaning |
|--------|---------|---------|
| `--id-tx` | `0x79E` | host → bootloader CAN ID |
| `--id-rx` | `0x79F` | bootloader → host CAN ID |
| `--bitrate` | `250000` | CAN bitrate |
| `--retries` | `3` | retry limit per protocol step |
| `--no-go` | off | flash and verify, but do not start the app |
| `--enter-bootloader` | off | reboot a running app into the bootloader via the Airform `/enter_bootloader` RPC first; then flash (or, with no firmware, just reboot and exit) |
| `--board-rx` | `0x07` | target board Airform RX CAN ID (host → board) for the `/enter_bootloader` RPC |
| `--board-tx` | `0x08` | target board Airform TX CAN ID (board → host, Flow Control) |
| `--info` | off | ask the parked bootloader (at `--id-tx`/`--id-rx`) for its product name and unit serial and exit: the `INFO: ...` line as before, then `SERIAL: '<serial>'`, `SERIAL: not provisioned` or `SERIAL: unknown (no valid SERIAL reply)` (an updater that predates SERIAL, silence, or a malformed reply) |
| `--app-info` | off | ask a **running** node app (at `--id-tx`/`--id-rx`) for its project name and version (APP_INFO) and exit; run it alone |
| `--enter-updater` | off | ask a **running** node app to restart into its CAN updater (ENTER_UPDATER) first; then flash (or, with no firmware, just park it and exit) |
| `--exit-updater` | off | release a node **parked in its updater** (EXIT_UPDATER, `0x0A`, at `--id-tx`/`--id-rx`): it restarts into its `otadata`-selected app (2 s per attempt, then up to 5 s of APP_INFO re-probing); run it alone |
| `--scan` | off | discover **all** parked boards, each on its own cmd/reply IDs, and print a table (see below); run it alone, then flash with `--id-tx`/`--id-rx` |
| `--scan-from` | `0x700` | first candidate cmd ID to probe with `--scan`, inclusive |
| `--scan-to` | `0x71F` | last candidate cmd ID to probe with `--scan`, inclusive |
| `--tui` | off | launch the interactive TUI (also the default when run with no arguments) |
| `--selftest` | off | run the full flow against an in-process fake bootloader (no hardware) |

`--scan-from`/`--scan-to` take any base (`0x700`, `1792`). The legacy `0x79E`
and the known-device cmd IDs (`0x01`–`0x09`) are always probed in addition to
the band, so a board on the default IDs, or a provisioned known board, is found
even outside the custom range.

Exit code is 0 on success, non-zero on any failure.

### Selftest

```
python can_flash.py --selftest
```

Runs HELLO→SIZE→ERASE→DATA→VERIFY→GO against a fake bootloader thread on
python-can's `virtual` interface, including a forced sequence-gap NAK to
exercise the window-rewind path, and asserts the received image matches.
It also brings up **three** fake bootloaders on distinct cmd/reply ID pairs and
asserts `--scan`'s broad listen discovers all of them (correct name, cmd, reply ID
and unit serial: one provisioned, one without a serial, one updater that predates
SERIAL) while ignoring a decoy cmd ID no board answers, and that an updater in the
middle of a transfer, a serial with a control character and a badly framed SERIAL
reply all read as "unknown". It also checks a golden vector:
that the encoded `/enter_bootloader`
`Uart_Packet` matches the exact bytes the device's `Uart_Communication`
library would parse, the APP_INFO / ENTER_UPDATER / EXIT_UPDATER golden vectors shared with
`tests/test_app_control.c`, `--app-info`/`--enter-updater` against a fake
running app (which must ignore INFO and EXIT_UPDATER) and against a fake updater
(whose NAK must be told apart, and which EXIT_UPDATER releases only when an app
is bootable, with every outcome, a late reply, a legacy updater and a lost ACK), and a headless TUI smoke test (via Textual's
`App.run_test()`) that the TUI mounts with all its key widgets and that
argument routing picks the TUI for bare/`--tui` invocations. No hardware
required.

## Protocol summary (CAN Update Protocol v1)

Full reference: [docs/reference/can-protocol.md](../../docs/reference/can-protocol.md).

Classic CAN 2.0B, 11-bit IDs, every frame DLC 8, unused bytes `0xFF`.
Host transmits on `0x79E`, bootloader replies on `0x79F`.
Required order: HELLO → SIZE → ERASE → DATA windows → VERIFY → GO.

| Cmd | byte0 | Payload | Notes |
|-----|-------|---------|-------|
| HELLO | `0x01` | byte1 = protocol version (`0x01`) | ACK: byte3 = bootloader version, bytes4..7 = app slot size (uint32 LE, ESP32-S3: `0x001C0000` = 1,835,008) |
| ERASE | `0x02` | — | ESP32-S3: opens the OTA slot and answers at once (sectors are erased as DATA reaches them); tool waits up to 15 s |
| DATA | `0x03` | byte1 = seq (uint8, mod 256 over the whole transfer), bytes2..7 = 6 image bytes | no per-frame reply |
| SIZE | `0x04` | bytes2..5 = image size (uint32 LE) | |
| VERIFY | `0x05` | bytes2..5 = CRC32 of image (uint32 LE, IEEE/zlib) | |
| GO | `0x06` | — | boot the application |
| INFO | `0x07` | — | updater identifies itself (5-frame reply, `--info`/`--scan`) |
| SERIAL | `0x0B` | — | parked **updater** reports its unit serial: header `{0x79, 0x0B, serial_len, 0x01, FF…}` + the 32-byte serial field (5 frames, `serial_len` 0 = none provisioned); an updater that predates it NAKs `{0x79, 0x0B, 0x05, 0x00, ...}` = serial unknown; a running app, and an updater for 2 s after each DATA frame of a transfer, are silent |
| APP_INFO | `0x08` | byte1 = protocol version | answered by a **running app** only (9-frame reply, below) |
| ENTER_UPDATER | `0x09` | byte1 = protocol version, bytes2..5 = key `0xB007CAFE` (uint32 LE) | running app ACKs, then restarts into its updater |
| EXIT_UPDATER | `0x0A` | byte1 = protocol version, bytes2..5 = key `0xB007CAFE` (uint32 LE) | idle **updater** ACKs `{0x79, 0x0A, 0x00, 0x00}`, then restarts into its app (`--exit-updater`); NAKs carry arg `0x0A`: `0x05` bad request or GO already done, `0x07` nothing bootable, `0x02` counters not cleared; a legacy updater's NAK has arg `0x00` |

Replies: ACK `{0x79, cmd_echo, 0x00, arg, ...}` / NAK `{0x79, cmd_echo, err, arg, ...}`
with err `0x01` unexpected seq (arg = seq to rewind to), `0x02` flash failure,
`0x03` CRC mismatch, `0x04` size out of bounds, `0x05` bad state, `0x06` image
rejected by the target (ESP32-S3: VERIFY's CRC matched but `esp_ota_end` refused
the image — not an esp32s3 app, or a bad SHA-256), `0x07` no bootable app
(EXIT_UPDATER only).

**App-control replies** (`0x08`/`0x09`) keep the ACK/NAK layout with
arg = `0xA5` (the app marker). The APP_INFO ACK is 9 frames: header
`{0x79, 0x08, 0x00, 0xA5, proto, version_len, project_len, check}`, then the
32-byte version field and the 32-byte project-name field (4 frames each,
`0x00`-padded); `check` = low byte of CRC32 over header bytes 4..6 plus both
fields, so a partial or foreign burst is rejected. The updater's engine NAKs
both opcodes as unknown commands, `{0x79, cmd, 0x05, 0x00, ...}`, in every
phase without touching its session: arg `0xA5` = app, arg `0x00` with err
`0x05` = updater, silence = neither.

**Windows:** one window = one 2048-byte flash block = 342 DATA frames
(341×6 + 1×2 bytes; the final image block may be short). Individual DATA
frames get no reply; after a full window the host must wait for the window
ACK/NAK — the bootloader stalls during flash writes and its RX FIFO is only
4 deep. On NAK `0x01` the host rewinds to the window containing the
requested seq and resends it from the start. Window start seqs repeat
every 128 windows, so the rewind is resolved against the current and the
next window only (an ESP32-S3 slot spans 896 windows).
