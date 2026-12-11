# Provisioning CAN IDs and the board profile

Use [ESP-PROG-2-PY-CLI](https://github.com/XiaoKChen/ESP-PROG-2-PY-CLI) on the **board's own USB port** for first flash. It selects the partition table and writes the v2 CAN-ID/name block plus the [board profile](../reference/board-profile.md) in `cancfg`. An unprovisioned v2 block means IDs `0x79E/0x79F` and an empty INFO name; an absent/invalid profile means TWAI TX 4/RX 5 at 250 kbit/s with no holds and no I2C safe writes. The records are validated independently. The profile is a 24-byte v1 or a 56-byte v2 record; **write v2 only together with a `c-cpp-esp32-v1.3.0` or later bundle**, because older bootloaders and updaters refuse v2 and fall back to the defaults ([compatibility](../reference/board-profile.md#v1-and-v2-compatibility)). The IDU preset is both brain and node; its app answers APP_INFO/ENTER_UPDATER on `0x05/0x06`.

## Recommended: flash a SOLO preset

From the ESP-PROG-2-PY-CLI checkout, use its `esp-prog2-flasher` entry point. Supply the board's port; it is not auto-detected. With no board argument on a terminal, `--flash-solo` prompts for `odu`, `idu` or `interaction`.

```sh
uv run esp-prog2-flasher --flash-solo odu --port COM7 --bundle path/to/unzipped-bundle
uv run esp-prog2-flasher --flash-solo idu --port COM8 --bundle path/to/unzipped-bundle --app idu.bin
uv run esp-prog2-flasher --flash-solo interaction --port COM9 --bundle path/to/unzipped-bundle
uv run esp-prog2-flasher --flash-solo --port COM8 --bundle path/to/unzipped-bundle
```

The bundle is `esp32s3-can-updater-<version>.zip`, containing one bootloader, one updater, the `node-4MB`, `node-16MB` and `idu-16MB` partition tables, blank `otadata` and `manifest.json`. The `interaction` preset needs a bundle from `c-cpp-esp32-v1.4.0` (the first with `node-16MB`). From the first good release (`c-cpp-esp32-v1.2.1`), use `--bundle-tag c-cpp-esp32-v1.2.1` instead of `--bundle` to fetch it with authenticated `gh`; or use a locally built, unzipped [bundle](../getting-started/build.md#outputs). Do not pass both options. `--manufacturer NAME` overrides the preset manufacturer; preset product and IDs cannot be overridden. `--migrate-stock` first erases `0x10000..0x1FFFF` when moving from a stock Arduino layout. `--app app.bin` additionally writes an app to `ota_0` and selects it in `otadata`; without it the factory updater boots.

| Preset | Layout | TWAI TX/RX | Hold LOW | Hold HIGH | I2C safe writes | v2 product | CAN command/reply |
|---|---|---|---|---|---|---|---|
| `odu` | `node-4MB` | 4/5, 250 kbit/s | GPIO 1, 2, 6, 17, 18, 33, 34, 35, 47, 48 | GPIO21 | EMC2305 `0x2C`, SDA 8 / SCL 9: `0x30`..`0x70` = 0 | `SOLO ODU Controller` | `0x03/0x04` |
| `idu` | `idu-16MB` | 6/7, 250 kbit/s | GPIO3 | none | none | `SOLO IDU Controller` | `0x05/0x06` |
| `interaction` | `node-16MB` | 4/5, 250 kbit/s | GPIO1 | none | PCAL6416A `0x20`, SDA 8 / SCL 18: `{0x02,0x00} {0x06,0xFF} {0x07,0xFF}` | `SOLO IDU Interaction` | `0x07/0x08` |

These are the v2 records ([golden bytes](../reference/board-profile.md#solo-presets-and-golden-bytes)). The ODU's I2C writes set the EMC2305's five Fan Setting registers to 0 % on every reset and every second in the updater, which also disables its power-up watchdog that would otherwise run every fan at full scale. The Interaction board's writes clear the PCAL6416A's output port 0 and make both ports inputs, so the panel and touch reset lines fall back to their pull-downs. With a bundle up to `c-cpp-esp32-v1.2.1` only the v1 records apply (ODU: no holds; IDU: GPIO3). The pairs are the post-renumber SOLO assignment (ODU `0x03/0x04`, IDU `0x05/0x06`, Interaction `0x07/0x08`).

The tool optionally erases the stock region, then writes bootloader `0x0`, selected table `0x8000`, blank `otadata` `0xE000`, updater at the layout's `factory`, and 4 KB `cancfg` at `0x11000` in one `write-flash` with `dio`, `80m` and the layout's flash size. It reads back and compares `cancfg`. An optional app is written at the layout's `ota_0` with an OTA selection entry. It finishes with `--after watchdog-reset`; USB RTS hard reset did not reboot these boards on the bench. See [first flash](../getting-started/first-flash.md).

To re-provision an existing install without reflashing the updater, use
`--provision-node --port COM7 --product <name>`. For `SOLO ODU Controller`,
`SOLO IDU Controller` and `SOLO IDU Interaction` it writes and verifies the full 4 KB `cancfg` image (v2
block + that preset's board profile). For any other product it writes the
80-byte v2 block only, with the pair from `--boot-cmd-id`/`--boot-reply-id`
(`--manufacturer` is optional). esptool erases the whole 4 KB sector, so a
v2-only write leaves no profile: the updater then uses the defaults (GPIO4/5,
no holds, no I2C writes). `--read-node-config --port COM7` shows the v2 settings, not the
profile.

## Manual esptool recipe (v2 block + v2 profile)

For a custom board, prepare a 4 KB `cancfg.bin`. This example uses the SOLO IDU preset; edit *both* records for other wiring, and validate the [profile rules](../reference/board-profile.md#record-v2). For I2C safe writes set `sda, scl, addr` and up to eight `(register, value)` pairs, e.g. the ODU's `8, 9, 0x2C, [(0x30, 0), (0x40, 0), (0x50, 0), (0x60, 0), (0x70, 0)]`. This v2 profile needs a `c-cpp-esp32-v1.3.0` or later bundle; for an older one use the [v1 layout](../reference/board-profile.md#record-v1) (IDU v1: `d1a7b0df0118ffff060701ff0800000000000000cba2ca5d`). Run in a trusted local directory with Python 3.12 (`uv run --python 3.12 -`):

```sh
uv run --python 3.12 - <<'PY'
import struct
import zlib
from pathlib import Path

manufacturer, product = b"Normal Corporation", b"SOLO IDU Controller"
cmd, reply, tx, rx, bitrate = 0x05, 0x06, 6, 7, 1
hold_low, hold_high = 1 << 3, 0
sda, scl, addr, writes = 0xFF, 0xFF, 0xFF, []  # no I2C safe writes
assert len(manufacturer) <= 32 and len(product) <= 32 and len(writes) <= 8
assert 0 <= cmd <= 0x7FF and 0 <= reply <= 0x7FF
v2 = struct.pack("<IBBBB", 0xDF0C0FDF, 2, len(manufacturer), len(product), 0xFF)
v2 += manufacturer.ljust(32, b"\xff") + product.ljust(32, b"\xff")
v2 += struct.pack("<HH", cmd, reply)
v2 += struct.pack("<I", zlib.crc32(v2))
profile = struct.pack("<IBBHBBBBQQBBBB", 0xDFB0A7D1, 2, 56, 0xFFFF,
                      tx, rx, bitrate, 0xFF, hold_low, hold_high,
                      sda, scl, addr, len(writes))
profile += b"".join(bytes(w) for w in writes).ljust(16, b"\xff") + b"\xff" * 4
profile += struct.pack("<I", zlib.crc32(profile))
assert len(v2) == 80 and len(profile) == 56
assert profile.hex() == ("d1a7b0df0238ffff060701ff0800000000000000"
                         "0000000000000000ffffff00ffffffffffffffff"
                         "ffffffffffffffffffffffff46c50b86")
Path("cancfg.bin").write_bytes((v2 + profile).ljust(4096, b"\xff"))
PY
```

Use the *unzipped* universal bundle. For the IDU, `factory` is `0xFA0000` and `ota_0` is `0x20000`. For the ODU, use `partition-table-node-4MB.bin`, `--flash-size 4MB`, factory `0x20000` and adjust the records to the ODU values; for the Interaction board, `partition-table-node-16MB.bin`, `--flash-size 16MB`, factory `0x20000` and its records. These commands do not write an app, so blank `otadata` boots the updater. Replace `<port>` and `<bundle>`:

```sh
uv run --with esptool -m esptool --chip esp32s3 -p <port> --after watchdog-reset write-flash --flash-mode dio --flash-freq 80m --flash-size 16MB 0x0 <bundle>/bootloader.bin 0x8000 <bundle>/partition-table-idu-16MB.bin 0xe000 <bundle>/ota_data_initial.bin 0x11000 cancfg.bin 0xfa0000 <bundle>/can_updater.bin
uv run --with esptool -m esptool --chip esp32s3 -p <port> read-flash 0x11000 0x1000 cancfg-readback.bin
```

Compare `cancfg-readback.bin` byte-for-byte with `cancfg.bin` before use. If migrating from stock, erase `0x10000` for `0x10000` bytes *before* writing. Keep the bootloader/table/updater on the board's own layout; never use the normal app upload to overwrite `factory`. A v2-only re-provision without a profile makes the updater use ODU wiring, no holds and no I2C writes.

## Unit serial

`cancfg + 0x100` holds an optional 44-byte [unit serial record](../reference/board-profile.md#unit-serial-record): a per-board serial of up to 32 printable ASCII characters (`0x20..0x7E`) such as `S3-001-IDU`; a record with any other byte in the serial is ignored. The updater (`c-cpp-esp32-v1.5.0` and later) reports it over CAN ([SERIAL](../reference/can-protocol.md#serial-the-unit-serial)) and uses it as its USB serial-number string; a board without the record behaves exactly as before (SERIAL answers "none", USB serial = MAC).

Rules for choosing and handling serials:

- **Use letters, digits, `-`, `_` and `.` only.** The record accepts any printable ASCII, but the serial is also a USB string: in particular **no comma**, because Windows ignores a USB serial number that contains one (the board then enumerates as if it had none).
- **Keep the first 31 characters unique.** The USB library sends at most 31 characters of a string, so two serials that differ only in the 32nd character are the same serial over USB (CAN reports all 32, and the updater logs a warning on UART0).
- **A `cancfg.bin` that carries a serial belongs to one board. Never clone it** to another board, and never keep it as a template: two boards with one serial cannot be told apart over CAN or USB.
- **Writing or erasing the record changes the board's USB identity.** The updater's USB serial number switches between the MAC and the unit serial, so the host sees a new device and Windows assigns it a different COM port. Scripts that address the board by port or by USB serial must be updated.

### With ESP-PROG-2-PY-CLI (v4.1.0 or later)

`--flash-solo <preset> --serial S3-001-IDU` and `--provision-node ... --serial S3-001-IDU` write the record, and `--read-node-config` prints it. A run without `--serial` keeps a serial already on the board; a new `--serial` replaces it. If the tool cannot read the old record and no `--serial` was given, it stops before erasing anything. Releases before v4.1.0 erase the record on every `--flash-solo` or `--provision-node` run.

### Adding a serial by hand (read, patch, write back)

Without ESP-PROG-2-PY-CLI, this is the way to add or change a serial: it keeps bytes `0x00..0x87` of the board's own `cancfg` (the CAN IDs, names and board profile) exactly as they are and changes only `0x100..0x12B`. `cancfg` is at `0x11000`, 4 KB, in all three layouts (`node-4MB`, `node-16MB`, `idu-16MB`). Put the board in [ROM download mode](../getting-started/first-flash.md#download-mode-and-the-boot-button), work in a trusted local directory with Python 3.12, and replace `<port>`:

1. Read the board's `cancfg`. Keep `cancfg.bin` as the backup of this board:

   ```sh
   uv run --with esptool -m esptool --chip esp32s3 -p <port> --after no-reset read-flash 0x11000 0x1000 cancfg.bin
   ```

2. Patch the record into a copy, `cancfg-new.bin`. The serial is the script's one argument (`S3-001-IDU` here):

   ```sh
   uv run --python 3.12 - S3-001-IDU <<'PY'
   import struct
   import sys
   import zlib
   from pathlib import Path

   if len(sys.argv) != 2:
       sys.exit("usage: give the unit serial as the one argument")
   serial = sys.argv[1].encode("ascii")
   assert 1 <= len(serial) <= 32 and all(0x20 <= byte <= 0x7E for byte in serial)
   record = struct.pack("<IBBH", 0xDF5E71A1, 1, len(serial), 0xFFFF) + serial.ljust(32, b"\xff")
   record += struct.pack("<I", zlib.crc32(record))
   assert len(record) == 44
   image = bytearray(Path("cancfg.bin").read_bytes())
   assert len(image) == 4096, "cancfg.bin must be the whole 4 KB partition"
   image[0x100:0x100 + len(record)] = record
   Path("cancfg-new.bin").write_bytes(image)
   PY
   ```

   The length check matters: on a shorter file Python would append the record at the wrong offset instead of failing. For `S3-001-IDU` the record is the [golden bytes](../reference/board-profile.md#unit-serial-record) ending in `c8689091`.

3. Write it back, read it back and compare:

   ```sh
   uv run --with esptool -m esptool --chip esp32s3 -p <port> --after no-reset write-flash 0x11000 cancfg-new.bin
   uv run --with esptool -m esptool --chip esp32s3 -p <port> --after watchdog-reset read-flash 0x11000 0x1000 cancfg-readback.bin
   ```

   `cancfg-readback.bin` must equal `cancfg-new.bin` byte for byte, and both must equal `cancfg.bin` outside `0x100..0x12B`.

esptool **erases the sector before it rewrites it**. If the write is interrupted (cable, power), `cancfg` is erased or partial: the board still boots its updater, but on the **default wiring** (TWAI TX 4/RX 5 at 250 kbit/s, IDs `0x79E/0x79F`, no holds, no I2C safe writes) until it is provisioned again. Repeat step 3 with `cancfg-new.bin`, or write the backup `cancfg.bin`, before the board goes back on a bus.

Check the result with `can_flash.py --info` (`SERIAL: 'S3-001-IDU'`) or `GET /node/scan`. To remove a serial, write the backup `cancfg.bin` from before it was added, or patch `0x100..0x12B` back to `0xFF`.

### Including a serial in a first flash

For a board flashed with the [manual recipe](#manual-esptool-recipe-v2-block--v2-profile), run the script of step 2 on that recipe's `cancfg.bin` and write `cancfg-new.bin` at `0x11000` in its place. The file is then that board's alone: build a fresh `cancfg.bin` for the next board.

## Using provisioned IDs

- Give each board on a shared bus a distinct command/reply pair. Replies need not be command + 1. Product names are not serial numbers; the [unit serial](#unit-serial) is the per-board identifier.
- Discover with `GET /node/scan` or `can_flash.py --scan` ([INFO and discovery](../reference/can-protocol.md#info-and-discovery)). The default band is `0x700..0x71F`; widen it with `?from=&to=` or `--scan-from`/`--scan-to`.
- Supply **both** IDs for `/node/flash`, `can_flash.py --id-tx/--id-rx` or a package `--node` entry. Package `name=` compares the updater's product name exactly, including case and length.

Multi-board workflow: [can-flash guide](../../tools/can-flash/README.md#multi-board-workflow).
