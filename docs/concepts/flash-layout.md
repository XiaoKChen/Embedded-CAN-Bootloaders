# Flash layout

The universal bundle uses **one bootloader and one factory updater**, with a different partition table per flash size. `esptool write-flash --flash-size 4MB|16MB` patches the common bootloader image header at write time. The updater does not use PSRAM. The first 80 bytes of `cancfg` are the v2 identity/ID block; the [board profile](../reference/board-profile.md) (24-byte v1 or 56-byte v2) follows at `+0x50`, and the 44-byte [unit serial record](../reference/board-profile.md#unit-serial-record) sits at `+0x100` ([`cancfg` contents](#cancfg-contents)).

## Which board uses which layout

| Layout (bundle name) | Table | Flash | Boards |
|---|---|---|---|
| `node-4MB` | `node_updater/partitions.csv` | 4 MB (a 16 MB part may use its first 4 MB) | SOLO ODU Controller |
| `node-16MB` | `node_updater/partitions_node_16MB.csv` | 16 MB | SOLO IDU Interaction (ESP32-S3 N16R8) |
| `idu-16MB` | `node_updater/partitions_idu_16MB.csv` | 16 MB | SOLO IDU Controller (brain and node) |

`node-16MB` exists from `c-cpp-esp32-v1.4.0`; the universal bundle carries all three tables ([build.md](../getting-started/build.md#outputs)).

## Node (4 MB, `node_updater/partitions.csv`)

The existing 4 MB node layout is unchanged. Its `factory` holds the updater; `ota_0`/`ota_1` hold node apps. The SOLO ODU selects this table.

| Partition | Offset | Size | Contents |
|---|---|---|---|
| bootloader | `0x0` | — | ESP-IDF 2nd stage + recovery selection |
| partition table | `0x8000` | 4 KB | `node-4MB` table |
| `nvs` | `0x9000` | `0x5000` (20 KB) | application data |
| `otadata` | `0xE000` | `0x2000` (8 KB) | erased = boot `factory` |
| `phy_init` | `0x10000` | `0x1000` | |
| `cancfg` | `0x11000` | `0x1000` | identity, IDs, profile; subtype `0x40` |
| `bootcnt` | `0x12000` | `0x1000` | recovery log; subtype `0x42` |
| `factory` | `0x20000` | `0x60000` (384 KB) | CAN updater |
| `ota_0` | `0x80000` | `0x1C0000` (1.75 MiB) | app slot A |
| `ota_1` | `0x240000` | `0x1C0000` (1.75 MiB) | app slot B |

HELLO announces a 1,835,008-byte slot (896 windows of 2 KB). The update path never writes `factory`.

## Node (16 MB, `node_updater/partitions_node_16MB.csv`)

A CAN node on a 16 MB part. The first 4 MB are **identical** to the `node-4MB` table (same offsets and sizes, so the updater, `bootcnt`, `cancfg` and both 1.75 MiB app slots are where a 4 MB node expects them); `assets` takes the rest of the flash except the last 64 KB, a `coredump` partition (Arduino builds that enable core dump to flash write there). The SOLO IDU Interaction board selects it.

| Partition | Offset | Size | Contents |
|---|---|---|---|
| bootloader | `0x0` | — | same recovery bootloader, header patched for 16 MB |
| partition table | `0x8000` | 4 KB | `node-16MB` table |
| `nvs` ... `ota_1` | `0x9000` ... `0x240000` | as `node-4MB` | see the 4 MB table above |
| `assets` | `0x400000` | `0xBF0000` (just under 12 MiB) | app data (type `data`, subtype `0x82`); written over USB or by the app, never by a CAN update. Flash from before the migration may still hold stock-layout data here: format or erase it before use |
| `coredump` | `0xFF0000` | `0x10000` (64 KiB) | type `data`, subtype `coredump`; written by the app's core-dump-to-flash handler |

Node app slots stay 1.75 MiB (`0x1C0000`), the CAN node cap, so HELLO announces the same 1,835,008-byte slot and a 4 MB node image fits unchanged. An app that opens `assets` must treat it as its own data: the updater, the bootloader and a package never write it.

## IDU (16 MB, `node_updater/partitions_idu_16MB.csv`)

The SOLO IDU is both brain and node. Its app runs from `ota_0`/`ota_1`, handles its own node command/reply pair, and can stage other node images and packages. The shared updater sits at the **end** of flash, not at `0x20000`.

| Partition | Offset | Size | Contents |
|---|---|---|---|
| bootloader | `0x0` | — | same recovery bootloader, header patched for 16 MB |
| partition table | `0x8000` | 4 KB | `idu-16MB` table |
| `nvs` | `0x9000` | `0x5000` (20 KB) | application/package data |
| `otadata` | `0xE000` | `0x2000` (8 KB) | erased = boot `factory` |
| `phy_init` | `0x10000` | `0x1000` | |
| `cancfg` | `0x11000` | `0x1000` | identity, IDs, profile; subtype `0x40` |
| `bootcnt` | `0x12000` | `0x1000` | recovery log; subtype `0x42` |
| `ota_0` | `0x20000` | `0x300000` (3 MiB) | IDU app slot A |
| `ota_1` | `0x320000` | `0x300000` (3 MiB) | IDU app slot B |
| `node_fw` | `0x620000` | `0x200000` (2 MiB) | staged node image; subtype `0x41` |
| `pkg` | `0x820000` | `0x780000` (7.5 MiB) | package staging; subtype `0x43` |
| `factory` | `0xFA0000` | `0x60000` (384 KB) | CAN updater |

An IDU updater with no app flashed boots from `factory` and enumerates on USB as `SOLO IDU Controller`. The profile holds GPIO3 LOW from the 2nd-stage bootloader onward; ROM boot happens earlier and may leave it floating.

## `cancfg` contents

`cancfg` is 4 KB at `0x11000` in all three node layouts. It holds three records that are validated independently; firmware only reads them, and everything else is `0xFF`.

| Offset in `cancfg` | Size | Record | Defined in |
|---|---|---|---|
| `0x000..0x04F` | 80 | v2 DFU configuration: CAN command/reply IDs, manufacturer and product names | `src/boot/dfu_config.h` |
| `0x050..0x087` | 24 or 56 | [board profile](../reference/board-profile.md) v1 or v2 | `src/boot/board_profile.h` |
| `0x088..0x0FF` | | unused (`0xFF`) | |
| `0x100..0x12B` | 44 | [unit serial record](../reference/board-profile.md#unit-serial-record) v1: the per-board serial | `src/boot/serial_record.h` |
| `0x12C..0xFFF` | | unused (`0xFF`) | |

A table whose `cancfg` is too small to hold a record simply has none: a missing record selects that record's defaults (no serial), never an error.

## Brain example (16 MB, `brain/partitions.csv`)

The separate `brain/` ESP-IDF example retains its **existing** A/B table. It has no `factory`, `cancfg` or `bootcnt`; it is not the SOLO IDU universal-bundle layout. `nvs`, `otadata`, `phy_init`, both 3 MiB OTA slots and the 2 MiB `node_fw` staging partition use the same offsets as the IDU table. Its physical `pkg` region begins at `0x820000` and extends to the end of 16 MB flash (8,257,536 bytes). The **accepted package maximum is still only `0x780000`**, checked by the package parser, builder and HTTP handler. The physical partition has more room than the supported package format allows. USB-install a new table before relying on partitions an older table lacks; `/ota` cannot install a table.

## Package limits

The complete `.ecbpkg` including manifest, gaps and payloads is limited to **`0x780000` = 7,864,320 bytes (7.5 MiB)** for either 16 MB staging layout. Each BRAIN payload is at most 3,145,728 bytes, and each NODE payload at most 1,835,008 bytes; eight maximum-size nodes plus a maximum-size brain do not fit. Packages do not replace a bootloader, updater or partition table. See [package format](../reference/package-format.md#esp32-s3-payloads-and-capacity).
