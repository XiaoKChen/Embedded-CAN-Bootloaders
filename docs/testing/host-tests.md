# Host tests

Unity/CTest suites for the shared pure logic, built for the PC. No ESP-IDF or
hardware needed.

```sh
cmake -S tests -B build-host && cmake --build build-host && ctest --test-dir build-host -C Debug --output-on-failure
```

or step by step:

```sh
cmake -S tests -B build-host
cmake --build build-host --config Debug
ctest --test-dir build-host -C Debug --output-on-failure
```

`-C Debug` is needed with multi-config generators (the Visual Studio default
on Windows) and ignored by single-config ones. CI
(`.github/workflows/esp32-build.yml`, [build.md](../getting-started/build.md#ci-and-releases))
already runs all CTest suites.

## What they cover

- The shared pure-logic core in `src/boot/`: protocol engine (`test_can_update`,
  including the INFO / SERIAL reply encoding as golden frames at text lengths
  0, 10 and 32, the engine's byte-exact NAK of `0x0B` with the session
  untouched in every phase, and a short `0x0B` frame NAKed as malformed), CRC32,
  config-block parser, **`test_serial_record`** (the unit serial record: valid
  and 32-character records, every rejection including a serial byte outside
  printable ASCII, erased and all-zero flash, and the shared 44-byte golden
  record for `A7-000-IDU`), **`test_board_profile`** (both SOLO golden 24-byte v1
  records and the 56-byte v2 records (ODU, IDU, Interaction) in `tests/vectors/board_profile_v2.txt`,
  v1 read through a v2-sized buffer, default fallback, invalid
  header/CRC/rules for both versions, hold-HIGH and I2C rules, reserved fields
  and unused write pairs, high GPIOs, both encoders and bitrate codes),
  **`test_i2c_bitbang`** (the bit-banged I2C safe writes against a simulated
  open-drain bus and slave: exact bit sequence of one write, NACK, UM10204 bus
  clear with idle/stuck/permanently stuck SDA, clock-stretch budget, the SOLO
  ODU sequence and the 4,475 us worst-case bound), app-control codec (`test_app_control`, with golden
  vectors shared with `can_flash.py --selftest`, including EXIT_UPDATER's request
  and its updater-only reply classification including the legacy NAK), the otadata
  slot decision (`test_ota_select`: VALID, NEW, PENDING with and without an older
  VALID entry, erased, bad CRC, sequence wrap), package parser
  (`test_update_pkg`), boot counter, and the RA4M1 image validator kept as
  prior art.
- The SLCAN codec in `components/slcan_codec/`.
- **Host/node integration:** `test_can_flash_host` compiles
  `components/can_flash_host/` against the real node engine with a simulated
  CAN bus, RAM slot and fake clock (loss/retry/wrap, CRC and discovery tests).
  The suite includes >256 KB/wrap recovery, lost/duplicate DATA, lost
  intermediate and final ACKs, final-frame loss, node reset/restart,
  CRC/image rejection, size/timeout errors, three-node discovery, mixed app/updater discovery
  (`can_flash_host_discover`) and every
  name length 0..32. The SERIAL query (`can_flash_host_serial`) is covered for
  a provisioned serial at every length, none provisioned, an older updater's
  NAK, silence, a running app, a short burst, non-zero padding, an oversized
  length, a malformed DLC, non-printable bytes, frames of other traffic inside
  the INFO and SERIAL replies, a slow burst against the attempt deadline, an
  abandoned transfer (read on the second attempt, session untouched) and
  discovery with a node mid-transfer (listed, serial unknown, one extra
  window). The fake node restates the updater's 2 s quiet rule; the rule's own
  code in `node_updater/main/main.c` is bench-tested, not host-tested. A 5099-byte deterministic image was cross-checked against
  the actual Python `CanFlasher`: all **857 frames / 6856 payload bytes**
  (HELLO through GO, including padding and sequence bytes) matched, CRC32
  `0xBBCFA65A`.
- **Recovery counters:** threshold, sticky trip, clear, one-use clean marks,
  RTC garbage, every single weak programmed bit, erased/garbage logs, and
  full-log wrap ([recovery.md](../concepts/recovery.md)).

Builds and host tests do not prove real EN timing, early bootloader GPIO
holds, I2C safe writes reaching a real EMC2305, USB 1200-baud ROM entry, TWAI retry, RTC retention, brownout
flash behaviour, HTTP task stack headroom, watchdogs, NVS interruption or real
GPIO/CAN timing: run the [bench tests](bench/README.md) before deployment.

Other host-side checks: `can_flash.py --selftest`
([tools/can-flash/README.md](../../tools/can-flash/README.md#selftest)) and
the package vector / `ecb_pkg.py info`
([tools/pkg/README.md](../../tools/pkg/README.md#parser-interoperability-vector)).
