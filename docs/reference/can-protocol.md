# CAN Update Protocol v1

The node updater speaks the same **CAN Update Protocol v1** as the RA4M1
bootloader on `version/c-cpp/ra4m1`. The engine (`src/boot/can_update.c`,
frame layouts in `src/boot/can_update.h`) is shared, host-tested pure C
behind a slot HAL. Hosts: `tools/can-flash/can_flash.py` (Python) and
`components/can_flash_host` (C, used by the brain).

## Frames

Classic CAN 2.0B, 11-bit IDs, every frame DLC 8, unused bytes `0xFF`. Default
IDs `0x79E` (host→board) / `0x79F` (board→host), or a per-device pair from
the `cancfg` block (same 80-byte v2 format the RA4M1 parses,
`src/boot/dfu_config.h`; [provisioning](../guides/provisioning-can-ids.md)).
Required order: `HELLO → SIZE → ERASE → DATA windows → VERIFY → GO`, 2 KB
ACK-paced windows, CRC32 (IEEE/zlib) over the image, plus `INFO (0x07)` for
discovery (`--scan`) and `SERIAL (0x0B)` for the per-board unit serial.

| Cmd | byte0 | Payload | Notes |
|-----|-------|---------|-------|
| HELLO | `0x01` | byte1 = protocol version (`0x01`) | ACK: byte3 = bootloader version, bytes4..7 = app slot size (uint32 LE, ESP32-S3: `0x001C0000` = 1,835,008) |
| ERASE | `0x02` | — | ESP32-S3: opens the OTA slot and answers at once (sectors are erased as DATA reaches them); hosts wait up to 15 s |
| DATA | `0x03` | byte1 = seq (uint8, mod 256 over the whole transfer), bytes2..7 = 6 image bytes | no per-frame reply |
| SIZE | `0x04` | bytes2..5 = image size (uint32 LE) | |
| VERIFY | `0x05` | bytes2..5 = CRC32 of image (uint32 LE, IEEE/zlib) | |
| GO | `0x06` | — | boot the application |
| INFO | `0x07` | — | updater identifies itself (5-frame reply) |
| APP_INFO | `0x08` | byte1 = protocol version | answered by a **running app** only (9-frame reply) |
| ENTER_UPDATER | `0x09` | byte1 = protocol version, bytes2..5 = key `0xB007CAFE` (uint32 LE) | running app ACKs, then restarts into its updater |
| EXIT_UPDATER | `0x0A` | byte1 = protocol version, bytes2..5 = key `0xB007CAFE` (uint32 LE) | answered by the **parked updater** only (`c-cpp-esp32-v1.4.0`+): ACKs, then restarts into the app `otadata` selects. See [EXIT_UPDATER](#exit_updater-releasing-a-parked-node) |
| SERIAL | `0x0B` | — | answered by the **parked updater** only (`c-cpp-esp32-v1.5.0`+): its unit serial (5-frame reply). See [SERIAL](#serial-the-unit-serial) |

Replies: ACK `{0x79, cmd_echo, 0x00, arg, ...}` / NAK `{0x79, cmd_echo, err, arg, ...}`
with err `0x01` unexpected seq (arg = seq to rewind to), `0x02` flash failure,
`0x03` CRC mismatch, `0x04` size out of bounds, `0x05` bad state, `0x06` image
rejected by the target, `0x07` no bootable app (EXIT_UPDATER only). Every
EXIT_UPDATER NAK of a v1.4.0+ updater carries arg `0x0A`; a legacy updater's
unknown-command NAK (`err 0x05`, arg `0x00`) means "updater too old".

**Windows:** one window = one 2048-byte flash block = 342 DATA frames
(341×6 + 1×2 bytes; the final image block may be short). Individual DATA
frames get no reply; after a full window the host must wait for the window
ACK/NAK. On NAK `0x01` the host rewinds to the window containing the
requested seq and resends it from the start.

## ESP32-S3 deltas

All handled by `tools/can-flash` on this branch (the wire format is unchanged):

- HELLO announces a **1.75 MB** slot (896 windows). Window start seqs repeat
  every 128 windows, so hosts resolve a rewind NAK against the current/next
  window only.
- New NAK code **`0x06`** on VERIFY: the CRC matched, but `esp_ota_end`
  rejected the image (not an esp32s3 app, bad SHA-256).
- ERASE answers immediately; flash sectors are erased as DATA reaches them.

## INFO and discovery

The INFO reply is 5 frames: header `{0x79, 0x07, name_len, ver, FF…}` + the
32-byte product-name field. INFO's five frames are unnumbered: an
incomplete burst is retried (or a scan miss), not guessed. The C host skips
frames on other IDs that arrive between the reply's frames (a bus with running
apps is never quiet) and gives up only at the attempt's deadline or on a frame
on the reply ID that is not DLC 8; `can_flash.py --scan` still counts a foreign
frame inside the INFO burst as a miss.
Provisioned names are ASCII, at most 32 bytes; unprovisioned boards answer
with an empty name. The reply layout is encoded in one place,
`can_update_encode_text_reply()` (`src/boot/can_update.c`), shared with SERIAL
and pinned by golden frames in `tests/test_can_update.c`.

**INFO is answered in every phase, also between the DATA frames of a
transfer.** That is deliberate: existing hosts depend on it, so the quiet time
described under [SERIAL](#serial-the-unit-serial) applies to SERIAL only. The
consequence is a rule for whoever operates the bus: **do not scan or query a
bus while another master is flashing on it.** A query sent on a command ID that
master is streaming DATA on collides with its frames (same ID, different data:
bit errors), and the five-frame INFO reply competes with DATA for
the node's TX queue and service loop; both show up as window rewinds, or as a
failed flash once the retries run out.

A scan (`can_flash_host_scan`, updaters only) sends INFO to each candidate
command ID and listens on **any** standard reply ID, because a board's reply
ID is arbitrary; it requires the header plus four name frames on the same ID.
The discovery scan (`can_flash_host_discover`, used by the brain's
`/node/scan`) also finds **running apps**: see
[Discovering apps and updaters](#discovering-apps-and-updaters). Default
candidates: the band
`0x700..0x71F`, plus `0x79E`, plus the known-device command IDs
`0x01, 0x03, 0x05, 0x07, 0x09`. Multiple parked nodes need distinct command
IDs and unambiguous reply IDs. Brain specifics:
[`/node/scan`](brain-http-api.md#get-nodescan); PC: `can_flash.py --scan`
([tool README](../../tools/can-flash/README.md#discovering-multiple-parked-boards---scan)).

## SERIAL: the unit serial

`SERIAL (0x0B)` asks a parked updater for the board's **unit serial** (for
example `S3-001-IDU`): the 44-byte record at `cancfg + 0x100`
([layout](board-profile.md#unit-serial-record), `src/boot/serial_record.h`).
The serial is per board; the INFO name is per product.

| | Frames (all DLC 8) |
|---|---|
| Request | `{0x0B, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}` on the node's command ID (padding and filtering as INFO) |
| Reply, frame 0 | `{0x79, 0x0B, serial_len, 0x01, 0xFF, 0xFF, 0xFF, 0xFF}` on the reply ID; byte 3 is the protocol version |
| Reply, frames 1..4 | the 32-byte serial field, `0x00`-padded past `serial_len` |
| No serial provisioned | the same five frames with `serial_len` 0 and 32 zero bytes |
| Updater without SERIAL (`c-cpp-esp32-v1.4.0` and older) | one frame, the unknown-command NAK `{0x79, 0x0B, 0x05, 0x00, ...}` |

The updater validates the record (magic, version, length `0..32`, CRC, and
every serial byte printable ASCII `0x20..0x7E`), so no control character ever
reaches a CAN reply, a USB string or a host terminal; the naming pattern is the
provisioning side's business. A missing, erased or invalid record is "no
serial", never an error.

Like INFO, SERIAL is answered by the integration layer
(`node_updater/main/main.c`), not by the engine's frame handler, and never
changes an update session. Only an 8-byte `0x0B` frame is a query: a shorter
one goes to the engine and gets its malformed-frame NAK
`{0x79, 0x0B, 0x05, 0x00, ...}`. Two rules differ from INFO:

- **SERIAL is never session activity.** Answering it must not refresh an idle
  timeout, a last-frame timestamp or a stay-in-updater timer, in any phase:
  otherwise a master polling serials could hold a stranded session open. The
  ESP32-S3 updater keeps no such timer (it stays parked until GO or
  EXIT_UPDATER), and the engine's state is byte-for-byte unchanged by `0x0B`
  (`tests/test_can_update.c`). INFO's behaviour is unchanged.
- **A device may stay silent while a firmware transfer is in flight.** The
  ESP32-S3 updater does, and decides it by time, not by session phase: it does
  not answer SERIAL for **2 s after each DATA frame it receives and after the
  ERASE ACK** (`SERIAL_QUIET_AFTER_DATA_MS` in `node_updater/main/main.c`), and
  answers at any other time. Its reply is five frames into an 8-frame TX queue;
  while the host's back-to-back DATA frames win arbitration that queue can
  fill, and a full queue blocks the service loop (50 ms per frame) long enough
  to overflow the 64-frame RX queue and drop DATA. The updater has no session
  timeout, so a phase test would leave a node whose transfer was abandoned
  answering INFO but never SERIAL until the next HELLO, EXIT_UPDATER or reset;
  with the time test it answers again 2 s after the last DATA frame, in
  whatever phase the session was left. DATA that arrives after the final image
  byte (a host resending its last window) keeps it silent just the same.
  SERIAL itself never restarts the 2 s. The polled RA4M1 bootloader stays
  silent during a transfer for the same reason.

A **running app never answers `0x0B`** (the app-control codec parses it as no
app-control opcode), so hosts ask only a node that discovery reports as
`updater`; a running app reads the record itself
([guide](../guides/writing-a-node-app.md#reading-the-unit-serial)).

Hosts accept a reply only if all five frames arrive with DLC 8, frame 0 byte 3
is `0x01`, `serial_len` is at most 32, every serial byte is printable ASCII and
the bytes past `serial_len` are all `0x00`. Anything else is **serial
unknown**, which is not a failure and never a non-zero exit: a NAK header is a
definitive "no SERIAL support" (an updater that predates the command) and is
not retried; silence means no updater on those IDs or one that received DATA
within the last 2 s; a short, malformed or shifted burst is retried, not
guessed, because the five frames are unnumbered like INFO's. Frames on other
IDs between the reply's frames are skipped by both hosts. A reply with
`serial_len` 0 is a different answer, "none provisioned".
`can_flash_host_serial()` (C) reports `known` plus the length and text and
returns `OK` for all of these; each of its up to four attempts ends 2 s after
its send, so a query takes at most 8 s, and a node whose transfer has just
stopped is read on the second attempt. `can_flash.py --info` prints a
`SERIAL:` line (`unknown (no valid SERIAL reply)` for every unknown case) and
`--scan` a `SERIAL` column. Hosts sanitise device-supplied names and serials
before printing them.

## App control: APP_INFO and ENTER_UPDATER

A running app (`examples/node_app`) answers `APP_INFO (0x08)` and
`ENTER_UPDATER (0x09)` instead of INFO; the updater NAKs those as unknown
commands, so a host tells app from updater (`src/boot/app_control.h`).
A running app built on `examples/node_app` (`main/can_service.c`) answers
two native single-frame commands on the node's own update IDs (no ISO-TP):

- **APP_INFO (`0x08`)**: a 9-frame reply with the app's project name and
  version (ESP app descriptor);
- **ENTER_UPDATER (`0x09`, key `0xB007CAFE`)**: ACK, then a clean restart into
  the updater (`can_updater_client_enter_updater()`; not a recovery crash).

It never answers HELLO/INFO/... (it is not an updater). App-control replies
keep the ACK/NAK layout with arg = `0xA5` (the app marker). The APP_INFO ACK
is 9 frames: header `{0x79, 0x08, 0x00, 0xA5, proto, version_len, project_len, check}`,
then the 32-byte version field and the 32-byte project-name field (4 frames
each, `0x00`-padded); `check` = low byte of CRC32 over header bytes 4..6 plus
both fields, so a partial or foreign burst is rejected
(`src/boot/app_control.h`).

### Telling app, updater and silence apart

The updater's engine NAKs both opcodes as unknown commands,
`{0x79, cmd, 0x05, 0x00, ...}` (`err 0x05, arg 0x00`), in every phase without
touching its session. So:

| Reply to APP_INFO / ENTER_UPDATER | Meaning |
|---|---|
| ACK/NAK with arg `0xA5` | a running app with the CAN service |
| NAK err `0x05`, arg `0x00` | the updater (already parked) |
| silence | neither: no node on those IDs, or an app without the CAN service (e.g. `examples/bench_app`) |

### Discovering apps and updaters

`can_flash_host_discover` probes each candidate command ID (same set as the
INFO scan) with **APP_INFO** once, listening on any standard reply ID for one
300 ms window, ignoring extended, RTR and error frames:

| First valid frame | Result |
|---|---|
| APP_INFO ACK header (arg `0xA5`) followed by a complete, check-valid 9-frame burst on the same ID | `app`: project, version, protocol; reply ID = that burst's ID |
| NAK err `0x05`, arg `0x00` | `updater`: the usual INFO exchange follows on the same ID for name and protocol, then one SERIAL query on that pair |
| nothing, or a partial/corrupt/foreign burst | skipped |

Silent IDs cost one window, so a default scan is still about 38 x 300 ms
(11.4 s); responders cost no extra waiting except a parked updater's INFO and
SERIAL round trips. Every updater answers SERIAL at once, with its serial or,
if it predates the command, the unknown-command NAK, so an older updater is
listed exactly as before with its serial unknown; only an updater that
received DATA or acknowledged ERASE within the last 2 s stays silent, lets that
one extra window run out and is listed without a serial. Stale frames are
flushed without waiting for a quiet bus, since running apps keep the bus busy,
and frames on other IDs inside an INFO or SERIAL reply are skipped. Nodes still
need distinct command IDs. Do not run a discovery while another master is
flashing on the bus ([INFO and discovery](#info-and-discovery)).

Hosts send ENTER_UPDATER (up to three 0.5 s attempts) and, on an app ACK, wait
1.5 s for the updater to boot before INFO/HELLO.

## EXIT_UPDATER: releasing a parked node

`EXIT_UPDATER (0x0A)` is the inverse of ENTER_UPDATER and the one command that
leaves the updater without flashing. It is **answered by the parked updater**
(`src/boot/can_update.c`) and is a single frame on the node's own update pair:

| | Frame |
|---|---|
| Request | `{0x0A, 0x01, 0xFE, 0xCA, 0x07, 0xB0, 0xFF, 0xFF}` (version `0x01`, key `0xB007CAFE` uint32 LE, as ENTER_UPDATER) |
| ACK | `{0x79, 0x0A, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF}` |
| NAK err `0x05` | `{0x79, 0x0A, 0x05, 0x0A, ...}`: wrong version, key or DLC, or GO has already activated a slot. An HELLO..VERIFY session in any phase does **not** block EXIT: it is aborted (the OTA handle closed) and the slot it wrote is not the one `otadata` selects |
| NAK err `0x07` | `{0x79, 0x0A, 0x07, 0x0A, ...}`: nothing bootable, `otadata` selects no slot the bootloader would start (the node stays parked, any session untouched) |
| NAK err `0x02` | `{0x79, 0x0A, 0x02, 0x0A, ...}`: the recovery counters could not be cleared (the node stays parked) |
| legacy NAK | `{0x79, 0x0A, 0x05, 0x00, ...}`: an updater from `c-cpp-esp32-v1.3.0` or earlier does not know the command (arg `0x00`, not `0x0A`): hosts report "updater too old, reinstall over USB" |

On an ACK the updater has already cleared both recovery counters (`bootcnt` and
the RTC record, read-back verified, exactly as before GO), so the restart does
not count towards the next three-reset recovery; the ACK leaves the bus, then
it restarts. **`otadata` is never written**: the bootloader boots the app it
already selects.

"Bootable" is decided the way the bootloader will decide at that restart
(`src/boot/ota_select.c: ota_select_boot_slot`, host-tested, from ESP-IDF v5.3's
`bootloader_utility_get_selected_boot_partition`; `node_updater/main/main.c`
adds the `esp_image_verify`), not by reading a state byte. The check is
conservative: only the slot `otadata` selects is considered.

1. Read both `otadata` entries. An entry in state `PENDING_VERIFY` counts as
   `ABORTED` (the bootloader marks it so before choosing, because rollback is
   enabled); `INVALID`, `ABORTED`, a bad CRC or sequence `0xFFFFFFFF` never
   qualify. `NEW` and `VALID` qualify.
2. The highest valid sequence wins (a plain unsigned comparison, as in the
   bootloader); its slot is `(seq - 1) % ota partition count`. An older valid
   entry still qualifies when a newer one was aborted.
3. That slot's image must pass the bootloader's own image check
   (`esp_image_verify`), otherwise the restart would just land in the updater
   again.

So a node whose app was **app-requested into the updater**
(`can_updater_client_enter_updater()`, ENTER_UPDATER) has an erased `otadata`:
EXIT answers `0x07` and only a CAN flash (GO) leaves. A node **parked by the
recovery counters** (for example by a shared reset, see
[recovery.md](../concepts/recovery.md#shared-reset-and-exit_updater)) keeps its
`otadata`, so EXIT returns it to the app it was running. A node whose app was
still `PENDING_VERIFY` when the counters tripped is rolled back by EXIT to its
older VALID entry (the bootloader writes `ABORTED` for the pending one); with no
older entry it answers `0x07`.

A **running app never answers `0x0A`**: the app-control codec parses it as no
app-control opcode, so the node stays silent (never an ACK with arg `0xA5`),
and an app that did not restart cannot be mistaken for one that did. Hosts
therefore send it only after discovery says "updater":

```text
discover (APP_INFO probe / INFO scan)  ->  node is "updater"
  -> EXIT_UPDATER on its pair (3 attempts, 2 s each: the updater verifies its app first)
       ACK            -> released; wait for the app (APP_INFO)
       NAK 0x07/0x02  -> stays parked; flash an image / retry
       NAK 0x05 + arg 0x0A -> bad request, or GO already activated a slot
       NAK 0x05 + arg 0x00 -> legacy updater: too old, reinstall over USB
       silence        -> re-probe APP_INFO for ~5 s (the app needs seconds to start TWAI):
                         app answers      -> released (ACK lost)
                         updater answers  -> not released
                         nothing          -> absent, or not in its updater
```

A reply that arrives after its attempt's window is classified by the next
attempt's flush, not discarded. After a recovery pulse train keep trying for at
least 3 s after the last pulse: the updater needs that long to boot.

Hosts: `can_flash_host_exit_updater()` (C; outcomes `OK` (with `result.ack_lost`),
`NAK` with `result.nak`, `UPDATER_OLD`, `IN_UPDATER`, `TIMEOUT`) and
`can_flash.py --exit-updater` (`released`, `released_ack_lost`, `no_app`,
`flash_error`, `bad_state`, `updater_too_old`, `not_acknowledged`, `absent`).

## Host implementations and known limits

`components/can_flash_host/include/can_flash_host.h` documents the portable
C API and typed diagnostics. The host tests run against the **real**
`src/boot/can_update.c`, not a permissive Python fake. Four attempts, 2 s
ordinary ACK, 15 s ERASE, 150 ms quiet drain, 2048-byte windows and current/
next-window rewind resolution match the Python defaults. The ESP-IDF adapter
rounds the 1 ms early receive poll up to one RTOS tick so it actually yields.
A continuously busy receive drain is bounded at 2 s rather than hanging.

Intentional differences / protocol limits:

- The Python `_command` calls commands idempotent; the real engine accepts
  SIZE, ERASE and VERIFY only in their exact phase. Losing those ACKs can
  cause a retry to get STATE. Restart the full upload rather than treating
  that NAK as success. A lost GO ACK is ambiguous: the app may already run.
- The Python host retries a lost final DATA ACK, but the real node is already
  TRANSFERRED and rejects DATA. The C host first probes VERIFY on a final
  DATA timeout: ACK proves delivery and CRC; STATE safely permits DATA retry;
  CRC/image rejection fails closed. It does not send VERIFY again after ACK.
- SIZE is sent even if the announced slot is smaller, obtaining the node's
  authoritative SIZE NAK rather than a Python-side size exception. No ERASE
  follows a rejected SIZE.
- INFO's unnumbered frames: see above.

Host verification: [host-tests.md](../testing/host-tests.md).
