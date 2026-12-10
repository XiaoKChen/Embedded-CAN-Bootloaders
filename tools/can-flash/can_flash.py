#!/usr/bin/env python3
"""Host-side CAN flashing tool for the Arduino UNO R4 Minima CAN bootloader.

Streams a .bin application image to the bootloader over classic CAN 2.0B
(11-bit IDs, DLC 8) using the CAN Update Protocol v1:

    HELLO -> SIZE -> ERASE -> DATA windows -> VERIFY -> GO

On the ESP32-S3 nodes it also speaks the app-control extension to a RUNNING
app (examples/node_app): --app-info identifies it, --enter-updater parks it
in the CAN updater on the same IDs.

Run with no arguments to launch the interactive Textual TUI; pass any flag
(or a firmware path) to run headless exactly as before. See README.md in this
directory for wiring, TUI/CLI usage, and adapter-specific notes.

Requires Python 3.9+, python-can >= 4.0, pyserial >= 3.0, can-isotp >= 2.0, and textual >= 0.60.
"""

# /// script
# requires-python = ">=3.9"
# dependencies = ["python-can>=4.0", "pyserial>=3.0", "can-isotp>=2.0", "textual>=0.60"]
# ///

import argparse
import errno
import os
import struct
import sys
import threading
import time
import zlib

import can

# ---------------------------------------------------------------------------
# CAN Update Protocol v1 constants (frozen -- must match the bootloader)
# ---------------------------------------------------------------------------
PROTOCOL_VERSION = 0x01

DEFAULT_ID_TX = 0x79E          # host -> bootloader
DEFAULT_ID_RX = 0x79F          # bootloader -> host
DEFAULT_BITRATE = 250_000
DEFAULT_RETRIES = 3

# Discovery (--scan): each parked board may listen on its own boot_cmd_id and
# reply on its own boot_reply_id (assigned at provisioning; 0x79E/0x79F if
# unset). --scan INFO-probes a band of candidate cmd IDs while listening on ANY
# reply id, since a board's reply id is arbitrary. Default band + legacy 0x79E.
CAN_ID_MAX = 0x7FF             # 11-bit standard identifier ceiling
DEFAULT_SCAN_FROM = 0x700      # inclusive
DEFAULT_SCAN_TO = 0x71F        # inclusive
SCAN_PROBE_TIMEOUT_S = 0.3     # short per-cmd-id INFO deadline (keeps scan fast)

# Known-device host->boot cmd IDs, provisioned by the ESP-Prog-2 flasher from the
# airform-server-dev BOARDS table (each board's board.rx; ODU/IDU overlap, so the
# unique set is these five). Always probed by --scan so provisioned known boards
# are found without --scan-from/--scan-to (like the legacy 0x79E).
KNOWN_DEVICE_CMD_IDS = (0x01, 0x03, 0x05, 0x07, 0x09)

# TUI defaults: the bare `uv run can_flash.py` launch pre-fills these.
DEFAULT_INTERFACE = "socketcan"
DEFAULT_CHANNEL = "can0"

CMD_HELLO = 0x01
CMD_ERASE = 0x02
CMD_DATA = 0x03
CMD_SIZE = 0x04
CMD_VERIFY = 0x05
CMD_GO = 0x06
CMD_INFO = 0x07                # identify a parked bootloader (5-frame reply)

# App-control extension (src/boot/can_update.h, app_control.h): answered only
# by a RUNNING app; the updater NAKs both as unknown commands (err 0x05, arg 0).
CMD_APP_INFO = 0x08            # identify a running app (9-frame reply)
CMD_ENTER_UPDATER = 0x09       # running app ACKs, then restarts into its updater
# Release extension: answered only by the PARKED updater; an app stays silent. ACK arg 0x00;
# every NAK of a v1.4.0+ updater carries arg 0x0A, a legacy updater's unknown-command NAK arg 0x00.
CMD_EXIT_UPDATER = 0x0A        # updater ACKs, then restarts into its selected app
EXIT_NAK_ARG = 0x0A
EXIT_ATTEMPTS = 3
EXIT_TIMEOUT_S = 2.0           # per attempt: the updater verifies a 1.75 MB slot first
APP_BOOT_WAIT_S = 5.0          # after an unanswered EXIT: wait this long for the app to answer
APP_MARKER = 0xA5              # byte3 (arg) of every app reply
ENTER_KEY = 0xB007CAFE         # ENTER_UPDATER bytes2..5, uint32 LE
APP_INFO_FIELD = 32            # esp_app_desc_t version / project_name
APP_INFO_BYTES = 8 + 2 * APP_INFO_FIELD   # header + both fields = 9 frames
APP_TIMEOUT_S = 0.5            # a running app answers from a task within ms
UPDATER_BOOT_WAIT_S = 1.5      # ENTER_UPDATER ACK -> updater answering INFO

# INFO reply: 1 header frame + the 32-byte product-name field, 8 bytes/frame.
INFO_NAME_FIELD = 32
INFO_NAME_FRAMES = INFO_NAME_FIELD // 8

# Unit serial query: answered only by the PARKED updater, framed like INFO: header
# {0x79, 0x0B, serial_len, 0x01, FF x4} + the 32-byte serial field (0x00-padded). An updater
# that predates it NAKs the unknown command {0x79, 0x0B, 0x05, 0x00, ...}; anything but the
# full reply with header byte3 == 0x01 means "serial unknown".
CMD_SERIAL = 0x0B
SERIAL_FIELD = 32
SERIAL_FRAMES = SERIAL_FIELD // 8

REPLY_MAGIC = 0x79             # byte0 of every bootloader reply
ACK = 0x00                     # byte2 == 0x00 means ACK, anything else is a NAK err code

ERR_UNEXPECTED_SEQ = 0x01      # arg = seq to rewind to
ERR_FLASH_FAILURE = 0x02
ERR_CRC_MISMATCH = 0x03
ERR_SIZE_BOUNDS = 0x04
ERR_BAD_STATE = 0x05
ERR_IMAGE_REJECTED = 0x06      # CRC ok, target refused the image (ESP32: not a valid esp32s3 app)
ERR_NO_APP = 0x07              # EXIT_UPDATER: nothing bootable (rolled-back/pending/erased); stays parked

ERR_NAMES = {
    ERR_UNEXPECTED_SEQ: "unexpected sequence number",
    ERR_FLASH_FAILURE: "flash write/erase failure",
    ERR_CRC_MISMATCH: "CRC mismatch",
    ERR_SIZE_BOUNDS: "image size out of bounds",
    ERR_BAD_STATE: "command received in bad state",
    ERR_IMAGE_REJECTED: "image rejected by the target (not a valid app for this chip?)",
    ERR_NO_APP: "no bootable app (otadata selects none; the node stays in its updater)",
}

FRAME_DLC = 8
PAD_BYTE = 0xFF

FLASH_BLOCK_SIZE = 2048        # one DATA window fills exactly one flash block
DATA_BYTES_PER_FRAME = 6       # DATA frame: cmd, seq, then 6 image bytes
FRAMES_PER_WINDOW = (FLASH_BLOCK_SIZE + DATA_BYTES_PER_FRAME - 1) // DATA_BYTES_PER_FRAME  # 342
SEQ_MODULUS = 256

ACK_TIMEOUT_S = 2.0            # ordinary command / window ACK
ERASE_TIMEOUT_S = 15.0         # ERASE wipes 120 blocks and takes seconds
SEND_TIMEOUT_S = 2.0           # give a full local TX queue this long to drain

# A NAK must be noticed before ~256 frames follow the offending one: seq is
# uint8 and a 342-frame window wraps, so frame 256 of a window repeats the
# window-start seq and a deeply buffered resend tail would be silently
# accepted as a fresh window start. A short blocking poll every few frames
# bounds how far the host can run ahead of the replies.
EARLY_POLL_EVERY_FRAMES = 32
EARLY_POLL_TIMEOUT_S = 0.001

# ESP32-S3 updater: one OTA slot of partitions.csv (1.75 MB = 896 windows),
# announced in the HELLO ACK.
EXPECTED_SLOT_SIZE = 0x001C_0000

# ---------------------------------------------------------------------------
# Airform RPC: reboot a RUNNING app into the CAN bootloader (no ACK expected)
# ---------------------------------------------------------------------------
# The A7-IDU-Controller app exposes an Airform route registered as
#   server.add_route("/enter_bootloader", enterCANBootloader)
# whose handler writes the CAN-update handoff magic and calls NVIC_SystemReset()
# WITHOUT sending any response. So this is fire-and-forget: send the request,
# then wait for the board to reboot into the bootloader.
#
# The request is a Uart_Packet, serialized exactly as the Uart_Communication
# library's Packet.cpp Uart_Packet::serialize() does:
#   [header u8=0x55]
#   [address_size u16 BE][address bytes (the route path, no NUL)]
#   [body_size u16 BE][body bytes]
#   [crc u8]
# The CRC is XOR of the header, both body_size bytes, and every body byte --
# the address bytes are NOT part of the CRC (see Packet.cpp calculateCRC()).
# For "/enter_bootloader" with an empty body the packet is 23 bytes, which
# exceeds one 8-byte CAN frame, so it is sent as standard ISO-TP 15765-2
# (First Frame + Consecutive Frames, honoring the board's Flow Control frame).
ENTER_BOOTLOADER_PATH = "/enter_bootloader"
UART_PACKET_HEADER = 0x55            # Uart_Packet::HEADER_VALUE

DEFAULT_BOARD_RX = 0x07              # host -> board CAN ID (IDU Controller RX)
DEFAULT_BOARD_TX = 0x08              # board -> host CAN ID (Flow Control / TX)

ISOTP_SEND_TIMEOUT_S = 2.0          # ISO-TP transfer (FF + FC + CFs) deadline
REBOOT_WAIT_S = 2.0                 # let the MCU reset and the bootloader boot

# --selftest parameters
SELFTEST_CHANNEL = "can_flash_selftest"
SELFTEST_IMAGE_SIZE = 2 * FLASH_BLOCK_SIZE + 1003  # 2 full windows + short final window/frame
SELFTEST_DROP_FRAME = 400      # fake bootloader "loses" this frame once -> forces a rewind NAK
SELFTEST_ERASE_DELAY_S = 0.2

# --selftest scan parameters: fake boards on distinct cmd/reply id pairs (reply
# ids deliberately NOT the legacy 0x79F and outside the probed band, to prove the
# broad listen captures replies on arbitrary ids). The third board sits on a
# known-device cmd id (0x07) reachable only via KNOWN_DEVICE_CMD_IDS, proving the
# default scan covers provisioned known boards without --scan-from/--scan-to.
SELFTEST_SCAN_CHANNEL = "can_flash_scan_selftest"
SELFTEST_SCAN_TIMEOUT_S = 0.2
# Serial per board: a provisioned one, none provisioned (""), and an updater that
# predates SERIAL (None: it NAKs the command, so the scan shows it as unknown).
SELFTEST_SCAN_BOARDS = [
    (0x700, 0x711, "IDU-Controller-A", "S3-001-IDU"),
    (0x705, 0x7AB, "Sensor-Node-B", ""),
    (0x07, 0x7CD, "Known-Device-C", None),
]


class FlashError(Exception):
    """Fatal protocol or transport error; aborts the flash with exit code 1."""


# ---------------------------------------------------------------------------
# Frame geometry (shared by the host flasher and the selftest fake bootloader)
# ---------------------------------------------------------------------------
def window_count(image_size):
    return (image_size + FLASH_BLOCK_SIZE - 1) // FLASH_BLOCK_SIZE


def window_frame_count(image_size, window):
    block_bytes = min(FLASH_BLOCK_SIZE, image_size - window * FLASH_BLOCK_SIZE)
    return (block_bytes + DATA_BYTES_PER_FRAME - 1) // DATA_BYTES_PER_FRAME


def frame_payload_range(image_size, frame_index):
    """Map a global DATA frame index to (image byte offset, valid byte count).

    Frames never straddle a flash block: the last frame of a full window
    carries only 2 valid bytes (341 * 6 + 2 = 2048).
    """
    window, idx = divmod(frame_index, FRAMES_PER_WINDOW)
    offset = window * FLASH_BLOCK_SIZE + idx * DATA_BYTES_PER_FRAME
    valid = min(
        DATA_BYTES_PER_FRAME,
        (window + 1) * FLASH_BLOCK_SIZE - offset,
        image_size - offset,
    )
    return offset, valid


def window_start_seq(window):
    return (window * FRAMES_PER_WINDOW) % SEQ_MODULUS


def rewind_window(window, n_windows, seq):
    """Map a rewind NAK's seq to the window the bootloader wants resent.

    The bootloader is always filling either our current window or, when our
    ACK for it was lost, the next one -- never anything further away. Window
    start seqs repeat every 128 windows (342 mod 256 = 86, period 128), so
    resolving only against those two keeps the mapping unique for slots of
    any size (an ESP32 OTA slot spans 896 windows). Returns None if neither
    matches."""
    for candidate in (window, window + 1):
        if candidate < n_windows and window_start_seq(candidate) == seq:
            return candidate
    return None


def _pad_frame(data):
    return bytes(data) + bytes([PAD_BYTE]) * (FRAME_DLC - len(data))


def _err_name(err):
    return ERR_NAMES.get(err, "unknown error 0x%02X" % err)


def encode_uart_packet(path, body=b""):
    """Serialize an Airform Uart_Packet, byte-for-byte matching the device's
    Uart_Communication Packet.cpp serialize()/calculateCRC().

    Layout: header(0x55), address_size(u16 BE), address, body_size(u16 BE),
    body, crc. CRC = header XOR both body_size bytes XOR every body byte
    (the address bytes are deliberately excluded, per calculateCRC())."""
    address = path.encode("ascii")
    body = bytes(body)
    body_size = len(body)
    crc = UART_PACKET_HEADER ^ (body_size & 0xFF) ^ ((body_size >> 8) & 0xFF)
    for byte in body:
        crc ^= byte
    return (bytes([UART_PACKET_HEADER])
            + struct.pack(">H", len(address)) + address
            + struct.pack(">H", body_size) + body
            + bytes([crc]))


# ---------------------------------------------------------------------------
# App-control codec (byte-identical to src/boot/app_control.c)
# ---------------------------------------------------------------------------
def encode_app_request(cmd):
    """APP_INFO {0x08, 0x01, FF...}, ENTER_UPDATER {0x09, 0x01, key LE, FF, FF} or
    EXIT_UPDATER {0x0A, 0x01, key LE, FF, FF}."""
    tail = struct.pack("<I", ENTER_KEY) if cmd in (CMD_ENTER_UPDATER, CMD_EXIT_UPDATER) else b""
    return _pad_frame(bytes([cmd, PROTOCOL_VERSION]) + tail)


def classify_app_reply(cmd, data):
    """'app_ack' / 'app_nak' / 'updater_nak' for a reply to `cmd`, else None."""
    if len(data) != FRAME_DLC or data[0] != REPLY_MAGIC or data[1] != cmd:
        return None
    if data[3] == APP_MARKER:
        return "app_ack" if data[2] == ACK else "app_nak"
    if data[2] == ERR_BAD_STATE and data[3] == 0x00:
        return "updater_nak"
    return None


def classify_exit_reply(data):
    """Outcome of one frame answering EXIT_UPDATER, else None (not a reply to it):
    'released' (ACK), 'no_app' (0x07), 'flash_error' (0x02), 'bad_state' (0x05), all with the
    EXIT-aware arg 0x0A; 'updater_too_old' for a legacy updater's unknown-command NAK
    (0x05, arg 0x00); 'unclear' for another err with arg 0x0A. An arg 0xA5 is never an updater's."""
    if len(data) != FRAME_DLC or data[0] != REPLY_MAGIC or data[1] != CMD_EXIT_UPDATER:
        return None
    err, arg = data[2], data[3]
    if arg == EXIT_NAK_ARG and err != ACK:
        return {ERR_NO_APP: "no_app", ERR_FLASH_FAILURE: "flash_error",
                ERR_BAD_STATE: "bad_state"}.get(err, "unclear")
    if arg != 0x00:
        return None
    if err == ACK:
        return "released"
    return "updater_too_old" if err == ERR_BAD_STATE else None


EXIT_MESSAGES = {
    "released": "EXIT_UPDATER acknowledged; the node restarts into its app "
                "(check with --app-info after %.1f s)" % APP_BOOT_WAIT_S,
    "released_ack_lost": "EXIT_UPDATER: no ACK, but the node now answers as an app "
                         "(released; the ACK was lost)",
    "no_app": "EXIT_UPDATER refused: no bootable app (nothing valid is selected, or the new "
              "image was never confirmed); the node stays in its updater - reflash it",
    "flash_error": "EXIT_UPDATER refused: the recovery counters could not be cleared "
                   "(flash failure); the node stays in its updater",
    "bad_state": "EXIT_UPDATER refused: bad request, or an update was already activated",
    "updater_too_old": "EXIT_UPDATER: the updater is too old to know the command "
                       "(v1.3.0 or earlier): reinstall it over USB",
    "not_acknowledged": "EXIT_UPDATER: no reply, and the node still answers as an updater "
                        "(not released)",
    "absent": "EXIT_UPDATER: no reply and no app answered within %.0f s (node absent, or not "
              "parked in its updater: a running app never answers EXIT)" % APP_BOOT_WAIT_S,
    "unclear": "EXIT_UPDATER: the updater sent an unrecognised NAK",
}


def _app_info_check(frames):
    """Low byte of CRC32 over header bytes 4..6 plus both 32-byte fields."""
    return zlib.crc32(bytes(frames[4:7]) + bytes(frames[8:])) & 0xFF


def encode_app_info(version, project):
    """The 72-byte (9-frame) APP_INFO reply a running app sends."""
    version = version.encode("ascii")[:APP_INFO_FIELD]
    project = project.encode("ascii")[:APP_INFO_FIELD]
    frames = bytearray([REPLY_MAGIC, CMD_APP_INFO, ACK, APP_MARKER,
                        PROTOCOL_VERSION, len(version), len(project), 0])
    frames += version.ljust(APP_INFO_FIELD, b"\0") + project.ljust(APP_INFO_FIELD, b"\0")
    frames[7] = _app_info_check(frames)
    return bytes(frames)


def _app_info_field(field, length):
    """The string of a 0x00-padded field, or None when it is malformed."""
    if length > APP_INFO_FIELD or 0 in field[:length] or any(field[length:]):
        return None
    return field[:length].decode("ascii", "replace")


def decode_app_info(frames):
    """(protocol, version, project) from a complete 72-byte burst, or None for
    a partial/foreign one (bad header, lengths, padding or check byte)."""
    if (len(frames) != APP_INFO_BYTES
            or classify_app_reply(CMD_APP_INFO, frames[:FRAME_DLC]) != "app_ack"
            or frames[7] != _app_info_check(frames)):
        return None
    version = _app_info_field(frames[8:8 + APP_INFO_FIELD], frames[5])
    project = _app_info_field(frames[8 + APP_INFO_FIELD:], frames[6])
    if version is None or project is None:
        return None
    return frames[4], version, project


# ---------------------------------------------------------------------------
# Host-side flasher
# ---------------------------------------------------------------------------
class CanFlasher:
    def __init__(self, bus, id_tx, id_rx, retries, progress=None):
        self.bus = bus
        self.id_tx = id_tx
        self.id_rx = id_rx
        self.retries = retries
        # progress(fraction) is called per accepted window when set; otherwise
        # the inline stdout progress line is used (identical CLI behaviour).
        self.progress = progress

    # -- transport ----------------------------------------------------------
    def _send(self, payload):
        msg = can.Message(
            arbitration_id=self.id_tx,
            is_extended_id=False,
            data=_pad_frame(payload),
        )
        # Bursting a 342-frame window outruns the bus: socketcan surfaces the
        # backpressure either as ENOBUFS (qdisc full) or as python-can's
        # "Transmit buffer full" (socket sndbuf full -- bus.send() without a
        # timeout polls writability with ZERO wait). Pass a real timeout and
        # retry both transient cases until the queue drains.
        deadline = time.monotonic() + SEND_TIMEOUT_S
        while True:
            try:
                self.bus.send(msg, timeout=max(0.0, deadline - time.monotonic()))
                return
            except can.CanOperationError as exc:
                text = str(exc).lower()
                transient = (getattr(exc, "error_code", None) == errno.ENOBUFS
                             or "buffer full" in text
                             or "no buffer space" in text)
                if not transient:
                    raise
                if time.monotonic() >= deadline:
                    raise FlashError(
                        "local CAN TX queue stayed full for %.0f s -- frames "
                        "are not leaving the interface (bus unpowered, wiring, "
                        "or termination?); check state/errors with: "
                        "ip -details -statistics link show <channel>"
                        % SEND_TIMEOUT_S)
                time.sleep(0.002)

    def _wait_reply(self, cmd, timeout):
        """Wait for an ACK/NAK echoing `cmd`. Returns (err, arg, raw) or None on timeout."""
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            msg = self.bus.recv(remaining)
            if msg is None:
                return None
            if msg.arbitration_id != self.id_rx or msg.is_error_frame or msg.is_remote_frame:
                continue
            if msg.dlc != FRAME_DLC:
                raise FlashError(
                    "bootloader reply with bad DLC %d (protocol requires 8)" % msg.dlc)
            data = bytes(msg.data)
            if data[0] != REPLY_MAGIC or data[1] != cmd:
                continue  # stale echo from a retried command, or foreign traffic
            return data[2], data[3], data

    def _command(self, payload, name, timeout=ACK_TIMEOUT_S):
        """Send an idempotent command, retrying on timeout. NAK is fatal."""
        cmd = payload[0]
        for _ in range(self.retries + 1):
            self._send(payload)
            reply = self._wait_reply(cmd, timeout)
            if reply is None:
                continue
            err, arg, raw = reply
            if err != ACK:
                raise FlashError("%s rejected: %s (arg=0x%02X)" % (name, _err_name(err), arg))
            return raw
        raise FlashError("no reply to %s after %d attempts" % (name, self.retries + 1))

    # -- protocol steps ------------------------------------------------------
    def hello(self):
        """Handshake. Returns the announced application slot size in bytes."""
        raw = self._command(bytes([CMD_HELLO, PROTOCOL_VERSION]), "HELLO")
        boot_version = raw[3]
        slot_size = struct.unpack_from("<I", raw, 4)[0]
        if boot_version != PROTOCOL_VERSION:
            raise FlashError(
                "bootloader speaks protocol v%d, this tool speaks v%d"
                % (boot_version, PROTOCOL_VERSION))
        return slot_size

    def send_size(self, image_size):
        self._command(
            bytes([CMD_SIZE, PAD_BYTE]) + struct.pack("<I", image_size), "SIZE")

    def erase(self):
        self._command(bytes([CMD_ERASE]), "ERASE", timeout=ERASE_TIMEOUT_S)

    def send_image(self, image):
        size = len(image)
        n_windows = window_count(size)
        started = time.monotonic()
        window = 0
        attempts = 0
        while window < n_windows:
            if attempts > self.retries:
                raise FlashError(
                    "DATA window %d not accepted after %d attempts" % (window, attempts))
            reply = self._send_window(image, window)
            if reply is None:
                reply = self._wait_reply(CMD_DATA, ACK_TIMEOUT_S)
            if reply is None:
                # ACK lost or the whole window lost: resend. If the bootloader
                # HAD accepted it, the resend draws a NAK 0x01 pointing at the
                # NEXT window's start seq and the rewind below advances us.
                attempts += 1
                self._drain()
                continue
            err, arg, _ = reply
            if err == ACK:
                first = window * FRAMES_PER_WINDOW
                last_seq = (first + window_frame_count(size, window) - 1) % SEQ_MODULUS
                if arg != last_seq:
                    attempts += 1  # stale ACK from an earlier resend; resync
                    self._drain()
                    continue
                window += 1
                attempts = 0
                self._report_progress(size, window, started)
            elif err == ERR_UNEXPECTED_SEQ:
                # The bootloader NAKs every frame after a seq gap; flush the
                # burst before resending or we would misread stale NAKs.
                self._drain()
                target = rewind_window(window, n_windows, arg)
                if target is None:
                    raise FlashError(
                        "bootloader asked to rewind to unknown seq 0x%02X" % arg)
                attempts = 0 if target > window else attempts + 1
                window = target
            elif err == ERR_FLASH_FAILURE:
                # Bootloader discarded the window and stays in transfer: resend.
                attempts += 1
                self._drain()
            else:
                raise FlashError("DATA window %d rejected: %s" % (window, _err_name(err)))
        if self.progress is None:
            sys.stdout.write("\n")

    def verify(self, crc32):
        self._command(
            bytes([CMD_VERIFY, PAD_BYTE]) + struct.pack("<I", crc32), "VERIFY")

    def go(self):
        self._command(bytes([CMD_GO]), "GO")

    def query_info(self, timeout=ACK_TIMEOUT_S):
        """Ask a parked bootloader to identify itself (INFO, CMD 0x07).

        Reply is a header frame {0x79, 0x07, name_len, proto, FF...} followed by
        the 32-byte product-name field, 8 bytes/frame, 0x00-padded past name_len.
        Returns (name, name_len, protocol_version)."""
        for _ in range(self.retries + 1):
            self._drain()
            self._send(bytes([CMD_INFO]))
            header = self._wait_reply(CMD_INFO, timeout)
            if header is None:
                continue
            name_len, proto, _ = header  # byte2 = name_len, byte3 = protocol ver
            name = bytearray()
            for _ in range(INFO_NAME_FRAMES):
                msg = self.bus.recv(timeout)
                if (msg is None or msg.arbitration_id != self.id_rx
                        or msg.is_error_frame or msg.is_remote_frame
                        or msg.dlc != FRAME_DLC):
                    break
                name.extend(bytes(msg.data))
            if len(name) != INFO_NAME_FIELD or name_len > INFO_NAME_FIELD:
                continue  # short/corrupt burst -- retry the whole INFO exchange
            return name[:name_len].decode("ascii", "replace"), name_len, proto
        raise FlashError("no INFO reply after %d attempts" % (self.retries + 1))

    def query_serial(self, timeout=ACK_TIMEOUT_S):
        """Ask a parked updater for its unit serial (SERIAL, CMD 0x0B). Returns the
        serial text, "" when none is provisioned, or None when it is unknown (an
        updater without the command, or no usable reply). Never raises on silence."""
        return probe_serial(self.bus, self.id_tx, self.id_rx, timeout, self.retries + 1)

    def query_app_info(self):
        """APP_INFO to a node that may be running its app. Returns
        ('app', (protocol, version, project)) or ('updater', None) when the
        updater NAKed it (the node is already parked)."""
        return self._app_request(CMD_APP_INFO, "APP_INFO")

    def enter_updater(self):
        """ENTER_UPDATER: ('app', None) once a running app ACKed (it restarts
        into its updater), ('updater', None) when the updater answered instead
        (already parked, or a retry after a lost ACK)."""
        return self._app_request(CMD_ENTER_UPDATER, "ENTER_UPDATER")

    def exit_updater(self):
        """EXIT_UPDATER to a node parked in its updater. Returns an outcome key of EXIT_MESSAGES:
        'released', 'released_ack_lost', 'no_app', 'flash_error', 'bad_state', 'updater_too_old',
        'not_acknowledged', 'absent' or 'unclear'. Up to EXIT_ATTEMPTS sends, EXIT_TIMEOUT_S
        each (the updater verifies its app first); a reply left over from an earlier attempt is
        classified, never flushed. With no reply at all the node is re-probed with APP_INFO
        for APP_BOOT_WAIT_S: an app answering means the ACK was lost, an updater answering
        means the node was not released."""
        for _ in range(EXIT_ATTEMPTS):
            while True:  # stale frames, but keep a late EXIT reply
                msg = self.bus.recv(0.0)
                if msg is None:
                    break
                outcome = self._exit_outcome(msg)
                if outcome is not None:
                    return outcome
            self._send(encode_app_request(CMD_EXIT_UPDATER))
            deadline = time.monotonic() + EXIT_TIMEOUT_S
            while True:
                msg = self._recv_reply_frame(deadline)
                if msg is None:
                    break
                outcome = self._exit_outcome(msg)
                if outcome is not None:
                    return outcome
        probe_end = time.monotonic() + APP_BOOT_WAIT_S
        while time.monotonic() < probe_end:
            try:
                kind, _ = self.query_app_info()
            except FlashError:
                continue  # silent or still starting
            return "released_ack_lost" if kind == "app" else "not_acknowledged"
        return "absent"

    def _exit_outcome(self, msg):
        if (msg.arbitration_id != self.id_rx or msg.is_extended_id or msg.is_error_frame
                or msg.is_remote_frame):
            return None
        return classify_exit_reply(bytes(msg.data))

    def _app_request(self, cmd, name):
        answered = False  # something spoke on id_rx, never validly
        for _ in range(self.retries + 1):
            while self.bus.recv(0.0) is not None:
                pass  # stale frames; no quiet-bus wait (running apps keep it busy)
            self._send(encode_app_request(cmd))
            deadline = time.monotonic() + APP_TIMEOUT_S
            kind = data = None
            while kind is None:
                msg = self._recv_reply_frame(deadline)
                if msg is None:
                    break
                data = bytes(msg.data)
                kind = classify_app_reply(cmd, data)
                if kind is None and (msg.dlc != FRAME_DLC
                                     or (data[:2] == bytes([REPLY_MAGIC, cmd]))):
                    answered = True
            if kind is None:
                continue
            if kind == "updater_nak":
                return "updater", None
            if kind == "app_nak":
                raise FlashError("%s rejected by the running app: %s"
                                 % (name, _err_name(data[2])))
            if cmd == CMD_ENTER_UPDATER:
                return "app", None
            frames = bytearray(data)
            while len(frames) < APP_INFO_BYTES:
                msg = self._recv_reply_frame(deadline)
                if msg is None or msg.dlc != FRAME_DLC:
                    break
                frames.extend(bytes(msg.data))
            info = decode_app_info(bytes(frames))
            if info is not None:
                return "app", info
            answered = True  # partial or check-failing burst: ask again
        if answered:
            raise FlashError("invalid %s reply after %d attempts" % (name, self.retries + 1))
        raise FlashError("no %s reply after %d attempts (node absent, or its app has "
                         "no CAN service)" % (name, self.retries + 1))

    def _recv_reply_frame(self, deadline):
        """Next standard data frame on id_rx before `deadline`, else None."""
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            msg = self.bus.recv(remaining)
            if msg is None:
                return None
            if (msg.arbitration_id == self.id_rx and not msg.is_extended_id
                    and not msg.is_error_frame and not msg.is_remote_frame):
                return msg

    # -- helpers -------------------------------------------------------------
    def _send_window(self, image, window):
        """Send every DATA frame of one window, polling for an early reply
        after each frame -- the bootloader NAKs immediately on a seq gap, so
        aborting the window early avoids flooding its 4-deep RX FIFO with
        frames it will reject anyway. Returns the reply or None."""
        first = window * FRAMES_PER_WINDOW
        count = window_frame_count(len(image), window)
        for i, frame_index in enumerate(range(first, first + count)):
            offset, valid = frame_payload_range(len(image), frame_index)
            self._send(bytes([CMD_DATA, frame_index % SEQ_MODULUS])
                       + image[offset:offset + valid])
            # Block briefly every EARLY_POLL_EVERY_FRAMES frames so pending
            # NAKs are actually delivered (see the constant's comment).
            yield_now = (i % EARLY_POLL_EVERY_FRAMES) == EARLY_POLL_EVERY_FRAMES - 1
            reply = self._poll_data_reply(EARLY_POLL_TIMEOUT_S if yield_now else 0)
            if reply is not None:
                return reply
        return None

    def _poll_data_reply(self, timeout):
        """Short-poll for a DATA ACK/NAK. Returns (err, arg, raw) or None."""
        msg = self.bus.recv(timeout)
        if (msg is None or msg.arbitration_id != self.id_rx
                or msg.is_error_frame or msg.is_remote_frame
                or msg.dlc != FRAME_DLC):
            return None
        data = bytes(msg.data)
        if data[0] != REPLY_MAGIC or data[1] != CMD_DATA:
            return None
        return data[2], data[3], data

    def _drain(self, quiet_s=0.15):
        """Flush queued replies (e.g. the per-frame NAK burst after a seq gap)
        until the RX side has been quiet for `quiet_s`."""
        while self.bus.recv(quiet_s) is not None:
            pass

    def _report_progress(self, size, windows_done, started):
        done = min(windows_done * FLASH_BLOCK_SIZE, size)
        if self.progress is not None:
            self.progress(done / size)
            return
        elapsed = time.monotonic() - started
        sys.stdout.write("\r  %5.1f%%  %d/%d bytes  %.1fs"
                         % (done * 100.0 / size, done, size, elapsed))
        sys.stdout.flush()


def build_bus_kwargs(interface, channel, bitrate):
    """Assemble can.Bus kwargs, omitting interface/channel so python-can's own
    config file can supply them when the caller leaves them blank."""
    kwargs = {"bitrate": bitrate}
    if interface:
        kwargs["interface"] = interface
    if channel:
        kwargs["channel"] = channel
    return kwargs


def flash_image(bus, image, id_tx, id_rx, retries, send_go, log=print, progress=None):
    """Run the full update flow. Returns (crc32, slot_size).

    `log(text)` receives each status line (defaults to print, so the CLI output
    is unchanged); `progress(fraction)`, when given, receives the 0..1 DATA
    progress instead of the inline stdout progress line (used by the TUI)."""
    flasher = CanFlasher(bus, id_tx, id_rx, retries, progress=progress)

    slot_size = flasher.hello()
    log("HELLO ok: protocol v%d, app slot %d bytes" % (PROTOCOL_VERSION, slot_size))
    if slot_size != EXPECTED_SLOT_SIZE:
        log("  note: announced slot differs from the expected 0x%08X"
            % EXPECTED_SLOT_SIZE)
    if len(image) > slot_size:
        raise FlashError("image is %d bytes but the app slot is only %d bytes"
                         % (len(image), slot_size))

    flasher.send_size(len(image))
    log("SIZE ok: %d bytes" % len(image))

    log("ERASE... (up to %.0f s)" % ERASE_TIMEOUT_S)
    flasher.erase()
    log("ERASE ok")

    log("DATA: %d windows of up to %d bytes"
        % (window_count(len(image)), FLASH_BLOCK_SIZE))
    flasher.send_image(image)

    crc32 = zlib.crc32(image) & 0xFFFFFFFF
    flasher.verify(crc32)
    log("VERIFY ok: CRC32 0x%08X" % crc32)

    if send_go:
        flasher.go()
        log("GO sent -- application starting")
    else:
        log("GO skipped (--no-go)")
    return crc32, slot_size


# ---------------------------------------------------------------------------
# Discovery: find every parked board, each on its own boot_cmd_id/boot_reply_id
# ---------------------------------------------------------------------------
def build_scan_ids(scan_from, scan_to):
    """Candidate cmd IDs to probe: the [scan_from, scan_to] band plus the legacy
    0x79E and the known-device cmd IDs (always included), sorted and de-duplicated."""
    return sorted(set(range(scan_from, scan_to + 1))
                  | {DEFAULT_ID_TX} | set(KNOWN_DEVICE_CMD_IDS))


def probe_info(bus, cmd_id, timeout):
    """Send one INFO (CMD 0x07) on cmd_id and listen BROADLY for the 5-frame
    reply on ANY arbitration id -- a parked board's reply id is arbitrary.

    A hit is a header frame {0x79, 0x07, name_len, proto, FF, FF, FF, FF} on some
    id, followed by 4 frames on that SAME id carrying the 32-byte product-name
    field. Returns (reply_id, name, name_len, proto) or None on timeout / a
    malformed reply. The bus must be opened WITHOUT a single reply-id filter."""
    while bus.recv(0.0) is not None:
        pass  # flush stale traffic before probing this id

    bus.send(can.Message(arbitration_id=cmd_id, is_extended_id=False,
                         data=_pad_frame(bytes([CMD_INFO]))))

    deadline = time.monotonic() + timeout
    reply_id = name_len = proto = None
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        msg = bus.recv(remaining)
        if msg is None:
            return None
        if (msg.is_error_frame or msg.is_remote_frame or msg.dlc != FRAME_DLC):
            continue
        data = bytes(msg.data)
        if data[0] == REPLY_MAGIC and data[1] == CMD_INFO:
            reply_id, name_len, proto = msg.arbitration_id, data[2], data[3]
            break

    name = bytearray()
    for _ in range(INFO_NAME_FRAMES):
        remaining = deadline - time.monotonic()
        msg = bus.recv(remaining if remaining > 0 else 0.0)
        if (msg is None or msg.arbitration_id != reply_id
                or msg.is_error_frame or msg.is_remote_frame
                or msg.dlc != FRAME_DLC):
            return None  # incomplete/foreign burst -- treat this id as no-hit
        name.extend(bytes(msg.data))
    if len(name) != INFO_NAME_FIELD or name_len > INFO_NAME_FIELD:
        return None
    return reply_id, name[:name_len].decode("ascii", "replace"), name_len, proto


def printable_text(text):
    """Device-supplied text made safe to print: every character outside printable
    ASCII (control characters and escape sequences included) becomes '?'."""
    return "".join(ch if " " <= ch <= "~" else "?" for ch in text)


def decode_serial_reply(header, field):
    """The serial text of a complete SERIAL reply ("" = none provisioned), or None
    when the 8-byte header and 32-byte field are not a valid v1 reply: wrong
    version, length above 32, a serial byte that is not printable ASCII
    (0x20..0x7E), or padding past the length that is not 0x00."""
    if (len(header) != FRAME_DLC or len(field) != SERIAL_FIELD
            or header[0] != REPLY_MAGIC or header[1] != CMD_SERIAL
            or header[3] != PROTOCOL_VERSION or header[2] > SERIAL_FIELD
            or any(field[header[2]:])
            or not all(0x20 <= byte <= 0x7E for byte in field[:header[2]])):
        return None
    return bytes(field[:header[2]]).decode("ascii")


def probe_serial(bus, cmd_id, reply_id, timeout, attempts=1):
    """Send SERIAL (CMD 0x0B) on cmd_id and collect the 5-frame reply on reply_id.

    Returns the serial text, "" when the updater has none provisioned, or None
    when the serial is unknown: an updater that predates SERIAL NAKs it (answered
    at once, not retried), or nothing usable arrived within `attempts` (silence,
    as from an updater that received DATA within the last 2 s, or a short or
    malformed reply). Unknown is an answer, never an error."""
    for _ in range(attempts):
        while bus.recv(0.0) is not None:
            pass  # flush stale traffic
        bus.send(can.Message(arbitration_id=cmd_id, is_extended_id=False,
                             data=_pad_frame(bytes([CMD_SERIAL]))))
        deadline = time.monotonic() + timeout
        frames = []
        while len(frames) < 1 + SERIAL_FRAMES:
            remaining = deadline - time.monotonic()
            msg = bus.recv(remaining) if remaining > 0 else None
            if msg is None:
                break
            if (msg.arbitration_id != reply_id or msg.is_extended_id
                    or msg.is_error_frame or msg.is_remote_frame or msg.dlc != FRAME_DLC):
                continue
            data = bytes(msg.data)
            if not frames:
                if data[0] != REPLY_MAGIC or data[1] != CMD_SERIAL:
                    continue  # stale reply to an earlier command
                if data[3] != PROTOCOL_VERSION:
                    return None  # unknown-command NAK: this updater has no SERIAL
            frames.append(data)
        if len(frames) == 1 + SERIAL_FRAMES:
            serial = decode_serial_reply(frames[0], b"".join(frames[1:]))
            if serial is not None:
                return serial
    return None


def format_serial(serial):
    """Display text for a query_serial()/probe_serial() result. None covers silence, a
    malformed reply and an updater that predates SERIAL alike, so the text names none of them."""
    if serial is None:
        return "unknown (no valid SERIAL reply)"
    return repr(serial) if serial else "not provisioned"


def scan_boards(bus, cmd_ids, timeout=SCAN_PROBE_TIMEOUT_S):
    """INFO-probe every candidate cmd id, one at a time (so at most one board can
    answer each), and return the parked boards found, in cmd-id order:
    [(cmd_id, reply_id, name, name_len, proto, serial), ...]; serial as
    probe_serial(). Only a board that answered INFO is asked for its serial, and
    every updater answers that at once (the serial, or an older one's NAK), so the
    scan is not slowed. The bus must be opened for BROAD listening (no single
    reply-id filter)."""
    boards = []
    for cmd_id in cmd_ids:
        hit = probe_info(bus, cmd_id, timeout)
        if hit is not None:
            reply_id, name, name_len, proto = hit
            serial = probe_serial(bus, cmd_id, reply_id, timeout)
            boards.append((cmd_id, reply_id, name, name_len, proto, serial))
    return boards


def print_scan_table(boards, scan_from, scan_to, total_ids):
    print("Scanned %d candidate cmd IDs (band 0x%03X..0x%03X plus legacy 0x%03X); "
          "found %d parked board(s)."
          % (total_ids, scan_from, scan_to, DEFAULT_ID_TX, len(boards)))
    if not boards:
        print("No board answered INFO. Check power, wiring, bitrate, and that the "
              "boards are parked in the bootloader.")
        return
    print()
    # SERIAL is the last column, so the columns before it are exactly as before.
    print("  %-3s %-32s %-8s %-9s %-5s  %s"
          % ("#", "NAME", "CMD_ID", "REPLY_ID", "PROTO", "SERIAL"))
    for i, (cmd_id, reply_id, name, _, proto, serial) in enumerate(boards, 1):
        shown = "(unknown)" if serial is None else (printable_text(serial) or "(none)")
        # The name comes off the bus unchecked: keep control characters out of the terminal.
        print("  %-3d %-32s 0x%03X    0x%03X     %-5s  %s"
              % (i, printable_text(name), cmd_id, reply_id, "v%d" % proto, shown))
    print()
    prog = os.path.basename(sys.argv[0]) or "can_flash.py"
    print("Flash one with:  %s app.bin --id-tx 0x%03X --id-rx 0x%03X "
          "[--interface ... --channel ...]"
          % (prog, boards[0][0], boards[0][1]))


def enter_bootloader(bus, board_rx, board_tx):
    """Reboot a RUNNING app into the CAN bootloader via the Airform
    '/enter_bootloader' RPC, sent as standard ISO-TP.

    The device's handler resets the MCU and never replies, so this is
    fire-and-forget: it returns once the ISO-TP transfer (First Frame ->
    Flow Control -> Consecutive Frames) has been acknowledged at the
    transport layer. It does NOT wait for an application-level response."""
    try:
        import isotp
    except ImportError:
        raise FlashError(
            "the --enter-bootloader pre-step needs the 'can-isotp' package; "
            "run this tool with 'uv run' (deps are declared inline) or "
            "'pip install can-isotp'")

    payload = encode_uart_packet(ENTER_BOOTLOADER_PATH)
    # txid = the board's RX id (host->board); rxid = the board's TX id, where
    # its Flow Control frame arrives. tx_padding pads every frame to 8 bytes,
    # matching the library's fixed-DLC-8 frames.
    addr = isotp.Address(isotp.AddressingMode.Normal_11bits,
                         txid=board_rx, rxid=board_tx)
    stack = isotp.CanStack(bus, address=addr,
                           params={"blocking_send": True, "tx_padding": 0x00})
    stack.start()
    try:
        stack.send(payload, send_timeout=ISOTP_SEND_TIMEOUT_S)
    except isotp.BlockingSendFailure as exc:
        raise FlashError(
            "ISO-TP send of %s to board RX 0x%X failed (%s) -- no Flow Control "
            "from the board: wrong --board-rx/--board-tx, or the app isn't "
            "running the /enter_bootloader route?"
            % (ENTER_BOOTLOADER_PATH, board_rx, exc))
    finally:
        stack.stop()


# ---------------------------------------------------------------------------
# Selftest: in-process fake bootloader on python-can's 'virtual' interface
# ---------------------------------------------------------------------------
class FakeBootloader(threading.Thread):
    """Protocol v1 bootloader simulation over a bytearray 'flash'.

    Once per run it pretends to lose DATA frame `drop_frame` and answers the
    enclosing window with NAK 0x01, exercising the host's rewind path.
    """

    def __init__(self, channel, id_host, id_boot,
                 slot_size=EXPECTED_SLOT_SIZE, drop_frame=SELFTEST_DROP_FRAME,
                 name="UNO R4 Minima", serial=None):
        super().__init__(name="fake-bootloader", daemon=True)
        self.bus = can.Bus(interface="virtual", channel=channel)
        self.bus.set_filters([{"can_id": id_host, "can_mask": 0x7FF, "extended": False}])
        self.id_boot = id_boot
        self.slot_size = slot_size
        self.drop_frame = drop_frame
        self.product_name = name
        self.serial = serial        # None: predates SERIAL (NAKs it); "" = none provisioned
        self.flash = bytearray([PAD_BYTE]) * slot_size

        self.image_size = None
        self.rewind_naks_sent = 0
        self.verify_ok = False
        self.go_received = False
        self.bootable = True        # does otadata select a bootable app (EXIT_UPDATER)?
        self.exit_received = False
        self.legacy = False         # a v1.3.0 updater: EXIT is an unknown command (arg 0x00)
        self.exit_delay_s = 0.0     # verify time before the EXIT reply
        self.drop_exit_reply = False
        self.exit_nak_err = None    # force an EXIT NAK err (arg 0x0A)

        self._state = "idle"
        self._expect_frame = 0      # next global DATA frame index expected
        self._window = 0
        self._block_buf = bytearray(FLASH_BLOCK_SIZE)
        self._drop_done = False
        self._stop_requested = threading.Event()  # do not shadow Thread._stop

    def stop(self):
        self._stop_requested.set()
        self.join(timeout=2.0)
        self.bus.shutdown()

    def run(self):
        while not self._stop_requested.is_set():
            msg = self.bus.recv(0.1)
            if msg is None or msg.dlc != FRAME_DLC:
                continue
            self._handle_frame(bytes(msg.data))

    # -- internals -----------------------------------------------------------
    def _reply(self, cmd, err, tail=b""):
        self.bus.send(can.Message(
            arbitration_id=self.id_boot,
            is_extended_id=False,
            data=_pad_frame(bytes([REPLY_MAGIC, cmd, err]) + tail),
        ))

    # Not `_handle`: Python 3.13's threading.Thread keeps its OS thread handle in that attribute.
    def _handle_frame(self, data):
        cmd = data[0]
        if cmd == CMD_HELLO:
            self._state = "hello"
            self._reply(CMD_HELLO, ACK,
                        bytes([PROTOCOL_VERSION]) + struct.pack("<I", self.slot_size))
        elif cmd == CMD_SIZE:
            if self._state not in ("hello", "sized"):
                self._reply(CMD_SIZE, ERR_BAD_STATE)
                return
            size = struct.unpack_from("<I", data, 2)[0]
            if size == 0 or size > self.slot_size:
                self._reply(CMD_SIZE, ERR_SIZE_BOUNDS)
                return
            self.image_size = size
            self._state = "sized"
            self._reply(CMD_SIZE, ACK)
        elif cmd == CMD_ERASE:
            if self._state not in ("sized", "data"):
                self._reply(CMD_ERASE, ERR_BAD_STATE)
                return
            time.sleep(SELFTEST_ERASE_DELAY_S)  # stand-in for the 120-block erase
            self.flash[:] = bytes([PAD_BYTE]) * self.slot_size
            self._expect_frame = 0
            self._window = 0
            self._state = "data"
            self._reply(CMD_ERASE, ACK)
        elif cmd == CMD_DATA:
            if self._state != "data":
                self._reply(CMD_DATA, ERR_BAD_STATE)
                return
            self._handle_data_frame(data)
        elif cmd == CMD_VERIFY:
            if self._state != "flashed":
                self._reply(CMD_VERIFY, ERR_BAD_STATE)
                return
            expected = struct.unpack_from("<I", data, 2)[0]
            actual = zlib.crc32(bytes(self.flash[:self.image_size])) & 0xFFFFFFFF
            if actual != expected:
                self._reply(CMD_VERIFY, ERR_CRC_MISMATCH)
                return
            self.verify_ok = True
            self._state = "verified"
            self._reply(CMD_VERIFY, ACK)
        elif cmd == CMD_GO:
            if self._state != "verified":
                self._reply(CMD_GO, ERR_BAD_STATE)
                return
            self.go_received = True
            self._reply(CMD_GO, ACK)
        elif cmd == CMD_INFO:
            self._reply_text(CMD_INFO, self.product_name)
        elif cmd == CMD_SERIAL and self.serial is not None:
            # The updater is silent for 2 s after each DATA frame; this fake, with no clock, for
            # as long as it awaits DATA.
            if self._state != "data":
                self._reply_text(CMD_SERIAL, self.serial)
        elif cmd == CMD_EXIT_UPDATER and not self.legacy:
            # Like the real engine: any phase until GO, the right key, a bootable app; every NAK
            # carries arg 0x0A.
            time.sleep(self.exit_delay_s)
            if data[1] != PROTOCOL_VERSION or data[2:6] != struct.pack("<I", ENTER_KEY):
                self._reply(CMD_EXIT_UPDATER, ERR_BAD_STATE, bytes([EXIT_NAK_ARG]))
            elif self.exit_nak_err is not None:
                self._reply(CMD_EXIT_UPDATER, self.exit_nak_err, bytes([EXIT_NAK_ARG]))
            elif not self.bootable:
                self._reply(CMD_EXIT_UPDATER, ERR_NO_APP, bytes([EXIT_NAK_ARG]))
            else:
                self.exit_received = True
                self._state = "idle"
                if not self.drop_exit_reply:
                    self._reply(CMD_EXIT_UPDATER, ACK, bytes([0x00]))
        else:
            # Like the real engine: unknown commands (APP_INFO, ENTER_UPDATER, and
            # SERIAL on an updater that predates it) are NAKed err 0x05 with arg
            # 0x00 and change nothing.
            self._reply(cmd, ERR_BAD_STATE, bytes([0x00]))

    def _reply_text(self, cmd, text):
        """The 5-frame reply INFO and SERIAL share: header frame {0x79, cmd, len,
        proto, FF...} then the 32-byte text field, 8 bytes/frame, 0x00-padded."""
        name = text.encode("ascii")[:INFO_NAME_FIELD]
        field = name + bytes(INFO_NAME_FIELD - len(name))
        self._reply(cmd, len(name), bytes([PROTOCOL_VERSION]))
        for i in range(INFO_NAME_FRAMES):
            self.bus.send(can.Message(
                arbitration_id=self.id_boot, is_extended_id=False,
                data=field[i * FRAME_DLC:(i + 1) * FRAME_DLC]))

    def _handle_data_frame(self, data):
        if self._expect_frame == self.drop_frame and not self._drop_done:
            self._drop_done = True  # pretend the frame never arrived
            return
        seq = data[1]
        window_first = self._window * FRAMES_PER_WINDOW
        if seq != self._expect_frame % SEQ_MODULUS:
            # Firmware behaviour: NAK immediately on EVERY out-of-order frame,
            # arg = the window's first seq; the window buffer is discarded and
            # retransmission is expected from that seq.
            self.rewind_naks_sent += 1
            self._expect_frame = window_first
            self._reply(CMD_DATA, ERR_UNEXPECTED_SEQ,
                        bytes([window_first % SEQ_MODULUS]))
            return
        offset, valid = frame_payload_range(self.image_size, self._expect_frame)
        block_offset = offset - self._window * FLASH_BLOCK_SIZE
        self._block_buf[block_offset:block_offset + valid] = data[2:2 + valid]
        self._expect_frame += 1

        frames_expected = window_frame_count(self.image_size, self._window)
        if self._expect_frame < window_first + frames_expected:
            return  # mid-window frames get no reply
        last_seq = (self._expect_frame - 1) % SEQ_MODULUS
        block_offset = self._window * FLASH_BLOCK_SIZE
        block_bytes = min(FLASH_BLOCK_SIZE, self.image_size - block_offset)
        self.flash[block_offset:block_offset + block_bytes] = self._block_buf[:block_bytes]
        self._window += 1
        if self._window == window_count(self.image_size):
            self._state = "flashed"
        self._reply(CMD_DATA, ACK, bytes([last_seq]))


class FakeApp(threading.Thread):
    """A running node app with the CAN service (examples/node_app): answers
    APP_INFO and ENTER_UPDATER on its cmd id and nothing else."""

    def __init__(self, channel, id_host, id_reply, version, project):
        super().__init__(name="fake-app", daemon=True)
        self.bus = can.Bus(interface="virtual", channel=channel)
        self.bus.set_filters([{"can_id": id_host, "can_mask": 0x7FF, "extended": False}])
        self.id_reply = id_reply
        self.version = version
        self.project = project
        self.entered = False
        self.ignored = 0
        self._stop_requested = threading.Event()

    def stop(self):
        self._stop_requested.set()
        self.join(timeout=2.0)
        self.bus.shutdown()

    def _send(self, data):
        self.bus.send(can.Message(arbitration_id=self.id_reply,
                                  is_extended_id=False, data=data))

    def run(self):
        while not self._stop_requested.is_set():
            msg = self.bus.recv(0.1)
            if msg is None or self.entered:
                continue
            data = bytes(msg.data)
            if msg.dlc == FRAME_DLC and data[0] == CMD_APP_INFO:
                frames = encode_app_info(self.version, self.project)
                for i in range(0, APP_INFO_BYTES, FRAME_DLC):
                    self._send(frames[i:i + FRAME_DLC])
            elif msg.dlc == FRAME_DLC and data == encode_app_request(CMD_ENTER_UPDATER):
                self._send(_pad_frame(bytes([REPLY_MAGIC, CMD_ENTER_UPDATER, ACK, APP_MARKER])))
                self.entered = True  # restarted: silent from now on
            else:
                self.ignored += 1    # HELLO/INFO/...: an app never answers them


def check_app_control_vector():
    """Golden vectors shared with tests/test_app_control.c (C codec)."""
    expected_info = bytes.fromhex(
        "790800a50105086a" "312e322e33000000" + "00" * 16 + "0000000000000000"
        "6e6f64655f617070" + "00" * 24)
    checks = [
        (encode_app_request(CMD_ENTER_UPDATER), bytes.fromhex("0901feca07b0ffff")),
        (encode_app_request(CMD_APP_INFO), bytes.fromhex("0801ffffffffffff")),
        (encode_app_request(CMD_EXIT_UPDATER), bytes.fromhex("0a01feca07b0ffff")),
        (encode_app_info("1.2.3", "node_app"), expected_info),
    ]
    for actual, expected in checks:
        if actual != expected:
            raise FlashError("selftest FAILED: app-control encoding mismatch\n"
                             "  expected %s\n  actual   %s" % (expected.hex(" "), actual.hex(" ")))
    if decode_app_info(expected_info) != (PROTOCOL_VERSION, "1.2.3", "node_app"):
        raise FlashError("selftest FAILED: APP_INFO golden vector does not decode")
    corrupt = bytearray(expected_info)
    corrupt[16:24] = corrupt[8:16]  # a repeated frame in place of a lost one
    if decode_app_info(bytes(corrupt)) is not None:
        raise FlashError("selftest FAILED: a shifted APP_INFO burst was accepted")
    updater_nak = bytes([REPLY_MAGIC, CMD_ENTER_UPDATER, ERR_BAD_STATE, 0x00]) + b"\xff" * 4
    if classify_app_reply(CMD_ENTER_UPDATER, updater_nak) != "updater_nak":
        raise FlashError("selftest FAILED: updater NAK not recognised")
    def exit_frame(err, arg):
        return bytes([REPLY_MAGIC, CMD_EXIT_UPDATER, err, arg]) + b"\xff" * 4

    exit_cases = [
        (exit_frame(ACK, 0x00), "released"),
        (exit_frame(ERR_NO_APP, EXIT_NAK_ARG), "no_app"),
        (exit_frame(ERR_FLASH_FAILURE, EXIT_NAK_ARG), "flash_error"),
        (exit_frame(ERR_BAD_STATE, EXIT_NAK_ARG), "bad_state"),
        (exit_frame(ERR_CRC_MISMATCH, EXIT_NAK_ARG), "unclear"),
        (exit_frame(ERR_BAD_STATE, 0x00), "updater_too_old"),   # the legacy unknown-command NAK
        (exit_frame(ERR_NO_APP, 0x00), None),
        (exit_frame(ACK, EXIT_NAK_ARG), None),
        (exit_frame(ACK, APP_MARKER), None),
        (bytes([REPLY_MAGIC, CMD_ENTER_UPDATER, ACK, 0x00]) + b"\xff" * 4, None),
    ]
    for frame, expected in exit_cases:
        if classify_exit_reply(frame) != expected:
            raise FlashError("selftest FAILED: EXIT_UPDATER reply %s classified %r, expected %r"
                             % (frame.hex(), classify_exit_reply(frame), expected))
    print("selftest: APP_INFO / ENTER_UPDATER / EXIT_UPDATER golden vectors OK")


def run_app_control_selftest(retries):
    """--app-info / --enter-updater against a fake running app, then against a
    fake parked updater (which must be told apart by its NAK)."""
    check_app_control_vector()

    def check(condition, message):
        if not condition:
            raise FlashError("selftest FAILED: " + message)

    app = FakeApp(SELFTEST_CHANNEL, DEFAULT_ID_TX, DEFAULT_ID_RX, "v6.0.0-test", "node_app")
    app.start()
    bus = can.Bus(interface="virtual", channel=SELFTEST_CHANNEL)
    bus.set_filters([{"can_id": DEFAULT_ID_RX, "can_mask": 0x7FF, "extended": False}])
    try:
        flasher = CanFlasher(bus, DEFAULT_ID_TX, DEFAULT_ID_RX, retries)
        mode, info = flasher.query_app_info()
        check(mode == "app" and info == (PROTOCOL_VERSION, "v6.0.0-test", "node_app"),
              "APP_INFO from the running app: %r %r" % (mode, info))
        try:
            flasher.query_info(timeout=0.2)
            check(False, "a running app answered INFO")
        except FlashError:
            pass
        check(app.ignored >= 1, "the fake app never saw INFO")
        check(flasher.query_serial(timeout=0.2) is None, "a running app answered SERIAL")
        check(flasher.enter_updater() == ("app", None), "ENTER_UPDATER not ACKed by the app")
        check(app.entered, "the app did not restart")
    finally:
        app.stop()
        bus.shutdown()

    fake = FakeBootloader(SELFTEST_CHANNEL, DEFAULT_ID_TX, DEFAULT_ID_RX)
    fake.start()
    bus = can.Bus(interface="virtual", channel=SELFTEST_CHANNEL)
    bus.set_filters([{"can_id": DEFAULT_ID_RX, "can_mask": 0x7FF, "extended": False}])
    try:
        flasher = CanFlasher(bus, DEFAULT_ID_TX, DEFAULT_ID_RX, retries)
        check(flasher.query_app_info() == ("updater", None), "updater NAK to APP_INFO not detected")
        check(flasher.enter_updater() == ("updater", None), "updater NAK to ENTER_UPDATER not detected")
        fake.bootable = False
        check(flasher.exit_updater() == "no_app", "EXIT_UPDATER NAK 0x07 not reported")
        check(not fake.exit_received, "the updater exited without a bootable app")
        fake.bootable = True
        fake.exit_nak_err = ERR_FLASH_FAILURE
        check(flasher.exit_updater() == "flash_error", "EXIT_UPDATER NAK 0x02 not reported")
        fake.exit_nak_err = None
        check(flasher.exit_updater() == "released", "EXIT_UPDATER not ACKed by the updater")
        check(fake.exit_received, "the updater did not exit")
        # An open session does not block the release (any phase until GO).
        fake.exit_received = False
        fake._state = "hello"
        check(flasher.exit_updater() == "released" and fake.exit_received,
              "EXIT_UPDATER refused with a session open")
        # A late reply (after its window) is classified, not discarded: shrink the window.
        fake.exit_received = False
        fake.exit_delay_s = 0.5
        saved_timeout = globals()["EXIT_TIMEOUT_S"]
        globals()["EXIT_TIMEOUT_S"] = 0.3
        try:
            check(flasher.exit_updater() == "released", "a late EXIT reply was lost")
        finally:
            globals()["EXIT_TIMEOUT_S"] = saved_timeout
        fake.exit_delay_s = 0.0
        time.sleep(1.0)  # let the fake answer the second EXIT, then drop that leftover reply
        while bus.recv(0.0) is not None:
            pass
        # A legacy updater answers the unknown command with arg 0x00: "too old".
        fake.legacy = True
        check(flasher.exit_updater() == "updater_too_old", "legacy updater not recognised")
        fake.legacy = False
        # No reply at all but still an updater (APP_INFO is NAKed): not released.
        fake.drop_exit_reply = True
        fake.exit_delay_s = 0.0
        saved = (globals()["EXIT_ATTEMPTS"], globals()["EXIT_TIMEOUT_S"], globals()["APP_BOOT_WAIT_S"])
        globals()["EXIT_ATTEMPTS"], globals()["EXIT_TIMEOUT_S"], globals()["APP_BOOT_WAIT_S"] = 1, 0.2, 0.6
        try:
            check(flasher.exit_updater() == "not_acknowledged", "unanswered EXIT of an updater not reported")
        finally:
            globals()["EXIT_ATTEMPTS"], globals()["EXIT_TIMEOUT_S"], globals()["APP_BOOT_WAIT_S"] = saved
    finally:
        fake.stop()
        bus.shutdown()

    app = FakeApp(SELFTEST_CHANNEL, DEFAULT_ID_TX, DEFAULT_ID_RX, "v6.0.0-test", "node_app")
    app.start()
    bus = can.Bus(interface="virtual", channel=SELFTEST_CHANNEL)
    bus.set_filters([{"can_id": DEFAULT_ID_RX, "can_mask": 0x7FF, "extended": False}])
    try:
        flasher = CanFlasher(bus, DEFAULT_ID_TX, DEFAULT_ID_RX, retries)
        saved = (globals()["EXIT_ATTEMPTS"], globals()["EXIT_TIMEOUT_S"], globals()["APP_BOOT_WAIT_S"])
        globals()["EXIT_ATTEMPTS"], globals()["EXIT_TIMEOUT_S"], globals()["APP_BOOT_WAIT_S"] = 1, 0.2, 1.0
        try:
            # A running app never answers EXIT; it does answer APP_INFO, so the silence reads as
            # "released (ACK lost)" -- hosts send EXIT only after discovery said "updater".
            check(flasher.exit_updater() == "released_ack_lost", "a silent app not re-probed")
        finally:
            globals()["EXIT_ATTEMPTS"], globals()["EXIT_TIMEOUT_S"], globals()["APP_BOOT_WAIT_S"] = saved
        check(app.ignored >= 1 and not app.entered, "the fake app mishandled EXIT_UPDATER")
    finally:
        app.stop()
        bus.shutdown()
    print("selftest PASS: app answers APP_INFO/ENTER_UPDATER, ignores INFO and EXIT_UPDATER; "
          "the updater's NAK is told apart; EXIT_UPDATER releases a bootable updater only")


def check_enter_bootloader_vector():
    """Golden vector: the encoded '/enter_bootloader' Uart_Packet must match,
    byte for byte, what Uart_Communication's Packet.cpp would deserialize.

      55            header (0x55)
      00 11         address_size = 17 (u16 BE)
      2F..72        "/enter_bootloader" (17 ASCII bytes)
      00 00         body_size = 0 (u16 BE)
      55            crc = 0x55 ^ 0x00 ^ 0x00 (empty body)
    """
    expected = bytes([
        0x55, 0x00, 0x11,
        0x2F, 0x65, 0x6E, 0x74, 0x65, 0x72, 0x5F, 0x62, 0x6F, 0x6F,
        0x74, 0x6C, 0x6F, 0x61, 0x64, 0x65, 0x72,
        0x00, 0x00, 0x55,
    ])
    actual = encode_uart_packet(ENTER_BOOTLOADER_PATH)
    if actual != expected:
        raise FlashError(
            "selftest FAILED: /enter_bootloader Uart_Packet encoding mismatch\n"
            "  expected %s\n  actual   %s" % (expected.hex(" "), actual.hex(" ")))
    print("selftest: /enter_bootloader Uart_Packet golden vector OK (%d bytes)"
          % len(actual))


def check_rewind_window_beyond_128():
    """Window start seqs repeat every 128 windows; a rewind must still resolve
    to the current or next window in a slot as large as the ESP32 OTA slot."""
    n_windows = window_count(EXPECTED_SLOT_SIZE)
    for window in (0, 127, 128, 130, n_windows - 2):
        same = rewind_window(window, n_windows, window_start_seq(window))
        nxt = rewind_window(window, n_windows, window_start_seq(window + 1))
        if same != window or nxt != window + 1:
            raise FlashError("selftest FAILED: rewind for window %d resolved to "
                             "%r/%r" % (window, same, nxt))
    if rewind_window(n_windows - 1, n_windows, window_start_seq(n_windows)) is not None:
        raise FlashError("selftest FAILED: rewind past the last window accepted")
    print("selftest: rewind resolution OK across %d windows" % n_windows)


def run_selftest(retries):
    import random

    check_enter_bootloader_vector()
    check_rewind_window_beyond_128()

    print("selftest: %d-byte image, virtual bus, forced frame drop at frame %d"
          % (SELFTEST_IMAGE_SIZE, SELFTEST_DROP_FRAME))
    image = bytes(random.Random(0xB007CAFE).randrange(256)
                  for _ in range(SELFTEST_IMAGE_SIZE))

    fake = FakeBootloader(SELFTEST_CHANNEL, DEFAULT_ID_TX, DEFAULT_ID_RX)
    fake.start()
    bus = can.Bus(interface="virtual", channel=SELFTEST_CHANNEL)
    bus.set_filters([{"can_id": DEFAULT_ID_RX, "can_mask": 0x7FF, "extended": False}])
    try:
        crc32, slot_size = flash_image(
            bus, image, DEFAULT_ID_TX, DEFAULT_ID_RX, retries, send_go=True)
    finally:
        fake.stop()
        bus.shutdown()

    def check(condition, message):
        if not condition:
            raise FlashError("selftest FAILED: " + message)

    check(slot_size == EXPECTED_SLOT_SIZE, "announced slot size mismatch")
    check(fake.image_size == len(image), "SIZE not registered by fake bootloader")
    check(bytes(fake.flash[:len(image)]) == image, "flashed bytes differ from the image")
    check(all(b == PAD_BYTE for b in fake.flash[len(image):len(image) + 64]),
          "bytes past the image end were written")
    check(fake.rewind_naks_sent >= 1, "rewind path was not exercised")
    check(fake.verify_ok, "VERIFY did not succeed on the fake bootloader")
    check(crc32 == (zlib.crc32(image) & 0xFFFFFFFF), "host-side CRC mismatch")
    check(fake.go_received, "GO was not received")
    print("selftest PASS: image verified in fake flash, rewind path exercised")

    run_scan_selftest()
    run_app_control_selftest(retries)
    run_tui_smoke_test()


def run_scan_selftest():
    """Bring up two fake bootloaders on distinct cmd/reply id pairs over the
    virtual bus and assert --scan's broad listen finds BOTH (correct name, cmd,
    reply) while ignoring a decoy cmd id that no board answers."""
    print("selftest: scan discovery with %d fake boards on distinct cmd/reply IDs"
          % len(SELFTEST_SCAN_BOARDS))
    fakes = [FakeBootloader(SELFTEST_SCAN_CHANNEL, cmd, reply, name=name, serial=serial)
             for cmd, reply, name, serial in SELFTEST_SCAN_BOARDS]
    for fake in fakes:
        fake.start()
    bus = can.Bus(interface="virtual", channel=SELFTEST_SCAN_CHANNEL)
    # Broad listen: NO single reply-id filter -- reply ids here are arbitrary.
    try:
        # Probe with the DEFAULT scan set (no --scan-from/--scan-to overrides):
        # the two band boards fall in 0x700..0x71F while the known-device board on
        # cmd 0x07 is reachable ONLY via KNOWN_DEVICE_CMD_IDS -- so finding it
        # proves the default scan covers provisioned known boards. Empty in-band
        # ids (e.g. 0x702) sit among the probes, so a clean count rules out
        # false positives.
        probe_ids = build_scan_ids(DEFAULT_SCAN_FROM, DEFAULT_SCAN_TO)
        boards = scan_boards(bus, probe_ids, timeout=SELFTEST_SCAN_TIMEOUT_S)

        # An updater in the middle of a transfer is silent to SERIAL, and a serial with a
        # control character is never accepted: both read as "unknown", not as an error.
        cmd, reply = SELFTEST_SCAN_BOARDS[0][:2]
        fakes[0]._state = "data"
        silent_mid_transfer = probe_serial(bus, cmd, reply, SELFTEST_SCAN_TIMEOUT_S)
        fakes[0]._state = "idle"
        fakes[0].serial = "S3\x1b[2J"
        control_character = probe_serial(bus, cmd, reply, SELFTEST_SCAN_TIMEOUT_S)
    finally:
        for fake in fakes:
            fake.stop()
        bus.shutdown()

    def check(condition, message):
        if not condition:
            raise FlashError("selftest FAILED: " + message)

    found = {(cmd, reply, name, serial) for cmd, reply, name, _, _, serial in boards}
    for cmd, reply, name, serial in SELFTEST_SCAN_BOARDS:
        check((cmd, reply, name, serial) in found,
              "scan did not find %r (serial %r) on cmd 0x%X -> reply 0x%X"
              % (name, serial, cmd, reply))
    check(len(boards) == len(SELFTEST_SCAN_BOARDS),
          "scan reported %d boards, expected %d (in-band false-positive?)"
          % (len(boards), len(SELFTEST_SCAN_BOARDS)))
    default_ids = set(build_scan_ids(DEFAULT_SCAN_FROM, DEFAULT_SCAN_TO))
    check(DEFAULT_ID_TX in default_ids,
          "default scan set omits the legacy 0x%03X cmd id" % DEFAULT_ID_TX)
    check(set(KNOWN_DEVICE_CMD_IDS) <= default_ids,
          "default scan set omits the known-device cmd IDs")
    check(silent_mid_transfer is None, "an updater mid-transfer answered SERIAL")
    check(control_character is None, "a serial with a control character was accepted")

    def decoded(serial_len, field, version=PROTOCOL_VERSION):
        header = bytes([REPLY_MAGIC, CMD_SERIAL, serial_len, version]) + bytes([PAD_BYTE]) * 4
        return decode_serial_reply(header, field.ljust(SERIAL_FIELD, b"\x00"))

    check(decoded(4, b"AB C") == "AB C" and decoded(0, b"") == "", "valid SERIAL replies rejected")
    for bad in (b"A\x1bBC", b"A\nBC", b"A\x00BC", b"A\x7fBC", b"A\x80BC"):
        check(decoded(4, bad) is None, "SERIAL reply %r accepted" % bad)
    check(decoded(3, b"ABCD") is None, "SERIAL reply with non-zero padding accepted")
    check(decoded(SERIAL_FIELD + 1, b"A" * SERIAL_FIELD) is None, "SERIAL length 33 accepted")
    check(decoded(4, b"ABCD", version=2) is None, "SERIAL reply of another version accepted")
    check(decode_serial_reply(b"\x79\x0b\x04", b"ABCD".ljust(SERIAL_FIELD, b"\x00")) is None,
          "short SERIAL header accepted")
    check(printable_text("a\x1b[31m\x07b\n") == "a?[31m?b?", "control characters reach the terminal")
    # --info prints the name through printable_text: a byte >= 0x80 (U+FFFD once decoded) must
    # come out as text any console encoding can print.
    high_bytes = printable_text(b"A\x80\xffB".decode("ascii", "replace"))
    check(high_bytes == "A??B" and repr(high_bytes).encode("cp1252"),
          "a name byte >= 0x80 reaches the terminal")
    check(format_serial(None) == "unknown (no valid SERIAL reply)"
          and format_serial("") == "not provisioned" and format_serial("S3") == "'S3'",
          "SERIAL display text changed")
    print("selftest PASS: default scan found all boards with correct "
          "name/cmd/reply/serial (provisioned, none, updater without SERIAL), "
          "including the known-device cmd id, no false positives; SERIAL replies "
          "with control characters or bad framing, and an updater mid-transfer, "
          "read as unknown")


def run_tui_smoke_test():
    """Headless check (no terminal) that the TUI mounts with its key widgets,
    and that bare invocation / --tui route to the TUI instead of headless."""
    import asyncio

    from textual.widgets import Button, Input, ProgressBar, RichLog, Switch

    # Arg routing: no args -> TUI; --tui flag -> TUI; a firmware path -> headless.
    if parse_args(["--tui"]).tui is not True:
        raise FlashError("selftest FAILED: --tui did not set the TUI route")
    if parse_args(["app.bin"]).tui is not False:
        raise FlashError("selftest FAILED: a firmware path wrongly set the TUI route")

    async def _drive():
        app = FlasherApp()
        async with app.run_test() as pilot:
            for wid, kind in (
                ("#interface_input", Input), ("#channel_input", Input),
                ("#bitrate_input", Input), ("#bin_input", Input),
                ("#board_rx_input", Input), ("#board_tx_input", Input),
                ("#enter_bl_switch", Switch), ("#no_go_switch", Switch),
                ("#identify", Button), ("#flash", Button), ("#browse_bin", Button),
                ("#progress", ProgressBar), ("#log", RichLog),
            ):
                app.query_one(wid, kind)
            if app.query_one("#interface_input", Input).value != DEFAULT_INTERFACE:
                raise FlashError("selftest FAILED: interface input default wrong")
            if app.query_one("#channel_input", Input).value != DEFAULT_CHANNEL:
                raise FlashError("selftest FAILED: channel input default wrong")
            await pilot.pause()

    asyncio.run(_drive())
    print("selftest: TUI mounts headless with all key widgets; arg routing OK")


# ---------------------------------------------------------------------------
# Textual TUI (bare `uv run can_flash.py` launches this)
# ---------------------------------------------------------------------------
from pathlib import Path

from rich.text import Text
from textual import work
from textual.app import App, ComposeResult
from textual.containers import Horizontal, Vertical
from textual.screen import ModalScreen
from textual.widgets import (
    Button,
    DirectoryTree,
    Footer,
    Header,
    Input,
    Label,
    ProgressBar,
    RichLog,
    Static,
    Switch,
)


class _BinDirectoryTree(DirectoryTree):
    """Directory tree showing only directories and .bin files matching a filter."""

    name_filter = ""

    def filter_paths(self, paths):
        needle = self.name_filter.lower()
        return [
            p for p in paths
            if (p.is_dir() and not p.name.startswith("."))
            or (p.suffix.lower() == ".bin" and needle in p.name.lower())
        ]


class BinPickerScreen(ModalScreen):
    """Modal file dialog: type a path, browse the tree, filter .bin files by name."""

    BINDINGS = [("escape", "cancel", "Cancel")]

    CSS = """
    BinPickerScreen { align: center middle; }
    #picker_dialog {
        width: 90;
        max-width: 95%;
        height: 80%;
        background: $panel;
        border: round $primary;
        padding: 1 2;
    }
    #picker_dialog Input { margin: 0 0 1 0; }
    #picker_tree { height: 1fr; border: round $accent; }
    #picker_buttons { height: auto; align: right middle; padding: 1 0 0 0; }
    #picker_buttons Button { margin: 0 0 0 1; }
    """

    def __init__(self, start):
        super().__init__()
        self._start = start
        self._chosen = None

    def compose(self):
        with Vertical(id="picker_dialog"):
            yield Input(value=str(self._start), placeholder="directory to browse", id="picker_path")
            yield Input(placeholder="filter .bin file names...", id="picker_filter")
            yield _BinDirectoryTree(self._start, id="picker_tree")
            with Horizontal(id="picker_buttons"):
                yield Button("Select", id="picker_select", variant="primary", disabled=True)
                yield Button("Cancel", id="picker_cancel")

    def on_mount(self):
        self.query_one("#picker_dialog", Vertical).border_title = "Select firmware .bin"

    def on_input_submitted(self, event):
        if event.input.id != "picker_path":
            return
        new_root = Path(event.value).expanduser()
        if new_root.is_dir():
            self.query_one(_BinDirectoryTree).path = new_root
        else:
            self.notify("Not a directory: %s" % new_root, severity="error")

    def on_input_changed(self, event):
        if event.input.id != "picker_filter":
            return
        tree = self.query_one(_BinDirectoryTree)
        tree.name_filter = event.value
        tree.reload()

    def on_directory_tree_file_selected(self, event):
        self._chosen = event.path
        self.query_one("#picker_select", Button).disabled = False

    def on_button_pressed(self, event):
        if event.button.id == "picker_select":
            self.dismiss(self._chosen)
        elif event.button.id == "picker_cancel":
            self.dismiss(None)

    def action_cancel(self):
        self.dismiss(None)


class FlasherApp(App):
    """Flash a .bin over CAN to the UNO R4 Minima bootloader (Protocol v1)."""

    TITLE = "CAN Flasher"
    SUB_TITLE = "UNO R4 Minima CAN bootloader  -  Protocol v1"

    CSS = """
    Screen { background: $surface; }
    #panels { height: auto; padding: 1 2 0 2; }
    .panel {
        width: 1fr;
        height: auto;
        margin: 0 1 0 0;
        padding: 1 2;
        background: $panel;
        border: round $primary;
    }
    .panel:last-of-type { margin: 0; }
    #device_status { height: auto; padding: 0 0 1 0; }
    .ok { color: $success; text-style: bold; }
    .warn { color: $warning; text-style: bold; }
    .err { color: $error; text-style: bold; }
    .row { height: auto; padding: 1 0 0 0; }
    .row Label { padding: 1 1 0 0; width: auto; }
    .row Button { margin: 0 1 0 0; }
    .row Switch { margin: 0 1 0 0; }
    .row Input { width: 1fr; }
    #bin_input { width: 1fr; margin: 0 1 0 0; }
    #footer_row { height: auto; padding: 1 2; align: left middle; }
    #progress { width: 1fr; margin: 0 2 0 0; }
    RichLog {
        height: 1fr;
        margin: 0 2 1 2;
        border: round $accent;
        background: $surface-darken-1;
        padding: 0 1;
    }
    """

    BINDINGS = [
        ("i", "identify", "Identify"),
        ("f", "flash", "Flash"),
        ("b", "browse", "Browse .bin"),
        ("q", "quit", "Quit"),
    ]

    def __init__(self, interface=None, channel=None, bitrate=DEFAULT_BITRATE,
                 firmware=None, id_tx=DEFAULT_ID_TX, id_rx=DEFAULT_ID_RX,
                 retries=DEFAULT_RETRIES, board_rx=DEFAULT_BOARD_RX,
                 board_tx=DEFAULT_BOARD_TX, no_go=False):
        super().__init__()
        self._interface = interface or DEFAULT_INTERFACE
        self._channel = channel or DEFAULT_CHANNEL
        self._bitrate = bitrate
        self._firmware = firmware or ""
        self._id_tx = id_tx
        self._id_rx = id_rx
        self._retries = retries
        self._board_rx = board_rx
        self._board_tx = board_tx
        self._no_go = no_go

    def compose(self):
        yield Header()
        with Horizontal(id="panels"):
            with Vertical(id="bus_panel", classes="panel"):
                yield Static("Device: not identified", id="device_status")
                with Horizontal(classes="row"):
                    yield Label("Interface:")
                    yield Input(value=self._interface, id="interface_input")
                with Horizontal(classes="row"):
                    yield Label("Channel:")
                    yield Input(value=self._channel, id="channel_input")
                with Horizontal(classes="row"):
                    yield Label("Bitrate:")
                    yield Input(value=str(self._bitrate), id="bitrate_input")
                with Horizontal(classes="row"):
                    yield Button("Identify", id="identify", variant="primary")

            with Vertical(id="fw_panel", classes="panel"):
                with Horizontal(classes="row"):
                    yield Label("Firmware (.bin):")
                    yield Input(value=self._firmware, placeholder="path to .bin", id="bin_input")
                    yield Button("Browse", id="browse_bin")
                with Horizontal(classes="row"):
                    yield Label("Board RX:")
                    yield Input(value="0x%02X" % self._board_rx, id="board_rx_input")
                    yield Label("Board TX:")
                    yield Input(value="0x%02X" % self._board_tx, id="board_tx_input")
                with Horizontal(classes="row"):
                    yield Switch(value=False, id="enter_bl_switch")
                    yield Label("Enter bootloader first (reboot running app)")
                with Horizontal(classes="row"):
                    yield Switch(value=self._no_go, id="no_go_switch")
                    yield Label("Skip GO (flash + verify only)")

        with Horizontal(id="footer_row"):
            yield ProgressBar(total=100, show_eta=False, id="progress")
            yield Button("Flash", id="flash", variant="success")
            yield Button("Quit", id="quit", variant="error")
        yield RichLog(id="log", markup=True, highlight=True)
        yield Footer()

    def on_mount(self):
        self.query_one("#bus_panel").border_title = "CAN bus"
        self.query_one("#fw_panel").border_title = "Firmware & target"
        self.query_one("#log", RichLog).border_title = "Log"
        self._log("Ready. Set the bus, pick a .bin, then [b]Flash[/b]. "
                  "[b]Identify[/b] queries a parked bootloader (CMD_INFO 0x07).")

    # ----- input helpers -----------------------------------------------------

    def _bus_kwargs(self):
        interface = self.query_one("#interface_input", Input).value.strip()
        channel = self.query_one("#channel_input", Input).value.strip()
        bitrate = int(self.query_one("#bitrate_input", Input).value.strip(), 0)
        return build_bus_kwargs(interface, channel, bitrate)

    # ----- actions -----------------------------------------------------------

    def action_identify(self):
        try:
            bus_kwargs = self._bus_kwargs()
        except ValueError:
            self._log("[red]Bitrate must be an integer.[/red]")
            return
        self._busy(True)
        self.query_one("#device_status", Static).set_classes("warn")
        self.query_one("#device_status", Static).update("Device: identifying...")
        self._log("[b]Identify[/b] on %s..." % bus_kwargs)
        self.identify_worker(bus_kwargs, self._id_tx, self._id_rx, self._retries)

    def action_flash(self):
        bin_path = self.query_one("#bin_input", Input).value.strip()
        if not bin_path:
            self._log("[red]Enter a firmware .bin path (or use Browse).[/red]")
            return
        try:
            image = load_image(bin_path)
        except FlashError as exc:
            self._log("[red]%s[/red]" % exc)
            return
        if len(image) > EXPECTED_SLOT_SIZE:
            self._log("[red]Image is %d bytes, larger than the %d-byte app slot.[/red]"
                      % (len(image), EXPECTED_SLOT_SIZE))
            return
        try:
            bus_kwargs = self._bus_kwargs()
            board_rx = int(self.query_one("#board_rx_input", Input).value.strip(), 0)
            board_tx = int(self.query_one("#board_tx_input", Input).value.strip(), 0)
        except ValueError:
            self._log("[red]Bitrate and board RX/TX must be integers.[/red]")
            return
        enter_bl = self.query_one("#enter_bl_switch", Switch).value
        send_go = not self.query_one("#no_go_switch", Switch).value
        self._busy(True)
        self._set_progress(0)
        self._log("[b]Flashing[/b] %s (%d bytes)..." % (bin_path, len(image)))
        self.flash_worker(image, bus_kwargs, self._id_tx, self._id_rx, self._retries,
                          send_go, enter_bl, board_rx, board_tx)

    def action_browse(self):
        current = self.query_one("#bin_input", Input).value
        start = Path(current).expanduser().parent if current else Path.cwd()
        if not start.is_dir():
            start = Path.cwd()

        def apply_choice(chosen):
            if chosen is not None:
                self.query_one("#bin_input", Input).value = str(chosen)

        self.push_screen(BinPickerScreen(start), apply_choice)

    def on_button_pressed(self, event):
        handler = {
            "identify": self.action_identify,
            "flash": self.action_flash,
            "browse_bin": self.action_browse,
            "quit": self.exit,
        }.get(event.button.id)
        if handler:
            handler()

    # ----- workers (off the UI thread) --------------------------------------

    @work(thread=True, exclusive=True, group="can")
    def identify_worker(self, bus_kwargs, id_tx, id_rx, retries):
        try:
            bus = can.Bus(**bus_kwargs)
            bus.set_filters([{"can_id": id_rx, "can_mask": 0x7FF, "extended": False}])
            try:
                flasher = CanFlasher(bus, id_tx, id_rx, retries)
                name, name_len, proto = flasher.query_info()
                serial = flasher.query_serial()
            finally:
                bus.shutdown()
            self.call_from_thread(
                self._identify_done, True,
                "protocol v%d, product name (%d chars): %r, serial: %s"
                % (proto, name_len, name, format_serial(serial)))
        except (FlashError, can.CanError) as exc:
            self.call_from_thread(self._identify_done, False, str(exc))
        except Exception as exc:  # noqa: BLE001
            self.call_from_thread(self._identify_done, False, repr(exc))

    @work(thread=True, exclusive=True, group="can")
    def flash_worker(self, image, bus_kwargs, id_tx, id_rx, retries,
                     send_go, enter_bl, board_rx, board_tx):
        def log(message):
            self.call_from_thread(self._log, message)

        def progress(fraction):
            self.call_from_thread(self._set_progress, fraction * 100.0)

        try:
            if enter_bl:
                log("Rebooting running app into the bootloader via %s "
                    "(board RX 0x%X, TX 0x%X)..." % (ENTER_BOOTLOADER_PATH, board_rx, board_tx))
                reboot_bus = can.Bus(**bus_kwargs)
                reboot_bus.set_filters(
                    [{"can_id": board_tx, "can_mask": 0x7FF, "extended": False}])
                try:
                    enter_bootloader(reboot_bus, board_rx, board_tx)
                finally:
                    reboot_bus.shutdown()
                log("RPC sent (no ack expected); waiting %.1f s for reboot..." % REBOOT_WAIT_S)
                time.sleep(REBOOT_WAIT_S)

            bus = can.Bus(**bus_kwargs)
            bus.set_filters([{"can_id": id_rx, "can_mask": 0x7FF, "extended": False}])
            try:
                crc32, _ = flash_image(bus, image, id_tx, id_rx, retries,
                                       send_go=send_go, log=log, progress=progress)
            finally:
                bus.shutdown()
            self.call_from_thread(
                self._flash_done, True,
                "Done: %d bytes, CRC32 0x%08X" % (len(image), crc32))
        except (FlashError, can.CanError) as exc:
            self.call_from_thread(self._flash_done, False, "error: %s" % exc)
        except Exception as exc:  # noqa: BLE001
            self.call_from_thread(self._flash_done, False, repr(exc))

    # ----- UI updates (main thread) -----------------------------------------

    def _identify_done(self, ok, message):
        # The message quotes text a device sent: it is shown as plain Text, never parsed as
        # markup, so no bracket sequence in a name or serial can style or break the display.
        self._busy(False)
        status = self.query_one("#device_status", Static)
        if ok:
            status.set_classes("ok")
            status.update(Text.assemble("Device: ", (message, "bold")))
            self._log(Text("INFO: %s" % message, style="green"))
        else:
            status.set_classes("err")
            status.update("Device: [b]no reply[/b]")
            self._log(Text("Identify: %s" % message, style="yellow"))

    def _flash_done(self, ok, message):
        self._busy(False)
        if ok:
            self._set_progress(100)
            self._log("[green]%s[/green]" % message)
        else:
            self._log("[red]%s[/red]" % message)

    def _busy(self, busy):
        for bid in ("identify", "flash"):
            self.query_one("#%s" % bid, Button).disabled = busy

    def _set_progress(self, value):
        self.query_one("#progress", ProgressBar).update(progress=value)

    def _log(self, message):
        self.query_one("#log", RichLog).write(message)


def run_tui(interface=None, channel=None, bitrate=DEFAULT_BITRATE, firmware=None,
            id_tx=DEFAULT_ID_TX, id_rx=DEFAULT_ID_RX, retries=DEFAULT_RETRIES,
            board_rx=DEFAULT_BOARD_RX, board_tx=DEFAULT_BOARD_TX, no_go=False):
    """Launch the interactive TUI. Returns 0 when the app exits."""
    FlasherApp(interface=interface, channel=channel, bitrate=bitrate,
               firmware=firmware, id_tx=id_tx, id_rx=id_rx, retries=retries,
               board_rx=board_rx, board_tx=board_tx, no_go=no_go).run()
    return 0


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def _int_any_base(text):
    return int(text, 0)


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Flash a .bin application image over CAN to the "
                    "UNO R4 Minima CAN bootloader (protocol v1).",
        epilog="Examples:  %(prog)s app.bin --interface slcan --channel COM5 | "
               "%(prog)s app.bin --interface socketcan --channel can0 | "
               "%(prog)s --selftest")
    parser.add_argument("firmware", nargs="?",
                        help="application image (.bin); not needed with --selftest")
    parser.add_argument("--interface",
                        help="python-can interface (socketcan, slcan, gs_usb, ...); "
                             "falls back to the python-can config if omitted")
    parser.add_argument("--channel",
                        help="python-can channel (can0, COM5, /dev/ttyACM0, ...)")
    parser.add_argument("--bitrate", type=int, default=DEFAULT_BITRATE,
                        help="CAN bitrate in bit/s (default %(default)s)")
    parser.add_argument("--id-tx", type=_int_any_base, default=DEFAULT_ID_TX,
                        help="host->bootloader CAN ID (default 0x%03X)" % DEFAULT_ID_TX)
    parser.add_argument("--id-rx", type=_int_any_base, default=DEFAULT_ID_RX,
                        help="bootloader->host CAN ID (default 0x%03X)" % DEFAULT_ID_RX)
    parser.add_argument("--retries", type=int, default=DEFAULT_RETRIES,
                        help="retry limit per protocol step (default %(default)s)")
    parser.add_argument("--no-go", action="store_true",
                        help="flash and verify but do not send GO")
    parser.add_argument("--info", action="store_true",
                        help="ask the parked bootloader for its product name "
                             "(INFO, CMD 0x07) and unit serial (SERIAL, CMD 0x0B) "
                             "and exit; no firmware needed")
    parser.add_argument("--scan", action="store_true",
                        help="discover ALL parked boards -- INFO-probe a band of "
                             "candidate cmd IDs while listening on ANY reply id "
                             "(each board may have its own cmd/reply IDs) -- print "
                             "a table and exit; no firmware needed")
    parser.add_argument("--scan-from", type=_int_any_base, default=DEFAULT_SCAN_FROM,
                        help="first cmd ID to probe with --scan, inclusive "
                             "(default 0x%03X); 0x%03X is always included too"
                             % (DEFAULT_SCAN_FROM, DEFAULT_ID_TX))
    parser.add_argument("--scan-to", type=_int_any_base, default=DEFAULT_SCAN_TO,
                        help="last cmd ID to probe with --scan, inclusive "
                             "(default 0x%03X)" % DEFAULT_SCAN_TO)
    parser.add_argument("--enter-bootloader", action="store_true",
                        help="first reboot a RUNNING app into the CAN "
                             "bootloader via the Airform /enter_bootloader RPC "
                             "(ISO-TP), then flash; with no firmware, just "
                             "reboot into the bootloader and exit")
    parser.add_argument("--board-rx", type=_int_any_base, default=DEFAULT_BOARD_RX,
                        help="target board Airform RX CAN ID for the "
                             "/enter_bootloader RPC (host->board, default 0x%02X)"
                             % DEFAULT_BOARD_RX)
    parser.add_argument("--board-tx", type=_int_any_base, default=DEFAULT_BOARD_TX,
                        help="target board Airform TX CAN ID (board->host Flow "
                             "Control, default 0x%02X)" % DEFAULT_BOARD_TX)
    parser.add_argument("--app-info", action="store_true",
                        help="identify a RUNNING node app (APP_INFO, CMD 0x08, "
                             "on --id-tx/--id-rx): project name and version; "
                             "reports when the node is parked in its updater "
                             "instead; no firmware needed")
    parser.add_argument("--enter-updater", action="store_true",
                        help="first ask a RUNNING node app to restart into its "
                             "CAN updater (ENTER_UPDATER, CMD 0x09, native "
                             "frames on --id-tx/--id-rx), wait %.1f s, then "
                             "flash; with no firmware, just park it and exit"
                             % UPDATER_BOOT_WAIT_S)
    parser.add_argument("--exit-updater", action="store_true",
                        help="release a node PARKED in its CAN updater (EXIT_UPDATER, "
                             "CMD 0x0A, native frames on --id-tx/--id-rx): it restarts "
                             "into the app its otadata selects (an unconfirmed new image "
                             "rolls back to an older valid one; NAK 0x07 and parked when "
                             "nothing is bootable). 2 s per attempt, then up to 5 s of "
                             "APP_INFO re-probing to tell 'released (ACK lost)' from 'still "
                             "parked'. Run it alone, only after --scan/--info says the node "
                             "is in its updater")
    parser.add_argument("--selftest", action="store_true",
                        help="run the full flow against an in-process fake "
                             "bootloader on a virtual bus (no hardware)")
    parser.add_argument("--tui", action="store_true",
                        help="launch the interactive Textual TUI (also the "
                             "default when the tool is run with no arguments)")
    args = parser.parse_args(argv)
    if (not args.selftest and not args.info and not args.scan
            and not args.enter_bootloader and not args.app_info
            and not args.enter_updater and not args.exit_updater
            and not args.tui and not args.firmware):
        parser.error("firmware image is required unless --selftest, --info, "
                     "--scan, --app-info, --enter-bootloader, --enter-updater, "
                     "--exit-updater, or --tui is given")
    if args.exit_updater and (args.info or args.scan or args.firmware or args.app_info
                              or args.enter_bootloader or args.enter_updater):
        parser.error("--exit-updater releases a parked node and exits; run it alone")
    if args.app_info and (args.info or args.scan or args.firmware
                          or args.enter_bootloader or args.enter_updater):
        parser.error("--app-info identifies a running app and exits; run it alone")
    if args.enter_updater and (args.enter_bootloader or args.info or args.scan):
        parser.error("--enter-updater combines only with a firmware image")
    if args.info and args.enter_bootloader:
        parser.error("--info and --enter-bootloader cannot be combined")
    if args.scan and (args.info or args.enter_bootloader or args.firmware):
        parser.error("--scan lists all parked boards and exits; run it alone, "
                     "then flash a specific board with --id-tx/--id-rx")
    if not (0 <= args.scan_from <= args.scan_to <= CAN_ID_MAX):
        parser.error("--scan-from/--scan-to must be 11-bit CAN IDs (0..0x%03X) "
                     "with scan-from <= scan-to" % CAN_ID_MAX)
    return args


def load_image(path):
    if not os.path.isfile(path):
        raise FlashError("firmware image not found: %s" % path)
    with open(path, "rb") as handle:
        image = handle.read()
    if not image:
        raise FlashError("firmware image is empty: %s" % path)
    return image


def main(argv=None):
    if argv is None:
        argv = sys.argv[1:]
    # Bare invocation -> interactive TUI; any flag/firmware -> headless as before.
    if not argv:
        return run_tui()
    args = parse_args(argv)
    if args.tui:
        return run_tui(interface=args.interface, channel=args.channel,
                       bitrate=args.bitrate, firmware=args.firmware,
                       id_tx=args.id_tx, id_rx=args.id_rx, retries=args.retries,
                       board_rx=args.board_rx, board_tx=args.board_tx,
                       no_go=args.no_go)
    try:
        if args.selftest:
            run_selftest(args.retries)
            return 0

        image = None if (args.info or args.scan or not args.firmware) else load_image(args.firmware)
        bus_kwargs = build_bus_kwargs(args.interface, args.channel, args.bitrate)

        if args.scan:
            scan_ids = build_scan_ids(args.scan_from, args.scan_to)
            print("Scanning %d candidate cmd IDs on %s (up to %.1f s each)..."
                  % (len(scan_ids), bus_kwargs, SCAN_PROBE_TIMEOUT_S))
            bus = can.Bus(**bus_kwargs)
            # Broad listen: NO single reply-id filter -- reply ids are arbitrary.
            try:
                boards = scan_boards(bus, scan_ids)
            finally:
                bus.shutdown()
            print_scan_table(boards, args.scan_from, args.scan_to, len(scan_ids))
            return 0

        if args.enter_bootloader:
            print("Rebooting running app into the bootloader via %s "
                  "(board RX 0x%X, TX 0x%X)..."
                  % (ENTER_BOOTLOADER_PATH, args.board_rx, args.board_tx))
            reboot_bus = can.Bus(**bus_kwargs)
            reboot_bus.set_filters(
                [{"can_id": args.board_tx, "can_mask": 0x7FF, "extended": False}])
            try:
                enter_bootloader(reboot_bus, args.board_rx, args.board_tx)
            finally:
                reboot_bus.shutdown()
            print("  RPC sent (no ack expected); waiting %.1f s for reboot..."
                  % REBOOT_WAIT_S)
            time.sleep(REBOOT_WAIT_S)
            if image is None:
                print("Bootloader entry requested; no firmware to flash.")
                return 0

        if args.exit_updater:
            bus = can.Bus(**bus_kwargs)
            bus.set_filters([{"can_id": args.id_rx, "can_mask": 0x7FF, "extended": False}])
            try:
                outcome = CanFlasher(bus, args.id_tx, args.id_rx, args.retries).exit_updater()
            finally:
                bus.shutdown()
            print(EXIT_MESSAGES[outcome])
            return 0 if outcome in ("released", "released_ack_lost") else 1

        if args.app_info or args.enter_updater:
            bus = can.Bus(**bus_kwargs)
            bus.set_filters([{"can_id": args.id_rx, "can_mask": 0x7FF, "extended": False}])
            try:
                flasher = CanFlasher(bus, args.id_tx, args.id_rx, args.retries)
                if args.app_info:
                    mode, info = flasher.query_app_info()
                else:
                    mode, info = flasher.enter_updater()
            finally:
                bus.shutdown()
            if args.app_info:
                if mode == "app":
                    print("APP_INFO: running app %r, version %r, protocol v%d"
                          % (info[2], info[1], info[0]))
                else:
                    print("APP_INFO: the node is parked in its CAN updater "
                          "(it NAKed APP_INFO); use --info")
                return 0
            if mode == "app":
                print("ENTER_UPDATER acknowledged; waiting %.1f s for the updater..."
                      % UPDATER_BOOT_WAIT_S)
                time.sleep(UPDATER_BOOT_WAIT_S)
            else:
                print("ENTER_UPDATER: the node is already in its CAN updater")
            if image is None:
                return 0

        started = time.monotonic()
        bus = can.Bus(**bus_kwargs)
        bus.set_filters([{"can_id": args.id_rx, "can_mask": 0x7FF, "extended": False}])
        try:
            if args.info:
                flasher = CanFlasher(bus, args.id_tx, args.id_rx, args.retries)
                name, name_len, proto = flasher.query_info()
                # The name comes off the bus unchecked: a byte >= 0x80 decodes to U+FFFD, which
                # a cp1252 console cannot encode, and the SERIAL line would never be printed.
                print("INFO: protocol v%d, product name (%d chars): %r"
                      % (proto, name_len, printable_text(name)))
                # Its own line: the INFO line stays exactly as older scripts expect.
                print("SERIAL: %s" % format_serial(flasher.query_serial()))
                return 0
            crc32, _ = flash_image(bus, image, args.id_tx, args.id_rx,
                                   args.retries, send_go=not args.no_go)
        finally:
            bus.shutdown()
        elapsed = time.monotonic() - started
        print("Done: %d bytes, CRC32 0x%08X, %.1f s" % (len(image), crc32, elapsed))
        return 0
    except (FlashError, can.CanError) as exc:
        print("error: %s" % exc, file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\naborted", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
