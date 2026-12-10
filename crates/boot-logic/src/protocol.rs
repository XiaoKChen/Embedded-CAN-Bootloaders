//! CAN Update Protocol v1 engine: phases, windowing and replies (SPEC §4, R16–R26).
//!
//! The engine is a pure state machine: the firmware task feeds it [`Event`]s (received frames
//! plus completions of previously requested operations) and gets back an [`Output`] — at most
//! one reply frame to transmit on the effective boot→host ID and at most one abstract
//! [`Effect`] to perform. Flash, CAN and the clock never appear here, so every wire behavior is
//! host-testable (R41).
//!
//! Owns:        the session state machine and the frame formats. The slot size HELLO announces
//!              and SIZE is checked against comes from `memory_map` (the C++ bootloader's map).
//! Not here:    performing flash, CRC streaming and CAN I/O — the firmware task executes each
//!              [`Effect`] and feeds the completion back.
//! Invariants:  the machine can never wedge: a completion matching no outstanding effect is
//!              ignored, and a frame arriving mid-effect is NAKed `ERR_STATE` rather than
//!              corrupting the in-flight operation. Only protocol frames are answered
//!              (`Engine::accepts_frame`); anything else on the command ID is app traffic
//!              and draws no reply.
//! Errors:      reported on the wire as NAK codes (`ERR_*`), never as `Result`; a frame that
//!              is not a protocol frame gets no reply at all.
//! Depends on:  `dfu_config` (name field width), `image_meta` (the image size floor, the
//!              vector unit and `check_vectors`, which VERIFY runs), `memory_map` (slot and
//!              block sizes, the write unit), `serial_record` (the unit serial and its field
//!              width).
//! See also:    `image_meta.rs`, `crc32.rs`, `serial_record.rs`.
//!
//! # Effect / completion contract
//!
//! Fallible or slow operations are split across two events:
//!
//! | Effect emitted            | Completion the task must feed back |
//! |---------------------------|------------------------------------|
//! | [`Effect::EraseAll`]      | [`Event::EraseDone`]               |
//! | [`Effect::Program`]       | [`Event::ProgramDone`]             |
//! | [`Effect::ComputeCrc`]    | [`Event::CrcResult`]               |
//! | [`Effect::Commit`]        | [`Event::CommitDone`]              |
//!
//! The reply frame the host is waiting for is produced by the *completion*
//! event, matching the C engine where the flash call ran inline. The task
//! performs each effect synchronously before draining more frames; should a
//! frame slip in while an effect is outstanding anyway, the engine NAKs
//! `ERR_STATE` (HELLO still restarts, INFO is still served, SERIAL draws
//! nothing) rather than corrupt the in-flight operation, and a completion that
//! matches no outstanding effect is ignored — the machine can never wedge.
//!
//! # Identity queries (INFO, SERIAL)
//!
//! INFO and SERIAL are answered with one header frame and four text frames
//! ([`build_info_reply`], [`build_serial_reply`]). Neither changes the phase, the window in
//! progress or flash ownership. SERIAL is `0x0B`: `0x08`, `0x09` and `0x0A` are commands of the
//! ESP32 bootloaders (APP_INFO, ENTER_UPDATER, EXIT_UPDATER) and are no protocol frames here.
//! SERIAL differs from INFO in two ways:
//!
//! - **It is not session activity** ([`Output::activity`]), in any phase. A master that polls
//!   the serials of a bus must not keep alive a session its host walked away from, and with it
//!   the hold on flash. INFO counts, as it always did.
//! - **It draws no reply between the ERASE of a session and the ACK of its VERIFY**: while an
//!   effect is outstanding, and in `Transfer` and `Transferred`, the phases in which DATA
//!   frames are protocol frames. The task transmits the five reply frames without taking a
//!   received frame in between, and its hardware RX FIFO holds four: answering there could drop
//!   DATA frames of the window in flight. A host reads the silence as "serial unknown". INFO is
//!   answered in every phase and while an effect is outstanding, as before.
//!
//! The four text frames carry no sequence number and no checksum, and nothing but their order
//! ties them to the header frame. A serial read over CAN is therefore trustworthy only when
//! exactly one board answers on the ID pair, which takes a v2 config block that gives each
//! board its own IDs: two boards on the default `0x79E`/`0x79F` both answer, and their frames
//! interleave and collide. A host must discard a reply in which a second `79 0B` header frame
//! appears.
//!
//! The silence of a transfer has no time limit of the engine's own. In parked mode the task's
//! idle timeout ends an abandoned session; in CAN-only mode it does not run, and a board left
//! in `Transfer` or `Transferred` stays silent to SERIAL until a HELLO or a reset.
//!
//! # Retries (C++ `can_update_handle_frame`)
//!
//! The host resends a command whose ACK it did not see, and treats any NAK as fatal. An exact
//! repeat of the previous command is therefore re-ACKed without acting again: SIZE with the
//! same size while `Sized`, ERASE while `Transfer` holds no data yet, the final DATA window
//! while `Transferred` (only its last frame is answered, once: `Engine::on_resent_data`), and
//! VERIFY with the committed CRC while `Verified`.
//!
//! # Flash ownership (C++ `can_update_owns_flash`, `hal->flash_locked`)
//!
//! The session owns flash from SIZE until it is back in `Idle` or `Greeted`
//! ([`Engine::owns_flash`]); the task mirrors that into the flash-owner latch it shares with
//! USB DFU. While the other transport owns flash the task says so with each frame
//! (`flash_locked`), and SIZE, ERASE, DATA and VERIFY are NAKed `ERR_STATE` in the phase that
//! would otherwise act on them. [`Engine::end_session`] gives ownership up when the host has
//! walked away.
//!
//! # Deferred vector unit and the VERIFY commit (C++ `handle_data`, `handle_verify`)
//!
//! The image's first 8 bytes — initial SP and reset vector — are never programmed with block 0:
//! the engine keeps them ([`Engine::vector_unit`]) and block 0 is programmed from its second
//! write unit. The SP word therefore reads erased over a partial image, and an interrupted
//! update cannot boot through the stock SP-word fallback (`image_meta`).
//!
//! VERIFY is the C++ `image_check_staged` split along the flash seam. The engine first runs
//! [`check_vectors`] on the held unit and NAKs `ERR_CRC` if it fails. It never sees flash
//! contents, so it then emits [`Effect::ComputeCrc`]; the task hashes the held unit followed by
//! flash and answers with [`Event::CrcResult`]. The comparison against the host's value stays
//! *inside* the engine — the task computes, the engine decides. Only on a match does
//! [`Effect::Commit`] program the vector unit and then the record, so the commit decision is
//! host-tested.

use crate::dfu_config::NAME_LEN;
use crate::image_meta::{check_vectors, MIN_IMAGE_SIZE, VECTOR_UNIT_LEN};
use crate::serial_record::{UnitSerial, SERIAL_MAX_LEN};

/// Reply-frame marker, byte 0 of every ACK/NAK/INFO frame (SPEC §4.3).
pub const REPLY_MARKER: u8 = 0x79;
/// Protocol version spoken and announced (SPEC §4.2).
pub const PROTOCOL_VERSION: u8 = 0x01;
/// Fill value for unused payload bytes — DLC is always 8 (SPEC §4.1).
pub const FILL: u8 = 0xFF;

/// HELLO — restarts the session from any phase (SPEC §4.2).
pub const CMD_HELLO: u8 = 0x01;
/// ERASE — accepted in SIZED only.
pub const CMD_ERASE: u8 = 0x02;
/// DATA — accepted in TRANSFER only.
pub const CMD_DATA: u8 = 0x03;
/// SIZE — accepted in GREETED only.
pub const CMD_SIZE: u8 = 0x04;
/// VERIFY — accepted in TRANSFERRED only.
pub const CMD_VERIFY: u8 = 0x05;
/// GO — accepted in VERIFIED only.
pub const CMD_GO: u8 = 0x06;
/// INFO — any time, session state untouched (SPEC §4.7).
pub const CMD_INFO: u8 = 0x07;
/// SERIAL — the board's unit serial; session state untouched, no reply in
/// `Transfer` and `Transferred` or while an effect is outstanding.
/// `0x08`..=`0x0A` lie between it and INFO and are not commands here.
pub const CMD_SERIAL: u8 = 0x0B;

/// Unexpected DATA seq; NAK arg = window-start seq to rewind to.
pub const ERR_SEQ: u8 = 0x01;
/// Flash program/erase/read-back failure.
pub const ERR_FLASH: u8 = 0x02;
/// VERIFY refused: the image's CRC does not match, or its initial SP or entry
/// point is out of bounds. Nothing is committed — fail closed.
pub const ERR_CRC: u8 = 0x03;
/// SIZE below the two vector words (8 B) or above the app-slot capacity.
pub const ERR_SIZE: u8 = 0x04;
/// Out-of-order command or bad HELLO version.
pub const ERR_STATE: u8 = 0x05;

/// Bit n set: byte n of an accepted frame must be [`FILL`]. Indexed by
/// command byte − [`CMD_HELLO`] (the C++ `k_fill_mask`).
const FILL_MASKS: [u8; 7] = [
    0xFC, // HELLO:  bytes 2..7 (byte 1 = version)
    0xFE, // ERASE:  bytes 1..7
    0x00, // DATA:   payload, nothing to check
    0xC2, // SIZE:   bytes 1, 6, 7 (bytes 2..5 = size)
    0xC2, // VERIFY: bytes 1, 6, 7 (bytes 2..5 = CRC32)
    0xFE, // GO:     bytes 1..7
    0xFE, // INFO:   bytes 1..7
];
/// [`CMD_SERIAL`]'s fill mask, bytes 1..7 as INFO's. It is not in
/// [`FILL_MASKS`]: the command bytes between INFO and SERIAL are not commands.
const SERIAL_FILL_MASK: u8 = 0xFE;

/// Image payload bytes carried per DATA frame (bytes 2..8, SPEC §4.4).
pub const DATA_BYTES_PER_FRAME: usize = DATA_BYTES_PER_FRAME_U32 as usize;
/// [`DATA_BYTES_PER_FRAME`] for arithmetic on image sizes.
const DATA_BYTES_PER_FRAME_U32: u32 = 6;
/// Distinct DATA sequence numbers: the seq is one byte and wraps.
const SEQ_COUNT: u32 = 256;
/// How long a session that owns flash may go without activity
/// ([`Output::activity`]) before the task drops it, in milliseconds (the C++
/// `CAN_UPDATE_IDLE_TIMEOUT_MS`). The task's clock and the host tests of the
/// idle rule both run on this value.
pub const IDLE_TIMEOUT_MS: u64 = 20_000;
/// Frames in a text reply, the reply to INFO and to SERIAL: 1 header + 4
/// text frames (SPEC §4.7).
pub const TEXT_REPLY_FRAMES: usize = 5;
/// Width of a text reply's text field in bytes: what its four text frames
/// carry, 32.
const TEXT_FIELD_LEN: usize = (TEXT_REPLY_FRAMES - 1) * 8;
const _: () = assert!(
    NAME_LEN == TEXT_FIELD_LEN && SERIAL_MAX_LEN == TEXT_FIELD_LEN,
    "a config-block name and a unit serial both fit the text field exactly"
);

/// App-slot capacity in bytes: 119 × 2 KB, the C++ bootloader's slot (`memory_map`).
pub(crate) use crate::memory_map::APP_SLOT_SIZE;
/// Flash erase-block size = one protocol window (SPEC §4.4).
pub(crate) use crate::memory_map::FLASH_BLOCK_SIZE as BLOCK_SIZE;
/// Code-flash write unit; the final short block pads to a multiple of this.
pub(crate) const WRITE_UNIT: usize = crate::memory_map::FLASH_WRITE_UNIT as usize;

/// Session phase as visible on the wire (SPEC §4.2 `can_update_phase_t`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Power-on state; only HELLO (and INFO) get a positive response.
    Idle,
    /// HELLO accepted; awaiting SIZE.
    Greeted,
    /// SIZE accepted; awaiting ERASE.
    Sized,
    /// ERASE completed; DATA windows in flight.
    Transfer,
    /// Full image received; awaiting VERIFY.
    Transferred,
    /// Metadata committed; awaiting GO.
    Verified,
}

/// Operation requested of the task and not yet completed (module doc table).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PendingOp {
    Erase,
    Program,
    Crc,
    Commit,
}

/// Abstract side effect for the firmware task to perform. The engine names
/// flash positions as byte offsets from `APP_BASE`; absolute addresses are
/// the task's business.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Effect {
    /// Put the update-in-progress marker in place — erasing what
    /// `image_meta::update_start_plan` requires — then erase every app-slot
    /// block, the first block first (the C++ `flash_erase_app_and_metadata`).
    /// Answer with [`Event::EraseDone`].
    EraseAll,
    /// Program [`Engine::window`]'s bytes at `APP_BASE + offset` and
    /// read-back verify. Answer with [`Event::ProgramDone`].
    Program {
        /// Byte offset from `APP_BASE`: a multiple of the block size, except
        /// block 0, which starts after the deferred vector unit (8).
        offset: u32,
    },
    /// Compute the image CRC-32 as it will read once committed —
    /// [`Engine::vector_unit`], then flash
    /// `[APP_BASE + 8, APP_BASE + len)` — and answer with
    /// [`Event::CrcResult`]. `len` is the SIZE-declared image size.
    ComputeCrc {
        /// Image bytes to hash, 9..=`APP_SLOT_SIZE`.
        len: u32,
    },
    /// CRC and vector words passed — the commit: program
    /// [`Engine::vector_unit`] at `APP_BASE`, then the 16-byte metadata
    /// record, in that order (SPEC §4.6). Answer with [`Event::CommitDone`].
    Commit {
        /// Image size in bytes for the record.
        image_size: u32,
        /// CRC-32 of the image for the record.
        image_crc: u32,
    },
    /// Serve the 5-frame INFO reply ([`build_info_reply`]); no completion
    /// event — session state is untouched (SPEC §4.7).
    SendInfo,
    /// Serve the 5-frame SERIAL reply ([`build_serial_reply`]); no
    /// completion event — session state is untouched, as for INFO. Never
    /// emitted in `Transfer` or `Transferred`, or while an effect is
    /// outstanding.
    SendSerial,
    /// GO accepted: transmit the ACK in [`Output::reply`] FIRST, then deinit
    /// CAN and `NVIC_SystemReset()` (SPEC §4.6, R13). No completion event.
    Reset,
}

/// Input to the engine: a received frame or the completion of an [`Effect`].
#[derive(Debug, Clone, Copy)]
pub enum Event<'a> {
    /// A received CAN frame: 11-bit `id` and its payload (`data.len()` =
    /// DLC). Frames that are not protocol frames are ignored.
    Frame {
        /// Received 11-bit CAN ID.
        id: u16,
        /// Frame payload; length is the received DLC.
        data: &'a [u8],
        /// True while another update transport owns flash: the commands
        /// that claim or write it are refused.
        flash_locked: bool,
    },
    /// [`Effect::EraseAll`] finished; `true` = every block erased.
    EraseDone(bool),
    /// [`Effect::Program`] finished; `true` = programmed and verified.
    ProgramDone(bool),
    /// [`Effect::ComputeCrc`] result.
    CrcResult(u32),
    /// [`Effect::Commit`] finished; `true` = vector unit and record both
    /// programmed and verified.
    CommitDone(bool),
}

/// What one [`Engine::handle`] call asks of the task: transmit `reply` (if
/// any) on the boot→host ID, then perform `effect` (if any), and restart the
/// session's idle clock when `activity` is set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Output {
    /// Reply frame payload (always DLC 8) or `None` — mid-window DATA frames
    /// and frames that are not protocol frames produce no reply (SPEC §4.4,
    /// `Engine::accepts_frame`).
    pub reply: Option<[u8; 8]>,
    /// Side effect to perform, or `None`.
    pub effect: Option<Effect>,
    /// True when the event was a frame that is activity of the update
    /// session: a protocol frame (`Engine::accepts_frame`) other than SERIAL,
    /// whatever the answer. The task drops a session that owns flash once
    /// [`IDLE_TIMEOUT_MS`] have passed since the last such frame, so app
    /// traffic on the command ID does not hold a session open, and neither
    /// does a stream of SERIAL queries, in any phase. INFO counts.
    pub activity: bool,
}

impl Output {
    // `activity` is false in all three: `Engine::on_frame` alone sets it.

    const fn none() -> Self {
        Self {
            reply: None,
            effect: None,
            activity: false,
        }
    }

    const fn reply(frame: [u8; 8]) -> Self {
        Self {
            reply: Some(frame),
            ..Self::none()
        }
    }

    const fn effect(effect: Effect) -> Self {
        Self {
            effect: Some(effect),
            ..Self::none()
        }
    }
}

/// The protocol engine. Owns the 2 KB window buffer, so one instance costs
/// ~2 KB of RAM — the task allocates it once (e.g. via `StaticCell`).
pub struct Engine {
    /// Effective host→boot ID (default `0x79E` or v2-config override);
    /// frames on any other ID are silently ignored.
    cmd_id: u16,
    phase: Phase,
    pending: Option<PendingOp>,
    /// SIZE-declared image size in bytes; valid from `Sized` onward.
    image_size: u32,
    /// Host's expected image CRC from VERIFY.
    expected_crc: u32,
    /// Bytes successfully programmed (whole blocks); rewinds never cross it.
    committed: u32,
    /// Bytes accumulated in the current window buffer.
    window_fill: usize,
    /// Seq the next DATA frame must carry.
    expected_seq: u8,
    /// Seq of the current window's first frame — the `ERR_SEQ` rewind
    /// target; in `Transferred`, still the last window's first seq.
    window_start_seq: u8,
    /// In `Transferred`: frames of the resent last window taken so far, 0
    /// when none is under way. Always below `last_window_frames`.
    resent_frames: u32,
    /// The image's vector unit, held from block 0 until the commit.
    vector_unit: [u8; VECTOR_UNIT_LEN],
    window: [u8; BLOCK_SIZE as usize],
}

impl Engine {
    /// New engine matching frames addressed to `cmd_id` (11-bit; the
    /// effective host→boot ID from [`crate::dfu_config`]). Starts in
    /// [`Phase::Idle`].
    pub fn new(cmd_id: u16) -> Self {
        Self {
            cmd_id,
            phase: Phase::Idle,
            pending: None,
            image_size: 0,
            expected_crc: 0,
            committed: 0,
            window_fill: 0,
            expected_seq: 0,
            window_start_seq: 0,
            resent_frames: 0,
            vector_unit: [FILL; VECTOR_UNIT_LEN],
            window: [FILL; BLOCK_SIZE as usize],
        }
    }

    /// Current wire-visible phase (for logging/tests).
    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// Bytes to program for the outstanding [`Effect::Program`]: the
    /// window contents tail-padded with `0xFF` to a whole number of 8-byte
    /// write units (SPEC §4.4), without block 0's vector unit. Meaningful
    /// only between a `Program` emission and its [`Event::ProgramDone`];
    /// 8..=2048 bytes long there, empty when there is nothing to program.
    pub fn window(&self) -> &[u8] {
        let end = self.window_fill.next_multiple_of(WRITE_UNIT);
        self.window.get(self.window_skip()..end).unwrap_or(&[])
    }

    /// The image's first 8 bytes (initial SP and reset vector), held back
    /// from block 0. Meaningful from block 0's completion onward: the source
    /// of [`Effect::ComputeCrc`]'s first bytes and of [`Effect::Commit`]'s
    /// first program.
    pub fn vector_unit(&self) -> &[u8; VECTOR_UNIT_LEN] {
        &self.vector_unit
    }

    /// True when a received frame is an update-protocol frame for this
    /// engine (the C++ `can_update_accepts_frame`): on the command ID, DLC 8,
    /// command byte HELLO..=INFO or SERIAL, and every unused byte `0xFF`
    /// (HELLO bytes 2..7; SIZE/VERIFY bytes 1, 6, 7; ERASE/GO/INFO/SERIAL
    /// bytes 1..7).
    ///
    /// DATA carries payload, so it has no padding to check, and its command
    /// byte (`0x03`) is also how a 3-byte ISO-TP single frame starts. It is
    /// accepted only while a transfer is in progress, or as the resend of
    /// its last window; anywhere else it can only be app traffic sharing
    /// the command ID.
    ///
    /// [`Engine::handle`] ignores every other frame — answering it would
    /// only put noise on the reply ID.
    pub(crate) fn accepts_frame(&self, id: u16, data: &[u8]) -> bool {
        if id != self.cmd_id {
            return false;
        }
        let Ok(frame) = <&[u8; 8]>::try_from(data) else {
            return false;
        };
        let cmd = frame[0];
        let mask = if cmd == CMD_SERIAL {
            SERIAL_FILL_MASK
        } else {
            let Some(&mask) = FILL_MASKS.get(usize::from(cmd.wrapping_sub(CMD_HELLO))) else {
                return false;
            };
            mask
        };
        if cmd == CMD_DATA
            && !(self.phase == Phase::Transfer
                || self.phase == Phase::Transferred && self.in_last_window(frame[1]))
        {
            return false;
        }
        frame
            .iter()
            .enumerate()
            .all(|(i, &byte)| mask >> i & 1 == 0 || byte == FILL)
    }

    /// Advance the machine by one event. Never panics on any input; frames
    /// that are not protocol frames are ignored (`Engine::accepts_frame`),
    /// ill-timed commands produce an `ERR_STATE` NAK.
    pub fn handle(&mut self, event: Event<'_>) -> Output {
        match event {
            Event::Frame {
                id,
                data,
                flash_locked,
            } => self.on_frame(id, data, flash_locked),
            Event::EraseDone(ok) => self.on_erase_done(ok),
            Event::ProgramDone(ok) => self.on_program_done(ok),
            Event::CrcResult(crc) => self.on_crc_result(crc),
            Event::CommitDone(ok) => self.on_commit_done(ok),
        }
    }

    /// True from an accepted SIZE until the session is back in `Idle` or
    /// `Greeted` (the C++ `can_update_owns_flash`): the span in which the
    /// session may erase and program, and no other transport may.
    pub fn owns_flash(&self) -> bool {
        !matches!(self.phase, Phase::Idle | Phase::Greeted)
    }

    /// Drop the session (the C++ `can_update_end_session`): back to `Idle`,
    /// flash untouched. For the task's ownership timeout — call it only
    /// while no effect is outstanding.
    pub fn end_session(&mut self) {
        self.reset_session();
    }

    fn on_frame(&mut self, id: u16, data: &[u8], flash_locked: bool) -> Output {
        // Not a protocol frame (other ID, app traffic, our own reply
        // marker): silence.
        if !self.accepts_frame(id, data) {
            return Output::none();
        }
        let Ok(frame) = <&[u8; 8]>::try_from(data) else {
            return Output::none();
        };
        Output {
            // Whatever the answer: a NAKed command and an INFO query count,
            // a SERIAL query never does.
            activity: frame[0] != CMD_SERIAL,
            ..self.on_protocol_frame(frame, flash_locked)
        }
    }

    /// A frame `accepts_frame` admitted. The output's `activity` is the
    /// caller's to set.
    fn on_protocol_frame(&mut self, frame: &[u8; 8], flash_locked: bool) -> Output {
        let cmd = frame[0];
        if cmd == CMD_INFO {
            return Output::effect(Effect::SendInfo);
        }
        if cmd == CMD_SERIAL {
            // Silent from ERASE to the VERIFY ACK: while an effect is
            // outstanding or DATA frames may be on the bus (module docs).
            let silent = self.pending.is_some()
                || matches!(self.phase, Phase::Transfer | Phase::Transferred);
            return if silent {
                Output::none()
            } else {
                Output::effect(Effect::SendSerial)
            };
        }
        if cmd == CMD_HELLO {
            return self.on_hello(frame);
        }
        if self.pending.is_some() {
            // Unreachable when the task completes effects before draining
            // more frames; guarded so misuse can't corrupt the in-flight op.
            return Output::reply(nak(cmd, ERR_STATE, 0));
        }
        // Every command is valid in exactly one phase, or is an exact
        // repeat of the previous command whose ACK the host did not see.
        // The four that claim or write flash are out of order while the
        // other transport owns it.
        match (cmd, self.phase) {
            (CMD_SIZE, Phase::Greeted)
            | (CMD_ERASE, Phase::Sized)
            | (CMD_DATA, Phase::Transfer)
            | (CMD_VERIFY, Phase::Transferred)
                if flash_locked =>
            {
                Output::reply(nak(cmd, ERR_STATE, 0))
            }
            (CMD_SIZE, Phase::Greeted) => self.on_size(frame),
            (CMD_SIZE, Phase::Sized) if le_u32(frame, 2) == self.image_size => {
                Output::reply(ack(CMD_SIZE, 0))
            }
            (CMD_ERASE, Phase::Sized) => {
                self.pending = Some(PendingOp::Erase);
                Output::effect(Effect::EraseAll)
            }
            (CMD_ERASE, Phase::Transfer) if self.committed == 0 && self.window_fill == 0 => {
                Output::reply(ack(CMD_ERASE, 0))
            }
            (CMD_DATA, Phase::Transfer) => self.on_data(frame),
            (CMD_DATA, Phase::Transferred) => self.on_resent_data(frame[1]),
            (CMD_VERIFY, Phase::Transferred) => self.on_verify(frame),
            // `Verified` is reached only by committing `expected_crc`.
            (CMD_VERIFY, Phase::Verified) if le_u32(frame, 2) == self.expected_crc => {
                Output::reply(ack(CMD_VERIFY, 0))
            }
            (CMD_GO, Phase::Verified) => Output {
                effect: Some(Effect::Reset),
                ..Output::reply(ack(CMD_GO, 0))
            },
            _ => Output::reply(nak(cmd, ERR_STATE, 0)),
        }
    }

    /// True for a seq of the last DATA window: every seq when that window
    /// has 256 frames or more. `Transferred` keeps `window_start_seq` at the
    /// window's first seq.
    fn in_last_window(&self, seq: u8) -> bool {
        u32::from(seq.wrapping_sub(self.window_start_seq)) < self.last_window_frames()
    }

    /// Frames in the image's last DATA window: 1..=342.
    fn last_window_frames(&self) -> u32 {
        let bytes = self.image_size.saturating_sub(1) % BLOCK_SIZE + 1;
        bytes.div_ceil(DATA_BYTES_PER_FRAME_U32)
    }

    /// A DATA frame of the last window while `Transferred` (`accepts_frame`
    /// admits no other): the host resends that window when it missed the
    /// ACK. Nothing is programmed again; the window's final frame is
    /// re-ACKed, and no other frame is answered.
    ///
    /// A seq names one frame only in a window of up to 256 frames, and a
    /// full window has 342: there the final frame shares its seq with the
    /// frame 256 before it. The C++ engine goes by the seq alone
    /// (`can_update_handle_frame`), so it ACKs both, the first in the middle
    /// of the burst. Here a frame past the window's 256th is recognised by
    /// arriving in order after the ones before it:
    ///
    /// - A frame in order continues the count, also across the wrap.
    /// - Any other frame is taken for what its seq says within the first
    ///   256. So a lost frame there costs nothing, a resend started over
    ///   is counted from its start, and a window of up to 256 frames is
    ///   answered exactly as in the C++, by the seq of its final frame.
    /// - A frame lost past the 256th leaves the count short, the window
    ///   unanswered, and the host to time out and resend it whole.
    ///
    /// One case the seq cannot settle: a resend given up after exactly 256
    /// frames and started over reads as going on, and is answered early as
    /// in the C++. The ACK is still true — the window was programmed.
    fn on_resent_data(&mut self, seq: u8) -> Output {
        let by_seq = u32::from(seq.wrapping_sub(self.window_start_seq));
        let index = if by_seq == self.resent_frames % SEQ_COUNT {
            self.resent_frames
        } else {
            by_seq
        };
        self.resent_frames = index + 1;
        if self.resent_frames < self.last_window_frames() {
            return Output::none();
        }
        self.resent_frames = 0;
        Output::reply(ack(CMD_DATA, seq))
    }

    fn on_hello(&mut self, frame: &[u8; 8]) -> Output {
        if frame[1] != PROTOCOL_VERSION {
            return Output::reply(nak(CMD_HELLO, ERR_STATE, 0));
        }
        // Session restart from ANY phase, including mid-window and while an
        // effect is outstanding (SPEC §4.2); a stale completion arriving
        // afterwards no longer matches `pending` and is ignored.
        self.reset_session();
        self.phase = Phase::Greeted;
        let slot = APP_SLOT_SIZE.to_le_bytes();
        Output::reply([
            REPLY_MARKER,
            CMD_HELLO,
            0x00,
            PROTOCOL_VERSION,
            slot[0],
            slot[1],
            slot[2],
            slot[3],
        ])
    }

    fn on_size(&mut self, frame: &[u8; 8]) -> Output {
        let size = le_u32(frame, 2);
        // Below the two vector words no image can validate (C++ `IMAGE_MIN_SIZE`).
        if !(MIN_IMAGE_SIZE..=APP_SLOT_SIZE).contains(&size) {
            return Output::reply(nak(CMD_SIZE, ERR_SIZE, 0));
        }
        self.image_size = size;
        self.phase = Phase::Sized;
        Output::reply(ack(CMD_SIZE, 0))
    }

    fn on_data(&mut self, frame: &[u8; 8]) -> Output {
        let seq = frame[1];
        if seq != self.expected_seq {
            // Rewind: discard the window (completed blocks stay counted) and
            // NAK every frame of the stale burst (SPEC §4.4).
            self.discard_window();
            return Output::reply(nak(CMD_DATA, ERR_SEQ, self.window_start_seq));
        }
        // Clamp against both the block boundary and image_size regardless of
        // how the host packed the frame (SPEC §4.4).
        let target = self.window_target();
        let take = DATA_BYTES_PER_FRAME.min(target - self.window_fill);
        self.window[self.window_fill..self.window_fill + take].copy_from_slice(&frame[2..2 + take]);
        self.window_fill += take;
        self.expected_seq = self.expected_seq.wrapping_add(1);
        if self.window_fill < target {
            // Mid-window frames get NO reply (SPEC §4.4).
            return Output::none();
        }
        // Block complete: pad the tail to a write-unit boundary and hand it
        // to the task; the window ACK follows ProgramDone(true).
        let padded = target.next_multiple_of(WRITE_UNIT);
        self.window[target..padded].fill(FILL);
        self.pending = Some(PendingOp::Program);
        // Block 0 skips its vector unit: it waits here until VERIFY commits
        // it, so the SP word stays erased over a partial image.
        let skip = self.window_skip();
        if skip != 0 {
            self.vector_unit
                .copy_from_slice(&self.window[..VECTOR_UNIT_LEN]);
        }
        if padded == skip {
            // An image of only the vector unit: nothing to program yet.
            return self.on_program_done(true);
        }
        // Behind the vector unit, the image's first `MIN_IMAGE_SIZE` bytes.
        let offset = if skip == 0 {
            self.committed
        } else {
            MIN_IMAGE_SIZE
        };
        Output::effect(Effect::Program { offset })
    }

    fn on_verify(&mut self, frame: &[u8; 8]) -> Output {
        self.expected_crc = le_u32(frame, 2);
        // Fail closed: nothing is committed over an image that would not
        // validate at boot. Bad vector words draw the same NAK as a CRC
        // mismatch (C++ `handle_verify`); the session stays Transferred.
        if check_vectors(&self.vector_unit, self.image_size).is_err() {
            return Output::reply(nak(CMD_VERIFY, ERR_CRC, 0));
        }
        self.pending = Some(PendingOp::Crc);
        Output::effect(Effect::ComputeCrc {
            len: self.image_size,
        })
    }

    fn on_erase_done(&mut self, ok: bool) -> Output {
        if self.pending != Some(PendingOp::Erase) {
            return Output::none();
        }
        self.pending = None;
        if !ok {
            // Stay in Sized: the host may retry ERASE after its own recovery.
            return Output::reply(nak(CMD_ERASE, ERR_FLASH, 0));
        }
        self.phase = Phase::Transfer;
        self.committed = 0;
        self.window_fill = 0;
        self.expected_seq = 0;
        self.window_start_seq = 0;
        Output::reply(ack(CMD_ERASE, 0))
    }

    fn on_program_done(&mut self, ok: bool) -> Output {
        if self.pending != Some(PendingOp::Program) {
            return Output::none();
        }
        self.pending = None;
        if !ok {
            // A failed program may have written part of the block, which
            // cannot be programmed again without an erase: drop the session
            // so the host restarts from HELLO and ERASE (C++ `handle_data`).
            self.reset_session();
            return Output::reply(nak(CMD_DATA, ERR_FLASH, 0));
        }
        // window_target() is still this window's size: committed moves after.
        let programmed = self.window_target();
        // Lossless: programmed ≤ BLOCK_SIZE (2048).
        self.committed += programmed as u32;
        self.window_fill = 0;
        if self.committed == self.image_size {
            // `window_start_seq` stays: it bounds the resend of this window.
            self.phase = Phase::Transferred;
        } else {
            self.window_start_seq = self.expected_seq;
        }
        Output::reply(ack(CMD_DATA, self.expected_seq.wrapping_sub(1)))
    }

    fn on_crc_result(&mut self, crc: u32) -> Output {
        if self.pending != Some(PendingOp::Crc) {
            return Output::none();
        }
        self.pending = None;
        if crc != self.expected_crc {
            // Fail closed: neither the vector unit nor the record is
            // programmed (SPEC §4.6). Host may re-VERIFY (it won't — a NAK
            // here is fatal to it — but the engine stays consistent).
            return Output::reply(nak(CMD_VERIFY, ERR_CRC, 0));
        }
        self.pending = Some(PendingOp::Commit);
        Output::effect(Effect::Commit {
            image_size: self.image_size,
            image_crc: crc,
        })
    }

    fn on_commit_done(&mut self, ok: bool) -> Output {
        if self.pending != Some(PendingOp::Commit) {
            return Output::none();
        }
        self.pending = None;
        if !ok {
            // Vector unit or record possibly torn — still fail closed (the
            // marker parks the board; a torn record fails its header CRC).
            // Neither can be programmed again without an erase: drop the
            // session so the host restarts from HELLO (C++ `handle_verify`).
            self.reset_session();
            return Output::reply(nak(CMD_VERIFY, ERR_FLASH, 0));
        }
        self.phase = Phase::Verified;
        Output::reply(ack(CMD_VERIFY, 0))
    }

    /// Size of the window currently being filled: a full block or the final
    /// short remainder of the image (SPEC §4.4).
    fn window_target(&self) -> usize {
        // Lossless: the min is ≤ BLOCK_SIZE (2048).
        BLOCK_SIZE.min(self.image_size.saturating_sub(self.committed)) as usize
    }

    /// Bytes at the start of the current window that are not programmed with
    /// it: block 0's vector unit.
    fn window_skip(&self) -> usize {
        if self.committed == 0 {
            VECTOR_UNIT_LEN
        } else {
            0
        }
    }

    fn discard_window(&mut self) {
        self.window_fill = 0;
        self.expected_seq = self.window_start_seq;
    }

    /// Back to [`Phase::Idle`] with nothing outstanding; flash is untouched.
    fn reset_session(&mut self) {
        self.phase = Phase::Idle;
        self.pending = None;
        self.image_size = 0;
        self.expected_crc = 0;
        self.committed = 0;
        self.window_fill = 0;
        self.expected_seq = 0;
        self.window_start_seq = 0;
        self.resent_frames = 0;
    }
}

/// Build the 5-frame INFO reply (SPEC §4.7): header frame + the 32-byte
/// product-name field, 8 bytes per frame, ASCII, `0x00`-padded past the
/// name. `name` longer than 32 bytes is truncated to 32. Pass an empty name
/// when the config block is absent/invalid or data flash is unproven (R25).
pub fn build_info_reply(name: &[u8]) -> [[u8; 8]; TEXT_REPLY_FRAMES] {
    build_text_reply(CMD_INFO, name)
}

/// Build the 5-frame SERIAL reply, the INFO reply's shape: the header frame
/// `{0x79, 0x0B, serial_len, protocol version, FF, FF, FF, FF}`, then the
/// 32-byte serial field, 8 bytes per frame, `0x00`-padded past the serial.
/// Taking a [`UnitSerial`] is what keeps control characters out of the
/// reply: it holds printable ASCII only. A board without a serial
/// ([`UnitSerial::NONE`]) still gets the reply, with length 0 and 32 zero
/// bytes, which tells a host "no serial" from a bootloader that does not
/// know the command and stays silent. The text frames carry no sequence
/// number or checksum: the module docs say when a host may trust a reply.
pub fn build_serial_reply(serial: &UnitSerial) -> [[u8; 8]; TEXT_REPLY_FRAMES] {
    build_text_reply(CMD_SERIAL, serial.as_bytes())
}

/// The reply INFO and SERIAL share: a header frame echoing `cmd` with the
/// text's length, then the 32-byte text field.
fn build_text_reply(cmd: u8, text: &[u8]) -> [[u8; 8]; TEXT_REPLY_FRAMES] {
    let len = text.len().min(TEXT_FIELD_LEN);
    let mut frames = [[0x00; 8]; TEXT_REPLY_FRAMES];
    // Lossless: len ≤ TEXT_FIELD_LEN (32).
    frames[0] = [
        REPLY_MARKER,
        cmd,
        len as u8,
        PROTOCOL_VERSION,
        FILL,
        FILL,
        FILL,
        FILL,
    ];
    for (i, &byte) in text.iter().take(len).enumerate() {
        frames[1 + i / 8][i % 8] = byte;
    }
    frames
}

/// `{0x79, cmd_echo, 0x00, arg, FF, FF, FF, FF}` (SPEC §4.3).
fn ack(cmd_echo: u8, arg: u8) -> [u8; 8] {
    [REPLY_MARKER, cmd_echo, 0x00, arg, FILL, FILL, FILL, FILL]
}

/// `{0x79, cmd_echo, err, arg, FF, FF, FF, FF}` (SPEC §4.3).
fn nak(cmd_echo: u8, err: u8, arg: u8) -> [u8; 8] {
    [REPLY_MARKER, cmd_echo, err, arg, FILL, FILL, FILL, FILL]
}

fn le_u32(frame: &[u8; 8], offset: usize) -> u32 {
    u32::from_le_bytes([
        frame[offset],
        frame[offset + 1],
        frame[offset + 2],
        frame[offset + 3],
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    const CMD_ID: u16 = 0x79E;
    const F: u8 = FILL;

    impl Engine {
        /// A frame received while no other transport owns flash.
        fn handle_frame(&mut self, id: u16, data: &[u8]) -> Output {
            self.handle(Event::Frame {
                id,
                data,
                flash_locked: false,
            })
        }
    }

    fn engine() -> Engine {
        Engine::new(CMD_ID)
    }

    /// `out` as the engine gives it for a frame that is session activity.
    fn active(out: Output) -> Output {
        Output {
            activity: true,
            ..out
        }
    }

    fn hello_frame() -> [u8; 8] {
        [CMD_HELLO, PROTOCOL_VERSION, F, F, F, F, F, F]
    }

    fn size_frame(size: u32) -> [u8; 8] {
        let s = size.to_le_bytes();
        [CMD_SIZE, F, s[0], s[1], s[2], s[3], F, F]
    }

    fn erase_frame() -> [u8; 8] {
        [CMD_ERASE, F, F, F, F, F, F, F]
    }

    fn data_frame(seq: u8, payload: &[u8]) -> [u8; 8] {
        let mut f = [CMD_DATA, seq, F, F, F, F, F, F];
        f[2..2 + payload.len()].copy_from_slice(payload);
        f
    }

    fn verify_frame(crc: u32) -> [u8; 8] {
        let c = crc.to_le_bytes();
        [CMD_VERIFY, F, c[0], c[1], c[2], c[3], F, F]
    }

    fn go_frame() -> [u8; 8] {
        [CMD_GO, F, F, F, F, F, F, F]
    }

    fn serial_frame() -> [u8; 8] {
        [CMD_SERIAL, F, F, F, F, F, F, F]
    }

    fn ack_bytes(cmd: u8, arg: u8) -> [u8; 8] {
        [0x79, cmd, 0x00, arg, F, F, F, F]
    }

    fn nak_bytes(cmd: u8, err: u8, arg: u8) -> [u8; 8] {
        [0x79, cmd, err, arg, F, F, F, F]
    }

    /// Deterministic test image contents.
    fn image_byte(offset: usize) -> u8 {
        (offset.wrapping_mul(31).wrapping_add(7) % 251) as u8
    }

    fn hello(e: &mut Engine) -> Output {
        e.handle_frame(CMD_ID, &hello_frame())
    }

    /// Drive HELLO → SIZE → ERASE(+done) into Transfer.
    fn enter_transfer(e: &mut Engine, size: u32) {
        assert_eq!(hello(e).reply, Some(hello_ack_bytes()));
        assert_eq!(
            e.handle_frame(CMD_ID, &size_frame(size)).reply,
            Some(ack_bytes(CMD_SIZE, 0))
        );
        let out = e.handle_frame(CMD_ID, &erase_frame());
        assert_eq!(out.effect, Some(Effect::EraseAll));
        assert_eq!(out.reply, None);
        assert_eq!(
            e.handle(Event::EraseDone(true)).reply,
            Some(ack_bytes(CMD_ERASE, 0))
        );
        assert_eq!(e.phase(), Phase::Transfer);
    }

    /// Feed one whole window's DATA frames starting at `image[offset..]`,
    /// with `start_seq`, returning the Output of the block-completing frame.
    fn send_window(e: &mut Engine, image: &[u8], offset: usize, start_seq: u8) -> Output {
        let target = (image.len() - offset).min(BLOCK_SIZE as usize);
        let mut seq = start_seq;
        let mut sent = 0usize;
        loop {
            let n = DATA_BYTES_PER_FRAME.min(target - sent);
            let out = e.handle_frame(
                CMD_ID,
                &data_frame(seq, &image[offset + sent..offset + sent + n]),
            );
            sent += n;
            seq = seq.wrapping_add(1);
            if sent == target {
                return out;
            }
            assert_eq!(
                out,
                active(Output::none()),
                "mid-window frame must be silent"
            );
        }
    }

    /// Full transfer of `image`, checking window ACK args; leaves Transferred.
    fn transfer_image(e: &mut Engine, image: &[u8]) {
        let mut offset = 0usize;
        let mut seq = 0u8;
        while offset < image.len() {
            let target = (image.len() - offset).min(BLOCK_SIZE as usize);
            let frames = target.div_ceil(DATA_BYTES_PER_FRAME);
            let out = send_window(e, image, offset, seq);
            // Block 0 is programmed without its vector unit.
            let skip = if offset == 0 { VECTOR_UNIT_LEN } else { 0 };
            assert_eq!(
                out.effect,
                Some(Effect::Program {
                    offset: (offset + skip) as u32
                })
            );
            assert_eq!(
                &e.window()[..target - skip],
                &image[offset + skip..offset + target]
            );
            seq = seq.wrapping_add(frames as u8);
            let ack = e.handle(Event::ProgramDone(true));
            assert_eq!(ack.reply, Some(ack_bytes(CMD_DATA, seq.wrapping_sub(1))));
            offset += target;
        }
        assert_eq!(e.phase(), Phase::Transferred);
    }

    fn hello_ack_bytes() -> [u8; 8] {
        // APP_SLOT_SIZE 0x0003_B800 LE = 00 B8 03 00 (`memory_map`).
        [0x79, 0x01, 0x00, 0x01, 0x00, 0xB8, 0x03, 0x00]
    }

    /// Vector words that pass `check_vectors` for any image of 9 bytes or
    /// more: SP at the top of SRAM, entry right after the vector unit.
    const VALID_SP: u32 = crate::memory_map::SRAM_END;
    const VALID_ENTRY: u32 = (crate::memory_map::APP_BASE + 8) | 1;

    fn vector_unit(sp: u32, entry: u32) -> [u8; VECTOR_UNIT_LEN] {
        let mut unit = [0u8; VECTOR_UNIT_LEN];
        unit[..4].copy_from_slice(&sp.to_le_bytes());
        unit[4..].copy_from_slice(&entry.to_le_bytes());
        unit
    }

    /// Deterministic image starting with valid vector words (`len` ≥ 8).
    fn make_image(len: usize) -> Vec<u8> {
        let mut image: Vec<u8> = (0..len).map(image_byte).collect();
        image[..VECTOR_UNIT_LEN].copy_from_slice(&vector_unit(VALID_SP, VALID_ENTRY));
        image
    }

    // ---- HELLO ----

    /// The HELLO ACK is byte-exact and announces the slot size.
    #[test]
    fn hello_ack_is_byte_exact() {
        let mut e = engine();
        let out = hello(&mut e);
        assert_eq!(out.reply, Some(hello_ack_bytes()));
        assert_eq!(out.effect, None);
        assert_eq!(e.phase(), Phase::Greeted);
    }

    /// A HELLO with a bad protocol version is NAKed `ERR_STATE` and the phase
    /// is kept.
    #[test]
    fn hello_bad_version_is_refused() {
        let mut e = engine();
        for bad in [0x00, 0x02, 0xFF] {
            let out = e.handle_frame(CMD_ID, &[CMD_HELLO, bad, F, F, F, F, F, F]);
            assert_eq!(out.reply, Some(nak_bytes(CMD_HELLO, ERR_STATE, 0)));
            assert_eq!(e.phase(), Phase::Idle);
        }
    }

    #[test]
    fn hello_restarts_from_every_phase() {
        // Idle
        let mut e = engine();
        assert_eq!(hello(&mut e).reply, Some(hello_ack_bytes()));

        // Greeted
        assert_eq!(hello(&mut e).reply, Some(hello_ack_bytes()));
        assert_eq!(e.phase(), Phase::Greeted);

        // Sized
        e.handle_frame(CMD_ID, &size_frame(100));
        assert_eq!(e.phase(), Phase::Sized);
        assert_eq!(hello(&mut e).reply, Some(hello_ack_bytes()));
        assert_eq!(e.phase(), Phase::Greeted);

        // Transfer, mid-window
        let mut e = engine();
        enter_transfer(&mut e, 100);
        e.handle_frame(CMD_ID, &data_frame(0, &[1, 2, 3, 4, 5, 6]));
        assert_eq!(hello(&mut e).reply, Some(hello_ack_bytes()));
        assert_eq!(e.phase(), Phase::Greeted);

        // Transferred
        let img = make_image(64);
        let mut e = engine();
        enter_transfer(&mut e, 64);
        transfer_image(&mut e, &img);
        assert_eq!(hello(&mut e).reply, Some(hello_ack_bytes()));
        assert_eq!(e.phase(), Phase::Greeted);

        // Verified
        let mut e = engine();
        enter_transfer(&mut e, 64);
        transfer_image(&mut e, &img);
        e.handle_frame(CMD_ID, &verify_frame(0xDEAD_BEEF));
        e.handle(Event::CrcResult(0xDEAD_BEEF));
        e.handle(Event::CommitDone(true));
        assert_eq!(e.phase(), Phase::Verified);
        assert_eq!(hello(&mut e).reply, Some(hello_ack_bytes()));
        assert_eq!(e.phase(), Phase::Greeted);
    }

    /// A HELLO while an effect is outstanding restarts the session, and the
    /// effect's stale completion is then ignored.
    #[test]
    fn hello_restarts_during_pending_effect() {
        let mut e = engine();
        enter_transfer(&mut e, 16);
        let out = send_window(&mut e, &make_image(16), 0, 0);
        assert_eq!(out.effect, Some(Effect::Program { offset: 8 }));
        // Restart while the program effect is outstanding.
        assert_eq!(hello(&mut e).reply, Some(hello_ack_bytes()));
        // The stale completion must not produce a reply or corrupt state.
        assert_eq!(e.handle(Event::ProgramDone(true)), Output::none());
        assert_eq!(e.phase(), Phase::Greeted);
    }

    // ---- ID / DLC filtering ----

    /// Asserts the frame is not a protocol frame: no reply, no effect, no
    /// state change, and not counted as protocol activity.
    fn assert_ignored(e: &mut Engine, data: &[u8]) {
        let phase = e.phase();
        assert!(!e.accepts_frame(CMD_ID, data), "accepted {data:02x?}");
        assert_eq!(e.handle_frame(CMD_ID, data), Output::none(), "{data:02x?}");
        assert_eq!(e.phase(), phase);
    }

    mod frame_filter {
        use super::*;

        /// Frames on any ID but the command ID are silently ignored, in `Idle` and
        /// mid-transfer alike.
        #[test]
        fn ignores_foreign_id_frames() {
            let mut e = engine();
            for foreign in [0x000u16, 0x79F, 0x7FF] {
                assert_eq!(e.handle_frame(foreign, &hello_frame()), Output::none());
            }
            assert_eq!(e.phase(), Phase::Idle);
            enter_transfer(&mut e, 100);
            assert_eq!(
                e.handle_frame(0x79F, &data_frame(0, &[1, 2, 3, 4, 5, 6])),
                Output::none()
            );
            assert_eq!(e.phase(), Phase::Transfer);
        }

        /// A frame of any length but 8 bytes is not a protocol frame.
        #[test]
        fn ignores_dlc_not_8() {
            let mut e = engine();
            // A HELLO cut short, an empty frame, 7 and 9 bytes.
            assert_ignored(&mut e, &[CMD_HELLO, PROTOCOL_VERSION]);
            assert_ignored(&mut e, &[]);
            assert_ignored(&mut e, &hello_frame()[..7]);
            let mut nine = [F; 9];
            nine[..2].copy_from_slice(&[CMD_HELLO, PROTOCOL_VERSION]);
            assert_ignored(&mut e, &nine);
            // The same bytes as a whole frame are a HELLO.
            assert!(e.accepts_frame(CMD_ID, &hello_frame()));
        }

        /// Every unused byte of a command must be `0xFF`; the C++ fill masks,
        /// byte by byte. A frame padded any other way is app traffic sharing
        /// the command ID (ISO-TP, the master's polls) and gets no reply.
        #[test]
        fn ignores_wrong_fill_bytes() {
            // (frame, indexes that carry data and so are not checked)
            let cases: [([u8; 8], &[usize]); 7] = [
                (hello_frame(), &[1]),
                (size_frame(16), &[2, 3, 4, 5]),
                (erase_frame(), &[]),
                (verify_frame(0x1234_5678), &[2, 3, 4, 5]),
                (go_frame(), &[]),
                ([CMD_INFO, F, F, F, F, F, F, F], &[]),
                (serial_frame(), &[]),
            ];
            for (frame, data_bytes) in cases {
                // In the phase where the command is expected, so that only the
                // padding can be what rejects it.
                let phase = match frame[0] {
                    CMD_SIZE => Phase::Greeted,
                    CMD_ERASE => Phase::Sized,
                    CMD_VERIFY => Phase::Transferred,
                    CMD_GO => Phase::Verified,
                    _ => Phase::Idle,
                };
                let mut e = engine_in_phase(phase);
                assert!(e.accepts_frame(CMD_ID, &frame), "{frame:02x?}");
                for i in 1..8 {
                    let mut bad = frame;
                    bad[i] ^= 0x01;
                    if data_bytes.contains(&i) {
                        assert!(e.accepts_frame(CMD_ID, &bad), "{bad:02x?}");
                    } else {
                        assert_ignored(&mut e, &bad);
                    }
                }
            }
        }

        /// A `0x03`-led frame outside a transfer is a 3-byte ISO-TP single frame
        /// from the app protocol, not DATA.
        #[test]
        fn ignores_data_outside_transfer() {
            for phase in [Phase::Idle, Phase::Greeted, Phase::Sized, Phase::Verified] {
                let mut e = engine_in_phase(phase);
                assert_ignored(&mut e, &data_frame(0, &[0x22, 0xF1, 0x90, 0, 0, 0]));
            }
            let e = engine_in_phase(Phase::Transfer);
            assert!(e.accepts_frame(CMD_ID, &data_frame(0, &[1, 2, 3, 4, 5, 6])));
        }

        /// A command byte that is neither HELLO..=INFO nor SERIAL, the
        /// engine's own reply marker included, draws no reply.
        #[test]
        fn ignores_unknown_commands() {
            let mut e = engine();
            hello(&mut e);
            for cmd in [0x00u8, 0x08, 0x0C, 0x42, 0xFF] {
                assert_ignored(&mut e, &[cmd, F, F, F, F, F, F, F]);
            }
            // Our own reply marker echoed back on the command ID.
            assert_ignored(&mut e, &hello_ack_bytes());
        }

        /// `0x08`..=`0x0A`, the ESP32 bootloaders' commands between INFO and
        /// SERIAL, are no protocol frames in any phase, whatever their
        /// payload.
        #[test]
        fn ignores_esp32_commands() {
            for phase in ALL_PHASES {
                let mut e = engine_in_phase(phase);
                for cmd in [0x08u8, 0x09, 0x0A] {
                    assert_ignored(&mut e, &[cmd, F, F, F, F, F, F, F]);
                    assert_ignored(&mut e, &[cmd, 0, 0, 0, 0, 0, 0, 0]);
                    assert_ignored(&mut e, &[cmd, 1, F, F, F, F, F, F]);
                }
            }
        }

        /// `accepts_frame` is false on any ID but the command ID.
        #[test]
        fn rejects_foreign_id() {
            let e = engine();
            assert!(!e.accepts_frame(0x79F, &hello_frame()));
            assert!(e.accepts_frame(CMD_ID, &hello_frame()));
        }
    }

    // ---- retries: the ACK was lost and the host repeats the command ----

    mod retries {
        use super::*;

        /// A repeated SIZE is re-ACKed only when it names the size already
        /// accepted; another size is out of order.
        #[test]
        fn size_needs_same_size() {
            let mut e = engine_in_phase(Phase::Sized);
            let out = e.handle_frame(CMD_ID, &size_frame(16));
            assert_eq!(out, active(Output::reply(ack(CMD_SIZE, 0))));
            // A different size is a new command in the wrong phase.
            let out = e.handle_frame(CMD_ID, &size_frame(24));
            assert_eq!(out, active(Output::reply(nak(CMD_SIZE, ERR_STATE, 0))));
            assert_eq!(e.phase(), Phase::Sized);
            // The session goes on with the size first declared.
            e.handle_frame(CMD_ID, &erase_frame());
            e.handle(Event::EraseDone(true));
            transfer_image(&mut e, &make_image(16));
            assert_eq!(e.phase(), Phase::Transferred);
        }

        /// A repeated ERASE is re-ACKed, without erasing again, while the window
        /// holds no data.
        #[test]
        fn erase_until_data_arrives() {
            let mut e = engine_in_phase(Phase::Transfer);
            let out = e.handle_frame(CMD_ID, &erase_frame());
            assert_eq!(
                out,
                active(Output::reply(ack(CMD_ERASE, 0))),
                "nothing erased again"
            );
            assert_eq!(e.phase(), Phase::Transfer);
            // Once a DATA frame is buffered, ERASE is out of order.
            let img = make_image(16);
            assert_eq!(
                e.handle_frame(CMD_ID, &data_frame(0, &img[..6])),
                active(Output::none())
            );
            let out = e.handle_frame(CMD_ID, &erase_frame());
            assert_eq!(out, active(Output::reply(nak(CMD_ERASE, ERR_STATE, 0))));
            // A rewind empties the window again: back to "no data yet".
            let out = e.handle_frame(CMD_ID, &data_frame(7, &img[..6]));
            assert_eq!(out, active(Output::reply(nak(CMD_DATA, ERR_SEQ, 0))));
            let out = e.handle_frame(CMD_ID, &erase_frame());
            assert_eq!(out, active(Output::reply(ack(CMD_ERASE, 0))));
        }

        /// Once a block is programmed, a repeated ERASE is out of order.
        #[test]
        fn erase_after_block_is_refused() {
            let img = make_image(BLOCK_SIZE as usize + 16);
            let mut e = engine();
            enter_transfer(&mut e, img.len() as u32);
            send_window(&mut e, &img, 0, 0);
            e.handle(Event::ProgramDone(true));
            let out = e.handle_frame(CMD_ID, &erase_frame());
            assert_eq!(out, active(Output::reply(nak(CMD_ERASE, ERR_STATE, 0))));
        }

        /// A repeated VERIFY is re-ACKed, without a second commit, only with the
        /// CRC that was committed.
        #[test]
        fn verify_needs_committed_crc() {
            let mut e = engine_in_phase(Phase::Verified); // committed 0x1234_5678
            let out = e.handle_frame(CMD_ID, &verify_frame(0x1234_5678));
            assert_eq!(
                out,
                active(Output::reply(ack(CMD_VERIFY, 0))),
                "no second commit"
            );
            let out = e.handle_frame(CMD_ID, &verify_frame(0x1234_5679));
            assert_eq!(out, active(Output::reply(nak(CMD_VERIFY, ERR_STATE, 0))));
            assert_eq!(e.phase(), Phase::Verified);
            let out = e.handle_frame(CMD_ID, &go_frame());
            assert_eq!(out.effect, Some(Effect::Reset));
        }
    }

    mod resent_window {
        use super::*;

        /// The final window is resent when its ACK was lost: nothing is
        /// programmed again, and only its last frame is answered.
        #[test]
        fn acks_on_last_frame() {
            // Two windows: seqs 0..=85 (342 frames, mod 256), then 86..=88.
            let img = make_image(BLOCK_SIZE as usize + 16);
            let mut e = engine();
            enter_transfer(&mut e, img.len() as u32);
            transfer_image(&mut e, &img);
            assert_eq!(e.phase(), Phase::Transferred);
            for seq in [86u8, 87] {
                let frame = data_frame(seq, &[0; 6]);
                assert!(e.accepts_frame(CMD_ID, &frame));
                assert_eq!(e.handle_frame(CMD_ID, &frame), active(Output::none()));
            }
            let out = e.handle_frame(CMD_ID, &data_frame(88, &[0; 6]));
            assert_eq!(out, active(Output::reply(ack(CMD_DATA, 88))));
            assert_eq!(e.phase(), Phase::Transferred);
            // Seqs outside that window are app traffic.
            for seq in [85u8, 89, 0] {
                assert_ignored(&mut e, &data_frame(seq, &[0; 6]));
            }
            // VERIFY still works after the resend.
            let out = e.handle_frame(CMD_ID, &verify_frame(1));
            assert_eq!(
                out.effect,
                Some(Effect::ComputeCrc {
                    len: img.len() as u32
                })
            );
        }

        /// The last window's seqs may wrap past 255. In a window of up to 256
        /// frames the seq names the frame, so the final one is answered even
        /// alone (as in the C++).
        #[test]
        fn seqs_wrap_past_255() {
            // A full block is 342 frames, so block 2 (the third) starts at seq
            // 684 % 256 = 172; its 600 bytes are 100 frames, ending at seq
            // 172 + 99 = 271 % 256 = 15.
            let mut e = transferred(2 * BLOCK_SIZE as usize + 600);
            assert!(e.accepts_frame(CMD_ID, &data_frame(172, &[0; 6])));
            assert!(e.accepts_frame(CMD_ID, &data_frame(255, &[0; 6])));
            assert!(e.accepts_frame(CMD_ID, &data_frame(0, &[0; 6])));
            assert!(!e.accepts_frame(CMD_ID, &data_frame(171, &[0; 6])));
            assert!(!e.accepts_frame(CMD_ID, &data_frame(16, &[0; 6])));
            let out = e.handle_frame(CMD_ID, &data_frame(15, &[0; 6]));
            assert_eq!(out, active(Output::reply(ack(CMD_DATA, 15))));
            assert_eq!(resend(&mut e, 172, 0..100), [(99, ack(CMD_DATA, 15))]);
        }

        /// An engine in `Transferred` after a whole image of `len` bytes.
        fn transferred(len: usize) -> Engine {
            let img = make_image(len);
            let mut e = engine();
            enter_transfer(&mut e, img.len() as u32);
            transfer_image(&mut e, &img);
            e
        }

        /// Resend the frames `indexes` of a last window whose first seq is
        /// `start_seq`; every reply, with the index of the frame that drew it.
        fn resend(
            e: &mut Engine,
            start_seq: u8,
            indexes: impl IntoIterator<Item = usize>,
        ) -> Vec<(usize, [u8; 8])> {
            let mut replies = Vec::new();
            for index in indexes {
                let frame = data_frame(start_seq.wrapping_add(index as u8), &[0; 6]);
                assert!(e.accepts_frame(CMD_ID, &frame), "frame {index} ignored");
                let out = e.handle_frame(CMD_ID, &frame);
                assert_eq!(out.effect, None);
                replies.extend(out.reply.map(|reply| (index, reply)));
            }
            replies
        }

        /// A full last window is 342 frames, seqs 172..=255 then 0..=255 then
        /// 0..=1: frame 85 carries the final frame's seq and draws nothing.
        #[test]
        fn long_window_acks_once() {
            let mut e = transferred(3 * BLOCK_SIZE as usize);
            let at_the_end = [(341, ack(CMD_DATA, 1))];
            assert_eq!(resend(&mut e, 172, 0..342), at_the_end);
            // And again, should that ACK be lost too.
            assert_eq!(resend(&mut e, 172, 0..342), at_the_end);
            assert_eq!(
                e.handle_frame(CMD_ID, &verify_frame(1)).effect,
                Some(Effect::ComputeCrc {
                    len: 3 * BLOCK_SIZE
                })
            );
        }

        /// A frame lost among the first 256 is told by the next one's seq.
        #[test]
        fn long_window_survives_early_loss() {
            let mut e = transferred(3 * BLOCK_SIZE as usize);
            let frames = (0..342).filter(|index| ![0, 85, 200].contains(index));
            assert_eq!(resend(&mut e, 172, frames), [(341, ack(CMD_DATA, 1))]);
        }

        /// A frame lost past the 256th, or the final one, leaves the window
        /// unanswered; the host times out and resends it whole.
        #[test]
        fn late_loss_needs_full_resend() {
            for lost in [256, 300, 341] {
                let mut e = transferred(3 * BLOCK_SIZE as usize);
                let frames = (0..342).filter(|&index| index != lost);
                assert_eq!(resend(&mut e, 172, frames), [], "frame {lost} lost");
                assert_eq!(
                    resend(&mut e, 172, 0..342),
                    [(341, ack(CMD_DATA, 1))],
                    "frame {lost} lost"
                );
            }
        }

        /// A resend given up part-way is counted from its start when it comes
        /// again.
        #[test]
        fn long_window_restarts_cleanly() {
            let mut e = transferred(3 * BLOCK_SIZE as usize);
            assert_eq!(resend(&mut e, 172, 0..100), []);
            assert_eq!(resend(&mut e, 172, 0..342), [(341, ack(CMD_DATA, 1))]);
            assert_eq!(resend(&mut e, 172, 0..300), []);
            assert_eq!(resend(&mut e, 172, 0..342), [(341, ack(CMD_DATA, 1))]);
        }

        /// A last window of exactly 256 frames holds every seq once.
        #[test]
        fn window_of_256_acks_once() {
            // 256 frames carry 1531..=1536 bytes.
            let mut e = transferred(BLOCK_SIZE as usize + 1536);
            assert_eq!(resend(&mut e, 86, 0..256), [(255, ack(CMD_DATA, 85))]);
            assert_eq!(resend(&mut e, 86, 0..256), [(255, ack(CMD_DATA, 85))]);
        }
    }

    // ---- phase-order enforcement ----

    /// Every command in every phase where it is out of order is NAKed
    /// `ERR_STATE` (DATA, no protocol frame there, draws nothing) and the
    /// phase stays.
    #[test]
    fn wrong_phase_naks_err_state() {
        // (frame, set of phases where it is accepted)
        let cases: [([u8; 8], &[Phase]); 5] = [
            (size_frame(100), &[Phase::Greeted]),
            // An empty Transfer re-ACKs ERASE (retries, tested below).
            (erase_frame(), &[Phase::Sized, Phase::Transfer]),
            (data_frame(0, &[0; 6]), &[Phase::Transfer]),
            (verify_frame(0), &[Phase::Transferred]),
            (go_frame(), &[Phase::Verified]),
        ];
        let phases = [
            Phase::Idle,
            Phase::Greeted,
            Phase::Sized,
            Phase::Transfer,
            Phase::Transferred,
            Phase::Verified,
        ];
        for phase in phases {
            for (frame, accepted_in) in &cases {
                if accepted_in.contains(&phase) {
                    continue;
                }
                let mut e = engine_in_phase(phase);
                let out = e.handle_frame(CMD_ID, frame);
                // DATA outside a transfer is not a protocol frame at all.
                let expected = if frame[0] == CMD_DATA {
                    None
                } else {
                    Some(nak_bytes(frame[0], ERR_STATE, 0))
                };
                assert_eq!(
                    out.reply, expected,
                    "cmd {:#04x} in phase {:?}",
                    frame[0], phase
                );
                assert_eq!(out.effect, None);
                assert_eq!(e.phase(), phase, "phase must not move on a NAK");
            }
        }
    }

    const ALL_PHASES: [Phase; 6] = [
        Phase::Idle,
        Phase::Greeted,
        Phase::Sized,
        Phase::Transfer,
        Phase::Transferred,
        Phase::Verified,
    ];

    /// Drive a fresh engine into `phase` via the wire (16-byte image).
    fn engine_in_phase(phase: Phase) -> Engine {
        let mut e = engine();
        if phase == Phase::Idle {
            return e;
        }
        hello(&mut e);
        if phase == Phase::Greeted {
            return e;
        }
        e.handle_frame(CMD_ID, &size_frame(16));
        if phase == Phase::Sized {
            return e;
        }
        e.handle_frame(CMD_ID, &erase_frame());
        e.handle(Event::EraseDone(true));
        if phase == Phase::Transfer {
            return e;
        }
        transfer_image(&mut e, &make_image(16));
        if phase == Phase::Transferred {
            return e;
        }
        e.handle_frame(CMD_ID, &verify_frame(0x1234_5678));
        e.handle(Event::CrcResult(0x1234_5678));
        e.handle(Event::CommitDone(true));
        assert_eq!(e.phase(), Phase::Verified);
        e
    }

    // ---- SIZE bounds ----

    /// SIZE 0 is NAKed `ERR_SIZE`.
    #[test]
    fn size_zero_rejected() {
        let mut e = engine();
        hello(&mut e);
        let out = e.handle_frame(CMD_ID, &size_frame(0));
        assert_eq!(out.reply, Some(nak_bytes(CMD_SIZE, ERR_SIZE, 0)));
        assert_eq!(e.phase(), Phase::Greeted);
    }

    /// The C++ engine rejects every size below `IMAGE_MIN_SIZE` (8), not only 0.
    #[test]
    fn size_below_vector_words_rejected() {
        let mut e = engine();
        hello(&mut e);
        for size in [1u32, 7] {
            let out = e.handle_frame(CMD_ID, &size_frame(size));
            assert_eq!(out.reply, Some(nak_bytes(CMD_SIZE, ERR_SIZE, 0)));
            assert_eq!(e.phase(), Phase::Greeted);
        }
        let out = e.handle_frame(CMD_ID, &size_frame(8));
        assert_eq!(out.reply, Some(ack_bytes(CMD_SIZE, 0)));
        assert_eq!(e.phase(), Phase::Sized);
    }

    #[test]
    fn size_at_slot_capacity_accepted() {
        let mut e = engine();
        hello(&mut e);
        let out = e.handle_frame(CMD_ID, &size_frame(243_712));
        assert_eq!(out.reply, Some(ack_bytes(CMD_SIZE, 0)));
        assert_eq!(e.phase(), Phase::Sized);
    }

    #[test]
    fn size_above_slot_capacity_rejected() {
        let mut e = engine();
        hello(&mut e);
        for size in [243_713u32, 0x0004_0000, u32::MAX] {
            let out = e.handle_frame(CMD_ID, &size_frame(size));
            assert_eq!(out.reply, Some(nak_bytes(CMD_SIZE, ERR_SIZE, 0)));
            assert_eq!(e.phase(), Phase::Greeted);
        }
    }

    // ---- DATA windowing ----

    /// A full block's window is 342 frames, and it is ACKed only after the
    /// program completes.
    #[test]
    fn full_block_acks_after_program() {
        let img = make_image(2 * BLOCK_SIZE as usize);
        let mut e = engine();
        enter_transfer(&mut e, img.len() as u32);
        let out = send_window(&mut e, &img, 0, 0);
        // 2048 = 341×6 + 2 → 342 frames, seqs 0..=341 (341 % 256 = 85).
        assert_eq!(out.effect, Some(Effect::Program { offset: 8 }));
        assert_eq!(out.reply, None);
        assert_eq!(e.window(), &img[8..2048]);
        let ack = e.handle(Event::ProgramDone(true));
        assert_eq!(ack.reply, Some(ack_bytes(CMD_DATA, 85)));
        assert_eq!(e.phase(), Phase::Transfer);
    }

    /// The final frame of a full block is clamped to the 2 bytes that still
    /// fit the block.
    #[test]
    fn final_frame_clamped_to_block() {
        // Frame 342 carries 6 payload bytes but only 2 fit the block; the
        // extra 4 must be dropped, not straddled into the next block.
        let img = make_image(2 * BLOCK_SIZE as usize);
        let mut e = engine();
        enter_transfer(&mut e, img.len() as u32);
        let mut seq = 0u8;
        for chunk in img[..2046].chunks(6) {
            assert_eq!(
                e.handle_frame(CMD_ID, &data_frame(seq, chunk)),
                active(Output::none())
            );
            seq = seq.wrapping_add(1);
        }
        // Block-completing frame stuffed with 6 bytes; the last 4 are garbage.
        let last = [CMD_DATA, seq, img[2046], img[2047], 0xAA, 0xBB, 0xCC, 0xDD];
        let out = e.handle_frame(CMD_ID, &last);
        assert_eq!(out.effect, Some(Effect::Program { offset: 8 }));
        assert_eq!(
            e.window(),
            &img[8..2048],
            "garbage must not enter the window"
        );
    }

    /// A short final block is padded to the write unit with `0xFF`.
    #[test]
    fn short_final_block_is_padded() {
        let len = BLOCK_SIZE as usize + 10;
        let img = make_image(len);
        let mut e = engine();
        enter_transfer(&mut e, len as u32);
        transfer_first_block(&mut e, &img);
        // Final window: 10 bytes → frames seq 86 (6 B) and 87 (4 B).
        assert_eq!(
            e.handle_frame(CMD_ID, &data_frame(86, &img[2048..2054])),
            active(Output::none())
        );
        let out = e.handle_frame(CMD_ID, &data_frame(87, &img[2054..2058]));
        assert_eq!(out.effect, Some(Effect::Program { offset: 2048 }));
        assert_eq!(e.window().len(), 16, "10 bytes pad to two 8-byte units");
        assert_eq!(&e.window()[..10], &img[2048..2058]);
        assert_eq!(&e.window()[10..], &[0xFF; 6]);
        let ack = e.handle(Event::ProgramDone(true));
        assert_eq!(ack.reply, Some(ack_bytes(CMD_DATA, 87)));
        assert_eq!(e.phase(), Phase::Transferred);
    }

    fn transfer_first_block(e: &mut Engine, img: &[u8]) {
        let out = send_window(e, img, 0, 0);
        assert_eq!(out.effect, Some(Effect::Program { offset: 8 }));
        e.handle(Event::ProgramDone(true));
    }

    #[test]
    fn short_image_pads_write_unit() {
        let img = make_image(10);
        let mut e = engine();
        enter_transfer(&mut e, 10);
        assert_eq!(
            e.handle_frame(CMD_ID, &data_frame(0, &img[..6])),
            active(Output::none())
        );
        let out = e.handle_frame(CMD_ID, &data_frame(1, &img[6..]));
        assert_eq!(out.effect, Some(Effect::Program { offset: 8 }));
        // 10 bytes pad to 16; the first 8 are the deferred vector unit.
        assert_eq!(e.window().len(), 8);
        assert_eq!(&e.window()[..2], &img[8..]);
        assert_eq!(&e.window()[2..], &[0xFF; 6]);
        e.handle(Event::ProgramDone(true));
        assert_eq!(e.phase(), Phase::Transferred);
    }

    mod vector_unit {
        use super::*;

        /// Block 0 is programmed from its second write unit; the first 8 bytes
        /// stay in the engine (C++ `handle_data`).
        #[test]
        fn held_back_from_block_0() {
            let img = make_image(2 * BLOCK_SIZE as usize);
            let mut e = engine();
            enter_transfer(&mut e, img.len() as u32);
            let out = send_window(&mut e, &img, 0, 0);
            assert_eq!(out.effect, Some(Effect::Program { offset: 8 }));
            assert_eq!(e.window(), &img[8..2048]);
            assert_eq!(e.vector_unit(), &img[..8]);
            e.handle(Event::ProgramDone(true));
            // Later blocks are programmed whole, and the unit is kept.
            let out = send_window(&mut e, &img, 2048, 86);
            assert_eq!(out.effect, Some(Effect::Program { offset: 2048 }));
            assert_eq!(e.window(), &img[2048..]);
            assert_eq!(e.vector_unit(), &img[..8]);
        }

        /// An 8-byte image is only the vector unit: nothing is programmed before
        /// the commit, and the window is ACKed at once.
        #[test]
        fn alone_programs_nothing() {
            let img = make_image(8);
            let mut e = engine();
            enter_transfer(&mut e, 8);
            assert_eq!(
                e.handle_frame(CMD_ID, &data_frame(0, &img[..6])),
                active(Output::none())
            );
            let out = e.handle_frame(CMD_ID, &data_frame(1, &img[6..]));
            assert_eq!(out.effect, None);
            assert_eq!(out.reply, Some(ack_bytes(CMD_DATA, 1)));
            assert_eq!(e.phase(), Phase::Transferred);
            assert_eq!(e.vector_unit(), &img[..]);
            // It can never commit: no byte lies past the vector words to enter.
            let out = e.handle_frame(CMD_ID, &verify_frame(0));
            assert_eq!(out.reply, Some(nak_bytes(CMD_VERIFY, ERR_CRC, 0)));
            assert_eq!(out.effect, None);
        }
    }

    // ---- seq errors & rewind ----

    mod seq_error {
        use super::*;

        /// A wrong seq is NAKed `ERR_SEQ` with the rewind target (the window's
        /// start seq), and every frame of the stale burst behind it draws the
        /// same NAK.
        #[test]
        fn naks_rewind_target_repeatedly() {
            let img = make_image(2 * BLOCK_SIZE as usize);
            let mut e = engine();
            enter_transfer(&mut e, img.len() as u32);
            transfer_first_block(&mut e, &img);
            // Window 1 starts at seq 86. Send two good frames, then skip one.
            assert_eq!(
                e.handle_frame(CMD_ID, &data_frame(86, &img[2048..2054])),
                active(Output::none())
            );
            assert_eq!(
                e.handle_frame(CMD_ID, &data_frame(87, &img[2054..2060])),
                active(Output::none())
            );
            // Frame seq 88 lost; 89 arrives.
            let out = e.handle_frame(CMD_ID, &data_frame(89, &img[2066..2072]));
            assert_eq!(out.reply, Some(nak_bytes(CMD_DATA, ERR_SEQ, 86)));
            // Every further stale frame NAKs the same rewind target.
            for seq in [90u8, 91, 92] {
                let out = e.handle_frame(CMD_ID, &data_frame(seq, &[0; 6]));
                assert_eq!(out.reply, Some(nak_bytes(CMD_DATA, ERR_SEQ, 86)));
            }
            // Retransmission from the window start completes the block; the
            // completed block 0 stayed counted (index is 1).
            let out = send_window(&mut e, &img, 2048, 86);
            assert_eq!(out.effect, Some(Effect::Program { offset: 2048 }));
            assert_eq!(e.window(), &img[2048..4096]);
            let ack = e.handle(Event::ProgramDone(true));
            assert_eq!(ack.reply, Some(ack_bytes(CMD_DATA, 171)));
            assert_eq!(e.phase(), Phase::Transferred);
        }

        /// A window resent because its ACK was lost is NAKed `ERR_SEQ` with the
        /// next window's start seq.
        #[test]
        fn resent_window_naks_next_start() {
            // Host resends a window whose ACK was lost; the device must NAK
            // ERR_SEQ pointing at the NEXT window's start seq ("advance", §4.8).
            let img = make_image(2 * BLOCK_SIZE as usize);
            let mut e = engine();
            enter_transfer(&mut e, img.len() as u32);
            transfer_first_block(&mut e, &img); // window 0 committed, ACK "lost"
            let out = e.handle_frame(CMD_ID, &data_frame(0, &img[..6]));
            assert_eq!(out.reply, Some(nak_bytes(CMD_DATA, ERR_SEQ, 86)));
            assert_eq!(e.phase(), Phase::Transfer);
        }
    }

    mod flash_failure {
        use super::*;

        /// A failed erase NAKs `ERR_FLASH` and keeps the phase, so the ERASE can be
        /// retried.
        #[test]
        fn erase_allows_a_retry() {
            let mut e = engine();
            hello(&mut e);
            e.handle_frame(CMD_ID, &size_frame(100));
            assert_eq!(
                e.handle_frame(CMD_ID, &erase_frame()).effect,
                Some(Effect::EraseAll)
            );
            let out = e.handle(Event::EraseDone(false));
            assert_eq!(out.reply, Some(nak_bytes(CMD_ERASE, ERR_FLASH, 0)));
            assert_eq!(e.phase(), Phase::Sized);
            // Retry succeeds.
            assert_eq!(
                e.handle_frame(CMD_ID, &erase_frame()).effect,
                Some(Effect::EraseAll)
            );
            assert_eq!(
                e.handle(Event::EraseDone(true)).reply,
                Some(ack_bytes(CMD_ERASE, 0))
            );
            assert_eq!(e.phase(), Phase::Transfer);
        }

        /// A failed program NAKs `ERR_FLASH` and ends the session: only HELLO is
        /// accepted next.
        #[test]
        fn program_drops_the_session() {
            // Second window, so a NAK arg of 0 is not the window-start seq (86).
            let img = make_image(2 * BLOCK_SIZE as usize);
            let mut e = engine();
            enter_transfer(&mut e, img.len() as u32);
            transfer_first_block(&mut e, &img);
            let out = send_window(&mut e, &img, 2048, 86);
            assert_eq!(out.effect, Some(Effect::Program { offset: 2048 }));
            let out = e.handle(Event::ProgramDone(false));
            assert_eq!(out.reply, Some(nak_bytes(CMD_DATA, ERR_FLASH, 0)));
            assert_eq!(out.effect, None);
            assert_eq!(e.phase(), Phase::Idle);
            // The slot is no longer known to be erased: nothing but HELLO is
            // accepted, and the session restarts from there.
            let out = e.handle_frame(CMD_ID, &erase_frame());
            assert_eq!(out.reply, Some(nak_bytes(CMD_ERASE, ERR_STATE, 0)));
            assert_eq!(hello(&mut e).reply, Some(hello_ack_bytes()));
            assert_eq!(e.phase(), Phase::Greeted);
        }

        /// A failed commit NAKs `ERR_FLASH` and ends the session.
        #[test]
        fn commit_drops_the_session() {
            let mut e = engine_in_phase(Phase::Transferred);
            e.handle_frame(CMD_ID, &verify_frame(0x3333_3333));
            e.handle(Event::CrcResult(0x3333_3333));
            let out = e.handle(Event::CommitDone(false));
            assert_eq!(out.reply, Some(nak_bytes(CMD_VERIFY, ERR_FLASH, 0)));
            assert_eq!(out.effect, None);
            // The vector unit or the record may be half written: only a new
            // session, with its ERASE, can go on (C++ `handle_verify`).
            assert_eq!(e.phase(), Phase::Idle);
        }
    }

    // ---- seq wrap over a full 119-block image ----

    /// Seq wrap over a full 119-block image: every window starts at seq
    /// 86·k mod 256, and the 119 start seqs are pairwise distinct.
    #[test]
    fn window_start_seqs_stay_unique() {
        let img = make_image(APP_SLOT_SIZE as usize); // 243,712 B = 119 blocks
        let mut e = engine();
        enter_transfer(&mut e, APP_SLOT_SIZE);
        let mut start_seqs = Vec::new();
        let mut seq = 0u8;
        for block in 0..119u32 {
            start_seqs.push(seq);
            // Window-start seq must be 86·k mod 256 (SPEC §4.4).
            assert_eq!(seq, (86u32 * block % 256) as u8, "block {block}");
            let offset = (block * BLOCK_SIZE) as usize;
            let out = send_window(&mut e, &img, offset, seq);
            let skip = if block == 0 {
                VECTOR_UNIT_LEN as u32
            } else {
                0
            };
            assert_eq!(
                out.effect,
                Some(Effect::Program {
                    offset: block * BLOCK_SIZE + skip
                })
            );
            seq = seq.wrapping_add(86); // 342 frames per window, mod 256
            let ack = e.handle(Event::ProgramDone(true));
            assert_eq!(ack.reply, Some(ack_bytes(CMD_DATA, seq.wrapping_sub(1))));
        }
        assert_eq!(e.phase(), Phase::Transferred);
        // No ambiguity: 119 window-start seqs are pairwise distinct because
        // 86·k mod 256 has period 128 and 119 < 128.
        let mut sorted = start_seqs.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), 119, "window-start seqs must be unique");
    }

    // ---- VERIFY / metadata / GO ----

    mod verify_crc {
        use super::*;

        /// A matching CRC writes the metadata (the commit) and only then ACKs
        /// VERIFY.
        #[test]
        fn match_commits_then_acks() {
            let mut e = engine_in_phase(Phase::Transferred);
            let out = e.handle_frame(CMD_ID, &verify_frame(0xCAFE_F00D));
            assert_eq!(out.effect, Some(Effect::ComputeCrc { len: 16 }));
            assert_eq!(out.reply, None);
            let out = e.handle(Event::CrcResult(0xCAFE_F00D));
            assert_eq!(
                out.effect,
                Some(Effect::Commit {
                    image_size: 16,
                    image_crc: 0xCAFE_F00D
                })
            );
            assert_eq!(out.reply, None, "no ACK before the metadata commit");
            let out = e.handle(Event::CommitDone(true));
            assert_eq!(out.reply, Some(ack_bytes(CMD_VERIFY, 0)));
            assert_eq!(e.phase(), Phase::Verified);
        }

        /// A CRC mismatch is NAKed `ERR_CRC` and the metadata is never written.
        #[test]
        fn mismatch_never_commits() {
            let mut e = engine_in_phase(Phase::Transferred);
            let out = e.handle_frame(CMD_ID, &verify_frame(0x1111_1111));
            assert_eq!(out.effect, Some(Effect::ComputeCrc { len: 16 }));
            let out = e.handle(Event::CrcResult(0x2222_2222));
            assert_eq!(out.reply, Some(nak_bytes(CMD_VERIFY, ERR_CRC, 0)));
            assert_eq!(out.effect, None, "metadata must stay erased on mismatch");
            assert_eq!(e.phase(), Phase::Transferred);
        }
    }

    mod verify_vectors {
        use super::*;

        /// Drive a session to Transferred with the given vector words in a
        /// 16-byte image.
        fn transferred_with_vectors(sp: u32, entry: u32) -> Engine {
            let mut img = make_image(16);
            img[..VECTOR_UNIT_LEN].copy_from_slice(&vector_unit(sp, entry));
            let mut e = engine();
            enter_transfer(&mut e, 16);
            transfer_image(&mut e, &img);
            e
        }

        /// Asserts that VERIFY is refused before any flash work: the C++ NAK for
        /// bad vector words (`ERR_CRC`, arg 0), no CRC pass, no commit.
        fn assert_verify_refused(mut e: Engine) {
            let out = e.handle_frame(CMD_ID, &verify_frame(0xCAFE_F00D));
            assert_eq!(out.reply, Some(nak_bytes(CMD_VERIFY, ERR_CRC, 0)));
            assert_eq!(out.effect, None, "neither vector unit nor record written");
            assert_eq!(e.phase(), Phase::Transferred);
            // No effect is outstanding: a stray completion commits nothing.
            assert_eq!(e.handle(Event::CrcResult(0xCAFE_F00D)), Output::none());
            assert_eq!(e.handle(Event::CommitDone(true)), Output::none());
            assert_eq!(e.phase(), Phase::Transferred);
        }

        /// VERIFY of an image whose initial SP is out of bounds is NAKed `ERR_CRC`
        /// and commits nothing.
        #[test]
        fn bad_sp_is_refused() {
            for sp in [
                crate::memory_map::SRAM_BASE,
                VALID_SP + 8,
                VALID_SP - 4,
                0xFFFF_FFFF,
            ] {
                assert_verify_refused(transferred_with_vectors(sp, VALID_ENTRY));
            }
        }

        /// VERIFY of an image whose entry point is out of bounds is NAKed
        /// `ERR_CRC` and commits nothing.
        #[test]
        fn bad_entry_is_refused() {
            let app_base = crate::memory_map::APP_BASE;
            for entry in [
                app_base + 8,        // Thumb bit clear
                app_base | 1,        // inside the vector words
                (app_base + 16) | 1, // first byte past the 16-byte image
                0xFFFF_FFFF,
            ] {
                assert_verify_refused(transferred_with_vectors(VALID_SP, entry));
            }
        }
    }

    mod ownership {
        use super::*;

        /// The session owns flash from SIZE until it is back in `Idle` or
        /// `Greeted`.
        #[test]
        fn spans_sized_to_verified() {
            let owns = |phase| engine_in_phase(phase).owns_flash();
            assert!(!owns(Phase::Idle));
            assert!(!owns(Phase::Greeted));
            assert!(owns(Phase::Sized));
            assert!(owns(Phase::Transfer));
            assert!(owns(Phase::Transferred));
            assert!(owns(Phase::Verified));
            // HELLO gives it back.
            let mut e = engine_in_phase(Phase::Transfer);
            hello(&mut e);
            assert!(!e.owns_flash());
        }

        /// `end_session` drops the session and its hold on flash.
        #[test]
        fn end_session_returns_to_idle() {
            let mut e = engine_in_phase(Phase::Transfer);
            e.end_session();
            assert_eq!(e.phase(), Phase::Idle);
            assert!(!e.owns_flash());
            // The host's next command is out of order; HELLO starts over.
            let out = e.handle_frame(CMD_ID, &erase_frame());
            assert_eq!(out, active(Output::reply(nak(CMD_ERASE, ERR_STATE, 0))));
            assert_eq!(hello(&mut e).reply, Some(hello_ack_bytes()));
        }

        /// While USB DFU owns flash, the commands that claim or write it are
        /// NAKed `ERR_STATE` (C++ `handle_size`/`_erase`/`_data`/`_verify`) and
        /// nothing moves; HELLO, GO and the retries need no flash.
        #[test]
        fn locked_flash_refuses_writers() {
            fn locked(e: &mut Engine, data: &[u8; 8]) -> Output {
                e.handle(Event::Frame {
                    id: CMD_ID,
                    data,
                    flash_locked: true,
                })
            }
            let cases = [
                (Phase::Greeted, size_frame(16)),
                (Phase::Sized, erase_frame()),
                (Phase::Transfer, data_frame(0, &[0; 6])),
                (Phase::Transferred, verify_frame(0x1234_5678)),
            ];
            for (phase, frame) in cases {
                let mut e = engine_in_phase(phase);
                let out = locked(&mut e, &frame);
                assert_eq!(out, active(Output::reply(nak(frame[0], ERR_STATE, 0))));
                assert_eq!(e.phase(), phase);
                // Unlocked, the same frame is acted on.
                let out = e.handle_frame(CMD_ID, &frame);
                assert_ne!(out.reply, Some(nak_bytes(frame[0], ERR_STATE, 0)));
            }
            // SIZE refused: the session never comes to own flash.
            let mut e = engine_in_phase(Phase::Greeted);
            locked(&mut e, &size_frame(16));
            assert!(!e.owns_flash());
            // HELLO and GO are answered as usual.
            let mut e = engine_in_phase(Phase::Verified);
            assert_eq!(locked(&mut e, &go_frame()).effect, Some(Effect::Reset));
            assert_eq!(
                locked(&mut e, &hello_frame()).reply,
                Some(hello_ack_bytes())
            );
        }
    }

    #[test]
    fn go_acks_and_emits_reset() {
        let mut e = engine_in_phase(Phase::Verified);
        let out = e.handle_frame(CMD_ID, &go_frame());
        assert_eq!(out.reply, Some(ack_bytes(CMD_GO, 0)));
        assert_eq!(out.effect, Some(Effect::Reset));
    }

    // ---- power-loss ordering, asserted via the effect sequence ----

    /// The effect sequence of a whole session proves the power-loss ordering:
    /// erase before any program, the commit after the last program, reset last.
    #[test]
    fn effects_follow_power_loss_order() {
        let img = make_image(3000);
        let crc = 0xABCD_EF01u32;
        let mut e = engine();
        let mut effects = Vec::new();
        let mut record = |out: Output| {
            if let Some(fx) = out.effect {
                effects.push(fx);
            }
            out
        };
        record(hello(&mut e));
        record(e.handle_frame(CMD_ID, &size_frame(img.len() as u32)));
        record(e.handle_frame(CMD_ID, &erase_frame()));
        record(e.handle(Event::EraseDone(true)));
        let mut offset = 0usize;
        let mut seq = 0u8;
        while offset < img.len() {
            let target = (img.len() - offset).min(BLOCK_SIZE as usize);
            let frames = target.div_ceil(DATA_BYTES_PER_FRAME);
            record(send_window(&mut e, &img, offset, seq));
            record(e.handle(Event::ProgramDone(true)));
            seq = seq.wrapping_add(frames as u8);
            offset += target;
        }
        record(e.handle_frame(CMD_ID, &verify_frame(crc)));
        record(e.handle(Event::CrcResult(crc)));
        record(e.handle(Event::CommitDone(true)));
        record(e.handle_frame(CMD_ID, &go_frame()));

        let pos = |fx: &Effect| effects.iter().position(|x| x == fx);
        let erase = pos(&Effect::EraseAll).expect("EraseAll emitted");
        let first_program = effects
            .iter()
            .position(|fx| matches!(fx, Effect::Program { .. }))
            .expect("Program emitted");
        let compute = pos(&Effect::ComputeCrc { len: 3000 }).expect("ComputeCrc emitted");
        let metadata = pos(&Effect::Commit {
            image_size: 3000,
            image_crc: crc,
        })
        .expect("Commit emitted");
        let reset = pos(&Effect::Reset).expect("Reset emitted");
        assert!(erase < first_program, "erase precedes all programming");
        let last_program = effects
            .iter()
            .rposition(|fx| matches!(fx, Effect::Program { .. }))
            .expect("Program emitted");
        assert!(
            last_program < compute && compute < metadata,
            "commit is last write"
        );
        assert_eq!(reset, effects.len() - 1, "reset is the final effect");
        assert_eq!(
            effects
                .iter()
                .filter(|fx| **fx
                    == Effect::Commit {
                        image_size: 3000,
                        image_crc: crc
                    })
                .count(),
            1
        );
    }

    // ---- INFO ----

    /// INFO returns `Effect::SendInfo` and never touches the session state.
    #[test]
    fn info_leaves_session_untouched() {
        let img = make_image(2 * BLOCK_SIZE as usize);
        let mut e = engine();
        enter_transfer(&mut e, img.len() as u32);
        assert_eq!(
            e.handle_frame(CMD_ID, &data_frame(0, &img[..6])),
            active(Output::none())
        );
        // INFO mid-window: served, state untouched.
        let out = e.handle_frame(CMD_ID, &[CMD_INFO, F, F, F, F, F, F, F]);
        assert_eq!(out.effect, Some(Effect::SendInfo));
        assert_eq!(out.reply, None);
        // The window continues seamlessly at seq 1.
        assert_eq!(
            e.handle_frame(CMD_ID, &data_frame(1, &img[6..12])),
            active(Output::none())
        );
    }

    #[test]
    fn info_reply_is_byte_exact() {
        let frames = build_info_reply(b"R4 CAN Boot");
        assert_eq!(frames[0], [0x79, 0x07, 11, 0x01, 0xFF, 0xFF, 0xFF, 0xFF]);
        assert_eq!(&frames[1], b"R4 CAN B");
        assert_eq!(&frames[2], b"oot\0\0\0\0\0");
        assert_eq!(frames[3], [0x00; 8]);
        assert_eq!(frames[4], [0x00; 8]);
    }

    /// An empty name gives a length of 0 and all-zero name frames.
    #[test]
    fn info_reply_zeroes_empty_name() {
        let frames = build_info_reply(&[]);
        assert_eq!(frames[0], [0x79, 0x07, 0, 0x01, 0xFF, 0xFF, 0xFF, 0xFF]);
        for frame in &frames[1..] {
            assert_eq!(frame, &[0x00; 8]);
        }
    }

    /// A name of more than 32 bytes is clamped to 32.
    #[test]
    fn info_reply_clamps_long_names() {
        let name = [b'A'; 40];
        let frames = build_info_reply(&name);
        assert_eq!(frames[0][2], 32);
        for frame in &frames[1..] {
            assert_eq!(frame, &[b'A'; 8]);
        }
    }

    // ---- SERIAL ----

    mod serial {
        use super::*;

        /// SERIAL is a protocol frame in every phase, also while the other
        /// transport owns flash, and leaves the phase and flash ownership as
        /// they were. With no effect outstanding it is answered
        /// (`Effect::SendSerial`, no reply frame of the engine's own) in
        /// every phase but `Transfer` and `Transferred`, where it draws
        /// nothing. INFO is answered in all six, as before.
        #[test]
        fn served_outside_transfer() {
            for phase in ALL_PHASES {
                let expected = match phase {
                    Phase::Transfer | Phase::Transferred => Output::none(),
                    _ => Output::effect(Effect::SendSerial),
                };
                for flash_locked in [false, true] {
                    let mut e = engine_in_phase(phase);
                    let owned = e.owns_flash();
                    assert!(e.accepts_frame(CMD_ID, &serial_frame()), "{phase:?}");
                    let out = e.handle(Event::Frame {
                        id: CMD_ID,
                        data: &serial_frame(),
                        flash_locked,
                    });
                    assert_eq!(out, expected, "{phase:?}");
                    assert_eq!(e.phase(), phase);
                    assert_eq!(e.owns_flash(), owned, "{phase:?}");

                    let out = e.handle(Event::Frame {
                        id: CMD_ID,
                        data: &[CMD_INFO, F, F, F, F, F, F, F],
                        flash_locked,
                    });
                    let info = active(Output::effect(Effect::SendInfo));
                    assert_eq!(out, info, "{phase:?}");
                    assert_eq!(e.phase(), phase);
                    assert_eq!(e.owns_flash(), owned, "{phase:?}");
                }
            }
        }

        /// SERIAL in the middle of a DATA window draws no reply and leaves
        /// the window as it was, where INFO is answered.
        #[test]
        fn silent_inside_a_window() {
            let img = make_image(2 * BLOCK_SIZE as usize);
            let mut e = engine();
            enter_transfer(&mut e, img.len() as u32);
            assert_eq!(
                e.handle_frame(CMD_ID, &data_frame(0, &img[..6])),
                active(Output::none())
            );
            assert_eq!(e.handle_frame(CMD_ID, &serial_frame()), Output::none());
            let info = e.handle_frame(CMD_ID, &[CMD_INFO, F, F, F, F, F, F, F]);
            assert_eq!(info.effect, Some(Effect::SendInfo));
            // The window continues seamlessly at seq 1.
            assert_eq!(
                e.handle_frame(CMD_ID, &data_frame(1, &img[6..12])),
                active(Output::none())
            );
        }

        /// A transfer with a SERIAL query before every DATA frame runs as
        /// one without: no reply but the window ACKs, every window
        /// programmed with the image's bytes, and the same commit.
        #[test]
        fn transfer_runs_through_queries() {
            let img = make_image(BLOCK_SIZE as usize + 100);
            let mut e = engine();
            enter_transfer(&mut e, img.len() as u32);
            let mut seq = 0u8;
            let mut acks = 0;
            // Image bytes sent so far, and where the window in progress starts.
            let (mut sent, mut window_start) = (0, 0);
            // A window's last frame is cut at the block boundary.
            let frames = img
                .chunks(BLOCK_SIZE as usize)
                .flat_map(|block| block.chunks(DATA_BYTES_PER_FRAME));
            for chunk in frames {
                assert_eq!(e.handle_frame(CMD_ID, &serial_frame()), Output::none());
                let mut out = e.handle_frame(CMD_ID, &data_frame(seq, chunk));
                sent += chunk.len();
                if out.effect.is_some() {
                    // Block 0 goes without its vector unit; the tail of a
                    // short window is `0xFF` up to the write unit.
                    let skip = if window_start == 0 {
                        VECTOR_UNIT_LEN
                    } else {
                        0
                    };
                    let from = window_start + skip;
                    let program = Effect::Program {
                        offset: from as u32,
                    };
                    assert_eq!(out.effect, Some(program));
                    let (image, padding) = e.window().split_at(sent - from);
                    assert_eq!(image, &img[from..sent]);
                    assert_eq!(padding.len(), sent.next_multiple_of(WRITE_UNIT) - sent);
                    assert!(padding.iter().all(|&byte| byte == FILL));
                    window_start = sent;
                    out = e.handle(Event::ProgramDone(true));
                    assert_eq!(out.reply, Some(ack_bytes(CMD_DATA, seq)));
                    acks += 1;
                } else {
                    assert_eq!(out, active(Output::none()));
                }
                seq = seq.wrapping_add(1);
            }
            assert_eq!(acks, 2);
            assert_eq!(sent, img.len());
            assert_eq!(e.phase(), Phase::Transferred);
            assert_eq!(e.vector_unit(), &img[..VECTOR_UNIT_LEN]);
            assert_eq!(e.handle_frame(CMD_ID, &serial_frame()), Output::none());
            let out = e.handle_frame(CMD_ID, &verify_frame(0xDEAD_BEEF));
            assert_eq!(
                out.effect,
                Some(Effect::ComputeCrc {
                    len: img.len() as u32
                })
            );
            assert_eq!(e.handle_frame(CMD_ID, &serial_frame()), Output::none());
            let commit = Effect::Commit {
                image_size: img.len() as u32,
                image_crc: 0xDEAD_BEEF,
            };
            assert_eq!(e.handle(Event::CrcResult(0xDEAD_BEEF)).effect, Some(commit));
        }

        /// SERIAL is never session activity, in any phase and whether it is
        /// answered or not; INFO is, as it always was, and so is every other
        /// protocol frame, a NAKed one included. App traffic on the command
        /// ID is not.
        #[test]
        fn never_counts_as_activity() {
            let activity = |phase, id, data: &[u8]| {
                let mut e = engine_in_phase(phase);
                e.handle_frame(id, data).activity
            };
            let info = [CMD_INFO, F, F, F, F, F, F, F];
            for phase in ALL_PHASES {
                assert!(!activity(phase, CMD_ID, &serial_frame()), "{phase:?}");
                assert!(activity(phase, CMD_ID, &info), "{phase:?}");
                assert!(activity(phase, CMD_ID, &hello_frame()), "{phase:?}");
                // ACKed in `Verified`, NAKed `ERR_STATE` everywhere else.
                assert!(activity(phase, CMD_ID, &go_frame()), "{phase:?}");
                assert!(!activity(phase, CMD_ID, &[0x08, F, F, F, F, F, F, F]));
                assert!(!activity(phase, 0x79F, &hello_frame()));
                assert!(!activity(phase, 0x79F, &serial_frame()));
                assert!(!activity(phase, CMD_ID, &[]));
            }
            let data = data_frame(0, &[1, 2, 3, 4, 5, 6]);
            assert!(activity(Phase::Transfer, CMD_ID, &data));
            // App traffic outside a transfer.
            assert!(!activity(Phase::Idle, CMD_ID, &data));

            // With an effect outstanding: SERIAL draws nothing and still
            // does not count; INFO and a NAKed command do.
            let mut e = engine_in_phase(Phase::Sized);
            e.handle_frame(CMD_ID, &erase_frame());
            assert!(!e.handle_frame(CMD_ID, &serial_frame()).activity);
            assert!(e.handle_frame(CMD_ID, &info).activity);
            assert!(e.handle_frame(CMD_ID, &erase_frame()).activity);
        }

        /// The completion of an effect is no frame, so no activity of its own.
        #[test]
        fn completions_are_no_activity() {
            let mut e = engine_in_phase(Phase::Sized);
            e.handle_frame(CMD_ID, &erase_frame());
            let out = e.handle(Event::EraseDone(true));
            assert_eq!(out, Output::reply(ack(CMD_ERASE, 0)));
            assert!(!out.activity);
        }

        /// The task's idle clock (`bootloader/src/tasks/can_update.rs`), in
        /// milliseconds: it restarts at every output with `activity` set,
        /// and a session that owns flash is dropped once [`IDLE_TIMEOUT_MS`]
        /// have passed on it. One `frame` arrives per second for `seconds`
        /// seconds; returns the second at which the session was dropped.
        fn poll_until_dropped(e: &mut Engine, frame: &[u8; 8], seconds: u64) -> Option<u64> {
            let mut last_activity_ms = 0;
            for second in 1..=seconds {
                let now_ms = second * 1000;
                if e.handle_frame(CMD_ID, frame).activity {
                    last_activity_ms = now_ms;
                }
                if e.owns_flash() && now_ms - last_activity_ms >= IDLE_TIMEOUT_MS {
                    e.end_session();
                    return Some(second);
                }
            }
            None
        }

        /// A stream of SERIAL queries does not extend a session the host
        /// walked away from: it runs into the idle timeout as if the bus
        /// were silent, in every phase that owns flash, and gives flash up.
        /// The same stream of INFO queries keeps the session, as before.
        #[test]
        fn stream_does_not_extend_session() {
            for phase in [
                Phase::Sized,
                Phase::Transfer,
                Phase::Transferred,
                Phase::Verified,
            ] {
                let mut e = engine_in_phase(phase);
                assert!(e.owns_flash());
                assert_eq!(
                    poll_until_dropped(&mut e, &serial_frame(), 60),
                    Some(IDLE_TIMEOUT_MS / 1000),
                    "{phase:?}"
                );
                assert_eq!(e.phase(), Phase::Idle);
                assert!(!e.owns_flash());

                let mut e = engine_in_phase(phase);
                let info = [CMD_INFO, F, F, F, F, F, F, F];
                assert_eq!(poll_until_dropped(&mut e, &info, 60), None, "{phase:?}");
                assert_eq!(e.phase(), phase);
                assert!(e.owns_flash());
            }
        }

        /// A session that reached `Verified` still commits after SERIAL
        /// queries along the way: GO is ACKed.
        #[test]
        fn session_completes_around_it() {
            let mut e = engine_in_phase(Phase::Verified);
            e.handle_frame(CMD_ID, &serial_frame());
            let out = e.handle_frame(CMD_ID, &go_frame());
            assert_eq!(out.reply, Some(ack_bytes(CMD_GO, 0)));
            assert_eq!(out.effect, Some(Effect::Reset));
        }

        /// Not on the command ID, or not DLC 8: not a SERIAL query.
        #[test]
        fn needs_command_id_and_dlc_8() {
            let mut e = engine();
            assert_eq!(e.handle_frame(0x79F, &serial_frame()), Output::none());
            assert_ignored(&mut e, &serial_frame()[..7]);
            assert_ignored(&mut e, &[CMD_SERIAL]);
        }

        /// The unit serial a board provisioned with `text` reports.
        fn unit_serial(text: &[u8]) -> UnitSerial {
            crate::serial_record::parse(&crate::serial_record::build_record(text))
                .expect("valid record")
        }

        #[test]
        fn reply_is_byte_exact() {
            let frames = build_serial_reply(&unit_serial(b"A7-000-IDU"));
            assert_eq!(frames[0], [0x79, 0x0B, 10, 0x01, 0xFF, 0xFF, 0xFF, 0xFF]);
            assert_eq!(&frames[1], b"A7-000-I");
            assert_eq!(&frames[2], b"DU\0\0\0\0\0\0");
            assert_eq!(frames[3], [0x00; 8]);
            assert_eq!(frames[4], [0x00; 8]);
        }

        /// No serial still gives a reply: length 0 and 32 zero bytes.
        #[test]
        fn reply_without_serial_is_zeroed() {
            let frames = build_serial_reply(&UnitSerial::NONE);
            assert_eq!(frames[0], [0x79, 0x0B, 0, 0x01, 0xFF, 0xFF, 0xFF, 0xFF]);
            for frame in &frames[1..] {
                assert_eq!(frame, &[0x00; 8]);
            }
        }

        /// A serial of the full 32 bytes fills the four text frames.
        #[test]
        fn reply_carries_32_bytes() {
            let serial: Vec<u8> = (b'A'..b'A' + 32).collect();
            let frames = build_serial_reply(&unit_serial(&serial));
            assert_eq!(frames[0][2], 32);
            assert_eq!(frames[1..].concat(), serial);
        }
    }

    // ---- robustness ----

    mod completion_events {
        use super::*;

        /// Completion events that arrive with no effect outstanding are ignored.
        #[test]
        fn ignored_with_nothing_pending() {
            for phase in [
                Phase::Idle,
                Phase::Greeted,
                Phase::Transfer,
                Phase::Verified,
            ] {
                let mut e = engine_in_phase(phase);
                for event in [
                    Event::EraseDone(true),
                    Event::EraseDone(false),
                    Event::ProgramDone(true),
                    Event::ProgramDone(false),
                    Event::CrcResult(0),
                    Event::CommitDone(true),
                    Event::CommitDone(false),
                ] {
                    assert_eq!(e.handle(event), Output::none());
                    assert_eq!(e.phase(), phase);
                }
            }
        }

        /// A completion of another kind than the pending effect is ignored, and
        /// the right one still resolves it.
        #[test]
        fn wrong_kind_ignored_while_pending() {
            let mut e = engine();
            hello(&mut e);
            e.handle_frame(CMD_ID, &size_frame(16));
            assert_eq!(
                e.handle_frame(CMD_ID, &erase_frame()).effect,
                Some(Effect::EraseAll)
            );
            // Wrong completion kinds must not resolve the pending erase.
            assert_eq!(e.handle(Event::ProgramDone(true)), Output::none());
            assert_eq!(e.handle(Event::CrcResult(1)), Output::none());
            assert_eq!(e.handle(Event::CommitDone(true)), Output::none());
            // The right one still does.
            assert_eq!(
                e.handle(Event::EraseDone(true)).reply,
                Some(ack_bytes(CMD_ERASE, 0))
            );
        }
    }

    /// Commands that arrive while an effect is outstanding are NAKed
    /// `ERR_STATE`. INFO is still served; SERIAL draws nothing, also in
    /// `Sized`, where it is answered once no ERASE is pending.
    #[test]
    fn pending_effect_naks_commands() {
        let info = [CMD_INFO, F, F, F, F, F, F, F];

        // ERASE pending: the phase is still `Sized`.
        let mut e = engine();
        hello(&mut e);
        e.handle_frame(CMD_ID, &size_frame(16));
        let out = e.handle_frame(CMD_ID, &serial_frame());
        assert_eq!(out.effect, Some(Effect::SendSerial));
        e.handle_frame(CMD_ID, &erase_frame());
        assert_eq!(e.phase(), Phase::Sized);
        let out = e.handle_frame(CMD_ID, &erase_frame());
        assert_eq!(out.reply, Some(nak_bytes(CMD_ERASE, ERR_STATE, 0)));
        assert_eq!(out.effect, None, "the erase in flight is not restarted");
        let out = e.handle_frame(CMD_ID, &info);
        assert_eq!(out.effect, Some(Effect::SendInfo));
        assert_eq!(e.handle_frame(CMD_ID, &serial_frame()), Output::none());
        assert_eq!(
            e.handle(Event::EraseDone(true)).reply,
            Some(ack_bytes(CMD_ERASE, 0))
        );

        // Program pending.
        let out = send_window(&mut e, &make_image(16), 0, 0);
        assert_eq!(out.effect, Some(Effect::Program { offset: 8 }));
        let out = e.handle_frame(CMD_ID, &go_frame());
        assert_eq!(out.reply, Some(nak_bytes(CMD_GO, ERR_STATE, 0)));
        let out = e.handle_frame(CMD_ID, &info);
        assert_eq!(out.effect, Some(Effect::SendInfo));
        assert_eq!(e.handle_frame(CMD_ID, &serial_frame()), Output::none());
        assert_eq!(
            e.handle(Event::ProgramDone(true)).reply,
            Some(ack_bytes(CMD_DATA, 2))
        );
    }

    mod adversarial_frames {
        use super::*;

        /// Fixed table of adversarial frames (rules/testing.md fault injection):
        /// none may panic, and after the barrage a normal session must still run.
        #[test]
        fn never_panic_or_wedge() {
            let adversarial: &[&[u8]] = &[
                &[],
                &[0x01],
                &[0x03, 0x00],
                &[0xFF; 8],
                &[0x00; 8],
                &[0x00; 9],
                &[CMD_HELLO, 0xFF, 0, 0, 0, 0, 0, 0],
                &[CMD_DATA, 0xFF, 1, 2, 3, 4, 5, 6],
                &[CMD_SIZE, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0],
                &[CMD_VERIFY, 0, 0xDE, 0xAD, 0xBE, 0xEF, 0, 0],
                &[CMD_GO, 0, 0, 0, 0, 0, 0, 0],
                &[0x08, 0x79, 0x79, 0x79, 0x79, 0x79, 0x79, 0x79],
                &[0x79, 0x01, 0x00, 0x01, 0x00, 0xB8, 0x03, 0x00], // our own reply echoed back
            ];
            let phases = [
                Phase::Idle,
                Phase::Greeted,
                Phase::Sized,
                Phase::Transfer,
                Phase::Transferred,
                Phase::Verified,
            ];
            for phase in phases {
                let mut e = engine_in_phase(phase);
                for data in adversarial {
                    let _ = e.handle_frame(CMD_ID, data); // replies irrelevant: must not panic
                    let _ = e.handle_frame(0x123, data);
                }
                // Not wedged: HELLO restarts and a full tiny session completes.
                assert_eq!(hello(&mut e).reply, Some(hello_ack_bytes()));
                let img = make_image(16);
                e.handle_frame(CMD_ID, &size_frame(16));
                e.handle_frame(CMD_ID, &erase_frame());
                e.handle(Event::EraseDone(true));
                transfer_image(&mut e, &img);
                e.handle_frame(CMD_ID, &verify_frame(7));
                e.handle(Event::CrcResult(7));
                e.handle(Event::CommitDone(true));
                let out = e.handle_frame(CMD_ID, &go_frame());
                assert_eq!(out.effect, Some(Effect::Reset), "from phase {phase:?}");
            }
        }

        /// Adversarial frames while an effect is outstanding must not resolve or
        /// cancel it (except HELLO, tested elsewhere).
        #[test]
        fn leave_pending_program_pending() {
            let img = make_image(16);
            let mut e = engine();
            enter_transfer(&mut e, 16);
            assert_eq!(
                send_window(&mut e, &img, 0, 0).effect,
                Some(Effect::Program { offset: 8 })
            );
            for data in [&[0xFFu8; 8][..], &[0x03, 0x02, 0, 0, 0, 0, 0, 0], &[]] {
                let _ = e.handle_frame(CMD_ID, data);
            }
            assert_eq!(
                e.handle(Event::ProgramDone(true)).reply,
                Some(ack_bytes(CMD_DATA, 2)) // 3 frames: seqs 0..=2
            );
            assert_eq!(e.phase(), Phase::Transferred);
        }
    }
}
