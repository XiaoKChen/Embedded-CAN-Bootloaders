//! Image metadata codec and validation (SPEC §3.1/§3.3, R10/R11/R15).
//!
//! The 16-byte little-endian metadata record lives at [`crate::memory_map::METADATA_ADDR`] and is
//! written **last** during an update — the commit point. Validation runs the SPEC §3.3 check
//! order over the [`ImageRead`] seam so this crate never touches hardware.
//!
//! Every check matches the C/C++ bootloader's `image_validate.c` (`image_validate`,
//! `image_check_bounds`, `image_check_staged`, `boot_decide` and `update_start_plan`) and the
//! marker layout of its `image_header.h`, so both bootloaders accept and reject the same
//! application images and leave the same bytes in the metadata block (issue #51).
//!
//! An update never leaves a bootable half-written image, by two independent means:
//!
//! - the **update-in-progress marker** ([`PENDING_MARKER`] at [`PENDING_MARKER_ADDR`]) is in
//!   place before the first app-slot erase ([`update_start_plan`]); marker plus no valid record
//!   parks ([`app_bootable`]);
//! - the image's **vector unit** (its first [`VECTOR_UNIT_LEN`] bytes: initial SP and reset
//!   vector) is held in RAM and programmed only at commit, after [`check_staged`] passes and
//!   right before the record. Until then the SP word reads erased, so the stock SP-word
//!   fallback fails closed even if the marker were lost.
//!
//! Owns:        the metadata record layout, the marker layout, the SPEC §3.3 validation order,
//!              the app-or-park decision and the update-start plan.
//! Not here:    flash access — the bootloader implements [`ImageRead`] in `flash_read.rs` with
//!              volatile raw-pointer copies (references to address 0 are UB, SPEC §9.1.7); the
//!              erases and programs an update performs (`bootloader/src/tasks/`).
//! Invariants:  fail closed, first failure wins; size bounds use the C++-matching app slot
//!              (243,712 B, issue #51). The initial SP is 8-byte aligned and inside
//!              `(SRAM_BASE, SRAM_END]`; the entry point lies inside the image's own bytes, past
//!              the two vector words (`[APP_BASE + 8, APP_BASE + image_size)`). The record is
//!              written last; the marker sits in its own write unit, so the record is later
//!              programmed into the same block without a second erase.
//! Errors:      [`ImageError`] and [`ReadError`] derive plain `Debug` only; `defmt::Format` is
//!              attached at the firmware boundary later (deliberate deviation in the plan).
//! Depends on:  `crc32`, `memory_map`.
//! See also:    `protocol.rs` (VERIFY commit decision); `dfu.rs` (the manifest's commit check).

use crate::crc32::{crc32, Crc32};
use crate::memory_map::{
    APP_BASE, APP_SLOT_SIZE, FLASH_WRITE_UNIT, METADATA_ADDR, SRAM_BASE, SRAM_END,
};

/// Metadata record magic (SPEC §3.1, `IMAGE_META_MAGIC`).
pub const IMAGE_META_MAGIC: u32 = 0xB007_D00D;

/// Metadata record length in bytes (SPEC §3.1).
pub const METADATA_LEN: usize = 16;

/// The header CRC covers the first 12 bytes of the record as stored (SPEC §3.1).
const HEADER_CRC_COVERAGE: usize = 12;

/// Smallest `image_size` the size check accepts: the SP + entry words (SPEC
/// §3.3 step 3). No image that small validates — the entry check wants the
/// entry point inside the image, past those two words.
pub const MIN_IMAGE_SIZE: u32 = 8;

/// Maximum valid `image_size`: the full app slot.
pub const MAX_IMAGE_SIZE: u32 = APP_SLOT_SIZE;

/// The image's first write unit — the initial SP and the reset vector — in
/// bytes (the C++ `IMAGE_VECTOR_UNIT_SIZE`). Both update paths hold it in RAM
/// and program it only at commit (module docs).
pub const VECTOR_UNIT_LEN: usize = MIN_IMAGE_SIZE as usize;
const _: () = assert!(
    VECTOR_UNIT_LEN == FLASH_WRITE_UNIT as usize,
    "the vector unit must be exactly one flash write unit"
);

/// Address of the update-in-progress marker: one write unit in the metadata
/// block, right after the record (the C++ `IMAGE_PENDING_OFFSET` = `0x10`).
pub const PENDING_MARKER_ADDR: u32 = METADATA_ADDR + METADATA_LEN as u32;

/// Marker length in bytes: exactly one code-flash write unit.
pub const PENDING_MARKER_LEN: usize = 8;
const _: () = assert!(
    PENDING_MARKER_LEN == FLASH_WRITE_UNIT as usize,
    "the marker must be exactly one flash write unit"
);

/// First marker word; the second is its complement (the C++
/// `IMAGE_PENDING_MAGIC`). A torn marker write cannot match both.
const PENDING_MAGIC: u32 = 0xB007_F1A5;

/// The marker as stored: [`PENDING_MAGIC`] then its complement, little-endian.
pub const PENDING_MARKER: [u8; PENDING_MARKER_LEN] = {
    let magic = PENDING_MAGIC.to_le_bytes();
    let inverse = (!PENDING_MAGIC).to_le_bytes();
    [
        magic[0], magic[1], magic[2], magic[3], inverse[0], inverse[1], inverse[2], inverse[3],
    ]
};

/// Thumb bit of a Cortex-M vector-table entry address.
const THUMB_BIT: u32 = 1;

/// Required alignment of the initial SP: AAPCS keeps the stack 8-byte aligned
/// at every public interface, the reset handler's entry included (the C++
/// `INITIAL_SP_ALIGN`).
const INITIAL_SP_ALIGN: u32 = 8;

/// Stock fallback check (SPEC §2 step 4, R11): high byte of the initial-SP
/// word must be `0x20` — i.e. the SP points somewhere into the SRAM region.
const STOCK_SP_WORD_MASK: u32 = 0xFF00_0000;
const STOCK_SP_WORD_EXPECTED: u32 = 0x2000_0000;

/// Stack-buffer size for streaming the payload CRC (SPEC §3.3 step 6);
/// sized small because it lives on the boot-decision stack frame.
const PAYLOAD_CRC_CHUNK: u32 = 64;

/// Incremental code-flash read seam (docs/plan.md §3). `offset` is the byte
/// offset from the code-flash base (address 0), so callers pass the
/// `memory_map` constants (`APP_BASE`, `METADATA_ADDR`) directly.
pub trait ImageRead {
    /// Fills `buf` entirely from flash starting at `offset`, or fails —
    /// partial reads are not part of the contract.
    fn read(&self, offset: u32, buf: &mut [u8]) -> Result<(), ReadError>;
}

/// Failure of an [`ImageRead`] read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ReadError {
    /// The requested range extends past the readable flash region.
    OutOfBounds,
}

/// Image validation failure (SPEC §3.3) — one variant per documented error
/// code, in check order. First failure wins; validation is fail-closed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ImageError {
    /// Step 1: metadata magic != [`IMAGE_META_MAGIC`] (absent/erased metadata).
    Magic,
    /// Step 2: CRC over the first 12 stored bytes != `header_crc32`.
    HeaderCrc,
    /// Step 3: `image_size` outside `[MIN_IMAGE_SIZE, MAX_IMAGE_SIZE]`.
    Size,
    /// Step 4: initial SP word not in `(SRAM_BASE, SRAM_END]`, or not 8-byte
    /// aligned.
    StackPointer,
    /// Step 5: reset vector missing the Thumb bit, or its address (Thumb bit
    /// cleared) outside `[APP_BASE + 8, APP_BASE + image_size)` — inside the
    /// two vector words, or past the bytes the payload CRC covers.
    Entry,
    /// Step 6: CRC over `[APP_BASE, APP_BASE + image_size)` != `image_crc32`.
    PayloadCrc,
    /// The reader failed; validation could not complete (fail closed).
    Read(ReadError),
}

impl From<ReadError> for ImageError {
    fn from(err: ReadError) -> Self {
        Self::Read(err)
    }
}

/// The 16-byte metadata record (SPEC §3.1). `parse` is a pure decode —
/// validation (magic, CRCs, ranges) happens separately in [`validate_image`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MetadataRecord {
    /// Offset 0x0: [`IMAGE_META_MAGIC`] on a committed image.
    pub magic: u32,
    /// Offset 0x4: bytes covered by `image_crc32`, counted from `APP_BASE`.
    pub image_size: u32,
    /// Offset 0x8: CRC-32 over flash `[APP_BASE, APP_BASE + image_size)`.
    pub image_crc32: u32,
    /// Offset 0xC: CRC-32 over the first 12 bytes of this record as stored.
    pub header_crc32: u32,
}

impl MetadataRecord {
    /// Decodes the record from its stored little-endian form. Never fails:
    /// garbage in, garbage fields out — [`validate_image`] judges them.
    #[must_use]
    pub fn parse(bytes: &[u8; METADATA_LEN]) -> Self {
        Self {
            magic: read_u32_le(bytes, 0x0),
            image_size: read_u32_le(bytes, 0x4),
            image_crc32: read_u32_le(bytes, 0x8),
            header_crc32: read_u32_le(bytes, 0xC),
        }
    }

    /// Encodes the record to its stored little-endian form (the exact 16
    /// bytes programmed at [`METADATA_ADDR`]).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; METADATA_LEN] {
        let mut out = [0u8; METADATA_LEN];
        out[0x0..0x4].copy_from_slice(&self.magic.to_le_bytes());
        out[0x4..0x8].copy_from_slice(&self.image_size.to_le_bytes());
        out[0x8..0xC].copy_from_slice(&self.image_crc32.to_le_bytes());
        out[0xC..0x10].copy_from_slice(&self.header_crc32.to_le_bytes());
        out
    }

    /// Builds the commit record for a verified image: magic fixed,
    /// `header_crc32` computed over the first 12 bytes as stored (R15).
    #[must_use]
    pub fn for_image(image_size: u32, image_crc32: u32) -> Self {
        let mut record = Self {
            magic: IMAGE_META_MAGIC,
            image_size,
            image_crc32,
            header_crc32: 0,
        };
        record.header_crc32 = crc32(&record.to_bytes()[..HEADER_CRC_COVERAGE]);
        record
    }
}

/// Full image validation in SPEC §3.3 order — fail closed, first failure
/// wins. Returns the parsed metadata on success (callers reuse
/// `image_size`/`image_crc32` for INFO replies etc.).
pub fn validate_image<R: ImageRead>(flash: &R) -> Result<MetadataRecord, ImageError> {
    let mut meta_bytes = [0u8; METADATA_LEN];
    flash.read(METADATA_ADDR, &mut meta_bytes)?;
    let meta = MetadataRecord::parse(&meta_bytes);

    // 1. Magic.
    if meta.magic != IMAGE_META_MAGIC {
        return Err(ImageError::Magic);
    }
    // 2. Header CRC over the record's first 12 bytes as stored.
    if crc32(&meta_bytes[..HEADER_CRC_COVERAGE]) != meta.header_crc32 {
        return Err(ImageError::HeaderCrc);
    }
    // 3–5. Size bounds, initial SP and reset vector from the app vector table.
    let mut vectors = [0u8; VECTOR_UNIT_LEN];
    flash.read(APP_BASE, &mut vectors)?;
    check_vectors(&vectors, meta.image_size)?;
    // 6. Payload CRC — the expensive check runs last.
    if payload_crc(flash, Crc32::new(), 0, meta.image_size)? != meta.image_crc32 {
        return Err(ImageError::PayloadCrc);
    }
    Ok(meta)
}

/// The size, initial-SP and entry-point checks of [`validate_image`] (steps
/// 3–5; the C++ `image_check_bounds`) on an image's vector unit — read from
/// flash at boot, or still held in RAM before an update commits.
///
/// # Errors
/// [`ImageError::Size`], [`ImageError::StackPointer`] or
/// [`ImageError::Entry`]: the first check that fails, in that order.
pub fn check_vectors(
    vector_unit: &[u8; VECTOR_UNIT_LEN],
    image_size: u32,
) -> Result<(), ImageError> {
    if !(MIN_IMAGE_SIZE..=MAX_IMAGE_SIZE).contains(&image_size) {
        return Err(ImageError::Size);
    }
    let initial_sp = read_u32_le(vector_unit, 0);
    if initial_sp <= SRAM_BASE
        || initial_sp > SRAM_END
        || !initial_sp.is_multiple_of(INITIAL_SP_ALIGN)
    {
        return Err(ImageError::StackPointer);
    }
    let reset_vector = read_u32_le(vector_unit, 4);
    if reset_vector & THUMB_BIT == 0 {
        return Err(ImageError::Entry);
    }
    // An entry past `image_size` would run flash the payload CRC never
    // covered; one inside the vector words would execute data.
    let entry_addr = reset_vector & !THUMB_BIT;
    if entry_addr < APP_BASE + MIN_IMAGE_SIZE || entry_addr - APP_BASE >= image_size {
        return Err(ImageError::Entry);
    }
    Ok(())
}

/// The commit check of an update (the C++ `image_check_staged`):
/// [`check_vectors`] on the vector unit still held in RAM, then the payload
/// CRC over the vector unit followed by flash
/// `[APP_BASE + VECTOR_UNIT_LEN, APP_BASE + image_size)` — the bytes the image
/// holds once the vector unit is programmed. The vector unit's own flash
/// bytes (still erased) are not read.
///
/// # Errors
/// What [`check_vectors`] returns, then [`ImageError::PayloadCrc`] when the
/// CRC differs from `image_crc32`, or [`ImageError::Read`].
pub fn check_staged<R: ImageRead>(
    flash: &R,
    vector_unit: &[u8; VECTOR_UNIT_LEN],
    image_size: u32,
    image_crc32: u32,
) -> Result<(), ImageError> {
    check_vectors(vector_unit, image_size)?;
    if staged_crc(flash, vector_unit, image_size)? != image_crc32 {
        return Err(ImageError::PayloadCrc);
    }
    Ok(())
}

/// The CRC-32 an image will have once its vector unit is programmed: the
/// vector unit still held in RAM, then flash
/// `[APP_BASE + VECTOR_UNIT_LEN, APP_BASE + image_size)`. The CRC half of
/// [`check_staged`], for the CAN path, whose engine compares the result
/// itself (`protocol.rs`).
///
/// # Errors
/// [`ReadError`] when the reader fails.
pub fn staged_crc<R: ImageRead>(
    flash: &R,
    vector_unit: &[u8; VECTOR_UNIT_LEN],
    image_size: u32,
) -> Result<u32, ReadError> {
    let mut crc = Crc32::new();
    crc.update(vector_unit);
    payload_crc(flash, crc, MIN_IMAGE_SIZE, image_size)
}

/// Continues `crc` over flash `[APP_BASE + from, APP_BASE + image_size)`,
/// streamed through a small stack buffer so no full-image buffer ever exists.
fn payload_crc<R: ImageRead>(
    flash: &R,
    mut crc: Crc32,
    from: u32,
    image_size: u32,
) -> Result<u32, ReadError> {
    let mut buf = [0u8; PAYLOAD_CRC_CHUNK as usize];
    let mut offset = from;
    while offset < image_size {
        let take = (image_size - offset).min(PAYLOAD_CRC_CHUNK);
        // take <= 64: u32 -> usize is a lossless widening here.
        let chunk = &mut buf[..take as usize];
        flash.read(APP_BASE + offset, chunk)?;
        crc.update(chunk);
        offset += take;
    }
    Ok(crc.finalize())
}

/// Stock SP-word plausibility check (SPEC §2 step 4, R11): the word at
/// `APP_BASE` must have high byte `0x20` (points into SRAM). Deliberately
/// looser than step 4 of [`validate_image`] — byte-identical to the stock
/// bootloader's check so SWD-flashed images without metadata still boot.
pub fn stock_sp_word_plausible<R: ImageRead>(flash: &R) -> Result<bool, ReadError> {
    let mut sp_word = [0u8; 4];
    flash.read(APP_BASE, &mut sp_word)?;
    Ok(u32::from_le_bytes(sp_word) & STOCK_SP_WORD_MASK == STOCK_SP_WORD_EXPECTED)
}

/// True when both words of the update-in-progress marker are in place.
fn pending_marker_present<R: ImageRead>(flash: &R) -> Result<bool, ReadError> {
    let mut marker = [0u8; PENDING_MARKER_LEN];
    flash.read(PENDING_MARKER_ADDR, &mut marker)?;
    // Compared as one integer: an array comparison would pull `memcmp` into
    // the 16 KB bootloader.
    Ok(u64::from_le_bytes(marker) == u64::from_le_bytes(PENDING_MARKER))
}

/// Boot-decision app check (SPEC §2 step 4, R10 + R11; the C++
/// `boot_decide`):
///
/// | Flash state | Decision |
/// |---|---|
/// | record valid | boot (marker irrelevant) |
/// | record present, a later check fails | park |
/// | no record (magic / header CRC), marker present | park: interrupted update |
/// | no record, no marker | [`stock_sp_word_plausible`], for images flashed without a record into an erased metadata block (SWD) |
///
/// The fallback never sees a half-written update: its SP word reads erased
/// until the commit (module docs). Read failures propagate.
pub fn app_bootable<R: ImageRead>(flash: &R) -> Result<bool, ReadError> {
    match validate_image(flash) {
        Ok(_) => Ok(true),
        Err(ImageError::Magic | ImageError::HeaderCrc) => {
            Ok(!pending_marker_present(flash)? && stock_sp_word_plausible(flash)?)
        }
        Err(ImageError::Read(err)) => Err(err),
        Err(_) => Ok(false),
    }
}

/// What an update must do to the metadata block (and the app slot's first
/// block) before it erases the rest of the app slot (the C++
/// `update_start_t`). Every plan ends with the marker in place and the
/// record area blank.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UpdateStart {
    /// Marker set and record area blank — an earlier update was interrupted:
    /// erase nothing, keep the marker. Erasing it would hand the partial
    /// image to the SP-word fallback.
    MarkerInPlace,
    /// Slot bootable: erase the metadata block, program the marker. Until
    /// the marker is in, the SP-word fallback still boots the intact old app.
    EraseMetadata,
    /// Slot not bootable: erase the `APP_BASE` block first and confirm its
    /// first word reads erased, so the SP-word fallback finds no SP word;
    /// then erase the metadata block and program the marker.
    EraseAppThenMetadata,
}

/// Decides what a starting update erases before the marker is in place (the
/// C++ `update_start_plan`), so that no prefix of those erases can take the
/// SP-word fallback into a partial image — retried and interrupted updates
/// included. The cheap marker case is checked first, so a retried update
/// does not pay for [`app_bootable`]'s payload CRC.
pub fn update_start_plan<R: ImageRead>(flash: &R) -> Result<UpdateStart, ReadError> {
    let mut record = [0u8; METADATA_LEN];
    flash.read(METADATA_ADDR, &mut record)?;
    if pending_marker_present(flash)? && u128::from_le_bytes(record) == u128::MAX {
        return Ok(UpdateStart::MarkerInPlace);
    }
    Ok(if app_bootable(flash)? {
        UpdateStart::EraseMetadata
    } else {
        UpdateStart::EraseAppThenMetadata
    })
}
/// Explicit little-endian u32 load — no aliased/misaligned pointer loads
/// (SPEC §3.3). Always inlined: every caller passes a fixed-size array and a
/// constant offset, so the bounds checks fold away with their panic paths.
#[inline(always)]
fn read_u32_le(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::memory_map::CODE_FLASH_SIZE;

    /// Erased code-flash byte.
    const ERASED: u8 = 0xFF;

    /// Full 256 KB fake code flash backed by a `Vec`.
    struct FakeFlash {
        data: Vec<u8>,
    }

    impl ImageRead for FakeFlash {
        fn read(&self, offset: u32, buf: &mut [u8]) -> Result<(), ReadError> {
            let start = offset as usize;
            let end = start.checked_add(buf.len()).ok_or(ReadError::OutOfBounds)?;
            if end > self.data.len() {
                return Err(ReadError::OutOfBounds);
            }
            buf.copy_from_slice(&self.data[start..end]);
            Ok(())
        }
    }

    /// Wrapper that fails every read at or past `fail_from` — models a
    /// faulty/truncated flash mid-payload.
    struct FaultyFrom<'a> {
        inner: &'a FakeFlash,
        fail_from: u32,
    }

    impl ImageRead for FaultyFrom<'_> {
        fn read(&self, offset: u32, buf: &mut [u8]) -> Result<(), ReadError> {
            if offset >= self.fail_from {
                return Err(ReadError::OutOfBounds);
            }
            self.inner.read(offset, buf)
        }
    }

    const VALID_SP: u32 = SRAM_END;
    const VALID_ENTRY: u32 = (APP_BASE + 8) | THUMB_BIT;

    fn erased_flash() -> FakeFlash {
        FakeFlash {
            data: vec![0xFF; CODE_FLASH_SIZE as usize],
        }
    }

    /// Payload with a plausible vector table and a deterministic body.
    fn valid_payload(size: usize) -> Vec<u8> {
        assert!(size >= 8);
        let mut payload: Vec<u8> = (0..size).map(|i| i as u8).collect();
        payload[0..4].copy_from_slice(&VALID_SP.to_le_bytes());
        payload[4..8].copy_from_slice(&VALID_ENTRY.to_le_bytes());
        payload
    }

    fn install_app(flash: &mut FakeFlash, payload: &[u8]) {
        let base = APP_BASE as usize;
        flash.data[base..base + payload.len()].copy_from_slice(payload);
    }

    fn install_meta(flash: &mut FakeFlash, record: &MetadataRecord) {
        let base = METADATA_ADDR as usize;
        flash.data[base..base + METADATA_LEN].copy_from_slice(&record.to_bytes());
    }

    fn flash_with_valid_image(size: usize) -> FakeFlash {
        let mut flash = erased_flash();
        let payload = valid_payload(size);
        install_app(&mut flash, &payload);
        install_meta(
            &mut flash,
            &MetadataRecord::for_image(size as u32, crc32(&payload)),
        );
        flash
    }

    // --- Codec ----------------------------------------------------------

    #[test]
    fn parse_explicit_little_endian_bytes() {
        let bytes: [u8; METADATA_LEN] = [
            0x0D, 0xD0, 0x07, 0xB0, // magic 0xB007D00D LE
            0x78, 0x56, 0x34, 0x12, // image_size 0x12345678
            0xEF, 0xBE, 0xAD, 0xDE, // image_crc32 0xDEADBEEF
            0x0D, 0xF0, 0xFE, 0xCA, // header_crc32 0xCAFEF00D
        ];
        let record = MetadataRecord::parse(&bytes);
        assert_eq!(record.magic, IMAGE_META_MAGIC);
        assert_eq!(record.image_size, 0x1234_5678);
        assert_eq!(record.image_crc32, 0xDEAD_BEEF);
        assert_eq!(record.header_crc32, 0xCAFE_F00D);
    }

    #[test]
    fn encode_parse_roundtrip() {
        let record = MetadataRecord::for_image(APP_SLOT_SIZE, 0x0BAD_F00D);
        assert_eq!(MetadataRecord::parse(&record.to_bytes()), record);
    }

    /// `MetadataRecord::for_image` seals the record with a header CRC over its
    /// first 12 bytes.
    #[test]
    fn header_crc_covers_12_bytes() {
        let record = MetadataRecord::for_image(1024, 0x1234_5678);
        let bytes = record.to_bytes();
        assert_eq!(record.magic, IMAGE_META_MAGIC);
        assert_eq!(crc32(&bytes[..HEADER_CRC_COVERAGE]), record.header_crc32);
    }

    // --- Validation: success + every error code --------------------------

    /// A valid image passes, and `validate_image` returns its record.
    #[test]
    fn valid_image_returns_record() {
        let flash = flash_with_valid_image(1024);
        let meta = validate_image(&flash).unwrap();
        assert_eq!(meta.image_size, 1024);
    }

    #[test]
    fn erased_metadata_fails_magic() {
        // Erased flash: metadata reads all-0xFF.
        assert_eq!(validate_image(&erased_flash()), Err(ImageError::Magic));
    }

    /// A record whose header CRC no longer matches fails `HeaderCrc`.
    #[test]
    fn corrupt_header_fails_header_crc() {
        let mut flash = flash_with_valid_image(1024);
        // Flip a bit inside the CRC-covered 12 bytes (image_size field).
        flash.data[METADATA_ADDR as usize + 0x4] ^= 0x01;
        assert_eq!(validate_image(&flash), Err(ImageError::HeaderCrc));
    }

    #[test]
    fn size_zero_fails_size() {
        let mut flash = flash_with_valid_image(1024);
        install_meta(&mut flash, &MetadataRecord::for_image(0, 0));
        assert_eq!(validate_image(&flash), Err(ImageError::Size));
    }

    #[test]
    fn size_one_fails_size() {
        let mut flash = flash_with_valid_image(1024);
        install_meta(&mut flash, &MetadataRecord::for_image(1, 0));
        assert_eq!(validate_image(&flash), Err(ImageError::Size));
    }

    /// `MIN_IMAGE_SIZE` passes the size check, but an image of only the two
    /// vector words has no byte an entry point could name (C++
    /// `image_check_bounds`); the smallest image that validates is 9 bytes.
    #[test]
    fn size_minimum_boundaries() {
        let payload = valid_payload(9);
        let mut flash = flash_with_valid_image(9);
        assert!(validate_image(&flash).is_ok());
        install_meta(
            &mut flash,
            &MetadataRecord::for_image(8, crc32(&payload[..8])),
        );
        assert_eq!(validate_image(&flash), Err(ImageError::Entry));
        install_meta(
            &mut flash,
            &MetadataRecord::for_image(7, crc32(&payload[..7])),
        );
        assert_eq!(validate_image(&flash), Err(ImageError::Size));
    }

    #[test]
    fn size_full_slot_passes() {
        let flash = flash_with_valid_image(APP_SLOT_SIZE as usize);
        assert!(validate_image(&flash).is_ok());
    }

    /// One byte more than the slot holds fails `Size`.
    #[test]
    fn size_past_slot_fails_size() {
        let mut flash = flash_with_valid_image(1024);
        install_meta(&mut flash, &MetadataRecord::for_image(APP_SLOT_SIZE + 1, 0));
        assert_eq!(validate_image(&flash), Err(ImageError::Size));
    }

    fn flash_with_vector_words(sp: u32, entry: u32) -> FakeFlash {
        let mut flash = erased_flash();
        let mut payload = valid_payload(1024);
        payload[0..4].copy_from_slice(&sp.to_le_bytes());
        payload[4..8].copy_from_slice(&entry.to_le_bytes());
        install_app(&mut flash, &payload);
        install_meta(
            &mut flash,
            &MetadataRecord::for_image(1024, crc32(&payload)),
        );
        flash
    }

    #[test]
    fn sp_boundaries() {
        // SRAM_BASE itself = zero-size stack: illegal.
        assert_eq!(
            validate_image(&flash_with_vector_words(SRAM_BASE, VALID_ENTRY)),
            Err(ImageError::StackPointer)
        );
        // Smallest legal SP.
        assert!(validate_image(&flash_with_vector_words(SRAM_BASE + 8, VALID_ENTRY)).is_ok());
        // SRAM_END is a legal full-descending stack top.
        assert!(validate_image(&flash_with_vector_words(SRAM_END, VALID_ENTRY)).is_ok());
        // One aligned step past the top: illegal.
        assert_eq!(
            validate_image(&flash_with_vector_words(SRAM_END + 8, VALID_ENTRY)),
            Err(ImageError::StackPointer)
        );
    }

    /// An SP that is not 8-byte aligned fails.
    /// Inside SRAM but only word-aligned: the C++ rejects it (`IMAGE_ERR_SP`).
    #[test]
    fn sp_misaligned_fails() {
        for sp in [SRAM_END - 4, SRAM_BASE + 4, SRAM_END - 1] {
            assert_eq!(
                validate_image(&flash_with_vector_words(sp, VALID_ENTRY)),
                Err(ImageError::StackPointer)
            );
        }
    }

    /// An entry point without the Thumb bit fails `Entry`.
    #[test]
    fn entry_missing_thumb_bit_fails() {
        assert_eq!(
            validate_image(&flash_with_vector_words(VALID_SP, APP_BASE + 8)),
            Err(ImageError::Entry)
        );
    }

    #[test]
    fn entry_range_boundaries() {
        // Just below the slot.
        assert_eq!(
            validate_image(&flash_with_vector_words(
                VALID_SP,
                (APP_BASE - 2) | THUMB_BIT
            )),
            Err(ImageError::Entry)
        );
        // Inside the two vector words: would execute data.
        for inside_vectors in [APP_BASE, APP_BASE + MIN_IMAGE_SIZE - 2] {
            assert_eq!(
                validate_image(&flash_with_vector_words(
                    VALID_SP,
                    inside_vectors | THUMB_BIT
                )),
                Err(ImageError::Entry)
            );
        }
        // First legal address: right after the vector words.
        let first_inside = (APP_BASE + MIN_IMAGE_SIZE) | THUMB_BIT;
        assert!(validate_image(&flash_with_vector_words(VALID_SP, first_inside)).is_ok());
        // Last legal address inside the 1024-byte image.
        let last_inside = (APP_BASE + 1024 - 2) | THUMB_BIT;
        assert!(validate_image(&flash_with_vector_words(VALID_SP, last_inside)).is_ok());
        // First address past the image, still inside the slot: flash the
        // payload CRC never covered.
        assert_eq!(
            validate_image(&flash_with_vector_words(
                VALID_SP,
                (APP_BASE + 1024) | THUMB_BIT
            )),
            Err(ImageError::Entry)
        );
        // First address past the slot (the metadata block).
        assert_eq!(
            validate_image(&flash_with_vector_words(
                VALID_SP,
                METADATA_ADDR | THUMB_BIT
            )),
            Err(ImageError::Entry)
        );
    }

    #[test]
    fn corrupt_payload_fails_payload_crc() {
        let mut flash = flash_with_valid_image(1024);
        // Corrupt one payload byte past the vector table.
        flash.data[APP_BASE as usize + 512] ^= 0xFF;
        assert_eq!(validate_image(&flash), Err(ImageError::PayloadCrc));
    }

    // --- Order of checks: first failure wins ------------------------------

    mod check_order {
        use super::*;

        /// A bad magic is reported before a bad header CRC.
        #[test]
        fn magic_before_header_crc() {
            let mut flash = flash_with_valid_image(1024);
            let meta_base = METADATA_ADDR as usize;
            flash.data[meta_base] ^= 0xFF; // breaks magic AND the header CRC
            assert_eq!(validate_image(&flash), Err(ImageError::Magic));
        }

        /// A bad header CRC is reported before a bad size.
        #[test]
        fn header_crc_before_size() {
            let mut flash = flash_with_valid_image(1024);
            // Oversize image_size with a stale header CRC: both step 2 and 3 fail.
            let mut record = MetadataRecord::for_image(1024, 0);
            record.image_size = APP_SLOT_SIZE + 1;
            install_meta(&mut flash, &record);
            assert_eq!(validate_image(&flash), Err(ImageError::HeaderCrc));
        }

        /// A bad size is reported before a bad SP.
        #[test]
        fn size_before_sp() {
            let mut flash = erased_flash(); // app slot erased: SP word 0xFFFFFFFF
            install_meta(&mut flash, &MetadataRecord::for_image(0, 0));
            assert_eq!(validate_image(&flash), Err(ImageError::Size));
        }

        /// A bad SP is reported before a bad entry point.
        #[test]
        fn sp_before_entry() {
            // Both vector words garbage: step 4 fires first.
            assert_eq!(
                validate_image(&flash_with_vector_words(0xFFFF_FFFF, 0xFFFF_FFFE)),
                Err(ImageError::StackPointer)
            );
        }

        /// A bad entry point is reported before a bad payload CRC.
        #[test]
        fn entry_before_payload_crc() {
            let mut flash = flash_with_vector_words(VALID_SP, 0xFFFF_FFFF); // entry out of slot
            flash.data[APP_BASE as usize + 512] ^= 0xFF; // payload CRC also broken
            assert_eq!(validate_image(&flash), Err(ImageError::Entry));
        }
    }

    // --- Vector-unit checks on their own (commit check of an update) -------

    fn vector_unit(sp: u32, entry: u32) -> [u8; VECTOR_UNIT_LEN] {
        let mut unit = [0u8; VECTOR_UNIT_LEN];
        unit[..4].copy_from_slice(&sp.to_le_bytes());
        unit[4..].copy_from_slice(&entry.to_le_bytes());
        unit
    }

    #[test]
    fn check_vectors_reports_first_failure() {
        let good = vector_unit(VALID_SP, VALID_ENTRY);
        assert_eq!(check_vectors(&good, 1024), Ok(()));
        // Size comes first, so a size below the vector words never reaches
        // the entry-range arithmetic.
        let bad_sp = vector_unit(SRAM_END + 8, VALID_ENTRY);
        assert_eq!(check_vectors(&bad_sp, 7), Err(ImageError::Size));
        assert_eq!(
            check_vectors(&good, APP_SLOT_SIZE + 1),
            Err(ImageError::Size)
        );
        assert_eq!(check_vectors(&bad_sp, 1024), Err(ImageError::StackPointer));
        assert_eq!(
            check_vectors(&vector_unit(VALID_SP, APP_BASE + 8), 1024),
            Err(ImageError::Entry)
        );
        // An image of only the vector words has no byte to enter.
        assert_eq!(check_vectors(&good, 8), Err(ImageError::Entry));
        assert_eq!(check_vectors(&good, 9), Ok(()));
    }

    /// Flash as an update leaves it before the commit: the whole image
    /// programmed except its vector unit, which still reads erased.
    fn flash_with_staged_image(payload: &[u8]) -> FakeFlash {
        let mut flash = erased_flash();
        install_app(&mut flash, payload);
        let base = APP_BASE as usize;
        flash.data[base..base + VECTOR_UNIT_LEN].fill(ERASED);
        flash
    }

    fn unit_of(payload: &[u8]) -> [u8; VECTOR_UNIT_LEN] {
        payload[..VECTOR_UNIT_LEN].try_into().unwrap()
    }

    mod check_staged {
        use super::*;

        /// A staged image passes with its vector unit taken from RAM, while flash
        /// still reads those bytes erased.
        #[test]
        fn accepts_unit_held_in_ram() {
            let payload = valid_payload(3000);
            let flash = flash_with_staged_image(&payload);
            assert_eq!(
                check_staged(&flash, &unit_of(&payload), 3000, crc32(&payload)),
                Ok(())
            );
        }

        /// Bad vector words are refused although the CRC matches the image as sent.
        #[test]
        fn rejects_bad_vectors_first() {
            let mut payload = valid_payload(3000);
            payload[0..4].copy_from_slice(&(SRAM_END + 8).to_le_bytes());
            let flash = flash_with_staged_image(&payload);
            // The CRC matches the image as sent; the SP check still refuses it.
            assert_eq!(
                check_staged(&flash, &unit_of(&payload), 3000, crc32(&payload)),
                Err(ImageError::StackPointer)
            );
            let mut payload = valid_payload(3000);
            payload[4..8].copy_from_slice(&(APP_BASE + 3000 + 1).to_le_bytes());
            let flash = flash_with_staged_image(&payload);
            assert_eq!(
                check_staged(&flash, &unit_of(&payload), 3000, crc32(&payload)),
                Err(ImageError::Entry)
            );
        }

        /// Flash that differs from the image as sent is a payload CRC error.
        #[test]
        fn rejects_crc_mismatch() {
            let payload = valid_payload(3000);
            let mut flash = flash_with_staged_image(&payload);
            flash.data[APP_BASE as usize + 2999] ^= 0x01;
            assert_eq!(
                check_staged(&flash, &unit_of(&payload), 3000, crc32(&payload)),
                Err(ImageError::PayloadCrc)
            );
        }

        /// The CAN path's half of the check: an image spanning several erase
        /// blocks hashes to the CRC of the bytes as sent, although its vector
        /// unit still reads erased in flash.
        #[test]
        fn crc_covers_multi_block_image() {
            let size = 3 * crate::memory_map::FLASH_BLOCK_SIZE + 100;
            let payload = valid_payload(size as usize);
            let flash = flash_with_staged_image(&payload);
            assert_eq!(
                staged_crc(&flash, &unit_of(&payload), size),
                Ok(crc32(&payload))
            );
            // The flash bytes under the vector unit are not part of it.
            let mut written = flash_with_staged_image(&payload);
            written.data[APP_BASE as usize] = 0x00;
            assert_eq!(
                staged_crc(&written, &unit_of(&payload), size),
                Ok(crc32(&payload))
            );
            // Every block after the first is: a flipped bit in the last one shows.
            written.data[(APP_BASE + size) as usize - 1] ^= 0x01;
            assert_ne!(
                staged_crc(&written, &unit_of(&payload), size),
                Ok(crc32(&payload))
            );
            let faulty = FaultyFrom {
                inner: &flash,
                fail_from: APP_BASE + 2 * crate::memory_map::FLASH_BLOCK_SIZE,
            };
            assert_eq!(
                staged_crc(&faulty, &unit_of(&payload), size),
                Err(ReadError::OutOfBounds)
            );
        }

        /// A read failure part-way through the image is reported, not hidden.
        #[test]
        fn propagates_read_errors() {
            let payload = valid_payload(4096);
            let flash = flash_with_staged_image(&payload);
            let faulty = FaultyFrom {
                inner: &flash,
                fail_from: APP_BASE + 1024,
            };
            assert_eq!(
                check_staged(&faulty, &unit_of(&payload), 4096, crc32(&payload)),
                Err(ImageError::Read(ReadError::OutOfBounds))
            );
        }
    }

    // --- Update-in-progress marker ------------------------------------------

    fn install_marker(flash: &mut FakeFlash) {
        let at = PENDING_MARKER_ADDR as usize;
        flash.data[at..at + PENDING_MARKER_LEN].copy_from_slice(&PENDING_MARKER);
    }

    fn erase_block(flash: &mut FakeFlash, addr: u32) {
        let at = addr as usize;
        flash.data[at..at + crate::memory_map::FLASH_BLOCK_SIZE as usize].fill(ERASED);
    }

    mod marker {
        use super::*;

        /// The bytes the C++ bootloader programs (`image_header.h`): its magic,
        /// then the complement, at block offset 0x10.
        #[test]
        fn layout_matches_cpp() {
            assert_eq!(PENDING_MARKER_ADDR, METADATA_ADDR + 0x10);
            assert_eq!(
                PENDING_MARKER,
                [0xA5, 0xF1, 0x07, 0xB0, 0x5A, 0x0E, 0xF8, 0x4F]
            );
        }

        /// A completed update leaves the marker beside its record: the record
        /// decides, the marker is irrelevant.
        #[test]
        fn beside_valid_record_boots() {
            let mut flash = flash_with_valid_image(1024);
            install_marker(&mut flash);
            assert!(validate_image(&flash).is_ok());
            assert_eq!(app_bootable(&flash), Ok(true));
        }

        /// The marker with no valid record parks, whatever the slot holds.
        #[test]
        fn without_record_parks() {
            // A whole, plausible image and no record: the fallback would boot
            // it, the marker says an update never finished.
            let mut flash = erased_flash();
            install_app(&mut flash, &valid_payload(1024));
            assert_eq!(app_bootable(&flash), Ok(true));
            install_marker(&mut flash);
            assert_eq!(app_bootable(&flash), Ok(false));
            // Same with a torn record (header CRC fails).
            let mut flash = flash_with_valid_image(1024);
            install_marker(&mut flash);
            flash.data[METADATA_ADDR as usize + 0xC] ^= 0xFF;
            assert_eq!(app_bootable(&flash), Ok(false));
        }

        /// A torn marker write matches at most one word: it is no marker, and at
        /// that instant the app slot is still intact.
        #[test]
        fn torn_is_no_marker() {
            for torn in [0..4, 4..8] {
                let mut flash = erased_flash();
                install_app(&mut flash, &valid_payload(1024));
                let at = PENDING_MARKER_ADDR as usize;
                flash.data[at + torn.start..at + torn.end].copy_from_slice(&PENDING_MARKER[torn]);
                assert_eq!(app_bootable(&flash), Ok(true));
            }
        }
    }

    mod update_start_plan {
        use super::*;

        /// Marker in place and a blank record area: nothing is erased.
        #[test]
        fn keeps_interrupted_updates_marker() {
            let mut flash = erased_flash();
            install_marker(&mut flash);
            // Whatever the slot holds — here a partial image whose SP word looks
            // fine — the marker stays.
            install_app(&mut flash, &valid_payload(1024));
            assert_eq!(update_start_plan(&flash), Ok(UpdateStart::MarkerInPlace));
        }

        /// A slot that boots keeps its app block until the marker is in.
        #[test]
        fn bootable_slot_erases_metadata_only() {
            // Valid record, with or without the marker of the update that wrote it.
            let mut flash = flash_with_valid_image(1024);
            assert_eq!(update_start_plan(&flash), Ok(UpdateStart::EraseMetadata));
            install_marker(&mut flash);
            assert_eq!(update_start_plan(&flash), Ok(UpdateStart::EraseMetadata));
            // No record, no marker, plausible SP word: the fallback boots it.
            let mut flash = erased_flash();
            install_app(&mut flash, &valid_payload(1024));
            assert_eq!(update_start_plan(&flash), Ok(UpdateStart::EraseMetadata));
        }

        /// A slot that does not boot loses its `APP_BASE` block first.
        #[test]
        fn unbootable_slot_erases_app_first() {
            assert_eq!(
                update_start_plan(&erased_flash()),
                Ok(UpdateStart::EraseAppThenMetadata)
            );
            // Record present, payload corrupt.
            let mut flash = flash_with_valid_image(1024);
            flash.data[APP_BASE as usize + 512] ^= 0xFF;
            assert_eq!(
                update_start_plan(&flash),
                Ok(UpdateStart::EraseAppThenMetadata)
            );
            // Marker and a torn record: the record area is not blank, so the
            // block must be erased, and the slot is not bootable.
            let mut flash = flash_with_valid_image(1024);
            install_marker(&mut flash);
            flash.data[METADATA_ADDR as usize + 0xC] ^= 0xFF;
            assert_eq!(
                update_start_plan(&flash),
                Ok(UpdateStart::EraseAppThenMetadata)
            );
        }

        /// A flash too short to hold the metadata block is a read error.
        #[test]
        fn propagates_read_errors() {
            let flash = FakeFlash {
                data: vec![0xFF; METADATA_ADDR as usize],
            };
            assert_eq!(update_start_plan(&flash), Err(ReadError::OutOfBounds));
        }
    }

    mod power_loss {
        use super::*;

        /// Replays an update over a bootable old image, step by step in the order
        /// the bootloader performs it, and asks after each step what a reset at
        /// that instant would boot. Only the intact old image (before the marker
        /// is in) and the committed new one may boot.
        #[test]
        fn bootable_slot_never_boots_partial() {
            let old = valid_payload(6000);
            let mut new: Vec<u8> = valid_payload(5000).iter().map(|b| b ^ 0x5A).collect();
            new[..VECTOR_UNIT_LEN].copy_from_slice(&valid_payload(8));
            let mut flash = erased_flash();
            install_app(&mut flash, &old);
            install_meta(&mut flash, &MetadataRecord::for_image(6000, crc32(&old)));
            assert_eq!(update_start_plan(&flash), Ok(UpdateStart::EraseMetadata));

            // Metadata block erased, marker not yet in: the old image is whole
            // and still boots through the SP-word fallback.
            erase_block(&mut flash, METADATA_ADDR);
            assert_eq!(app_bootable(&flash), Ok(true));
            install_marker(&mut flash);
            assert_eq!(app_bootable(&flash), Ok(false));

            // App blocks erased, first block first; the old tail is still there
            // after the first one.
            erase_block(&mut flash, APP_BASE);
            assert_eq!(app_bootable(&flash), Ok(false));
            erase_block(&mut flash, APP_BASE + 2048);
            erase_block(&mut flash, APP_BASE + 4096);
            assert_eq!(app_bootable(&flash), Ok(false));

            // Block 0 programmed without its vector unit, then the rest.
            let base = APP_BASE as usize;
            flash.data[base + VECTOR_UNIT_LEN..base + 2048]
                .copy_from_slice(&new[VECTOR_UNIT_LEN..2048]);
            assert_eq!(app_bootable(&flash), Ok(false));
            flash.data[base + 2048..base + 5000].copy_from_slice(&new[2048..]);
            assert_eq!(app_bootable(&flash), Ok(false));
            assert_eq!(
                check_staged(&flash, &unit_of(&new), 5000, crc32(&new)),
                Ok(())
            );

            // Commit, step 1: the vector unit. The image is whole, the record is
            // not there yet: the marker parks.
            flash.data[base..base + VECTOR_UNIT_LEN].copy_from_slice(&new[..VECTOR_UNIT_LEN]);
            assert_eq!(app_bootable(&flash), Ok(false));
            // Commit, step 2: the record, torn, then whole.
            let record = MetadataRecord::for_image(5000, crc32(&new));
            let meta = METADATA_ADDR as usize;
            flash.data[meta..meta + 8].copy_from_slice(&record.to_bytes()[..8]);
            assert_eq!(app_bootable(&flash), Ok(false));
            install_meta(&mut flash, &record);
            assert_eq!(app_bootable(&flash), Ok(true));
        }

        /// The deferred vector unit closes the same windows on its own: with the
        /// marker lost (a marginal program that later reads erased), every state
        /// before the commit still parks, because the SP word reads erased.
        #[test]
        fn vector_unit_parks_without_marker() {
            let new = valid_payload(5000);
            let mut flash = erased_flash();
            let base = APP_BASE as usize;
            flash.data[base + VECTOR_UNIT_LEN..base + 2048]
                .copy_from_slice(&new[VECTOR_UNIT_LEN..2048]);
            assert_eq!(app_bootable(&flash), Ok(false));
            flash.data[base + 2048..base + 5000].copy_from_slice(&new[2048..]);
            assert_eq!(app_bootable(&flash), Ok(false));
        }

        /// An update over a slot that does not boot: the `APP_BASE` block goes
        /// before the metadata block, so the old SP word is gone before a stale
        /// record or marker is.
        #[test]
        fn unbootable_slot_stays_parked() {
            // A whole image under a record whose CRC no longer matches.
            let mut flash = flash_with_valid_image(6000);
            flash.data[APP_BASE as usize + 3000] ^= 0xFF;
            assert_eq!(
                update_start_plan(&flash),
                Ok(UpdateStart::EraseAppThenMetadata)
            );
            erase_block(&mut flash, APP_BASE);
            assert_eq!(app_bootable(&flash), Ok(false));
            erase_block(&mut flash, METADATA_ADDR);
            assert_eq!(app_bootable(&flash), Ok(false));
            install_marker(&mut flash);
            assert_eq!(app_bootable(&flash), Ok(false));
            // A power loss here, then a retried update: the marker is kept.
            assert_eq!(update_start_plan(&flash), Ok(UpdateStart::MarkerInPlace));
        }
    }

    // --- Faulty readers propagate, never panic ----------------------------

    /// A flash too short to hold the metadata block: the read error of the
    /// metadata read is propagated.
    #[test]
    fn truncated_flash_propagates_read_error() {
        let flash = FakeFlash {
            data: vec![0xFF; METADATA_ADDR as usize],
        };
        assert_eq!(
            validate_image(&flash),
            Err(ImageError::Read(ReadError::OutOfBounds))
        );
    }

    #[test]
    fn read_failure_mid_payload_propagates() {
        let flash = flash_with_valid_image(4096);
        // Metadata + vector-table reads succeed; payload streaming hits the fault.
        let faulty = FaultyFrom {
            inner: &flash,
            fail_from: APP_BASE + 1024,
        };
        assert_eq!(
            validate_image(&faulty),
            Err(ImageError::Read(ReadError::OutOfBounds))
        );
    }

    // --- Fallback SP-word check (R11) --------------------------------------

    mod stock_sp_word_plausible {
        use super::*;

        #[test]
        fn accepts_sram_pointer() {
            let flash = flash_with_vector_words(0x2000_1234, VALID_ENTRY);
            assert_eq!(stock_sp_word_plausible(&flash), Ok(true));
        }

        #[test]
        fn rejects_erased_and_non_sram() {
            assert_eq!(stock_sp_word_plausible(&erased_flash()), Ok(false));
            let flash = flash_with_vector_words(0x1FFF_FFFC, VALID_ENTRY);
            assert_eq!(stock_sp_word_plausible(&flash), Ok(false));
        }
    }

    #[test]
    fn app_bootable_valid_image() {
        assert_eq!(app_bootable(&flash_with_valid_image(1024)), Ok(true));
    }

    /// With no metadata, `app_bootable` falls back on the SP-word check.
    #[test]
    fn app_bootable_accepts_missing_metadata() {
        // SWD-flashed app, no metadata: plausible SP word → bootable.
        let mut flash = erased_flash();
        install_app(&mut flash, &valid_payload(1024));
        assert_eq!(app_bootable(&flash), Ok(true));
    }

    /// With a corrupt header CRC, `app_bootable` falls back on the SP-word
    /// check.
    #[test]
    fn app_bootable_accepts_corrupt_header() {
        let mut flash = flash_with_valid_image(1024);
        flash.data[METADATA_ADDR as usize + 0xC] ^= 0xFF; // break header_crc32
        assert_eq!(app_bootable(&flash), Ok(true));
    }

    /// Empty flash is not bootable.
    #[test]
    fn app_bootable_rejects_empty_flash() {
        assert_eq!(app_bootable(&erased_flash()), Ok(false));
    }

    /// No SP-word fallback for a failure past the header: the slot is not
    /// bootable.
    #[test]
    fn app_bootable_rejects_later_failures() {
        // Valid metadata header but oversize image: fail closed even though
        // the SP word is plausible (R11 restricts fallback to magic/header).
        let mut flash = flash_with_valid_image(1024);
        install_meta(&mut flash, &MetadataRecord::for_image(APP_SLOT_SIZE + 1, 0));
        assert_eq!(app_bootable(&flash), Ok(false));
        // Same for a payload-CRC failure.
        let mut flash = flash_with_valid_image(1024);
        flash.data[APP_BASE as usize + 512] ^= 0xFF;
        assert_eq!(app_bootable(&flash), Ok(false));
    }

    #[test]
    fn app_bootable_propagates_read_errors() {
        let flash = FakeFlash {
            data: vec![0xFF; METADATA_ADDR as usize],
        };
        assert_eq!(app_bootable(&flash), Err(ReadError::OutOfBounds));
    }
}
