//! Unit serial record v1 parsing: the per-board serial provisioned at flash time.
//!
//! A board's unit serial (e.g. `A7-000-IDU`) is written into data flash next to the DFU config
//! block when the board is flashed. The bootloader reports it over CAN (`protocol`'s SERIAL
//! command) and as the USB DFU serial-number string (`dfu`). The caller (the bootloader, behind
//! the data-flash read gate of SPEC §2.4/R34) hands in the raw bytes; parsing never touches
//! hardware and never panics on any byte pattern.
//!
//! Owns:        the record layout and its offset from the config base — a **frozen external
//!              contract**, identical on every bootloader variant and shared with the
//!              provisioning flasher and with applications, which read the same record.
//! Not here:    the config base on this chip (`dfu_config`) and the check that the record lies
//!              in its data-flash block (`memory_map`); reading data flash and the readability
//!              gate (the bootloader); writing the record — firmware only ever reads it.
//! Invariants:  total over arbitrary input — every byte pattern yields a serial or a
//!              [`ParseError`]. Every byte of a serial is printable ASCII (`0x20..=0x7E`), so
//!              no control character reaches a CAN reply or a USB string; the naming pattern
//!              is not checked. The record is independent of the DFU config block: either may
//!              be valid without the other.
//! Errors:      [`ParseError`], in check order length of the input, magic, version, serial
//!              length, CRC, serial characters; callers treat every one as "no serial".
//! Depends on:  `crc32`.
//! See also:    `dfu_config.rs` (the block at the config base); `memory_map.rs` (the
//!              placement checks); `protocol.rs`; `dfu.rs`.
//!
//! Layout, little-endian, 44 bytes at the config base + [`SERIAL_RECORD_OFFSET`]:
//!
//! | Offset | Field | Value |
//! |---|---|---|
//! | `0x00` | `u32` magic | [`SERIAL_RECORD_MAGIC`] |
//! | `0x04` | `u8` version | [`SERIAL_RECORD_VERSION`] |
//! | `0x05` | `u8` serial_len | 0..=32; 0 = no serial |
//! | `0x06` | `u16` reserved | `0xFFFF`, ignored on read |
//! | `0x08` | `char[32]` serial | printable ASCII, `0xFF` past serial_len, not NUL-terminated |
//! | `0x28` | `u32` crc32 | CRC-32/IEEE over bytes `0x00..0x28` |

/// Offset of the record from the config base, the address of the DFU config block.
pub const SERIAL_RECORD_OFFSET: u32 = 0x100;

/// Record magic at offset 0, u32 LE.
pub const SERIAL_RECORD_MAGIC: u32 = 0xDF5E_71A1;

/// The one record version.
pub const SERIAL_RECORD_VERSION: u8 = 1;

/// Record length in bytes.
pub const SERIAL_RECORD_LEN: usize = 44;

/// Longest serial in bytes: the width of the record's serial field.
pub const SERIAL_MAX_LEN: usize = 32;

/// The bytes a serial may hold: printable ASCII, space to tilde.
const SERIAL_CHARS: core::ops::RangeInclusive<u8> = 0x20..=0x7E;

const VERSION_OFFSET: usize = 0x04;
const SERIAL_LEN_OFFSET: usize = 0x05;
const SERIAL_OFFSET: usize = 0x08;
const CRC_OFFSET: usize = 0x28;

const _: () = assert!(
    SERIAL_OFFSET + SERIAL_MAX_LEN == CRC_OFFSET && CRC_OFFSET + 4 == SERIAL_RECORD_LEN,
    "the serial field ends at the CRC, and the CRC ends the record"
);

/// Why a record was rejected, in check order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ParseError {
    /// Input shorter than [`SERIAL_RECORD_LEN`].
    Truncated,
    /// Magic ≠ [`SERIAL_RECORD_MAGIC`] (covers blank flash: all-`0xFF`/all-`0x00`).
    Magic,
    /// Version byte ≠ [`SERIAL_RECORD_VERSION`].
    Version,
    /// Serial length byte > [`SERIAL_MAX_LEN`].
    Len,
    /// The CRC-32 does not match the covered bytes.
    Crc,
    /// One of the serial_len serial bytes is not printable ASCII
    /// (`0x20..=0x7E`).
    Chars,
}

/// A board's unit serial: 0..=32 bytes of printable ASCII, empty when the board has none.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnitSerial {
    /// The serial's bytes, `0x00` past `len`.
    text: [u8; SERIAL_MAX_LEN],
    /// Valid bytes in `text`, 0..=32.
    len: u8,
}

impl UnitSerial {
    /// No serial: what an absent, invalid or unreadable record gives, and a valid one whose
    /// serial length is 0.
    pub const NONE: Self = Self {
        text: [0x00; SERIAL_MAX_LEN],
        len: 0,
    };

    /// The serial's bytes; empty when the board has none.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        self.text.get(..usize::from(self.len)).unwrap_or(&[])
    }
}

impl Default for UnitSerial {
    fn default() -> Self {
        Self::NONE
    }
}

/// Parse a raw record. `record` may be longer than the record itself; trailing bytes are
/// ignored. Never panics on any input.
///
/// # Errors
/// The first check that fails, in the order input length, magic, version, serial length,
/// CRC-32, serial characters.
pub fn parse(record: &[u8]) -> Result<UnitSerial, ParseError> {
    let record = record
        .first_chunk::<SERIAL_RECORD_LEN>()
        .ok_or(ParseError::Truncated)?;
    let (covered, stored_crc) = record.split_at(CRC_OFFSET);
    if !covered.starts_with(&SERIAL_RECORD_MAGIC.to_le_bytes()) {
        return Err(ParseError::Magic);
    }
    if record[VERSION_OFFSET] != SERIAL_RECORD_VERSION {
        return Err(ParseError::Version);
    }
    let len = record[SERIAL_LEN_OFFSET];
    let serial = record[SERIAL_OFFSET..CRC_OFFSET]
        .get(..usize::from(len))
        .ok_or(ParseError::Len)?;
    if crate::crc32::crc32(covered).to_le_bytes() != stored_crc {
        return Err(ParseError::Crc);
    }
    if !serial.iter().all(|byte| SERIAL_CHARS.contains(byte)) {
        return Err(ParseError::Chars);
    }
    let mut text = [0x00; SERIAL_MAX_LEN];
    for (dst, &src) in text.iter_mut().zip(serial) {
        *dst = src;
    }
    Ok(UnitSerial { text, len })
}

/// The fallback in one call: `None` (data flash unproven or unread, R34) or an invalid record
/// yields [`UnitSerial::NONE`]; a valid record yields its serial.
#[must_use]
pub fn effective_serial(record: Option<&[u8]>) -> UnitSerial {
    record
        .and_then(|bytes| parse(bytes).ok())
        .unwrap_or_default()
}

/// A valid record as flash holds it, `0xFF` past the serial and in the reserved field: what
/// the provisioning flasher writes. For this crate's tests, which have no other way to a
/// provisioned [`UnitSerial`].
#[cfg(test)]
pub(crate) fn build_record(serial: &[u8]) -> [u8; SERIAL_RECORD_LEN] {
    let mut record = [0xFF_u8; SERIAL_RECORD_LEN];
    record[..4].copy_from_slice(&SERIAL_RECORD_MAGIC.to_le_bytes());
    record[VERSION_OFFSET] = SERIAL_RECORD_VERSION;
    record[SERIAL_LEN_OFFSET] = serial.len() as u8;
    record[SERIAL_OFFSET..SERIAL_OFFSET + serial.len()].copy_from_slice(serial);
    let crc = crate::crc32::crc32(&record[..CRC_OFFSET]);
    record[CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
    record
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Recompute the CRC after an edit, so that only the edited field can reject the record.
    fn reseal(record: &mut [u8; SERIAL_RECORD_LEN]) {
        let crc = crate::crc32::crc32(&record[..CRC_OFFSET]);
        record[CRC_OFFSET..].copy_from_slice(&crc.to_le_bytes());
    }

    /// The record of `A7-000-IDU` as an independent implementation writes it (Python `struct`
    /// and `zlib.crc32`): pins the layout and the CRC for every variant and for the flasher.
    const A7_000_IDU_RECORD: [u8; SERIAL_RECORD_LEN] = [
        0xA1, 0x71, 0x5E, 0xDF, 0x01, 0x0A, 0xFF, 0xFF, 0x41, 0x37, 0x2D, 0x30, 0x30, 0x30, 0x2D,
        0x49, 0x44, 0x55, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x31, 0xB3, 0x1F, 0xE1,
    ];

    #[test]
    fn valid_record_yields_serial() {
        let serial = parse(&A7_000_IDU_RECORD).expect("valid record");
        assert_eq!(serial.as_bytes(), b"A7-000-IDU");
        assert_eq!(build_record(b"A7-000-IDU"), A7_000_IDU_RECORD);
    }

    /// Serials of other lengths in the naming scheme, up to the full field.
    #[test]
    fn full_length_serial_accepted() {
        for text in [
            &b"A7-1000-IDU"[..],
            b"A7-999999-ODU",
            &[b'Z'; SERIAL_MAX_LEN],
        ] {
            let serial = parse(&build_record(text)).expect("valid record");
            assert_eq!(serial.as_bytes(), text);
        }
    }

    /// A valid record with serial length 0 is a board without a serial.
    #[test]
    fn zero_length_is_no_serial() {
        let serial = parse(&build_record(b"")).expect("valid record");
        assert_eq!(serial, UnitSerial::NONE);
        assert_eq!(serial.as_bytes(), b"");
    }

    /// A CRC-valid record with a byte outside printable ASCII in its serial is no serial,
    /// wherever the byte sits: escape, line feed, NUL, DEL and the first non-ASCII byte, the
    /// two bytes just outside the range included.
    #[test]
    fn unprintable_serial_rejected() {
        for bad in [0x1Bu8, 0x0A, 0x00, 0x7F, 0x80, 0x1F, 0xFF] {
            for position in [0, 4, 9] {
                let mut text = *b"A7-000-IDU";
                text[position] = bad;
                let record = build_record(&text);
                assert_eq!(parse(&record), Err(ParseError::Chars), "{bad:#04x}");
                assert_eq!(effective_serial(Some(&record)), UnitSerial::NONE);
            }
            // Alone, and as the last byte of a full field.
            assert_eq!(parse(&build_record(&[bad])), Err(ParseError::Chars));
            let mut full = [b'Z'; SERIAL_MAX_LEN];
            full[SERIAL_MAX_LEN - 1] = bad;
            assert_eq!(parse(&build_record(&full)), Err(ParseError::Chars));
        }
    }

    /// Any printable ASCII is a serial: the naming scheme is not enforced. A space, the
    /// punctuation, and the two ends of the range.
    #[test]
    fn space_and_punctuation_accepted() {
        for text in [
            &b"A7 000 IDU"[..],
            b"a7_000.idu/#1",
            b" ~",
            b"!\"#$%&'()*+,-./:;<=>?@[\\]^_`{|}",
        ] {
            let serial = parse(&build_record(text)).expect("valid record");
            assert_eq!(serial.as_bytes(), text);
        }
    }

    /// Only the serial_len serial bytes are checked: the `0xFF` padding behind them is not
    /// printable, and a record that says so in its length holds no serial.
    #[test]
    fn padding_is_not_a_character() {
        let mut record = build_record(b"A7-000-IDU");
        assert_eq!(record[SERIAL_OFFSET + 10], 0xFF);
        assert!(parse(&record).is_ok());
        record[SERIAL_LEN_OFFSET] = 11;
        reseal(&mut record);
        assert_eq!(parse(&record), Err(ParseError::Chars));
    }

    /// The reserved field is ignored: any value passes, as long as the CRC covers it.
    #[test]
    fn reserved_field_is_ignored() {
        let mut record = build_record(b"A7-000-IDU");
        record[0x06..0x08].copy_from_slice(&[0x12, 0x34]);
        reseal(&mut record);
        assert_eq!(
            parse(&record).expect("valid record").as_bytes(),
            b"A7-000-IDU"
        );
    }

    #[test]
    fn serial_len_33_rejected() {
        for bad in [33u8, 0x7F, 0xFF] {
            let mut record = build_record(b"A7-000-IDU");
            record[SERIAL_LEN_OFFSET] = bad;
            reseal(&mut record);
            assert_eq!(parse(&record), Err(ParseError::Len));
        }
    }

    #[test]
    fn bad_magic_rejected() {
        let mut record = build_record(b"A7-000-IDU");
        record[0] ^= 0x01;
        reseal(&mut record);
        assert_eq!(parse(&record), Err(ParseError::Magic));
        // The DFU config block's magic is not this record's.
        record[..4].copy_from_slice(&crate::dfu_config::DFU_CONFIG_MAGIC.to_le_bytes());
        reseal(&mut record);
        assert_eq!(parse(&record), Err(ParseError::Magic));
    }

    #[test]
    fn version_2_rejected() {
        for bad in [0u8, 2, 0xFF] {
            let mut record = build_record(b"A7-000-IDU");
            record[VERSION_OFFSET] = bad;
            reseal(&mut record);
            assert_eq!(parse(&record), Err(ParseError::Version));
        }
    }

    /// A CRC mismatch is rejected, whichever byte it comes from.
    #[test]
    fn bad_crc_rejected() {
        let mut covered = build_record(b"A7-000-IDU");
        covered[SERIAL_OFFSET] ^= 0x01;
        assert_eq!(parse(&covered), Err(ParseError::Crc));
        let mut stored = build_record(b"A7-000-IDU");
        stored[CRC_OFFSET] ^= 0x01;
        assert_eq!(parse(&stored), Err(ParseError::Crc));
        // The padding past the serial and the reserved field are covered too.
        let mut padding = build_record(b"A7-000-IDU");
        padding[CRC_OFFSET - 1] = 0x00;
        assert_eq!(parse(&padding), Err(ParseError::Crc));
    }

    /// Blank data flash, erased or zeroed, holds no record.
    #[test]
    fn blank_flash_rejected() {
        assert_eq!(parse(&[0xFF; SERIAL_RECORD_LEN]), Err(ParseError::Magic));
        assert_eq!(parse(&[0x00; SERIAL_RECORD_LEN]), Err(ParseError::Magic));
    }

    #[test]
    fn short_slice_rejected() {
        let record = build_record(b"A7-000-IDU");
        assert_eq!(parse(&[]), Err(ParseError::Truncated));
        assert_eq!(parse(&record[..4]), Err(ParseError::Truncated));
        assert_eq!(
            parse(&record[..SERIAL_RECORD_LEN - 1]),
            Err(ParseError::Truncated)
        );
    }

    #[test]
    fn check_order_is_fixed() {
        // Bad magic wins over a bad version.
        let mut record = build_record(b"A7-000-IDU");
        record[0] ^= 0x01;
        record[VERSION_OFFSET] = 2;
        assert_eq!(parse(&record), Err(ParseError::Magic));
        // A bad version wins over a bad length.
        let mut record = build_record(b"A7-000-IDU");
        record[VERSION_OFFSET] = 2;
        record[SERIAL_LEN_OFFSET] = 33;
        assert_eq!(parse(&record), Err(ParseError::Version));
        // A bad length wins over the CRC it also breaks.
        let mut record = build_record(b"A7-000-IDU");
        record[SERIAL_LEN_OFFSET] = 33;
        assert_eq!(parse(&record), Err(ParseError::Len));
        // A bad CRC wins over an unprintable character.
        let mut record = build_record(b"A7-000-IDU");
        record[SERIAL_OFFSET] = 0x1B;
        assert_eq!(parse(&record), Err(ParseError::Crc));
    }

    /// Bytes beyond the record are ignored.
    #[test]
    fn trailing_bytes_are_ignored() {
        let mut region = vec![0xFF_u8; 256];
        region[..SERIAL_RECORD_LEN].copy_from_slice(&build_record(b"A7-999999-ODU"));
        assert_eq!(
            parse(&region).expect("valid record").as_bytes(),
            b"A7-999999-ODU"
        );
    }

    #[test]
    fn effective_serial_falls_back() {
        // Unreadable data flash (R34).
        assert_eq!(effective_serial(None), UnitSerial::NONE);
        // No record, and a corrupt one.
        assert_eq!(
            effective_serial(Some(&[0xFF; SERIAL_RECORD_LEN])),
            UnitSerial::NONE
        );
        let mut corrupt = build_record(b"A7-000-IDU");
        corrupt[CRC_OFFSET] ^= 0x01;
        assert_eq!(effective_serial(Some(&corrupt)), UnitSerial::NONE);
        // A valid record.
        let record = build_record(b"A7-1000-IDU");
        assert_eq!(effective_serial(Some(&record)).as_bytes(), b"A7-1000-IDU");
        assert_eq!(UnitSerial::default(), UnitSerial::NONE);
    }

    /// Fault injection (rules/testing.md): no byte pattern may panic, and no single corrupted
    /// byte of a valid record leaves it valid.
    #[test]
    fn adversarial_buffers_never_panic() {
        let full = build_record(&[b's'; SERIAL_MAX_LEN]);
        for len in 0..full.len() {
            assert_eq!(parse(&full[..len]), Err(ParseError::Truncated));
        }
        for i in 0..full.len() {
            let mut corrupt = full;
            corrupt[i] ^= 0xFF;
            assert!(parse(&corrupt).is_err(), "byte {i}");
            assert_eq!(effective_serial(Some(&corrupt)), UnitSerial::NONE);
        }
        for fill in [0x00u8, 0x55, 0xAA, 0xFF] {
            let _ = parse(&[fill; 4096]); // must not panic
        }
    }
}
