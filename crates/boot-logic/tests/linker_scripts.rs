//! Linker-script agreement: the three `memory.x` files against `boot_logic::memory_map`.
//!
//! The partition literals live in `memory_map.rs` and again in each linker script, where the
//! compiler cannot compare them. These tests read each script's `FLASH` region and fail when it
//! drifts from the constants.
//!
//! Covers:       `FLASH` ORIGIN and LENGTH of `bootloader/memory.x` (the shipped, lean length),
//!               `demo-app/memory.x` and `crates/ra4m1-hal/memory.x`.
//! Not covered:  the bootloader's debug-flavor length (a bench-only layout that overlaps the
//!               app slot on purpose); the `RAM` regions; section placement (`.ofs` is
//!               ASSERTed in the bootloader script and byte-checked in CI).

use boot_logic::memory_map::{APP_BASE, APP_SLOT_SIZE, BOOT_SIZE, CODE_FLASH_BASE};

const BOOTLOADER_SCRIPT: &str = include_str!("../../../bootloader/memory.x");
const DEMO_APP_SCRIPT: &str = include_str!("../../../demo-app/memory.x");
const HAL_EXAMPLES_SCRIPT: &str = include_str!("../../ra4m1-hal/memory.x");

/// The `FLASH` region of a linker script, in bytes.
#[derive(Debug, PartialEq, Eq)]
struct FlashRegion {
    origin: u32,
    /// The length the shipped image links with: of `DEFINED(sym) ? debug : lean`, the lean
    /// value.
    length: u32,
}

/// Reads the `FLASH : ORIGIN = ..., LENGTH = ...` line of `script`'s `MEMORY` command.
///
/// Comments are removed first, so nothing here depends on their wording.
fn flash_region(script: &str) -> Result<FlashRegion, String> {
    let code = without_block_comments(script)?;
    let (_, after_memory) = code
        .split_once("MEMORY")
        .ok_or("no MEMORY command outside comments")?;
    let (_, after_brace) = after_memory.split_once('{').ok_or("no `{` after MEMORY")?;
    let (regions, _) = after_brace.split_once('}').ok_or("no `}` closing MEMORY")?;

    let attributes = regions
        .lines()
        .filter_map(|line| line.split_once(':'))
        .find(|(name, _)| name.trim() == "FLASH")
        .map(|(_, attributes)| attributes)
        .ok_or("no `FLASH : ...` line inside MEMORY")?;
    let (origin, length) = attributes
        .split_once(',')
        .ok_or("the FLASH line has no `,` between ORIGIN and LENGTH")?;

    Ok(FlashRegion {
        origin: number(attribute(origin, "ORIGIN")?)?,
        length: number(shipped_value(attribute(length, "LENGTH")?))?,
    })
}

/// `script` with every `/* ... */` comment removed.
fn without_block_comments(script: &str) -> Result<String, String> {
    let mut code = String::new();
    let mut rest = script;
    while let Some((before, comment_onward)) = rest.split_once("/*") {
        code.push_str(before);
        let (_, after) = comment_onward
            .split_once("*/")
            .ok_or("unterminated `/*` comment")?;
        rest = after;
    }
    code.push_str(rest);
    Ok(code)
}

/// The value of a `KEY = value` attribute, after checking the key.
fn attribute<'a>(text: &'a str, key: &str) -> Result<&'a str, String> {
    let (found, value) = text
        .split_once('=')
        .ok_or(format!("the FLASH line has no `{key} = ...`"))?;
    if found.trim() != key {
        return Err(format!(
            "expected `{key}` on the FLASH line, found `{}`",
            found.trim()
        ));
    }
    Ok(value.trim())
}

/// Of `DEFINED(sym) ? debug : lean`, the lean (symbol undefined) value; a plain value as is.
fn shipped_value(expression: &str) -> &str {
    match expression.split_once('?') {
        Some((_, branches)) => branches.rsplit_once(':').map_or(branches, |(_, lean)| lean),
        None => expression,
    }
    .trim()
}

/// A linker-script integer: hex (`0x...`) or decimal, with an optional `K` or `M` suffix.
fn number(text: &str) -> Result<u32, String> {
    let (digits, scale) = if let Some(digits) = text.strip_suffix('K') {
        (digits, 1024)
    } else if let Some(digits) = text.strip_suffix('M') {
        (digits, 1024 * 1024)
    } else {
        (text, 1)
    };
    let value = match digits.strip_prefix("0x") {
        Some(hex) => u32::from_str_radix(hex, 16),
        None => digits.parse(),
    }
    .map_err(|err| format!("`{text}` is not a linker-script integer: {err}"))?;
    value
        .checked_mul(scale)
        .ok_or(format!("`{text}` overflows 32 bits"))
}

/// Parses `script`, naming `path` in the failure message.
fn flash_region_of(path: &str, script: &str) -> FlashRegion {
    flash_region(script).unwrap_or_else(|err| panic!("{path}: {err}"))
}

#[test]
fn bootloader_fills_boot_region() {
    assert_eq!(
        flash_region_of("bootloader/memory.x", BOOTLOADER_SCRIPT),
        FlashRegion {
            origin: CODE_FLASH_BASE,
            length: BOOT_SIZE,
        },
        "bootloader/memory.x FLASH (lean) must be CODE_FLASH_BASE / BOOT_SIZE of memory_map.rs"
    );
}

#[test]
fn demo_app_fills_app_slot() {
    assert_eq!(
        flash_region_of("demo-app/memory.x", DEMO_APP_SCRIPT),
        FlashRegion {
            origin: APP_BASE,
            length: APP_SLOT_SIZE,
        },
        "demo-app/memory.x FLASH must be APP_BASE / APP_SLOT_SIZE of memory_map.rs"
    );
}

#[test]
fn hal_examples_fill_app_slot() {
    assert_eq!(
        flash_region_of("crates/ra4m1-hal/memory.x", HAL_EXAMPLES_SCRIPT),
        FlashRegion {
            origin: APP_BASE,
            length: APP_SLOT_SIZE,
        },
        "crates/ra4m1-hal/memory.x FLASH must be APP_BASE / APP_SLOT_SIZE of memory_map.rs"
    );
}

mod parser {
    use super::{flash_region, FlashRegion};

    #[test]
    fn reads_suffixes_and_ternary() {
        let script = "MEMORY\n{\n  FLASH : ORIGIN = 0x00000000, LENGTH = DEFINED(dbg) ? 32K : 16K\n  RAM : ORIGIN = 0x20000000, LENGTH = 32K\n}\n";
        assert_eq!(
            flash_region(script),
            Ok(FlashRegion {
                origin: 0,
                length: 0x4000,
            })
        );
    }

    #[test]
    fn ignores_commented_regions() {
        let script = "/* MEMORY { FLASH : ORIGIN = 1, LENGTH = 2 } */\nMEMORY { }\n";
        assert_eq!(
            flash_region(script),
            Err("no `FLASH : ...` line inside MEMORY".to_owned())
        );
    }

    #[test]
    fn reports_missing_length() {
        let script = "MEMORY\n{\n  FLASH : ORIGIN = 0x4000\n}\n";
        assert_eq!(
            flash_region(script),
            Err("the FLASH line has no `,` between ORIGIN and LENGTH".to_owned())
        );
    }
}
