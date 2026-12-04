#!/usr/bin/env bash
# Build the release firmware and export flashable .elf/.bin/.hex artifacts into out/.
#
# Builds the bootloader and the demo app for thumbv7em-none-eabihf, copies each ELF to out/,
# converts it to .bin and .hex, and applies CI's two gates to bootloader.bin: the 16384 B
# size gate (the 16 KB region shared with the C++ bootloader) and the option-byte check (the
# 64 bytes at flash 0x400 against the stock dump).
# Runs anywhere with the pinned Rust toolchain (Git Bash / WSL / Linux / CI).
#
# Errors:      `set -euo pipefail` — the first failing step aborts the script; exits 1 when
#              bootloader.bin exceeds the size gate or its option bytes differ from the stock
#              dump.
# Depends on:  llvm-objcopy / llvm-size from the toolchain's llvm-tools component (already
#              required by rust-toolchain.toml) — same tool CI uses; scripts/expected-ofs.txt
#              (the stock option bytes, shared with CI).
# See also:    scripts/build-out.ps1 (the PowerShell 7+ port).
#
# Usage:  bash scripts/build-out.sh
set -euo pipefail

cd "$(dirname "$0")/.."

TARGET=thumbv7em-none-eabihf
OUT=out
# boot_logic::memory_map::BOOT_SIZE; .github/workflows/ci.yml SIZE_GATE_BYTES.
BOOT_GATE_BYTES=16384
# OFS0/OFS1/Security-MPU option bytes, flash 0x400..0x43F, byte-identical to the stock
# bootloader dump (bootloader/src/ofs.rs). The expected bytes are the hex digits of
# scripts/expected-ofs.txt, which CI reads too; its line breaks carry no meaning.
OFS_OFFSET=1024
OFS_LEN=64
EXPECTED_OFS_HEX="$(tr -d ' \r\n' < scripts/expected-ofs.txt)"
HOST="$(rustc -vV | sed -n 's/host: //p')"
OBJCOPY="$(rustc --print sysroot)/lib/rustlib/$HOST/bin/llvm-objcopy"
SIZE="$(rustc --print sysroot)/lib/rustlib/$HOST/bin/llvm-size"

# Two invocations, as in CI: built together, cargo unifies features and demo-app's
# defmt-enabled dependencies pull defmt calls into the lean bootloader, which then fails to link.
cargo build --release --target "$TARGET" -p bootloader
cargo build --release --target "$TARGET" -p demo-app

mkdir -p "$OUT"
for crate in bootloader demo-app; do
  elf="target/$TARGET/release/$crate"
  cp "$elf" "$OUT/$crate.elf"
  # 0xFF, the erased state, in the gap below the option bytes: the .bin then
  # holds what the .hex and the ELF leave unprogrammed there.
  "$OBJCOPY" -O binary --gap-fill 0xff "$elf" "$OUT/$crate.bin"
  "$OBJCOPY" -O ihex   "$elf" "$OUT/$crate.hex"
done

echo
echo "Artifacts written to $OUT/:"
ls -l "$OUT"/bootloader.* "$OUT"/demo-app.*
echo
echo "Sizes:"
"$SIZE" target/"$TARGET"/release/bootloader target/"$TARGET"/release/demo-app

boot_bytes="$(wc -c < "$OUT/bootloader.bin")"
echo
echo "bootloader.bin: $boot_bytes B / $BOOT_GATE_BYTES B gate"
if [ "$boot_bytes" -gt "$BOOT_GATE_BYTES" ]; then
  echo "error: bootloader.bin exceeds the $BOOT_GATE_BYTES B bootloader region" >&2
  exit 1
fi

# A wrong byte here can brick the board (SPEC §1.5), so a mismatch is as fatal as in CI.
actual_ofs_hex="$(od -An -v -tx1 -j "$OFS_OFFSET" -N "$OFS_LEN" "$OUT/bootloader.bin" | tr -d ' \n')"
if [ "$actual_ofs_hex" != "$EXPECTED_OFS_HEX" ]; then
  echo "error: bootloader.bin option bytes at flash 0x400..0x43F differ from the stock dump" >&2
  echo "  expected: $EXPECTED_OFS_HEX" >&2
  echo "  actual:   $actual_ofs_hex" >&2
  exit 1
fi
echo "bootloader.bin: option bytes 0x400..0x43F match the stock dump"
