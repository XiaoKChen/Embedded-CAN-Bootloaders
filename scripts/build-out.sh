#!/usr/bin/env bash
# Build the release firmware and export flashable .elf/.bin/.hex artifacts into out/.
#
# Builds the bootloader and the demo app for thumbv7em-none-eabihf, copies each ELF to out/,
# converts it to .bin and .hex, and checks bootloader.bin against the 16384 B bootloader gate
# (the 16 KB region shared with the C++ bootloader, same gate as CI).
# Runs anywhere with the pinned Rust toolchain (Git Bash / WSL / Linux / CI).
#
# Errors:      `set -euo pipefail` — the first failing step aborts the script; exits 1 when
#              bootloader.bin exceeds the gate.
# Depends on:  llvm-objcopy / llvm-size from the toolchain's llvm-tools component (already
#              required by rust-toolchain.toml) — same tool CI uses.
# See also:    scripts/build-out.ps1 (the PowerShell 7+ port).
#
# Usage:  bash scripts/build-out.sh
set -euo pipefail

cd "$(dirname "$0")/.."

TARGET=thumbv7em-none-eabihf
OUT=out
# boot_logic::memory_map::BOOT_SIZE; .github/workflows/ci.yml SIZE_GATE_BYTES.
BOOT_GATE_BYTES=16384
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
  "$OBJCOPY" -O binary "$elf" "$OUT/$crate.bin"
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
