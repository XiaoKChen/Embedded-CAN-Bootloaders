# Build the release firmware and export flashable .elf/.bin/.hex artifacts into out/.
#
# PowerShell 7+ port of build-out.sh for Windows: builds the bootloader and the demo app,
# copies each ELF to out/, converts it to .bin and .hex, and applies CI's two gates to
# bootloader.bin: the 16384 B size gate (the 16 KB region shared with the C++ bootloader) and
# the option-byte check (the 64 bytes at flash 0x400 against the stock dump).
#
# Errors:      `$ErrorActionPreference = 'Stop'`; a failed cargo build throws with its exit
#              code, and a bootloader.bin over the size gate or with option bytes that differ
#              from the stock dump throws.
# Depends on:  llvm-objcopy.exe / llvm-size.exe from the toolchain's llvm-tools component
#              (already required by rust-toolchain.toml) — same tool CI uses;
#              scripts/expected-ofs.txt (the stock option bytes, shared with CI).
# See also:    scripts/build-out.sh.
#
# Usage:  pwsh scripts/build-out.ps1   (or right-click > Run with PowerShell)
$ErrorActionPreference = 'Stop'

Set-Location (Join-Path $PSScriptRoot '..')

$Target = 'thumbv7em-none-eabihf'
$Out = 'out'
# boot_logic::memory_map::BOOT_SIZE; .github/workflows/ci.yml SIZE_GATE_BYTES.
$BootGateBytes = 16384
# OFS0/OFS1/Security-MPU option bytes, flash 0x400..0x43F, byte-identical to the stock
# bootloader dump (bootloader/src/ofs.rs). The expected bytes are the hex digits of
# scripts/expected-ofs.txt, which CI reads too; its line breaks carry no meaning.
$OfsOffset = 0x400
$OfsLength = 64
$ExpectedOfsHex = (Get-Content -Raw 'scripts/expected-ofs.txt') -replace '\s', ''
$Host_ = (& rustc -vV | Select-String '^host: ').Line -replace '^host: ', ''
$Sysroot = (& rustc --print sysroot).Trim()
$BinDir = Join-Path $Sysroot "lib\rustlib\$Host_\bin"
$Objcopy = Join-Path $BinDir 'llvm-objcopy.exe'
$Size = Join-Path $BinDir 'llvm-size.exe'

# Two invocations, as in CI: built together, cargo unifies features and demo-app's
# defmt-enabled dependencies pull defmt calls into the lean bootloader, which then fails to link.
foreach ($crate in 'bootloader', 'demo-app') {
    & cargo build --release --target $Target -p $crate
    if ($LASTEXITCODE -ne 0) { throw "cargo build -p $crate failed ($LASTEXITCODE)" }
}

New-Item -ItemType Directory -Force -Path $Out | Out-Null
foreach ($crate in 'bootloader', 'demo-app') {
    $elf = "target/$Target/release/$crate"
    Copy-Item $elf "$Out/$crate.elf" -Force
    # 0xFF, the erased state, in the gap below the option bytes: the .bin then
    # holds what the .hex and the ELF leave unprogrammed there.
    & $Objcopy -O binary --gap-fill 0xff $elf "$Out/$crate.bin"
    & $Objcopy -O ihex   $elf "$Out/$crate.hex"
}

Write-Host ''
Write-Host "Artifacts written to $Out/:"
Get-ChildItem "$Out/bootloader.*", "$Out/demo-app.*" | Select-Object Name, Length | Format-Table | Out-Host
Write-Host ''
Write-Host 'Sizes:'
& $Size "target/$Target/release/bootloader" "target/$Target/release/demo-app"

$BootBytes = (Get-Item "$Out/bootloader.bin").Length
Write-Host ''
Write-Host "bootloader.bin: $BootBytes B / $BootGateBytes B gate"
if ($BootBytes -gt $BootGateBytes) {
    throw "bootloader.bin exceeds the $BootGateBytes B bootloader region"
}

# A wrong byte here can brick the board (SPEC §1.5), so a mismatch is as fatal as in CI.
$BootImage = [System.IO.File]::ReadAllBytes((Resolve-Path "$Out/bootloader.bin").Path)
$OfsBytes = $BootImage | Select-Object -Skip $OfsOffset -First $OfsLength
$ActualOfsHex = -join ($OfsBytes | ForEach-Object { $_.ToString('x2') })
if ($ActualOfsHex -ne $ExpectedOfsHex) {
    Write-Host "  expected: $ExpectedOfsHex"
    Write-Host "  actual:   $ActualOfsHex"
    throw 'bootloader.bin option bytes at flash 0x400..0x43F differ from the stock dump'
}
Write-Host 'bootloader.bin: option bytes 0x400..0x43F match the stock dump'
