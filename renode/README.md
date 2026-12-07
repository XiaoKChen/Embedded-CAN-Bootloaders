# Renode emulation harness (M2.5)

Boots the **real** `ra4m1-hal` example ELFs and the bootloader ELF in the
[Renode](https://github.com/renode/renode) emulator (MIT-licensed, a test-time tool only — never
linked into firmware) and proves the async executor, the peripheral drivers, and the boot/flash/CAN
protocols run against register-level models — headless and deterministically, without hardware.

This is the **full per-peripheral coverage** of `docs/plan-m2.5-renode.md`: **15 cases across 4
Robot suites** (`smoke` 2, `analog` 2, `serial` 4, `bootloader` 7), all green on Renode **v1.16.1**.
Coverage: GPT time base + GPIO (smoke), DAC12 + ADC14 (analog), SPI + I2C/RIIC + UART/SCI (serial),
and FACI-LP flash P/E + CAN0 + the VBTBKR handoff words (across a reset, in the chip's byte order) +
the handoff to an application at `0x4000` (bootloader). USB DFU stays out of scope (Renode USB is
export-only; there is no RA4M1 USBFS device model).

## Files

| File | Role |
|------|------|
| `ra4m1-uno-r4.repl` | Platform: `using` the stock `renesas-r7fa4m1a.repl`, cancels the stock `gpt`, binds the custom models at their real addresses, adds the D13/P111 LED. |
| `Ra4m1Gpt320.cs` | Custom GPT320 channel-0 model — the one missing piece. Closes three gaps in Renode's stock `RenesasRA_GPT` so the HAL's GPT compare-match time driver ticks (CCMPA → ICU event `0x57`). Compiled at runtime via `include` (no Renode rebuild). |
| `Ra4m1Dac.cs` | DAC12 @ `0x4005_E000` (DADR0 read-back + DACR.DAOE0). |
| `Ra4m1Adc.cs` | ADC14 @ `0x4005_C000` (ADCSR.ADST self-clear, ADDR[0..14], S12ADI0 → ICU `0x29`). |
| `Ra4m1Spi.cs` | SPI0 full loopback (SPCR/SPSR/SPDR, SPTI/SPRI IRQs). |
| `Ra4m1FlashLp.cs` | FACI-LP flash P/E @ `0x407E_C000` (FENTRYR mode, FSTATR1.FRDY, FCR erase/program into backing code-flash). Models no P/E timing or fetch-stall hazard (bench-only). |
| `Ra4m1Can0.cs` | CAN0 @ `0x4005_0000` bridged to the stock `CANHub`. Frame-level, not bit-level. |
| `Ra4m1Vbtbkr.cs` | VBTBKR backup registers @ `0x4001_E500`: 512 bytes that survive every reset. A 32-bit access packs the lowest address into the most significant byte, as measured on the chip. Models no PRCR write protection. |
| `MockI2CSlave.cs` | Register-file I2C slave @ `0x50` for the RIIC scan/read-back cases. |
| `smoke` / `analog` / `serial` / `bootloader` `.robot` | The four pass/fail suites (run via `renode-test`) — 15 cases total, each mirroring a bench behaviour. |
| `smoke` / `analog` / `serial` / `bootloader` `.resc` | Generic loaders for manual/interactive runs. |

## Why the custom GPT model exists

Renode v1.16.1's stock `Timers.RenesasRA_GPT` cannot drive this firmware's time base. Three gaps
(verified against the stock model source and `crates/ra4m1-embassy/src/time_driver.rs`):

1. **`GTCR.CST` is inert** — the stock model only starts a channel on a `GTSTR` write; the HAL starts
   the counter with `GTCR.CST` (`time_driver.rs` `init`).
2. **`TPCS` is ignored** — cosmetic under virtual time.
3. **No `GTCCRA` compare-match** — the HAL alarm *is* the GTCCRA compare (`GTCCRA == GTCNT` →
   GPT0 CCMPA event `0x57` → ICU `IELSR0` → NVIC `IEL0`). The stock model never raises it, so the
   alarm never fires and the executor idles forever after the first `Timer`.

`Ra4m1Gpt320.cs` models GPT320 channel 0 as a **free-running 32-bit up-counter** (wraps
`0 → 0xFFFFFFFF → 0` without reset — the HAL's software 64-bit wrap-extension needs GTCNT to keep
running past every compare) plus a `GTCCRA` compare that **pulses** the CCMPA output (the ICU treats a
peripheral event as level-sensitive, so a rising edge latches/pends and the falling edge lets the
driver's `IELSR.IR` write-zero-to-clear stick). Built on Renode's `ComparingTimer`.

## Quick check — the smoke suite (automated pass/fail)

```sh
# From the repo root, in a checkout whose path has NO spaces or parentheses
# (Renode's monitor cannot tokenize those). CI checkout paths are clean.
cargo build --release -p ra4m1-hal --example blinky_gpio --example irq_smoke
<renode-install>/renode-test renode/smoke.robot
```

Expected:

```
+++++ Finished test 'smoke.Blinky Blinks The LED At 1 Hz'   ... status OK
+++++ Finished test 'smoke.Irq Smoke Heartbeat Advances'    ... status OK
Tests finished successfully :)
```

Both cases **fail** on the stock GPT model (negative control confirmed: LED stuck HIGH; RTT WrOff
frozen at `7 → 7`) and **pass** with `Ra4m1Gpt320`, so the assertions are meaningful.

## Running every suite locally (Windows, no CI)

The four suites — `smoke.robot`, `analog.robot`, `serial.robot`, `bootloader.robot` — run headless
against a pinned Renode. To reproduce a CI-equivalent run on a dev box:

1. **Renode 1.16.1 (pinned).** Download the official Windows portable build
   `renode-1.16.1.windows-portable-dotnet.zip` from the
   [v1.16.1 release](https://github.com/renode/renode/releases/tag/v1.16.1) and unzip it (no admin;
   the bundle ships its own .NET runtime). `renode-test` needs Python 3 with the test deps —
   `pip install robotframework==6.1 robotframework-retryfailed==0.2.0 psutil==5.9.3 pyyaml==6.0.* telnetlib3==2.0.*`
   into a Python the runner can see. Confirm `renode.exe --version` prints `Renode v1.16.1`.
2. **Build the ELFs the suites `LoadELF`** (from the repo root):
   ```sh
   cargo build --release --target thumbv7em-none-eabihf -p ra4m1-hal --examples
   cargo build --release --target thumbv7em-none-eabihf -p bootloader   # lean: flash/CAN/VBTBKR cases
   cargo build --release --target thumbv7em-none-eabihf -p bootloader --features defmt \
     --target-dir target/defmt                                          # debug: the RTT log-line case
   ```
   `bootloader.robot` loads the lean (shipped) ELF for every case that updates flash or boots an
   application: the `--features defmt` image links into `0x0000`–`0x7FFF`, over the start of the
   app slot, so it refuses to erase or program below `0x8000` and never boots an application (it
   always parks). The separate `--target-dir` keeps the two ELFs from overwriting each other.
3. **Run from a checkout path with NO spaces or parentheses.** Renode's monitor cannot tokenize
   `@paths` containing them, and the suites resolve their `.cs`/`.repl`/ELF assets through
   `${CURDIR}` (an absolute path). If your working copy lives under such a path (e.g.
   `…\Work ( Normal Corporation )\…`), run the suites from a clean-path **copy** of `renode/` plus
   the built `target/…` ELFs (`target/defmt/…` included) — a junction does **not** help because Robot resolves `${CURDIR}` back
   to the real path. Then:
   ```sh
   <renode-portable>/renode-test renode/smoke.robot renode/analog.robot renode/serial.robot renode/bootloader.robot
   ```
   All 15 cases pass; a wedged machine fails on the per-test timeout rather than hanging.

## Run it (manual / interactive)

```sh
cd <repo-root>
<renode-install>/renode --console --disable-xwt --plain \
  -e '$elf=@target/thumbv7em-none-eabihf/release/examples/blinky_gpio' \
  -e 'include @renode/smoke.resc' \
  -e 'start'
# blinky:   sysbus.port1.led_d13 State        (toggles ~1 Hz virtual)
# irq_smoke: sysbus ReadDoubleWord 0x2000002C (defmt-rtt WrOff, grows each heartbeat)
```

## What each test proves (and mirrors)

- **Blinky Blinks The LED At 1 Hz** — clocks → GPT time base → executor → task → GPIO. The D13/P111
  LED toggles at 1 Hz virtual (`Assert Led Is Blinking`). Mirrors bench **S2 "1 Hz blink"**.
- **Irq Smoke Heartbeat Advances** — a software-pended `IEL2` wakes a task, then the 1 s
  `embassy-time` heartbeat keeps logging: `defmt-rtt` WrOff strictly grows. Mirrors bench **S2
  "uptime heartbeat"** / spike **S-A** "time still ticking".
- **Bootloader Hands Off To An App That Needs Interrupts** (`bootloader.robot`) — the lean
  bootloader and the `irq_smoke` example at `0x4000`, with a blank metadata block. The bootloader
  takes the SP-word fallback and jumps with interrupts masked, as the C++ `boot5` does: a CPU hook
  at the application's reset handler reads PRIMASK = 1 (it is 0 out of reset, so this also proves
  the bootloader ran first). The application enables interrupts itself, and its heartbeat then
  advances. Mirrors the boot of an SWD-flashed application without a metadata record.
- **FACI Erase Then Program Reads Back** (`bootloader.robot`) — one whole CAN update of a 16-byte
  image, each step read back from flash: ERASE programs the update-in-progress marker at
  `0x3F810` and blanks the app slot; DATA programs the image without its first 8 bytes (SP and
  reset vector), so `0x4000`/`0x4004` still read erased; VERIFY with the right CRC-32 commits
  those 8 bytes and then the record at `0x3F800`. Every command frame carries the `0xFF` fill in
  its unused bytes — the engine ignores a frame without it, as the C++ bootloader does.
- **VBTBKR Magic Survives CPU Reset And Is Consumed** / **Double Tap Magic Parks The Bootloader**
  (`bootloader.robot`) — each handoff word is written as a C/C++ program writes it, with one 32-bit
  store (`0xB007CAFE` at `0x4001E504`, `0x07738135` at `0x4001E500`), and the byte registers are
  read back: `B0 07 CA FE` and `07 73 81 35`. With the `irq_smoke` example in the application
  slot, the bootloader clears the word and stays in the bootloader: VTOR never moves to `0x4000`,
  and after the double-tap word the parked-mode LED blinks. The first case also resets the CPU
  between the store and the boot. They mirror the board run of issue #55, where the bootloader
  read the words in the wrong byte order, left the magic in place and booted the application.
- **Bootloader Arms The Double Tap Word For A 32-Bit Reader** (`bootloader.robot`) — the write
  direction: during the double-tap window the word the bootloader wrote reads `0x07738135`
  through one 32-bit load, and it is cleared when the window ends.

## Why the VBTBKR model exists

`VBTBKR` is 512 byte-wide registers, but the C bootloader, the C++ applications and the Arduino
core access a handoff word with one 32-bit load or store. Measured on an RA4M1 (over SWD and with
the CPU's own `ldr`/`str`), that access puts byte register `[n]` in bits 31:24: byte registers
`11 22 33 44` load as `0x11223344`, and a 32-bit store of `0xB007CAFE` leaves `B0 07 CA FE`. The
Rust code reads and writes the four byte registers one by one, so it has to use that order.

Until issue #55 the bootloader machine mapped a plain `Memory.ArrayMemory` there, which is
little-endian, and the Rust code used little-endian order too: the suite passed while the board
ignored a magic written by a C++ application. `Ra4m1Vbtbkr.cs` packs 16- and 32-bit accesses as the
chip does, so the suite's 32-bit `sysbus WriteDoubleWord` now stands for the C store, and the three
handoff-word cases fail if the byte order regresses on either side. The 32-bit packing is the
measured one; the model applies the same rule to a 16-bit access, which nothing here makes.

## Honesty boundaries — what this does NOT catch (stays the HIL bench's job)

- **Timing is virtual, not wall-clock.** The 3 MHz count frequency matches the HAL tick rate so blink
  is 1 Hz *in virtual seconds*, but Renode is functional, not cycle-accurate. No HOCO/clock tolerance,
  no `TPCS` divider, no timing margins.
- **No flash program/erase timing or the P/E fetch-stall hazard** (the reason `flash_lp.rs` is
  RAM-resident). A RAM-residency regression that would brick silicon passes silently in emulation.
- **No USB PHY/DFU, no CAN bit-timing, no real UART baud/framing, no analog accuracy.** The CAN0,
  SCI, ADC, and DAC models are **frame-/register-functional**, not electrical — the bench owns the
  physical layer.
- **No PRCR write protection on VBTBKR, and no VBATT power-on clear.** A handoff-word write that
  forgot the PRC1 unlock lands in the model and is dropped on silicon.
- **Chip-fact BENCH-VERIFY items** are not exercised here, and a model coded from the same
  assumptions would pass circularly: the drivers' **ICU event numbers** and **SCI2 line settings**
  (plus option-bytes/OFS and oscillator behaviour) still need silicon confirmation.

A green run here complements — never replaces — the bench exit criteria.

## Remaining gaps (bench-owned)

Per-peripheral coverage is complete for the modelable subset. What stays off the emulator: the
end-to-end **`can_flash.py`** flash loop needs `CreateSocketCANBridge` (Linux-only) and is not wired
into CI — the `bootloader.robot` CAN case is frame-level (HELLO → reply) via the native `CANTester`.
**USB DFU** stays out of scope (Renode USB is export-only, no RA4M1 USBFS device model). See
[`TODO.md`](TODO.md) for the per-peripheral ledger.

## CI

All four suites run in CI as a **`renode` job** (`needs: firmware-build`) in the pinned
`antmicro/renode:1.16.1` container (`.github/workflows/ci.yml`), which rebuilds the `ra4m1-hal`
example ELFs and both bootloader ELFs (lean, and `--features defmt` under `target/defmt`) the suites
`LoadELF`. The suites use `${CURDIR}`-relative absolute paths
(clean in a CI checkout), the C# models compile at runtime (no Renode rebuild), and each run is
headless, bounded (per-test timeout), and deterministic (virtual time). CI runs on pushes to
`version/embassy/ra4m1`, on pull requests that target it, on `embassy-ra4m1-v*` tag pushes and on
manual `workflow_dispatch`. Renode version pinned: **v1.16.1**.
