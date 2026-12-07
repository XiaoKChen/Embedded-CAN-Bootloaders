*** Comments ***
# M2.5 bootloader-integration suite: the real bootloader ELF's boot, flash and CAN paths.
#
# Boots the release bootloader on the UNO R4 Minima platform under Renode v1.16.1 with the
# FACI-LP, CAN0 and VBTBKR additions, and exercises the M0-M2 integration paths that the
# boot-logic host tests structurally cannot reach.
#
# Covers:       the first defmt-rtt log line, both VBTBKR handoff words written as a C/C++
#               program writes them (one 32-bit store; the CAN-update word also across a CPU
#               reset) keeping the bootloader from booting an application, the double-tap
#               word the bootloader arms itself, a CAN HELLO reply, one whole CAN update read
#               back from flash (marker, erase, program without the vector unit, VERIFY
#               commit), and the handoff to an application at 0x4000 that is entered with
#               interrupts masked.
# Not covered:  flash P/E timing and the fetch-stall hazard, CAN bit-timing, HOCO tolerance,
#               USB PHY/DFU, analog, and the host-side can_flash.py loop (details below).
# Invariants:   the flash, CAN, VBTBKR and handoff cases load the lean (shipped) ELF, which
#               fits the 16 KB bootloader region; only the log-line case loads the
#               `--features defmt` ELF. That debug image links into 0x0000..0x7FFF, over the
#               start of the app slot, so it refuses to erase or program below 0x8000 and
#               never boots an application (it always parks): it cannot run an update or
#               the handoff. Every command frame carries the 0xFF fill in its unused bytes;
#               the engine ignores a frame without it.
# See also:     Ra4m1FlashLp.cs; Ra4m1Can0.cs; Ra4m1Vbtbkr.cs; bootloader.resc;
#               docs/plan-m2.5-renode.md §2.
#
# Boots the REAL bootloader release ELF (the artifact `cargo build --release -p
# bootloader` produces at target/thumbv7em-none-eabihf/release/bootloader) on the
# UNO R4 Minima platform, augmented with four custom models, and exercises the
# M0-M2 integration paths that boot-logic host tests structurally cannot reach.
# The lean ELF has no defmt and so no `_SEGGER_RTT` symbol; the one case that
# reads the RTT buffer loads the debug flavor, built into its own target
# directory so the two ELFs coexist:
#
#   - renode/Ra4m1Gpt320.cs   GPT320 time base (executor ticks; existing model).
#   - renode/Ra4m1FlashLp.cs  FACI-LP flash P/E sequencer -> backing code flash.
#   - renode/Ra4m1Can0.cs     CAN0 FIFO-mailbox controller <-> Renode CANHub.
#   - renode/Ra4m1Vbtbkr.cs   VBTBKR backup registers: 512 bytes that survive a reset,
#     with the chip's byte order for a 32-bit access (lowest address = most
#     significant byte), so a handoff word reads as on silicon (issue #55).
#
# WHAT EACH CASE MIRRORS FROM THE BENCH (docs/bench, docs/plan-m2.5-renode.md §2):
#   - S0 banner                         -> "Bootloader Boots To First Log Line".
#   - S5 VBTBKR round-trip / boot decn  -> "VBTBKR Magic Survives CPU Reset...".
#   - a C++ application's / the Arduino core's 32-bit store of a handoff word, as
#     measured on the board for issue #55 -> the same case and "Double Tap Magic
#     Parks The Bootloader"; a 32-bit load of the word the bootloader wrote ->
#     "Bootloader Arms The Double Tap Word For A 32-Bit Reader".
#   - M1 CAN HELLO/--info reply          -> "CAN Update HELLO Gets A Reply".
#   - S3 erase -> program -> read-back    -> "FACI Erase Then Program Reads Back"
#     (now through the VERIFY commit: marker, deferred vector unit, record last).
#   - boot of an SWD-flashed app (no record) -> "Bootloader Hands Off To An App That
#     Needs Interrupts" (issue #51: the jump leaves PRIMASK set, the app clears it).
#
# WHAT THIS DOES NOT COVER (stays the HIL bench's job — never a substitute):
#   - Flash P/E timing and the fetch-stall hazard that makes flash_lp.rs's P/E
#     leaves RAM-resident: this model completes P/E instantly with NO stall, so a
#     RAM-residency regression that would BRICK silicon passes silently here.
#   - CAN bit-timing / 250 kbit/s / sample point / arbitration / bus-off: the
#     model is frame-level, not bit-level.
#   - HOCO clock tolerance, USB PHY/DFU, analog. A green run here complements the
#     bench exit criteria; it does not replace them.
#
# HOST-SIDE CAN E2E (the real can_flash.py) is out of this suite's scope because
# `emulation CreateSocketCANBridge` is Linux-only. Here CAN is driven in-process:
# frames are injected with `sysbus.can0 InjectStandardFrame` (a test hook on the
# model) and replies observed with a native CANTester on the CANHub, so the suite
# runs headless cross-platform. For the full host-tool loop, see the bridge notes
# in renode/bootloader.resc and run can_flash.py against vcan0 on a Linux runner.
#
# Run from the REPO ROOT (paths are ${CURDIR}-relative; Renode's CWD must be the
# repo root and its path must have no spaces/parentheses):
#   cargo build --release -p bootloader
#   cargo build --release -p bootloader --features defmt --target-dir target/defmt
#   cargo build --release -p ra4m1-hal --example irq_smoke
#   <renode-install>/renode-test renode/bootloader.robot

*** Settings ***
Test Setup                      Reset Emulation

*** Variables ***
${GPT_MODEL}          @${CURDIR}/Ra4m1Gpt320.cs
${FACI_MODEL}         @${CURDIR}/Ra4m1FlashLp.cs
${CAN_MODEL}          @${CURDIR}/Ra4m1Can0.cs
${VBTBKR_MODEL}       @${CURDIR}/Ra4m1Vbtbkr.cs
${PLATFORM}           @${CURDIR}/ra4m1-uno-r4.repl
# Lean (shipped) ELF, and the `--features defmt` ELF from `--target-dir target/defmt`.
${BOOT_ELF}           @${CURDIR}/../target/thumbv7em-none-eabihf/release/bootloader
${BOOT_DEFMT_ELF}     @${CURDIR}/../target/defmt/thumbv7em-none-eabihf/release/bootloader
# The application of the handoff case: an `ra4m1-hal` example linked at APP_BASE. It needs
# interrupts for everything it does (an IEL2 wake, then the embassy-time heartbeat) and
# logs over defmt-rtt, which the lean bootloader does not have. The handoff-word cases
# load it too, as the application the bootloader must not boot.
${APP_ELF}            @${CURDIR}/../target/thumbv7em-none-eabihf/release/examples/irq_smoke

# Backup-register (VBTBKR) boot-mode handoff words (bootloader/src/main.rs, the
# `vbtbkr` module of ra4m1-embassy; VBTBKR array base 0x4001E500), and the byte
# registers one 32-bit store of each magic leaves on the chip, lowest address first.
${VBTBKR_DOUBLE_TAP}  0x4001E500
${VBTBKR_CAN_UPDATE}  0x4001E504
${DOUBLE_TAP_MAGIC}   0x07738135
${DOUBLE_TAP_BYTES}   07 73 81 35
${CAN_UPDATE_MAGIC}   0xB007CAFE
${CAN_UPDATE_BYTES}   B0 07 CA FE
# The bootloader's own vector table: VTOR while no application has been entered.
${BOOT_BASE}          0x0

# CAN update protocol defaults (crates/boot-logic: dfu_config, protocol).
${CMD_ID}             0x79E
${REPLY_ID}           0x79F
${CMD_HELLO}          0x01
${CMD_SIZE}           0x04
${CMD_ERASE}          0x02
${CMD_DATA}           0x03
${CMD_VERIFY}         0x05
# Fill of a command frame's unused bytes (boot_logic::protocol::FILL). A frame whose
# unused bytes are anything else is not a protocol frame and gets no reply.
${FILL}               0xFF
${PROTO_VERSION}      0x01

# App slot base (boot_logic::memory_map::APP_BASE) — first erasable app block,
# and the second word of that block's first write unit.
${APP_BASE}           0x4000
${APP_BASE_WORD_1}    0x4004

# Metadata block (boot_logic::memory_map::METADATA_ADDR), one 2 KB erase block of
# 32-bit words. Renode's flash memory starts as zeros, not as erased flash.
${METADATA_ADDR}      0x3F800
${METADATA_BYTES}     2048
# The 16-byte image record (boot_logic::image_meta): magic, image_size, image_crc32,
# header_crc32, then the 8-byte update-in-progress marker: its magic and the complement.
${RECORD_MAGIC}       0xB007D00D
${RECORD_SIZE_ADDR}   0x3F804
${RECORD_CRC_ADDR}    0x3F808
${MARKER_ADDR}        0x3F810
${MARKER_INV_ADDR}    0x3F814
${MARKER_MAGIC}       0xB007F1A5
${MARKER_INVERSE}     0x4FF80E5A

# The 16-byte image of the update case, as sent. Its first write unit is a vector unit
# the commit check accepts: initial SP 0x2000_8000, reset vector 0x4009 (Thumb, inside
# the image, past the two vector words). The second unit is payload.
${IMAGE_HEX}          0080002009400000 99AABBCCDDEE0102
${IMAGE_SP}           0x20008000
${IMAGE_RESET}        0x00004009
${IMAGE_PAYLOAD_LO}   0xCCBBAA99
${IMAGE_PAYLOAD_HI}   0x0201EEDD
${APP_BASE_WORD_2}    0x4008
${APP_BASE_WORD_3}    0x400C

# Test-only scratch word at an address the chip does not decode, where the handoff
# case's CPU hook records PRIMASK, tagged so that "hook never ran" (0) reads differently.
${PROBE_ADDR}         0xF0000000
${PROBE_TAG}          0xB0070000

*** Keywords ***
Build Bootloader Machine
    # Mirror renode/bootloader.resc: compile the models, load the base platform,
    # then a fragment binding FACI-LP, CAN0 and the VBTBKR backup registers, load the
    # real ELF (the lean one unless a case asks for the debug flavor), and wire
    # CAN0 to a CANHub. An application ELF goes in first: Renode starts the CPU
    # from the ELF whose symbols were loaded last, which must be the bootloader's.
    # Returns the address of the application's RTT WrOff word (none without one).
    [Arguments]                     ${elf}=${BOOT_ELF}    ${app_elf}=${NONE}
    Execute Command                 include ${GPT_MODEL}
    Execute Command                 include ${FACI_MODEL}
    Execute Command                 include ${CAN_MODEL}
    Execute Command                 include ${VBTBKR_MODEL}
    Execute Command                 mach create "uno-r4-boot"
    Execute Command                 machine LoadPlatformDescription ${PLATFORM}
    Execute Command                 machine LoadPlatformDescriptionFromString "faci: MTD.Ra4m1FlashLp @ sysbus 0x407EC000"
    Execute Command                 machine LoadPlatformDescriptionFromString "can0: CAN.Ra4m1Can0 @ sysbus 0x40050000"
    Execute Command                 machine LoadPlatformDescriptionFromString "vbtbkr: Miscellaneous.Ra4m1Vbtbkr @ sysbus 0x4001E500"
    ${app_rtt_wroff}=               Set Variable    ${NONE}
    IF    $app_elf is not None
        Execute Command             sysbus LoadELF ${app_elf}
        # Resolved now: the bootloader ELF, loaded next, replaces the symbol table.
        ${app_rtt_wroff}=           RTT WrOff Address
    END
    Execute Command                 sysbus LoadELF ${elf}
    Execute Command                 emulation CreateCANHub "canHub"
    Execute Command                 connector Connect sysbus.can0 canHub
    [Return]                        ${app_rtt_wroff}

Enter Can Only Update Mode
    # SPEC §2 step 2: the app-requested CAN magic in VBTBKR[4] makes the boot
    # decision enter CAN-only update mode (only can_update spawns — no USB/LED).
    # Planted as a C++ application plants it: one 32-bit store.
    Execute Command                 sysbus WriteDoubleWord ${VBTBKR_CAN_UPDATE} ${CAN_UPDATE_MAGIC}

Blank The Metadata Block
    # Erased flash: no image record, and nothing else a bootloader may keep in the block.
    FOR    ${offset}    IN RANGE    0    ${METADATA_BYTES}    4
        ${addr}=                    Evaluate    hex(${METADATA_ADDR} + ${offset})
        Execute Command             sysbus WriteDoubleWord ${addr} 0xFFFFFFFF
    END

Read Dword
    [Arguments]                     ${addr}
    ${raw}=                         Execute Command    sysbus ReadDoubleWord ${addr}
    ${val}=                         Convert To Integer    ${raw.strip()}    16
    [Return]                        ${val}

Read Backup Bytes
    # The four byte registers of a handoff word, lowest address first, as "B0 07 CA FE".
    [Arguments]                     ${addr}
    ${bytes}=                       Set Variable    ${EMPTY}
    FOR    ${offset}    IN RANGE    4
        ${byte_addr}=               Evaluate    hex(${addr} + ${offset})
        ${raw}=                     Execute Command    sysbus ReadByte ${byte_addr}
        ${bytes}=                   Catenate    ${bytes}    ${raw.strip()[2:].upper()}
    END
    [Return]                        ${bytes.strip()}

Read Model Uint
    # Read a public uint/int property off a peripheral (e.g. `sysbus.can0
    # SentCount`). Renode's monitor prints it as a 0x-hex string; base 16 handles
    # the 0x prefix. Renode has no `Create CAN Tester`/`Wait For Frame With Id`
    # keyword (v1.16.1), so reply frames are observed through the Ra4m1Can0 test
    # hooks (SentCount / LastSentId) instead — see renode/Ra4m1Can0.cs.
    [Arguments]                     ${expr}
    ${raw}=                         Execute Command    ${expr}
    ${val}=                         Convert To Integer    ${raw.strip()}    16
    [Return]                        ${val}

Inject And Settle
    # Inject one CAN frame and give the executor bounded virtual time to drain the
    # RX FIFO, run the protocol engine, and transmit any reply (deterministic; TX
    # completes instantly in the frame-level model).
    [Arguments]                     ${id}  ${b0}  ${b1}  ${b2}  ${b3}  ${b4}  ${b5}  ${b6}  ${b7}  ${settle}=0.4
    Inject Frame                    ${id}  ${b0}  ${b1}  ${b2}  ${b3}  ${b4}  ${b5}  ${b6}  ${b7}
    Execute Command                 emulation RunFor "${settle}"

RTT WrOff Address
    # defmt-rtt up-channel 0 bytes-written: _SEGGER_RTT control block + 0x24, of
    # the ELF whose symbols are loaded.
    ${sym}=                         Execute Command    sysbus GetSymbolAddress "_SEGGER_RTT"
    ${base}=                        Convert To Integer    ${sym.strip()}    16
    ${addr}=                        Evaluate    hex(${base} + 0x24)
    [Return]                        ${addr}

Read RTT WrOff
    ${addr}=                        RTT WrOff Address
    ${val}=                         Read Dword    ${addr}
    [Return]                        ${val}

Inject Frame
    [Arguments]                     ${id}  ${b0}  ${b1}  ${b2}  ${b3}  ${b4}  ${b5}  ${b6}  ${b7}
    Execute Command                 sysbus.can0 InjectStandardFrame ${id} ${b0} ${b1} ${b2} ${b3} ${b4} ${b5} ${b6} ${b7}

*** Test Cases ***
Bootloader Boots To First Log Line
    [Documentation]                 Core + memory + vector table + LoadELF + the
    ...                             CGC-ready shim: the debug-flavor ELF boots and
    ...                             defmt-rtt emits the S0 banner, so the up-channel
    ...                             WrOff grows from 0. Mirrors bench S0.
    Build Bootloader Machine        ${BOOT_DEFMT_ELF}
    Execute Command                 emulation RunFor "0.05"
    ${wroff}=                       Read RTT WrOff
    Should Be True                  ${wroff} > 0
    ...                             bootloader emitted no defmt output — it wedged before the S0 banner

VBTBKR Magic Survives CPU Reset And Is Consumed
    [Documentation]                 The CAN-update handoff word, written as a C++
    ...                             application writes it (one 32-bit store, which on
    ...                             the chip leaves byte registers B0 07 CA FE),
    ...                             persists across a soft (CPU) reset — the
    ...                             survive-NVIC_SystemReset semantic the boot decision
    ...                             depends on. The boot decision then reads and clears
    ...                             it, and does not boot the application that sits in
    ...                             the slot. Mirrors bench S5 and the board run of
    ...                             issue #55, where the word was read in the wrong
    ...                             byte order: left in place, application booted.
    Build Bootloader Machine        app_elf=${APP_ELF}
    Blank The Metadata Block
    Enter Can Only Update Mode
    ${planted}=                     Read Backup Bytes    ${VBTBKR_CAN_UPDATE}
    Should Be Equal                 ${planted}    ${CAN_UPDATE_BYTES}
    ...                             a 32-bit store of the magic must leave the most significant byte in the lowest register
    ${before}=                      Read Dword    ${VBTBKR_CAN_UPDATE}
    Should Be Equal As Integers     ${before}    ${CAN_UPDATE_MAGIC}
    ...                             magic did not land in the backup registers
    Execute Command                 sysbus.cpu Reset
    ${survived}=                    Read Dword    ${VBTBKR_CAN_UPDATE}
    Should Be Equal As Integers     ${survived}    ${CAN_UPDATE_MAGIC}
    ...                             backup register did NOT survive sysbus.cpu Reset
    Execute Command                 emulation RunFor "0.3"
    ${after}=                       Read Dword    ${VBTBKR_CAN_UPDATE}
    Should Be Equal As Integers     ${after}    0
    ...                             boot decision did not consume (clear) the CAN-update magic
    # Without the magic this machine is in the application by now (the handoff case).
    Execute Command                 emulation RunFor "1.0"
    ${vtor}=                        Read Model Uint    sysbus.cpu VectorTableOffset
    Should Be Equal As Integers     ${vtor}    ${BOOT_BASE}
    ...                             the bootloader booted the application although the CAN-update magic was set

Double Tap Magic Parks The Bootloader
    [Documentation]                 The double-tap / DFU-detach handoff word, written
    ...                             as the Arduino core and the C bootloaders write it
    ...                             (one 32-bit store, byte registers 07 73 81 35), is
    ...                             consumed at once and parks the bootloader: the
    ...                             parked-mode LED blinks and the application in the
    ...                             slot is not booted. USB DFU itself, which parked
    ...                             mode also serves, has no model here.
    Build Bootloader Machine        app_elf=${APP_ELF}
    Blank The Metadata Block
    Execute Command                 sysbus WriteDoubleWord ${VBTBKR_DOUBLE_TAP} ${DOUBLE_TAP_MAGIC}
    ${planted}=                     Read Backup Bytes    ${VBTBKR_DOUBLE_TAP}
    Should Be Equal                 ${planted}    ${DOUBLE_TAP_BYTES}
    ...                             a 32-bit store of the magic must leave the most significant byte in the lowest register
    Create Led Tester               sysbus.port1.led_d13
    # Read inside the double-tap window: a bootloader that did not recognise the word
    # has re-armed it by now and holds it until the window ends, so it does not read 0.
    Execute Command                 emulation RunFor "0.1"
    ${after}=                       Read Dword    ${VBTBKR_DOUBLE_TAP}
    Should Be Equal As Integers     ${after}    0
    ...                             boot decision did not consume (clear) the double-tap magic
    # 250 ms toggles: the parked-mode blink with no USB host (tasks/led.rs).
    Start Emulation
    Assert Led Is Blinking          testDuration=2.1  onDuration=0.25  offDuration=0.25  tolerance=0.25  pauseEmulation=true
    ${vtor}=                        Read Model Uint    sysbus.cpu VectorTableOffset
    Should Be Equal As Integers     ${vtor}    ${BOOT_BASE}
    ...                             the bootloader booted the application instead of parking

Bootloader Arms The Double Tap Word For A 32-Bit Reader
    [Documentation]                 The write direction of the same byte order. On a
    ...                             boot that is not a power-on reset the bootloader
    ...                             arms the double-tap word itself for the length of
    ...                             the double-tap window, then clears it. While armed
    ...                             it must read as the magic through one 32-bit load,
    ...                             which is how the C bootloaders read it.
    Build Bootloader Machine
    # Inside the window. RSTSR0 reads 0 here (no power-on flag), so this first boot
    # arms the word. The stock platform clocks SysTick at 120 MHz, not the 48 MHz the
    # bootloader counts on, so the 500 ms window lasts about 0.2 s of virtual time.
    Execute Command                 emulation RunFor "0.1"
    ${armed}=                       Read Dword    ${VBTBKR_DOUBLE_TAP}
    Should Be Equal As Integers     ${armed}    ${DOUBLE_TAP_MAGIC}
    ...                             the armed double-tap word does not read as the magic through a 32-bit load
    ${armed_bytes}=                 Read Backup Bytes    ${VBTBKR_DOUBLE_TAP}
    Should Be Equal                 ${armed_bytes}    ${DOUBLE_TAP_BYTES}
    ...                             the bootloader stored the double-tap magic in the wrong byte order
    Execute Command                 emulation RunFor "0.9"
    ${cleared}=                     Read Dword    ${VBTBKR_DOUBLE_TAP}
    Should Be Equal As Integers     ${cleared}    0
    ...                             the double-tap word was not cleared when the window ended

CAN Update HELLO Gets A Reply
    [Documentation]                 CAN-only mode -> CAN0 init (mode sequencing) ->
    ...                             RX FIFO drain -> protocol engine -> mailbox-0 TX:
    ...                             a HELLO injected on the bus draws a reply frame on
    ...                             the reply ID. Mirrors bench M1 HELLO/--info.
    Build Bootloader Machine
    Enter Can Only Update Mode
    Execute Command                 emulation RunFor "0.25"
    Inject And Settle               ${CMD_ID}  ${CMD_HELLO}  ${PROTO_VERSION}  ${FILL}  ${FILL}  ${FILL}  ${FILL}  ${FILL}  ${FILL}
    ${replies}=                     Read Model Uint    sysbus.can0 SentCount
    Should Be True                  ${replies} >= 1
    ...                             no reply frame was transmitted on the reply ID for HELLO
    ${id}=                          Read Model Uint    sysbus.can0 LastSentId
    Should Be Equal As Integers     ${id}    ${REPLY_ID}
    ...                             reply used CAN ID ${id}, expected the reply ID ${REPLY_ID}

FACI Erase Then Program Reads Back
    [Documentation]                 Drives the real flash driver through one whole CAN
    ...                             update of a 16-byte image and reads every step back
    ...                             through the FACI model. ERASE programs the
    ...                             update-in-progress marker and blanks the app slot.
    ...                             DATA programs the image without its first 8 bytes
    ...                             (SP and reset vector), which stay in RAM. VERIFY
    ...                             commits them, then the record. Mirrors bench S3. Does
    ...                             NOT test P/E timing or RAM-residency (see suite header).
    Build Bootloader Machine
    Enter Can Only Update Mode
    Execute Command                 emulation RunFor "0.25"
    # HELLO -> Greeted, SIZE(16) -> Sized.
    Inject And Settle               ${CMD_ID}  ${CMD_HELLO}  ${PROTO_VERSION}  ${FILL}  ${FILL}  ${FILL}  ${FILL}  ${FILL}  ${FILL}
    Inject And Settle               ${CMD_ID}  ${CMD_SIZE}  ${FILL}  0x10  0  0  0  ${FILL}  ${FILL}
    # ERASE -> the marker goes in first, then all 119 app blocks are erased.
    Inject And Settle               ${CMD_ID}  ${CMD_ERASE}  ${FILL}  ${FILL}  ${FILL}  ${FILL}  ${FILL}  ${FILL}  ${FILL}  settle=1.0
    ${marker}=                      Read Dword    ${MARKER_ADDR}
    ${marker_inv}=                  Read Dword    ${MARKER_INV_ADDR}
    Should Be Equal As Integers     ${marker}    ${MARKER_MAGIC}
    ...                             ERASE did not program the update-in-progress marker
    Should Be Equal As Integers     ${marker_inv}    ${MARKER_INVERSE}
    ...                             ERASE did not program the marker's complement word
    ${erased}=                      Read Dword    ${APP_BASE}
    Should Be Equal As Integers     ${erased}    0xFFFFFFFF
    ...                             FACI ERASE did not blank the app slot's first block
    # Three DATA frames (6 + 6 + 4 bytes) complete the 16-byte image. Block 0 is
    # programmed from its second write unit; the vector unit waits for the commit.
    Inject And Settle               ${CMD_ID}  ${CMD_DATA}  0x00  0x00  0x80  0x00  0x20  0x09  0x40
    Inject And Settle               ${CMD_ID}  ${CMD_DATA}  0x01  0x00  0x00  0x99  0xAA  0xBB  0xCC
    Inject And Settle               ${CMD_ID}  ${CMD_DATA}  0x02  0xDD  0xEE  0x01  0x02  ${FILL}  ${FILL}
    ${sp}=                          Read Dword    ${APP_BASE}
    ${reset}=                       Read Dword    ${APP_BASE_WORD_1}
    Should Be Equal As Integers     ${sp}    0xFFFFFFFF
    ...                             the SP word was programmed before the commit
    Should Be Equal As Integers     ${reset}    0xFFFFFFFF
    ...                             the reset vector was programmed before the commit
    ${lo}=                          Read Dword    ${APP_BASE_WORD_2}
    ${hi}=                          Read Dword    ${APP_BASE_WORD_3}
    Should Be Equal As Integers     ${lo}    ${IMAGE_PAYLOAD_LO}
    ...                             programmed low word read back wrong through the FACI model
    Should Be Equal As Integers     ${hi}    ${IMAGE_PAYLOAD_HI}
    ...                             programmed high word read back wrong through the FACI model
    ${record}=                      Read Dword    ${METADATA_ADDR}
    Should Be Equal As Integers     ${record}    0xFFFFFFFF
    ...                             the image record was written before VERIFY
    # VERIFY with the image's CRC-32 -> the commit: vector unit, then the record.
    ${crc}=                         Evaluate    zlib.crc32(bytes.fromhex('${IMAGE_HEX}'))    modules=zlib
    ${c0}=                          Evaluate    hex(${crc} & 0xFF)
    ${c1}=                          Evaluate    hex((${crc} >> 8) & 0xFF)
    ${c2}=                          Evaluate    hex((${crc} >> 16) & 0xFF)
    ${c3}=                          Evaluate    hex((${crc} >> 24) & 0xFF)
    Inject And Settle               ${CMD_ID}  ${CMD_VERIFY}  ${FILL}  ${c0}  ${c1}  ${c2}  ${c3}  ${FILL}  ${FILL}
    ${sp}=                          Read Dword    ${APP_BASE}
    ${reset}=                       Read Dword    ${APP_BASE_WORD_1}
    Should Be Equal As Integers     ${sp}    ${IMAGE_SP}
    ...                             VERIFY did not commit the SP word
    Should Be Equal As Integers     ${reset}    ${IMAGE_RESET}
    ...                             VERIFY did not commit the reset vector
    ${record}=                      Read Dword    ${METADATA_ADDR}
    ${record_size}=                 Read Dword    ${RECORD_SIZE_ADDR}
    ${record_crc}=                  Read Dword    ${RECORD_CRC_ADDR}
    Should Be Equal As Integers     ${record}    ${RECORD_MAGIC}
    ...                             VERIFY did not write the image record
    Should Be Equal As Integers     ${record_size}    16
    ...                             the record's image_size is wrong
    Should Be Equal As Integers     ${record_crc}    ${crc}
    ...                             the record's image_crc32 is wrong

Bootloader Hands Off To An App That Needs Interrupts
    [Documentation]                 The handoff of issue #51: with an application at
    ...                             0x4000 and a blank metadata block, the lean bootloader
    ...                             takes the SP-word fallback and jumps with interrupts
    ...                             masked (PRIMASK set), as the C++ `boot5` does. The
    ...                             application enables them itself and then depends on
    ...                             them: its defmt-rtt heartbeat only advances while the
    ...                             time driver's interrupt is delivered.
    ${rtt_wroff}=                   Build Bootloader Machine    app_elf=${APP_ELF}
    Blank The Metadata Block
    # Record PRIMASK at the first instruction of the application's reset handler. It
    # is 0 out of reset, so a 1 also proves the bootloader ran first and made the jump.
    ${reset_vector}=                Read Dword    ${APP_BASE_WORD_1}
    ${entry}=                       Evaluate    hex(${reset_vector} & ~1)
    Execute Command                 machine LoadPlatformDescriptionFromString "handoff_probe: Memory.ArrayMemory @ sysbus ${PROBE_ADDR} { size: 0x4 }"
    Execute Command                 sysbus.cpu AddHook ${entry} "machine.SystemBus.WriteDoubleWord(${PROBE_ADDR}, ${PROBE_TAG} | int(cpu.PRIMASK.RawValue))"
    Execute Command                 emulation RunFor "2.5"
    ${probe}=                       Read Dword    ${PROBE_ADDR}
    Should Be Equal As Integers     ${probe}    ${${PROBE_TAG} + 1}
    ...                             the application was not entered with PRIMASK set (probe ${probe}; 0 = never entered)
    ${vtor}=                        Read Model Uint    sysbus.cpu VectorTableOffset
    Should Be Equal As Integers     ${vtor}    ${APP_BASE}
    ...                             VTOR does not point at the application's vector table
    ${w1}=                          Read Dword    ${rtt_wroff}
    Should Be True                  ${w1} > 0
    ...                             the application logged nothing after the jump
    Execute Command                 emulation RunFor "2.0"
    ${w2}=                          Read Dword    ${rtt_wroff}
    Should Be True                  ${w2} > ${w1}
    ...                             the application's heartbeat stalled: interrupts are not delivered (${w1} -> ${w2})
