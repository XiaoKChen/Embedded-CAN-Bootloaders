// Renode model of the RA4M1 VBTBKR backup registers, with the chip's 16/32-bit byte order.
//
// Replaces the plain little-endian memory the bootloader machine mapped at 0x4001_E500, which
// hid a byte-order bug in the handoff words (issue #55): on the chip a 32-bit access to these
// byte registers puts the lowest address in the most significant byte. A test-time Renode
// peripheral (MIT-licensed), compiled at runtime via `include`.
//
// Owns:        the 512 byte registers VBTBKR[0..=511] and how wider accesses map onto them.
// Not here:    the PRCR.PRC1 write protection, VBTSR/VBTCR1 and the VBATT power-on clear (see
//              WHAT IS FAKED below).
// Invariants:  never linked into firmware; no reset changes a register.
// See also:    the external `ra4m1-embassy` crate's `vbtbkr` module, which the bootloader links
//              (pinned in bootloader/Cargo.toml), and its in-tree copy
//              crates/ra4m1-embassy/src/vbtbkr.rs; bootloader/src/main.rs; bootloader.robot;
//              bootloader.resc.
//
// WHY THIS EXISTS
// ---------------
// The bootloader is asked to stay in update mode through two 4-byte handoff words in VBTBKR
// (double-tap magic 0x07738135 at [0..4], CAN-update magic 0xB007CAFE at [4..8]).  The C
// bootloader, the C++ applications and the Arduino core read and write them with ONE 32-bit
// access (`*(volatile uint32_t *)&R_SYSTEM->VBTBKR[4] = 0xB007CAFE`); the Rust code uses four
// byte accesses.  The two only agree if the byte order of the 32-bit access is the chip's.
//
// Measured on an RA4M1, over SWD and with the CPU's own `ldr`/`str`: byte
// registers 11 22 33 44 load as 0x11223344, and a 32-bit store of 0xB007CAFE leaves byte
// registers B0 07 CA FE.  The bus packs byte register [n] into bits 31:24, although the core
// is little-endian.  A plain `Memory.ArrayMemory` is little-endian (the same store leaves
// FE CA 07 B0), so with it the suite passed while the board ignored the magic of a C++
// application.
//
// WHAT THIS MODELS
// ----------------
//   - 512 byte registers (R7FA4M1AB.h: `uint8_t VBTBKR[512]` at R_SYSTEM + 0x500, the base
//     this model is bound to).  A byte access maps 1:1.
//   - A 32-bit access at offset n covers registers [n..n+4] with [n] as the most significant
//     byte, as measured.  A 16-bit access follows the same rule with [n..n+2]; nothing in
//     this repo makes one and it was not part of the measurement.
//   - Contents survive every reset: `Reset()` keeps them, so they outlive `sysbus.cpu Reset`
//     and `machine Reset`, as the VBATT domain outlives every reset of the chip.  Only a new
//     machine starts from zero.
//
// WHAT IS FAKED / NOT MODELLED
// ----------------------------
//   - PRCR.PRC1 write protection: writes land whether or not the firmware unlocked PRCR, so
//     a missing unlock passes here and fails on silicon.
//   - VBTSR.VBTRVLD / VBTCR1 (backup-domain valid) gate nothing; the stock platform answers
//     VBTSR from a Python peripheral.
//   - The VBATT power-on reset that clears the registers on the chip, and the undefined
//     contents after it: a new machine reads all zero.
//
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class Ra4m1Vbtbkr : IBytePeripheral, IWordPeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public void Reset()
        {
            // Battery-backed: no reset the suites can issue clears these registers.
        }

        public long Size => RegisterCount;

        public byte ReadByte(long offset)
        {
            return registers[offset];
        }

        public void WriteByte(long offset, byte value)
        {
            registers[offset] = value;
        }

        public ushort ReadWord(long offset)
        {
            return (ushort)ReadMostSignificantFirst(offset, sizeof(ushort));
        }

        public void WriteWord(long offset, ushort value)
        {
            WriteMostSignificantFirst(offset, sizeof(ushort), value);
        }

        public uint ReadDoubleWord(long offset)
        {
            return ReadMostSignificantFirst(offset, sizeof(uint));
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            WriteMostSignificantFirst(offset, sizeof(uint), value);
        }

        private uint ReadMostSignificantFirst(long offset, int width)
        {
            if(!Fits(offset, width))
            {
                return 0;
            }
            var value = 0u;
            for(var i = 0; i < width; i++)
            {
                value = (value << 8) | registers[offset + i];
            }
            return value;
        }

        private void WriteMostSignificantFirst(long offset, int width, uint value)
        {
            if(!Fits(offset, width))
            {
                return;
            }
            for(var i = 0; i < width; i++)
            {
                registers[offset + i] = (byte)(value >> (8 * (width - 1 - i)));
            }
        }

        // The bus routes an access by its first address only, so a wide access that starts in
        // the last registers would run past the array.
        private bool Fits(long offset, int width)
        {
            if(offset + width <= RegisterCount)
            {
                return true;
            }
            this.Log(LogLevel.Warning, "{0}-byte access @ 0x{1:X} runs past VBTBKR[511], ignored", width, offset);
            return false;
        }

        private readonly byte[] registers = new byte[RegisterCount];

        private const int RegisterCount = 512;
    }
}
