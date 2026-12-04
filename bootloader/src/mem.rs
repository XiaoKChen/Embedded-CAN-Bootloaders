//! Size-first `memcpy`/`memset`/`memclr` routines that replace `compiler_builtins`' fast ones.
//!
//! The prebuilt `compiler_builtins` in the stable sysroot is optimized for speed: its word-wise
//! `memcpy` and `memset` families cost about 1.7 KB of the 16 KB bootloader region, and without
//! `-Z build-std` they cannot be rebuilt for size. Its definitions are weak, so the strong
//! byte-loop definitions here win at link time.
//!
//! Owns:        the `memcpy`, `memset` and `__aeabi_mem{cpy,set,clr}{,4,8}` symbols of the image.
//! Not here:    `memmove` and `memcmp` (nothing in the image calls them; if a change starts to,
//!              the linker falls back to `compiler_builtins`' copies, which are correct).
//! Invariants:  per the ARM run-time ABI the `__aeabi_*` helpers clobber only r0–r3, r12 and the
//!              flags; `memcpy` and `memset` return `dest` in r0. Written in assembly because a
//!              Rust byte loop is itself compiled into a call to `memcpy`/`memset`. Both
//!              sections are 2-byte aligned (`.p2align 1`): a hand-written section defaults to
//!              byte alignment, and after an odd-sized input the Thumb entry points would land
//!              on odd addresses.
//! See also:    `Cargo.toml` (release profile); ARM IHI 0043 (RTABI) §4.3.4.

core::arch::global_asm!(
    ".syntax unified",
    ".section .text.mem_copy,\"ax\",%progbits",
    ".p2align 1",
    ".global memcpy, __aeabi_memcpy, __aeabi_memcpy4, __aeabi_memcpy8",
    ".thumb_func",
    "memcpy:",
    ".thumb_func",
    "__aeabi_memcpy:",
    ".thumb_func",
    "__aeabi_memcpy4:",
    ".thumb_func",
    "__aeabi_memcpy8:",
    "    mov   r3, r0",
    "1:  cbz   r2, 2f",
    "    ldrb  r12, [r1], #1",
    "    strb  r12, [r3], #1",
    "    subs  r2, #1",
    "    b     1b",
    "2:  bx    lr",
    ".section .text.mem_set,\"ax\",%progbits",
    ".p2align 1",
    ".global memset, __aeabi_memset, __aeabi_memset4, __aeabi_memset8",
    ".global __aeabi_memclr, __aeabi_memclr4, __aeabi_memclr8",
    // C order: memset(dest, value, len). Swap into the RTABI's (dest, len, value).
    ".thumb_func",
    "memset:",
    "    mov   r3, r1",
    "    mov   r1, r2",
    "    mov   r2, r3",
    "    b     3f",
    ".thumb_func",
    "__aeabi_memclr:",
    ".thumb_func",
    "__aeabi_memclr4:",
    ".thumb_func",
    "__aeabi_memclr8:",
    "    movs  r2, #0",
    ".thumb_func",
    "__aeabi_memset:",
    ".thumb_func",
    "__aeabi_memset4:",
    ".thumb_func",
    "__aeabi_memset8:",
    "3:  mov   r3, r0",
    "4:  cbz   r1, 5f",
    "    strb  r2, [r3], #1",
    "    subs  r1, #1",
    "    b     4b",
    "5:  bx    lr",
);
