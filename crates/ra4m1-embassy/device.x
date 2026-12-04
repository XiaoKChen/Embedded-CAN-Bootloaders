/*
 * Weak interrupt-vector aliases for the RA4M1's 32 ICU NVIC lines, consumed via cortex-m-rt's
 * link.x.
 *
 * cortex-m-rt 0.7's link.x includes this file when its `device` feature is enabled (this crate
 * enables it, see Cargo.toml). Each `IELn` falls back to cortex-m-rt's DefaultHandler unless
 * the linked binary defines a strong symbol of that name. Pairs with the hand-written
 * `__INTERRUPTS` table in src/time_driver.rs.
 *
 * Owns:        the weak `IEL0`..`IEL31` aliases (U0.3, spike S2).
 * Not here:    the vector table (`__INTERRUPTS`, src/time_driver.rs); the strong handlers: IEL0
 *              in src/time_driver.rs, IEL1 in each USB binary, the rest through ra4m1-hal's
 *              `bind_interrupts!`.
 * Invariants:  the `ra4m1` PAC ships an identical file behind its `rt` feature, which stays OFF:
 *              it drags in the conflicting cortex-m-rt 0.6 runtime.
 * See also:    build.rs (copies this file to OUT_DIR); src/time_driver.rs.
 */

PROVIDE(IEL0 = DefaultHandler);
PROVIDE(IEL1 = DefaultHandler);
PROVIDE(IEL2 = DefaultHandler);
PROVIDE(IEL3 = DefaultHandler);
PROVIDE(IEL4 = DefaultHandler);
PROVIDE(IEL5 = DefaultHandler);
PROVIDE(IEL6 = DefaultHandler);
PROVIDE(IEL7 = DefaultHandler);
PROVIDE(IEL8 = DefaultHandler);
PROVIDE(IEL9 = DefaultHandler);
PROVIDE(IEL10 = DefaultHandler);
PROVIDE(IEL11 = DefaultHandler);
PROVIDE(IEL12 = DefaultHandler);
PROVIDE(IEL13 = DefaultHandler);
PROVIDE(IEL14 = DefaultHandler);
PROVIDE(IEL15 = DefaultHandler);
PROVIDE(IEL16 = DefaultHandler);
PROVIDE(IEL17 = DefaultHandler);
PROVIDE(IEL18 = DefaultHandler);
PROVIDE(IEL19 = DefaultHandler);
PROVIDE(IEL20 = DefaultHandler);
PROVIDE(IEL21 = DefaultHandler);
PROVIDE(IEL22 = DefaultHandler);
PROVIDE(IEL23 = DefaultHandler);
PROVIDE(IEL24 = DefaultHandler);
PROVIDE(IEL25 = DefaultHandler);
PROVIDE(IEL26 = DefaultHandler);
PROVIDE(IEL27 = DefaultHandler);
PROVIDE(IEL28 = DefaultHandler);
PROVIDE(IEL29 = DefaultHandler);
PROVIDE(IEL30 = DefaultHandler);
PROVIDE(IEL31 = DefaultHandler);
