//! Flash-owner latch: which update transport, if any, owns flash.
//!
//! Parked mode runs two update transports, CAN and USB DFU, over one flash driver. The latch
//! gives one of them at a time the whole erase → program → commit sequence. It is one atomic
//! byte with no hardware behind it, so its three operations are host-tested here; the firmware
//! holds the single instance.
//!
//! Owns:        the take / release / query rules of the latch.
//! Not here:    the instance and when each transport takes and releases it — `FLASH_OWNER` in
//!              `bootloader/src/main.rs`, used by `tasks/can_update.rs` and `tasks/usb_dfu.rs`.
//! Invariants:  at most one transport holds the latch; only its holder can release it.
//! Concurrency: every operation is a single atomic load or compare-exchange, so a `static`
//!              latch may be shared by tasks without a lock.
//! See also:    `protocol.rs` (`Engine::owns_flash`), `dfu.rs` (`DfuStorage`).

use core::sync::atomic::{AtomicU8, Ordering};

/// An update transport that can own flash.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FlashOwner {
    /// The CAN update session.
    Can = 1,
    /// The USB DFU download.
    Dfu = 2,
}

/// Which update transport, if any, owns flash.
pub struct FlashOwnerLatch(AtomicU8);

impl FlashOwnerLatch {
    /// No transport owns flash.
    const FREE: u8 = 0;

    /// A latch nobody holds.
    pub const fn new() -> Self {
        Self(AtomicU8::new(Self::FREE))
    }

    /// Take ownership for `who`. True when `who` now owns flash (it was
    /// free, or `who` already held it); false when the other transport does.
    pub fn try_take(&self, who: FlashOwner) -> bool {
        self.held_by(who)
            || self
                .0
                .compare_exchange(Self::FREE, who as u8, Ordering::Relaxed, Ordering::Relaxed)
                .is_ok()
    }

    /// Give ownership up. Does nothing unless `who` holds it, so a transport
    /// may release without checking and can never release the other's hold.
    pub fn release(&self, who: FlashOwner) {
        // An `Err` only says `who` was not the holder: nothing to release.
        let _ =
            self.0
                .compare_exchange(who as u8, Self::FREE, Ordering::Relaxed, Ordering::Relaxed);
    }

    /// True while `who` owns flash.
    pub fn held_by(&self, who: FlashOwner) -> bool {
        self.0.load(Ordering::Relaxed) == who as u8
    }
}

impl Default for FlashOwnerLatch {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn free_latch_is_taken() {
        let latch = FlashOwnerLatch::new();
        assert!(!latch.held_by(FlashOwner::Can));
        assert!(latch.try_take(FlashOwner::Can));
        assert!(latch.held_by(FlashOwner::Can));
        assert!(latch.try_take(FlashOwner::Can), "the holder may take again");
    }

    #[test]
    fn other_owner_is_refused() {
        let latch = FlashOwnerLatch::new();
        assert!(latch.try_take(FlashOwner::Dfu));
        assert!(!latch.try_take(FlashOwner::Can));
        assert!(latch.held_by(FlashOwner::Dfu));
        assert!(!latch.held_by(FlashOwner::Can));
    }

    /// A release by an owner that does not hold the latch is ignored.
    #[test]
    fn non_holder_release_is_ignored() {
        let latch = FlashOwnerLatch::new();
        latch.release(FlashOwner::Can); // free: nothing to release
        assert!(latch.try_take(FlashOwner::Dfu));
        latch.release(FlashOwner::Can);
        assert!(latch.held_by(FlashOwner::Dfu));
        latch.release(FlashOwner::Dfu);
        assert!(!latch.held_by(FlashOwner::Dfu));
        assert!(latch.try_take(FlashOwner::Can));
    }
}
