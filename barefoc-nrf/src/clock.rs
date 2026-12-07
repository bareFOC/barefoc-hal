//! nRF52840 clock and timing bridge.
//!
//! Upstream reference: `source/Arduino-FOC/src/common/time_utils.cpp`
//! (`_micros()` / `_delay(ms)`), reached through the portable
//! [`barefoc_core::common::time::Clock`] trait.

use barefoc_core::common::time::Clock;
use core::cell::Cell;

/// Monotonic microsecond clock for nRF52840.
///
/// Uses `embassy_time::Instant` when the `embassy-time` feature is enabled
/// (the RTC1 time driver installed by `embassy_nrf::init` with the
/// `time-driver-rtc1` feature), or a deterministic `Cell<u32>` counter
/// fallback for host unit tests. Mirrors `RpClock` / `Py32Clock`.
pub struct NrfClock {
    counter: Cell<u32>,
}

impl NrfClock {
    /// Create a new `NrfClock`.
    pub const fn new() -> Self {
        Self {
            counter: Cell::new(0),
        }
    }

    /// Advance the host-test fallback counter by `us` microseconds.
    pub fn advance_us(&self, us: u32) {
        self.counter.set(self.counter.get().wrapping_add(us));
    }

    /// Set the host-test fallback counter to `us` microseconds.
    pub fn set_us(&self, us: u32) {
        self.counter.set(us);
    }

    /// Return current time in milliseconds.
    pub fn now_ms(&self) -> u32 {
        self.now_us() / 1000
    }
}

impl Default for NrfClock {
    fn default() -> Self {
        Self::new()
    }
}

impl Clock for NrfClock {
    fn now_us(&self) -> u32 {
        #[cfg(feature = "embassy-time")]
        {
            embassy_time::Instant::now().as_micros() as u32
        }
        #[cfg(not(feature = "embassy-time"))]
        {
            self.counter.get()
        }
    }

    fn delay_ms(&self, ms: u32) {
        #[cfg(feature = "embassy-time")]
        {
            embassy_time::block_for(embassy_time::Duration::from_millis(ms as u64));
        }
        #[cfg(not(feature = "embassy-time"))]
        {
            let start = self.now_us();
            let target = ms.saturating_mul(1000);
            while self.now_us().wrapping_sub(start) < target {
                core::hint::spin_loop();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nrf_clock_counter_fallback() {
        let clk = NrfClock::new();
        assert_eq!(clk.now_us(), 0);
        clk.advance_us(2_500);
        assert_eq!(clk.now_us(), 2_500);
        assert_eq!(clk.now_ms(), 2);
        clk.set_us(10_000);
        assert_eq!(clk.now_ms(), 10);
    }
}
