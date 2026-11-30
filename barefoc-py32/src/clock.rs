//! PY32F072 / PY32F403 monotonic microsecond clock bridge.

use barefoc_core::common::time::Clock;
use core::cell::Cell;

/// Monotonic microsecond clock for Puya PY32 MCUs.
pub struct Py32Clock {
    core_clock_hz: u32,
    counter: Cell<u32>,
}

impl Py32Clock {
    /// Create a new `Py32Clock` with the configured core clock frequency in Hz.
    pub const fn new(core_clock_hz: u32) -> Self {
        Self {
            core_clock_hz,
            counter: Cell::new(0),
        }
    }

    pub fn core_clock_hz(&self) -> u32 {
        self.core_clock_hz
    }

    /// Advance the host-test fallback counter by `us` microseconds.
    pub fn advance_us(&self, us: u32) {
        self.counter.set(self.counter.get().wrapping_add(us));
    }
}

impl Default for Py32Clock {
    fn default() -> Self {
        Self::new(72_000_000)
    }
}

impl Clock for Py32Clock {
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
    fn py32_clock_counter() {
        let clk = Py32Clock::new(72_000_000);
        assert_eq!(clk.core_clock_hz(), 72_000_000);
        clk.advance_us(1_500);
        assert_eq!(clk.now_us(), 1_500);
    }
}
