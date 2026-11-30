//! RP2040 / RP2350 quadrature / PIO encoder bridge.

use barefoc_core::common::time::Clock;
use barefoc_core::math::_2PI;
use barefoc_core::traits::sensor::{Direction, Sensor, SensorBase};

/// Quadrature encoder sensor for RP2040 / RP2350 (PIO state-machine or mock count).
pub struct RpEncoder<F = fn() -> i32> {
    base: SensorBase,
    reader: F,
    cpr: u32,
    direction: Direction,
}

impl<F: Fn() -> i32> RpEncoder<F> {
    /// Create a new `RpEncoder` backed by a PIO quadrature count reader and `ppr` (CPR = 4 * PPR).
    pub fn new(reader: F, ppr: u32) -> Self {
        Self {
            base: SensorBase::new(),
            reader,
            cpr: ppr.saturating_mul(4).max(1),
            direction: Direction::CW,
        }
    }

    /// Return configured counts per revolution (`4 * PPR`).
    pub fn cpr(&self) -> u32 {
        self.cpr
    }

    /// Set expected rotation direction.
    pub fn set_direction(&mut self, direction: Direction) {
        self.direction = direction;
    }

    /// Read raw signed quadrature count.
    pub fn raw_count(&self) -> i32 {
        (self.reader)()
    }
}

impl<F: Fn() -> i32, C: Clock> Sensor<C> for RpEncoder<F> {
    fn base(&self) -> &SensorBase {
        &self.base
    }

    fn base_mut(&mut self) -> &mut SensorBase {
        &mut self.base
    }

    fn get_sensor_angle(&self) -> f32 {
        let raw = self.raw_count();
        let cpr_i = self.cpr as i32;
        let wrapped = raw.rem_euclid(cpr_i);
        let sign = if self.direction == Direction::CCW { -1.0 } else { 1.0 };
        let angle = (wrapped as f32 / self.cpr as f32) * _2PI * sign;
        if angle < 0.0 {
            angle + _2PI
        } else {
            angle
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::clock::RpClock;

    #[test]
    fn test_rp_encoder_angle() {
        let mut enc = RpEncoder::new(|| 1000, 1000); // CPR = 4000
        let clk = RpClock::new();
        <RpEncoder<_> as Sensor<RpClock>>::init(&mut enc, &clk);
        let angle = <RpEncoder<_> as Sensor<RpClock>>::get_sensor_angle(&enc);
        assert!((angle - core::f32::consts::FRAC_PI_2).abs() < 1e-4);
    }
}
