//! RP2040 / RP2350 ADC pin abstraction.

use barefoc_core::traits::adc::AdcPin;

/// RP2040 / RP2350 12-bit ADC pin wrapper implementing [`AdcPin`].
pub struct RpAdcPin<R = fn() -> u16> {
    reader: R,
}

impl<R: FnMut() -> u16> RpAdcPin<R> {
    /// Create a new `RpAdcPin` from a reading closure or function.
    pub const fn new(reader: R) -> Self {
        Self { reader }
    }

    /// Convert a raw 12-bit ADC reading (`0..=4095`) to volts.
    pub fn to_voltage(&self, raw: u16, vref: f32) -> f32 {
        (raw as f32 / 4095.0) * vref
    }
}

impl<R: FnMut() -> u16> AdcPin for RpAdcPin<R> {
    fn read(&mut self) -> u16 {
        (self.reader)()
    }
}

/// Fixed-value ADC pin helper for tests and simulation.
pub struct RpAdcPinFixed {
    value: u16,
}

impl RpAdcPinFixed {
    pub const fn new(value: u16) -> Self {
        Self { value }
    }

    pub fn set_value(&mut self, value: u16) {
        self.value = value;
    }
}

impl AdcPin for RpAdcPinFixed {
    fn read(&mut self) -> u16 {
        self.value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_rp_adc_pin() {
        let mut fixed = RpAdcPinFixed::new(2048);
        assert_eq!(fixed.read(), 2048);
        fixed.set_value(4095);
        assert_eq!(fixed.read(), 4095);

        let mut pin = RpAdcPin::new(|| 1024);
        assert_eq!(pin.read(), 1024);
        let v = pin.to_voltage(4095, 3.3);
        assert!((v - 3.3).abs() < 1e-4);
    }
}
