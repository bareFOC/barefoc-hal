//! Puya PY32 (PY32F072 / PY32F403) 12-bit ADC abstraction.

use barefoc_core::traits::adc::AdcPin;

/// Base address of ADC1 on PY32F072 / PY32F403.
pub const ADC1_BASE: usize = 0x4001_2400;

/// PY32 ADC pin wrapper implementing [`AdcPin`].
pub struct Py32AdcPin<R = fn() -> u16> {
    reader: R,
}

impl<R: FnMut() -> u16> Py32AdcPin<R> {
    pub const fn new(reader: R) -> Self {
        Self { reader }
    }

    pub fn to_voltage(&self, raw: u16, vref: f32) -> f32 {
        (raw as f32 / 4095.0) * vref
    }
}

impl<R: FnMut() -> u16> AdcPin for Py32AdcPin<R> {
    fn read(&mut self) -> u16 {
        (self.reader)()
    }
}

/// Fixed-value ADC pin helper for tests.
pub struct Py32AdcPinFixed {
    value: u16,
}

impl Py32AdcPinFixed {
    pub const fn new(value: u16) -> Self {
        Self { value }
    }

    pub fn set_value(&mut self, value: u16) {
        self.value = value;
    }
}

impl AdcPin for Py32AdcPinFixed {
    fn read(&mut self) -> u16 {
        self.value
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_py32_adc() {
        let mut pin = Py32AdcPinFixed::new(2048);
        assert_eq!(pin.read(), 2048);
        let mut closure = Py32AdcPin::new(|| 4095);
        assert_eq!(closure.read(), 4095);
        assert!((closure.to_voltage(4095, 3.3) - 3.3).abs() < 1e-4);
    }
}
