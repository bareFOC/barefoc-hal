//! nRF52840 SAADC pin abstraction (12-bit successive-approximation ADC).
//!
//! The SAADC runs at 12-bit resolution (`0..=4095`). With the internal
//! 0.6 V reference and `GAIN1_6`, full scale is `0.6 V * 6 = 3.6 V` —
//! matching 3.3 V logic for current-sense divider outputs. With `VDD/4`
//! reference and `GAIN1_4`, full scale tracks the supply rail for
//! ratiometric `Vbus` / current-mirror sensing. Sampling can be triggered
//! phase-aligned on the EasyDMA `PWM` period-end event via PPI for
//! low-side/inline current sensing (wiring responsibility of the caller;
//! see `openspec/changes/add-nordic-nrf52840-support/design.md` §2.2).
//!
//! Upstream reference: `source/Arduino-FOC/src/current_sense/InlineCurrentSense.cpp`
//! (ADC pin read path), reached through [`barefoc_core::traits::adc::AdcPin`].

use barefoc_core::traits::adc::AdcPin;

/// SAADC full-scale input voltage for the default configuration
/// (internal 0.6 V reference × `GAIN1_6` = 3.6 V).
pub const SAADC_FULL_SCALE_V: f32 = 3.6;

/// SAADC full-scale input voltage for `VDD/4` reference with `GAIN1_4`
/// at a 3.3 V supply rail (`0.825 V * 4 = 3.3 V`).
pub const SAADC_FULL_SCALE_VDD4_V: f32 = 3.3;

/// Convert a raw 12-bit SAADC reading to volts for a given full-scale voltage.
pub fn raw_to_voltage(raw: u16, full_scale_v: f32) -> f32 {
    (raw.min(4095) as f32 / 4095.0) * full_scale_v
}

/// nRF52840 SAADC pin wrapper implementing [`AdcPin`] over a reading closure.
///
/// The closure typically spin-polls one `embassy_nrf::saadc::Saadc` sample
/// (see [`NrfSaadcAdcPin`] for the embassy-backed variant), keeping this type
/// usable in host tests with a plain function.
pub struct NrfAdcPin<R = fn() -> u16> {
    reader: R,
}

impl<R: FnMut() -> u16> NrfAdcPin<R> {
    /// Create a new `NrfAdcPin` from a reading closure or function.
    pub const fn new(reader: R) -> Self {
        Self { reader }
    }

    /// Convert a raw 12-bit ADC reading (`0..=4095`) to volts at `vref` full scale.
    pub fn to_voltage(&self, raw: u16, vref: f32) -> f32 {
        raw_to_voltage(raw, vref)
    }
}

impl<R: FnMut() -> u16> AdcPin for NrfAdcPin<R> {
    fn read(&mut self) -> u16 {
        (self.reader)()
    }
}

/// Fixed-value ADC pin helper for tests and simulation.
pub struct NrfAdcPinFixed {
    value: u16,
}

impl NrfAdcPinFixed {
    pub const fn new(value: u16) -> Self {
        Self { value }
    }

    pub fn set_value(&mut self, value: u16) {
        self.value = value;
    }
}

impl AdcPin for NrfAdcPinFixed {
    fn read(&mut self) -> u16 {
        self.value
    }
}

/// Embassy-backed SAADC pin: single-channel `embassy_nrf::saadc::Saadc`
/// sampled synchronously by spin-polling the async `sample()` future with a
/// no-op waker (the SAADC interrupt completes the DMA; each poll either
/// returns the finished sample or makes hardware progress).
#[cfg(feature = "embassy-nrf")]
pub struct NrfSaadcAdcPin<'d> {
    saadc: embassy_nrf::saadc::Saadc<'d, 1>,
    full_scale_v: f32,
}

#[cfg(feature = "embassy-nrf")]
impl<'d> NrfSaadcAdcPin<'d> {
    /// Create a pin over a single-channel SAADC configured by the caller
    /// (internal 0.6 V ref / `Gain1_6` for [`SAADC_FULL_SCALE_V`], or
    /// `VDD/4` / `Gain1_4` for [`SAADC_FULL_SCALE_VDD4_V`]).
    pub fn new(saadc: embassy_nrf::saadc::Saadc<'d, 1>, full_scale_v: f32) -> Self {
        Self {
            saadc,
            full_scale_v,
        }
    }

    /// Take one blocking 12-bit sample, spin-polling the DMA future.
    pub fn read_blocking(&mut self) -> u16 {
        use core::future::Future;
        use core::task::{Context, Poll, Waker};
        let mut buf = [0i16; 1];
        let mut fut = self.saadc.sample(&mut buf);
        // SAFETY: `fut` is a fresh local created and polled in place; it is
        // not moved while pinned and is dropped at the end of the call.
        let mut fut = unsafe { core::pin::Pin::new_unchecked(&mut fut) };
        let waker = Waker::noop();
        let mut cx = Context::from_waker(waker);
        loop {
            match fut.as_mut().poll(&mut cx) {
                Poll::Ready(()) => break,
                Poll::Pending => core::hint::spin_loop(),
            }
        }
        buf[0].clamp(0, 4095) as u16
    }

    /// Full-scale voltage this pin was configured for.
    pub fn full_scale_v(&self) -> f32 {
        self.full_scale_v
    }
}

#[cfg(feature = "embassy-nrf")]
impl AdcPin for NrfSaadcAdcPin<'_> {
    fn read(&mut self) -> u16 {
        self.read_blocking()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nrf_adc_pin_and_fixed() {
        let mut fixed = NrfAdcPinFixed::new(2048);
        assert_eq!(fixed.read(), 2048);
        fixed.set_value(4095);
        assert_eq!(fixed.read(), 4095);

        let mut pin = NrfAdcPin::new(|| 1024);
        assert_eq!(pin.read(), 1024);
        let v = pin.to_voltage(4095, SAADC_FULL_SCALE_V);
        assert!((v - 3.6).abs() < 1e-4);
        let v = pin.to_voltage(2048, 3.3);
        assert!((v - 1.65).abs() < 0.01);
    }

    #[test]
    fn raw_to_voltage_clamps() {
        assert_eq!(raw_to_voltage(0, 3.6), 0.0);
        assert!((raw_to_voltage(8191, 3.6) - 3.6).abs() < 1e-4);
    }
}
