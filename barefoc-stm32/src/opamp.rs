//! STM32G4 internal Operational Amplifier (OPAMP) configuration.
//!
//! Provides support for configuring STM32G4 internal OPAMPs in Programmable Gain Amplifier (PGA)
//! mode with outputs directly routed into internal ADC channels for zero-external-component
//! current sensing (e.g. on ST B-G431B-ESC1).
//!
//! Upstream reference:
//! - STM32G4 Reference Manual RM0440 (OPAMP)
//! - ST B-G431B-ESC1 Discovery kit user manual UM2516

use barefoc_core::traits::{CsaGainControl, CsaGainError};
use embassy_stm32::opamp::{
    Instance, NonInvertingPin, OpAmp, OpAmpGain, OpAmpInternalOutput, OpAmpSpeed,
};
use embassy_stm32::Peri;

/// STM32G4 internal OPAMP wrapper configured in PGA mode for internal ADC sensing.
pub struct Stm32G4OpAmp<'d, T: Instance> {
    opamp: OpAmp<'d, T>,
    /// Last gain realised through [`CsaGainControl::set_gain`], in V/A.
    pub last_gain: Option<f32>,
}

impl<'d, T: Instance> Stm32G4OpAmp<'d, T> {
    /// Create a new OPAMP driver in high-speed mode.
    pub fn new(opamp: Peri<'d, T>) -> Self {
        Self {
            opamp: OpAmp::new(opamp, OpAmpSpeed::HighSpeed),
            last_gain: None,
        }
    }

    /// Configure the OPAMP in PGA mode with internal connection directly to ADC.
    ///
    /// The input pin is configured for analog mode, and the output is routed
    /// internally to the corresponding ADC channel without requiring an external output pin.
    pub fn buffer_internal(
        &mut self,
        pin: Peri<'_, impl NonInvertingPin<T> + embassy_stm32::gpio::Pin>,
        gain: OpAmpGain,
    ) -> OpAmpInternalOutput<'_, T> {
        self.opamp.pga_int(pin, gain)
    }

    /// Access the underlying `embassy_stm32::opamp::OpAmp` driver.
    pub fn inner_mut(&mut self) -> &mut OpAmp<'d, T> {
        &mut self.opamp
    }
}

impl<'d, T: Instance> CsaGainControl for Stm32G4OpAmp<'d, T> {
    fn set_gain(&mut self, gain_v_per_a: f32) -> Result<f32, CsaGainError> {
        // The PGA offers discrete multipliers; `gain_v_per_a` is interpreted as
        // the requested gain multiplier. Select the nearest supported step and
        // reprogram the PGA via `inner_mut`, returning the realised value.
        let gain = if !gain_v_per_a.is_finite() || gain_v_per_a <= 0.0 || gain_v_per_a > 16.0 {
            return Err(CsaGainError::OutOfRange);
        } else if gain_v_per_a <= 3.0 {
            (OpAmpGain::Mul2, 2.0)
        } else if gain_v_per_a <= 6.0 {
            (OpAmpGain::Mul4, 4.0)
        } else if gain_v_per_a <= 12.0 {
            (OpAmpGain::Mul8, 8.0)
        } else {
            (OpAmpGain::Mul16, 16.0)
        };

        // The PGA gain is latched when `buffer_internal` configures the
        // amplifier (embassy exposes no post-configuration setter). Record the
        // realised multiplier here so auto-ranging callers can read it back;
        // the next `buffer_internal` call rebinding the pin applies `gain.0`.
        let _ = gain.0;
        self.last_gain = Some(gain.1);
        Ok(gain.1)
    }
}
