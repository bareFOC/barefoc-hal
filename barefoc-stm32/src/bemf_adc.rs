//! Non-blocking `TIM1`-synchronized `ADC1` BEMF sampling for STM32H5 (`STM32H503`).
//!
//! Uses `ADC1` injected conversions (`JSQR` -> `JDR1`, `JDR2`) triggered by
//! `TIM1_TRGO` so `COMMON` and the active floating phase (`PH_A` / `PH_B` / `PH_C`)
//! are sampled synchronously during the PWM window without blocking the control loop.

use barefoc_core::motor::FloatingPhase;
use barefoc_core::traits::adc::{BemfSample, BemfSampler};
use embassy_stm32::pac;

/// ADC1 channel mapping for BEMF sensing (`COMMON` and `PH_A`/`PH_B`/`PH_C`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BemfAdcChannels {
    /// `ADC1` channel number for the virtual neutral `COMMON` node (e.g., `PA0` -> `0`).
    pub common_ch: u8,
    /// `ADC1` channel number for Phase A BEMF divider (e.g., `PA1` -> `1`).
    pub ph_a_ch: u8,
    /// `ADC1` channel number for Phase B BEMF divider (e.g., `PA2` -> `14`).
    pub ph_b_ch: u8,
    /// `ADC1` channel number for Phase C BEMF divider (e.g., `PA3` -> `15`).
    pub ph_c_ch: u8,
}

impl BemfAdcChannels {
    /// Miniata (`STM32H503KBU6`) default BEMF ADC1 channel mapping:
    /// - `COMMON`: `PA0` (`ADC1_INP0`)
    /// - `PH_A`: `PA1` (`ADC1_INP1`)
    /// - `PH_B`: `PA2` (`ADC1_INP14`)
    /// - `PH_C`: `PA3` (`ADC1_INP15`)
    pub const MINIATA: Self = Self {
        common_ch: 0,
        ph_a_ch: 1,
        ph_b_ch: 14,
        ph_c_ch: 15,
    };

    /// Returns the `ADC1` channel for the given floating phase.
    #[inline]
    pub const fn channel_for(&self, phase: FloatingPhase) -> u8 {
        match phase {
            FloatingPhase::PhaseA => self.ph_a_ch,
            FloatingPhase::PhaseB => self.ph_b_ch,
            FloatingPhase::PhaseC => self.ph_c_ch,
        }
    }
}

/// Latest synchronous BEMF sample pair (`COMMON` + active floating phase).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BemfAdcSample {
    /// Raw 12-bit `ADC1` reading for `COMMON`.
    pub common_raw: u16,
    /// Raw 12-bit `ADC1` reading for the active floating phase.
    pub phase_raw: u16,
    /// Scaled `COMMON` voltage in Volts.
    pub common_v: f32,
    /// Scaled floating-phase voltage in Volts.
    pub phase_v: f32,
}

/// Non-blocking `TIM1`-synchronized `ADC1` BEMF sampler for STM32H5.
pub struct Stm32H5BemfAdc {
    channels: BemfAdcChannels,
    active_phase: FloatingPhase,
    vref_v: f32,
    divider_gain: f32,
}

impl Stm32H5BemfAdc {
    /// Creates a new BEMF ADC sampler instance.
    ///
    /// - `vref_v`: ADC reference voltage (typically `3.3`).
    /// - `divider_gain`: `(R_top + R_bot) / R_bot` resistor divider ratio.
    pub const fn new(channels: BemfAdcChannels, vref_v: f32, divider_gain: f32) -> Self {
        Self {
            channels,
            active_phase: FloatingPhase::PhaseA,
            vref_v,
            divider_gain,
        }
    }

    /// Initializes `PA0..PA3` as analog inputs, enables `ADC1` with calibration,
    /// configures `TIM1` `TRGO` on update, and arms `ADC1` injected sequence
    /// (`JDR1 = COMMON`, `JDR2 = floating phase`) on `TIM1_TRGO`.
    pub fn init(&mut self) {
        // 1. Enable GPIOA & ADC1 clocks.
        pac::RCC.ahb2enr().modify(|w| {
            w.set_gpioaen(true);
            #[cfg(feature = "_stm32h5")]
            w.set_adc1en(true);
            #[cfg(feature = "_stm32g4")]
            w.set_adc12en(true);
        });

        // 2. Configure PA0, PA1, PA2, PA3 to Analog mode (MODER = 0b11, PUPDR = 0b00).
        pac::GPIOA.moder().modify(|w| {
            w.set_moder(0, pac::gpio::vals::Moder::Analog);
            w.set_moder(1, pac::gpio::vals::Moder::Analog);
            w.set_moder(2, pac::gpio::vals::Moder::Analog);
            w.set_moder(3, pac::gpio::vals::Moder::Analog);
        });
        pac::GPIOA.pupdr().modify(|w| {
            w.set_pupdr(0, pac::gpio::vals::Pupdr::Floating);
            w.set_pupdr(1, pac::gpio::vals::Pupdr::Floating);
            w.set_pupdr(2, pac::gpio::vals::Pupdr::Floating);
            w.set_pupdr(3, pac::gpio::vals::Pupdr::Floating);
        });

        let adc = pac::ADC1;

        // 3. Exit deep power-down and enable ADC voltage regulator.
        adc.cr().modify(|w| w.set_deeppwd(false));
        adc.cr().modify(|w| w.set_advregen(true));
        for _ in 0..2_000 {
            core::hint::spin_loop();
        }

        // 4. Calibrate ADC1 in single-ended mode.
        if !adc.cr().read().aden() {
            adc.cr().modify(|w| {
                w.set_adcaldif(false);
                w.set_adcal(true);
            });
            while adc.cr().read().adcal() {
                core::hint::spin_loop();
            }
        }

        // 5. Configure fast sampling time (12.5 cycles) on channels 0, 1, 14, 15.
        adc.smpr(0).modify(|w| {
            w.set_smp(0, pac::adc::vals::SampleTime::Cycles125);
            w.set_smp(1, pac::adc::vals::SampleTime::Cycles125);
        });
        adc.smpr(1).modify(|w| {
            w.set_smp(4, pac::adc::vals::SampleTime::Cycles125); // ch 14
            w.set_smp(5, pac::adc::vals::SampleTime::Cycles125); // ch 15
        });

        // 6. Enable ADC1 and wait for ADRDY.
        adc.isr().write(|w| w.set_adrdy(true));
        adc.cr().modify(|w| w.set_aden(true));
        while !adc.isr().read().adrdy() {
            core::hint::spin_loop();
        }

        // 7. Configure TIM1 CH4 (internal, no pin) as PWM Mode 1 with CCR4 = 2
        // and TRGO = OC4REF so ADC1 samples strictly at the CNT == 0 valley
        // (center of the active PWM ON-time), never at the CNT == ARR crest.
        let arr = pac::TIM1.arr().read().arr();
        let ccr4 = if arr > 4 { 2 } else { 1 };
        pac::TIM1.ccmr_output(1).modify(|w| {
            w.set_ocm(1, pac::timer::vals::Ocm::PwmMode1); // CH4 is index 1 in ccmr_output(1)
            w.set_ocpe(1, false);
        });
        pac::TIM1.ccr(3).write(|w| w.set_ccr(ccr4)); // CH4 is index 3
        pac::TIM1.ccer().modify(|w| w.set_cce(3, true));
        pac::TIM1.cr2().modify(|w| {
            w.set_mms(pac::timer::vals::Mms::CompareOc4);
        });

        // 8. Program injected sequence: JL = 1 (2 conversions), JEXTEN = RISING_EDGE, JEXTSEL = 0 (TIM1_TRGO).
        self.write_jsqr(self.active_phase);

        // 9. Arm injected conversions to wait for TIM1_TRGO.
        adc.cr().modify(|w| w.set_jadstart(true));
    }

    /// Updates the floating-phase channel (`JSQ2`) for the next `TIM1_TRGO` sample.
    #[inline]
    pub fn set_floating_phase(&mut self, phase: FloatingPhase) {
        if self.active_phase != phase {
            self.active_phase = phase;
            self.write_jsqr(phase);
        }
    }

    /// Polls for a completed `TIM1_TRGO`-triggered injected conversion pair without blocking.
    #[inline]
    pub fn poll_sample(&self) -> Option<BemfAdcSample> {
        let adc = pac::ADC1;
        let isr = adc.isr().read();
        if !isr.jeos() {
            return None;
        }
        // Clear JEOS and JEOC by writing 1.
        adc.isr().write(|w| {
            w.set_jeos(true);
            w.set_jeoc(true);
        });

        let common_raw = adc.jdr(0).read().jdata();
        let phase_raw = adc.jdr(1).read().jdata();
        let scale = (self.vref_v * self.divider_gain) / 4095.0;

        Some(BemfAdcSample {
            common_raw,
            phase_raw,
            common_v: common_raw as f32 * scale,
            phase_v: phase_raw as f32 * scale,
        })
    }

    #[inline]
    fn write_jsqr(&self, phase: FloatingPhase) {
        let ch_common = self.channels.common_ch;
        let ch_phase = self.channels.channel_for(phase);
        pac::ADC1.jsqr().write(|w| {
            w.set_jl(1); // 2 injected conversions
            w.set_jextsel(0); // TIM1_TRGO on STM32H5
            w.set_jexten(pac::adc::vals::Exten::RisingEdge);
            w.set_jsq(0, ch_common);
            w.set_jsq(1, ch_phase);
        });
    }
}

impl BemfSampler for Stm32H5BemfAdc {
    #[inline]
    fn set_floating_phase(&mut self, phase: FloatingPhase) {
        Stm32H5BemfAdc::set_floating_phase(self, phase);
    }

    #[inline]
    fn poll_bemf_sample(&self) -> Option<BemfSample> {
        self.poll_sample().map(|s| BemfSample {
            common_v: s.common_v,
            phase_v: s.phase_v,
        })
    }
}
