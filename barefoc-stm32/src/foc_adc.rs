//! Unified `TIM1`-synchronized `ADC1` acquisition for Option A (`BemfTerminal`)
//! and Option B1/B2 (`LowSideFoc` `V0`-valley current + `Vbus` / `PH_x` sampling).
//!
//! Runs zero-allocation `f32` Clarke reconstruction and modulation-index clamping
//! for `STM32G4` (Microspora) and `STM32H5` (Miniata).

use barefoc_core::traits::adc::{LowSideFocSampleData, LowSideFocSampler};
use embassy_stm32::pac;

/// Trigger/acquisition profile for the unified `TIM1` -> `ADC1` pipeline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleProfile {
    /// Option A: `COMMON` + floating `PH_x` sampled inside PWM on-time window.
    BemfTerminal,
    /// Option B1/B2: `CS_A/B/C` + `Vbus` (or `PH_x`) sampled strictly at `TIM1` `V0` valley.
    LowSideFoc,
}

/// Configuration for [`Stm32LowSideFocAdc`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LowSideFocConfig {
    /// `ADC1` channel indices for `[CS_A, CS_B, CS_C]`.
    pub csa_channels: [u8; 3],
    /// `ADC1` channel index for `Vbus` (Microspora `PB11`) or `PH_x` (Miniata).
    pub vbus_or_phx_channel: u8,
    /// Current-sense amplifier sensitivity in V/A (e.g., `0.15` or `0.25`).
    pub csa_gain_v_per_a: f32,
    /// ADC reference voltage in Volts (typically `3.3`).
    pub vref_v: f32,
    /// Voltage divider scale for `Vbus` or `PH_x`.
    pub vbus_scale: f32,
    /// Maximum modulation index (`0.85..=0.92`) during HFI to preserve the `V0` CSA window.
    pub max_modulation_index: f32,
    /// Zero-current raw ADC offsets `[off_a, off_b, off_c]`.
    pub zero_offsets: [f32; 3],
}

impl Default for LowSideFocConfig {
    fn default() -> Self {
        Self {
            csa_channels: [4, 5, 6],
            vbus_or_phx_channel: 0,
            csa_gain_v_per_a: 0.25,
            vref_v: 3.3,
            vbus_scale: 11.0,
            max_modulation_index: 0.90,
            zero_offsets: [2048.0, 2048.0, 2048.0],
        }
    }
}

/// Reconstructed `V0`-valley current and bus-voltage sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LowSideFocSample {
    /// Phase currents `(i_a, i_b, i_c)` in Amps.
    pub i_abc: (f32, f32, f32),
    /// Stationary-frame Clarke currents `(i_alpha, i_beta)` in Amps.
    pub i_ab: (f32, f32),
    /// Measured or inferred bus voltage $V_{bus}$ in Volts.
    pub v_bus: f32,
}

/// Non-blocking `TIM1` `V0`-synchronized `ADC1` sampler for Option B1/B2.
pub struct Stm32LowSideFocAdc {
    config: LowSideFocConfig,
    profile: SampleProfile,
}

impl Stm32LowSideFocAdc {
    /// Creates a new [`Stm32LowSideFocAdc`] instance.
    pub const fn new(config: LowSideFocConfig, profile: SampleProfile) -> Self {
        Self { config, profile }
    }

    /// Returns the active [`SampleProfile`].
    #[inline]
    pub const fn profile(&self) -> SampleProfile {
        self.profile
    }

    /// Clamps a normalized PWM duty cycle `[0.0, 1.0]` to preserve the `V0`
    /// low-side CSA settling window when HFI is active.
    #[inline]
    pub fn clamp_hfi_duty(&self, duty: f32) -> f32 {
        let max_m = self.config.max_modulation_index.clamp(0.5, 0.98);
        let min_d = 1.0 - max_m;
        duty.clamp(min_d, max_m)
    }

    /// Infers $V_{bus}$ on boards without a dedicated `Vbus` ADC pin (such as Miniata)
    /// from the active high-side phase terminal voltage `v_phx` and its duty cycle `duty`.
    #[inline]
    pub fn infer_vbus_from_phx(v_phx: f32, duty: f32, fallback_vbus: f32) -> f32 {
        if duty > 0.25 && v_phx > 1.0 {
            (v_phx / duty).clamp(3.0, 48.0)
        } else {
            fallback_vbus
        }
    }

    /// Configures `ADC1` clock/analog/enable if needed, sets `TIM1` `TRGO` = `Update`,
    /// and arms `ADC1` 4-channel injected sequence (`CS_A`, `CS_B`, `CS_C`, `Vbus/PH_x`).
    pub fn init(&self) {
        // Ensure GPIOA & ADC1 clocks are enabled before touching ADC1 registers.
        pac::RCC.ahb2enr().modify(|w| {
            w.set_gpioaen(true);
            #[cfg(feature = "_stm32h5")]
            w.set_adc1en(true);
            #[cfg(feature = "_stm32g4")]
            w.set_adc12en(true);
        });
        // Configure PA0, PA4, PA5, PA6 as analog inputs (Miniata COMMON + CS_A/B/C).
        pac::GPIOA.moder().modify(|w| {
            w.set_moder(0, pac::gpio::vals::Moder::Analog);
            w.set_moder(4, pac::gpio::vals::Moder::Analog);
            w.set_moder(5, pac::gpio::vals::Moder::Analog);
            w.set_moder(6, pac::gpio::vals::Moder::Analog);
        });

        let adc = pac::ADC1;
        if !adc.cr().read().aden() {
            adc.cr().modify(|w| w.set_deeppwd(false));
            adc.cr().modify(|w| w.set_advregen(true));
            for _ in 0..2_000 {
                core::hint::spin_loop();
            }
            adc.cr().modify(|w| {
                w.set_adcaldif(false);
                w.set_adcal(true);
            });
            while adc.cr().read().adcal() {
                core::hint::spin_loop();
            }
            adc.isr().write(|w| w.set_adrdy(true));
            adc.cr().modify(|w| w.set_aden(true));
            while !adc.isr().read().adrdy() {
                core::hint::spin_loop();
            }
        }

        let arr = pac::TIM1.arr().read().arr();
        let (ocm, ccr4) = match self.profile {
            SampleProfile::BemfTerminal => (
                pac::timer::vals::Ocm::PwmMode1,
                if arr > 4 { 2 } else { 1 },
            ),
            SampleProfile::LowSideFoc => (
                pac::timer::vals::Ocm::PwmMode2,
                arr.saturating_sub(2).max(1),
            ),
        };
        pac::TIM1.ccmr_output(1).modify(|w| {
            w.set_ocm(1, ocm); // CH4 is index 1 in ccmr_output(1)
            w.set_ocpe(1, false);
        });
        pac::TIM1.ccr(3).write(|w| w.set_ccr(ccr4)); // CH4 is index 3
        pac::TIM1.ccer().modify(|w| w.set_cce(3, true));
        pac::TIM1.cr2().modify(|w| {
            w.set_mms(pac::timer::vals::Mms::CompareOc4);
        });

        adc.jsqr().write(|w| {
            w.set_jl(3); // 4 injected conversions
            w.set_jextsel(0); // TIM1_TRGO
            w.set_jexten(pac::adc::vals::Exten::RisingEdge);
            w.set_jsq(0, self.config.csa_channels[0]);
            w.set_jsq(1, self.config.csa_channels[1]);
            w.set_jsq(2, self.config.csa_channels[2]);
            w.set_jsq(3, self.config.vbus_or_phx_channel);
        });
        adc.cr().modify(|w| w.set_jadstart(true));
    }

    /// Samples `samples` zero-current `TIM1`-triggered `ADC1` frames at idle and
    /// updates `zero_offsets` (`[CS_A, CS_B, CS_C]`) to eliminate CSA DC bias.
    pub fn calibrate_zero_offsets(&mut self, samples: u32) {
        let adc = pac::ADC1;
        let count = samples.max(1);
        let mut sum = [0.0f32; 3];
        let mut got = 0u32;
        let mut spins = 0u32;
        while got < count && spins < 500_000 {
            spins += 1;
            if adc.isr().read().jeos() {
                adc.isr().write(|w| {
                    w.set_jeos(true);
                    w.set_jeoc(true);
                });
                sum[0] += adc.jdr(0).read().jdata() as f32;
                sum[1] += adc.jdr(1).read().jdata() as f32;
                sum[2] += adc.jdr(2).read().jdata() as f32;
                got += 1;
            }
        }
        if got > 0 {
            let inv = 1.0 / (got as f32);
            self.config.zero_offsets = [sum[0] * inv, sum[1] * inv, sum[2] * inv];
        }
    }

    /// Polls `ADC1` injected end-of-sequence (`JEOS`) without blocking and
    /// reconstructs `(i_a, i_b, i_c)`, Clarke `(i_alpha, i_beta)`, and `v_bus`.
    #[inline]
    pub fn poll_sample(&self) -> Option<LowSideFocSample> {
        let adc = pac::ADC1;
        if !adc.isr().read().jeos() {
            return None;
        }
        adc.isr().write(|w| {
            w.set_jeos(true);
            w.set_jeoc(true);
        });

        let raw_a = adc.jdr(0).read().jdata() as f32;
        let raw_b = adc.jdr(1).read().jdata() as f32;
        let raw_c = adc.jdr(2).read().jdata() as f32;
        let raw_v = adc.jdr(3).read().jdata() as f32;

        let count_to_amps =
            self.config.vref_v / (4095.0 * self.config.csa_gain_v_per_a.max(0.01));
        let ia = (raw_a - self.config.zero_offsets[0]) * count_to_amps;
        let ib = (raw_b - self.config.zero_offsets[1]) * count_to_amps;
        let ic = (raw_c - self.config.zero_offsets[2]) * count_to_amps;

        // Balanced 3-phase Clarke transform:
        // i_alpha = ia, i_beta = (ia + 2*ib) / sqrt(3)
        let i_alpha = ia;
        let i_beta = (ia + 2.0 * ib) * 0.577_350_26;
        let v_bus = (raw_v / 4095.0) * self.config.vref_v * self.config.vbus_scale;

        Some(LowSideFocSample {
            i_abc: (ia, ib, ic),
            i_ab: (i_alpha, i_beta),
            v_bus,
        })
    }
}

impl LowSideFocSampler for Stm32LowSideFocAdc {
    #[inline]
    fn poll_foc_sample(&self) -> Option<LowSideFocSampleData> {
        self.poll_sample().map(|s| LowSideFocSampleData {
            i_ab: s.i_ab,
            v_bus: s.v_bus,
        })
    }

    #[inline]
    fn clamp_hfi_duty(&self, duty: f32) -> f32 {
        Stm32LowSideFocAdc::clamp_hfi_duty(self, duty)
    }
}
