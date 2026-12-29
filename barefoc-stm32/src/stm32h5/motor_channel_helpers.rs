//! Reusable `#![no_std]` STM32H5 motor-channel bring-up parameters and
//! canonical [`LowSideFocConfig`] constructors extracted from
//! `bareFOC/src/runners/motor_channel.rs`.
//!
//! Centralizes the bench-measured Miniata DRV8311H + MT6701 + `LowSideFocAdc`
//! constants and the hybrid DC + BLDC 3-PWM DRV8311H bring-up parameters so
//! firmware runners do not duplicate magic literals across
//! `assemble_motor_channels!` branches.

#[cfg(feature = "embassy-stm32")]
use crate::foc_adc::LowSideFocConfig;

/// Default DRV8311H supply voltage (Volts) for Miniata and hybrid 3-PWM bring-up.
pub const DEFAULT_DRV8311_SUPPLY_V: f32 = 5.0;

/// Default DRV8311H voltage limit (Volts) for Miniata and hybrid 3-PWM bring-up.
pub const DEFAULT_DRV8311_LIMIT_V: f32 = 1.5;

/// Bench-verified Miniata DRV8311H hardware `GAIN` strap (floating/Hi-Z = 1.0 V/A).
///
/// Verified 2026-12-09 via `J` DC step + PSU anchor: assuming 0.25 V/A over-read
/// phase currents by ~4×.
pub const MINIATA_DRV8311_CSA_GAIN_V_PER_A: f32 = 1.0;

/// Legacy hybrid-branch DRV8311H `GAIN` setting (0.25 V/A, `Drv8311CsaGain::Gain0V25`).
///
/// Preserved verbatim from the `cfg(all(has_dc, has_bldc_3pwm))` branch in
/// `motor_channel.rs`; intentionally distinct from [`MINIATA_DRV8311_CSA_GAIN_V_PER_A`].
pub const HYBRID_DRV8311_CSA_GAIN_V_PER_A: f32 = 0.25;

/// Default MT6701 SSI/SPI bus clock (Hz) for the 3-PWM shared-bus bring-up.
///
/// Matches `embassy_stm32::time::mhz(1)` and `MODE_1` (`SpiMode::Mode1`).
pub const DEFAULT_MT6701_SPI_HZ: u32 = 1_000_000;

/// Default MT6701 SSI/SPI retry limit passed to `UniversalSensor::build_mt6701`.
pub const DEFAULT_MT6701_MAX_RETRIES: u8 = 3;

/// Default delay (ms) after driver disable before initializing the MT6701 encoder.
pub const DEFAULT_ENCODER_POWERUP_DELAY_MS: u64 = 20;

/// Pure `#![no_std]` bring-up parameters for a DRV8311H 3-PWM channel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Drv8311BringupParams {
    /// Configured power-supply rail voltage (`voltage_power_supply`) in Volts.
    pub voltage_power_supply: f32,
    /// Configured phase voltage limit (`voltage_limit`) in Volts.
    pub voltage_limit: f32,
    /// Hardware CSA gain strap sensitivity in V/A.
    pub csa_gain_v_per_a: f32,
}

impl Drv8311BringupParams {
    /// Canonical Miniata DRV8311H bring-up parameters (floating `GAIN` pin = 1.0 V/A).
    pub const fn miniata() -> Self {
        Self {
            voltage_power_supply: DEFAULT_DRV8311_SUPPLY_V,
            voltage_limit: DEFAULT_DRV8311_LIMIT_V,
            csa_gain_v_per_a: MINIATA_DRV8311_CSA_GAIN_V_PER_A,
        }
    }

    /// Hybrid DC + BLDC-3PWM branch DRV8311H bring-up parameters (`Gain0V25`).
    pub const fn hybrid() -> Self {
        Self {
            voltage_power_supply: DEFAULT_DRV8311_SUPPLY_V,
            voltage_limit: DEFAULT_DRV8311_LIMIT_V,
            csa_gain_v_per_a: HYBRID_DRV8311_CSA_GAIN_V_PER_A,
        }
    }
}

/// Pure `#![no_std]` bring-up parameters for an MT6701 SPI encoder (`Mode1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mt6701SpiBringupParams {
    /// SPI bus frequency in Hz.
    pub frequency_hz: u32,
    /// Maximum CRC/framing retries passed to `UniversalSensor::build_mt6701`.
    pub max_retries: u8,
    /// Power-up settle delay before `encoder.init(clock)` in milliseconds.
    pub powerup_delay_ms: u64,
}

impl Mt6701SpiBringupParams {
    /// Canonical Miniata shared-SPI MT6701 bring-up (`1 MHz`, `Mode1`, 3 retries).
    pub const fn miniata() -> Self {
        Self {
            frequency_hz: DEFAULT_MT6701_SPI_HZ,
            max_retries: DEFAULT_MT6701_MAX_RETRIES,
            powerup_delay_ms: DEFAULT_ENCODER_POWERUP_DELAY_MS,
        }
    }
}

/// Canonical bench-measured [`LowSideFocConfig`] for Miniata (STM32H503 + DRV8311H).
///
/// Exact values extracted from `bareFOC/src/runners/motor_channel.rs`:
/// - `csa_channels`: `[18, 19, 3]` (`PA4=INP18`, `PA5=INP19`, `PA6=INP3`)
/// - `vbus_or_phx_channel`: `0` (`PA0=INP0`)
/// - `ph_channels`: `[1, 14, 15]` (`PA1=INP1`, `PA2=INP14`, `PA3=INP15`)
/// - `csa_gain_v_per_a`: `1.0` (floating DRV8311H `GAIN` strap, verified 2026-12-09)
/// - `vbus_scale`: `3.73` (bench-measured 2026-12-08)
/// - `regular_trigger_oc5_mid`: `true` (mid-active-vector BEMF sampling)
/// - `regular_bemf_pair`: `false` (disabled pending IRQ/DMA capture)
/// - All remaining fields match `LowSideFocConfig::default()`.
#[cfg(feature = "embassy-stm32")]
pub const fn miniata_low_side_foc_config() -> LowSideFocConfig {
    LowSideFocConfig {
        csa_channels: [18, 19, 3],
        vbus_or_phx_channel: 0,
        ph_channels: [1, 14, 15],
        csa_gain_v_per_a: MINIATA_DRV8311_CSA_GAIN_V_PER_A,
        vref_v: 3.3,
        vbus_scale: 3.73,
        max_modulation_index: 0.90,
        zero_offsets: [2048.0, 2048.0, 2048.0],
        r_ds_on_ls_ohm: 0.021,
        r_ds_on_tempco_per_c: 0.0039,
        junction_temp_c: 25.0,
        regular_trigger_v7: false,
        regular_trigger_oc5_mid: true,
        regular_bemf_pair: false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drv8311_miniata_and_hybrid_preserve_gain_divergence() {
        let miniata = Drv8311BringupParams::miniata();
        let hybrid = Drv8311BringupParams::hybrid();
        assert_eq!(miniata.voltage_power_supply, 5.0);
        assert_eq!(miniata.voltage_limit, 1.5);
        assert_eq!(miniata.csa_gain_v_per_a, 1.0);
        assert_eq!(hybrid.voltage_power_supply, 5.0);
        assert_eq!(hybrid.voltage_limit, 1.5);
        assert_eq!(hybrid.csa_gain_v_per_a, 0.25);
    }

    #[test]
    fn mt6701_miniata_defaults_match_runner() {
        let spi = Mt6701SpiBringupParams::miniata();
        assert_eq!(spi.frequency_hz, 1_000_000);
        assert_eq!(spi.max_retries, 3);
        assert_eq!(spi.powerup_delay_ms, 20);
    }

    #[cfg(feature = "embassy-stm32")]
    #[test]
    fn miniata_low_side_foc_config_matches_exact_bench_values() {
        let cfg = miniata_low_side_foc_config();
        let def = LowSideFocConfig::default();
        assert_eq!(cfg.csa_channels, [18, 19, 3]);
        assert_eq!(cfg.vbus_or_phx_channel, 0);
        assert_eq!(cfg.ph_channels, [1, 14, 15]);
        assert_eq!(cfg.csa_gain_v_per_a, 1.0);
        assert_eq!(cfg.vbus_scale, 3.73);
        assert!(cfg.regular_trigger_oc5_mid);
        assert!(!cfg.regular_bemf_pair);
        assert_eq!(cfg.vref_v, def.vref_v);
        assert_eq!(cfg.max_modulation_index, def.max_modulation_index);
        assert_eq!(cfg.zero_offsets, def.zero_offsets);
        assert_eq!(cfg.r_ds_on_ls_ohm, def.r_ds_on_ls_ohm);
        assert_eq!(cfg.r_ds_on_tempco_per_c, def.r_ds_on_tempco_per_c);
        assert_eq!(cfg.junction_temp_c, def.junction_temp_c);
        assert_eq!(cfg.regular_trigger_v7, def.regular_trigger_v7);
    }
}
