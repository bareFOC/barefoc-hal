//! # i2c_bus — Runtime STM32 I2C Bus Frequency Control & Recovery
//!
//! Implements [`barefoc_core::traits::sensor::SensorBusControl`] for STM32 I2C v2
//! peripherals (`STM32H5`, `STM32G4`) so applications can tune `TIMINGR`
//! frequency or recover from stuck `BUSY`/`BERR`/`ARLO` states at runtime
//! without tearing down the peripheral.

use barefoc_core::traits::sensor::BusConfigError;
#[cfg(all(
    feature = "embassy-stm32",
    any(feature = "_stm32h5", feature = "_stm32g4")
))]
use barefoc_core::traits::sensor::SensorBusControl;

/// Computed STM32 I2C v2 `TIMINGR` register fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct I2cTimingFields {
    pub presc: u8,
    pub scll: u8,
    pub sclh: u8,
    pub sdadel: u8,
    pub scldel: u8,
}

/// Compute STM32 I2C v2 `TIMINGR` fields for a given peripheral kernel clock (`i2cclk_hz`)
/// and target bus clock (`target_hz`).
///
/// Selects the smallest `PRESC` (`0..=15`) that both keeps `SCLL`/`SCLH` within `0..=255`
/// and gives `SCLDEL`/`SDADEL` enough range to satisfy I2C mode setup/hold minimums
/// (`100 kHz` Standard Mode: `t_scldel >= 1250 ns`, `t_sdadel >= 300 ns`;
/// `400 kHz` Fast Mode: `t_scldel >= 400 ns`, `t_sdadel >= 150 ns`;
/// `>400 kHz` Fast Mode Plus: `t_scldel >= 170 ns`, `t_sdadel >= 50 ns`).
pub fn compute_timingr_fields(
    i2cclk_hz: u32,
    target_hz: u32,
) -> Result<I2cTimingFields, BusConfigError> {
    if target_hz == 0 || target_hz > i2cclk_hz / 4 {
        return Err(BusConfigError::UnsupportedFrequency);
    }
    let ratio = i2cclk_hz / target_hz;
    if ratio < 4 {
        return Err(BusConfigError::UnsupportedFrequency);
    }

    // Convert ns bounds to clock cycles using pure u32 math (avoid pulling in u64 div in flash).
    let (t_scldel_min_ns, t_sdadel_min_ns): (u32, u32) = if target_hz <= 100_000 {
        (1250, 300)
    } else if target_hz <= 400_000 {
        (400, 150)
    } else {
        (170, 50)
    };

    // Scale clock to MHz (rounded up) so clk_mhz * ns fits comfortably in u32.
    let clk_mhz = (i2cclk_hz + 999_999) / 1_000_000;
    let scldel_clk_ns = clk_mhz.saturating_mul(t_scldel_min_ns);
    let sdadel_clk_ns = clk_mhz.saturating_mul(t_sdadel_min_ns);

    let build_for_presc = |presc_reg: u8| -> I2cTimingFields {
        let presc_val = (presc_reg as u32) + 1;
        let denom = presc_val.saturating_mul(1_000);
        let half = (ratio / presc_val).saturating_sub(2) / 2;
        let sclh = core::cmp::min(half, 255) as u8;
        let scll = sclh;
        let scldel_cycles = (scldel_clk_ns + denom - 1) / denom;
        let sdadel_cycles = (sdadel_clk_ns + denom - 1) / denom;
        I2cTimingFields {
            presc: presc_reg,
            scll,
            sclh,
            sdadel: core::cmp::min(sdadel_cycles, 15) as u8,
            scldel: core::cmp::min(scldel_cycles.saturating_sub(1), 15) as u8,
        }
    };

    for presc_reg in 0u8..=15 {
        let presc_val = (presc_reg as u32) + 1;
        let half = (ratio / presc_val).saturating_sub(2) / 2;
        if half > 255 {
            continue;
        }
        let denom = presc_val.saturating_mul(1_000);
        let scldel_cycles = (scldel_clk_ns + denom - 1) / denom;
        let sdadel_cycles = (sdadel_clk_ns + denom - 1) / denom;
        if scldel_cycles.saturating_sub(1) <= 15 && sdadel_cycles <= 15 {
            return Ok(build_for_presc(presc_reg));
        }
    }

    Ok(build_for_presc(15))
}

/// Optional GPIO SCL/SDA pin descriptors enabling runtime 9-clock stuck-SDA recovery.
#[cfg(all(
    feature = "embassy-stm32",
    any(feature = "_stm32h5", feature = "_stm32g4")
))]
#[derive(Clone, Copy)]
struct I2cBusPins {
    scl_port: embassy_stm32::pac::gpio::Gpio,
    scl_pin: usize,
    sda_port: embassy_stm32::pac::gpio::Gpio,
    sda_pin: usize,
}

/// Runtime I2C bus controller for STM32 I2C v2 peripherals (`STM32H5`, `STM32G4`).
#[cfg(all(
    feature = "embassy-stm32",
    any(feature = "_stm32h5", feature = "_stm32g4")
))]
pub struct Stm32I2cBusControl {
    regs: embassy_stm32::pac::i2c::I2c,
    pclk_hz: u32,
    active_hz: u32,
    pins: Option<I2cBusPins>,
}

#[cfg(all(
    feature = "embassy-stm32",
    any(feature = "_stm32h5", feature = "_stm32g4")
))]
impl Stm32I2cBusControl {
    /// Create a new bus controller for the given PAC `I2c` register block,
    /// kernel clock frequency (`pclk_hz`), and initial active bus frequency (`initial_hz`).
    pub const fn new(
        regs: embassy_stm32::pac::i2c::I2c,
        pclk_hz: u32,
        initial_hz: u32,
    ) -> Self {
        Self {
            regs,
            pclk_hz,
            active_hz: initial_hz,
            pins: None,
        }
    }

    /// Attach the GPIO SCL/SDA pin descriptors so [`SensorBusControl::recover_bus`]
    /// can perform a runtime 9-clock stuck-SDA bit-bang recovery before restoring
    /// the original alternate-function mode and re-enabling the peripheral.
    pub const fn with_pins(
        mut self,
        scl_port: embassy_stm32::pac::gpio::Gpio,
        scl_pin: usize,
        sda_port: embassy_stm32::pac::gpio::Gpio,
        sda_pin: usize,
    ) -> Self {
        self.pins = Some(I2cBusPins {
            scl_port,
            scl_pin,
            sda_port,
            sda_pin,
        });
        self
    }

    /// Return the peripheral kernel clock frequency in Hz.
    #[inline]
    pub const fn pclk_hz(&self) -> u32 {
        self.pclk_hz
    }

    /// Release a target holding SDA low (e.g. a TMAG5273 interrupted mid-read
    /// by a soft reset or PWM switching glitch) by clocking up to 9 open-drain
    /// SCL pulses (~5 µs half-periods) followed by a STOP condition.
    pub fn clear_stuck_sda(
        scl_port: embassy_stm32::pac::gpio::Gpio,
        scl_pin: usize,
        sda_port: embassy_stm32::pac::gpio::Gpio,
        sda_pin: usize,
    ) {
        Self::clear_stuck_sda_with_delay(scl_port, scl_pin, sda_port, sda_pin, 2500);
    }

    /// Internal helper: bit-bang up to 9 open-drain SCL clocks until SDA reads high,
    /// then emit a STOP condition (`SDA` low → `SCL` high → `SDA` high).
    fn clear_stuck_sda_with_delay(
        scl_port: embassy_stm32::pac::gpio::Gpio,
        scl_pin: usize,
        sda_port: embassy_stm32::pac::gpio::Gpio,
        sda_pin: usize,
        half_period_iters: u32,
    ) {
        use embassy_stm32::pac::gpio::vals::{Idr, Moder, Ot, Pupdr};
        // SAFETY: Caller ensures this peripheral is disabled (`PE = 0`) during runtime
        // recovery or not yet initialized at boot, and owns the configured SCL/SDA pins.
        scl_port.otyper().modify(|w| w.set_ot(scl_pin, Ot::OpenDrain));
        sda_port.otyper().modify(|w| w.set_ot(sda_pin, Ot::OpenDrain));
        scl_port.pupdr().modify(|w| w.set_pupdr(scl_pin, Pupdr::PullUp));
        sda_port.pupdr().modify(|w| w.set_pupdr(sda_pin, Pupdr::PullUp));
        // Release both lines high (open-drain + pull-up) before switching MODER to Output.
        scl_port.bsrr().write(|w| w.set_bs(scl_pin, true));
        sda_port.bsrr().write(|w| w.set_bs(sda_pin, true));
        scl_port.moder().modify(|w| w.set_moder(scl_pin, Moder::Output));
        sda_port.moder().modify(|w| w.set_moder(sda_pin, Moder::Output));
        let wait = || {
            for _ in 0..half_period_iters {
                core::hint::spin_loop();
            }
        };
        // Up to 9 SCL clock pulses to finish a stalled 8-bit frame + ACK.
        for _ in 0..9u8 {
            if sda_port.idr().read().idr(sda_pin) == Idr::High {
                break;
            }
            scl_port.bsrr().write(|w| w.set_br(scl_pin, true));
            wait();
            scl_port.bsrr().write(|w| w.set_bs(scl_pin, true));
            wait();
        }
        // Emit STOP condition: SDA low -> SCL high -> SDA high.
        sda_port.bsrr().write(|w| w.set_br(sda_pin, true));
        wait();
        scl_port.bsrr().write(|w| w.set_bs(scl_pin, true));
        wait();
        sda_port.bsrr().write(|w| w.set_bs(sda_pin, true));
        wait();
    }

    /// Probe candidate frequencies in descending order and select the fastest
    /// frequency for which `probe_fn()` returns `true`.
    ///
    /// Leaves the bus configured at the winning frequency (or `fallback_hz` if
    /// all candidates fail).
    pub fn probe_max_frequency_hz<F>(
        &mut self,
        candidates_hz: &[u32],
        fallback_hz: u32,
        mut probe_fn: F,
    ) -> u32
    where
        F: FnMut(u32) -> bool,
    {
        for &hz in candidates_hz {
            if self.set_bus_frequency_hz(hz).is_ok() && probe_fn(hz) {
                return hz;
            }
        }
        let _ = self.set_bus_frequency_hz(fallback_hz);
        fallback_hz
    }
}

#[cfg(all(
    feature = "embassy-stm32",
    any(feature = "_stm32h5", feature = "_stm32g4")
))]
impl SensorBusControl for Stm32I2cBusControl {
    fn bus_frequency_hz(&self) -> u32 {
        self.active_hz
    }

    fn set_bus_frequency_hz(&mut self, hz: u32) -> Result<u32, BusConfigError> {
        let fields = compute_timingr_fields(self.pclk_hz, hz)?;

        self.regs.cr1().modify(|w| w.set_pe(false));
        // STM32 I2C v2 requires PE=0 for at least 3 APB clock cycles before re-enabling.
        while self.regs.cr1().read().pe() {}

        self.regs.timingr().write(|w| {
            w.set_presc(fields.presc);
            w.set_scll(fields.scll);
            w.set_sclh(fields.sclh);
            w.set_sdadel(fields.sdadel);
            w.set_scldel(fields.scldel);
        });
        self.regs.cr1().modify(|w| w.set_pe(true));

        self.active_hz = hz;
        Ok(hz)
    }

    fn recover_bus(&mut self) -> Result<(), BusConfigError> {
        self.regs.cr1().modify(|w| w.set_pe(false));
        while self.regs.cr1().read().pe() {}

        // If SCL/SDA pins were attached via `with_pins`, run the 9-clock stuck-SDA
        // bit-bang recovery + STOP while PE=0, then restore the original GPIO/AF mode.
        if let Some(pins) = self.pins {
            let scl_port = pins.scl_port;
            let scl_pin = pins.scl_pin;
            let sda_port = pins.sda_port;
            let sda_pin = pins.sda_pin;

            let scl_moder = scl_port.moder().read().moder(scl_pin);
            let sda_moder = sda_port.moder().read().moder(sda_pin);
            let scl_otyper = scl_port.otyper().read().ot(scl_pin);
            let sda_otyper = sda_port.otyper().read().ot(sda_pin);
            let scl_pupdr = scl_port.pupdr().read().pupdr(scl_pin);
            let sda_pupdr = sda_port.pupdr().read().pupdr(sda_pin);
            let scl_afr = scl_port.afr(scl_pin / 8).read().afr(scl_pin % 8);
            let sda_afr = sda_port.afr(sda_pin / 8).read().afr(sda_pin % 8);

            // ~5 µs half-period scaled from peripheral clock (at 250 MHz -> ~625 iterations).
            let half_period_iters = (self.pclk_hz / 400_000).clamp(160, 2500);
            Self::clear_stuck_sda_with_delay(
                scl_port,
                scl_pin,
                sda_port,
                sda_pin,
                half_period_iters,
            );

            // Restore original output type, pull, AF, and mode while PE=0.
            scl_port.otyper().modify(|w| w.set_ot(scl_pin, scl_otyper));
            sda_port.otyper().modify(|w| w.set_ot(sda_pin, sda_otyper));
            scl_port.pupdr().modify(|w| w.set_pupdr(scl_pin, scl_pupdr));
            sda_port.pupdr().modify(|w| w.set_pupdr(sda_pin, sda_pupdr));
            scl_port
                .afr(scl_pin / 8)
                .modify(|w| w.set_afr(scl_pin % 8, scl_afr));
            sda_port
                .afr(sda_pin / 8)
                .modify(|w| w.set_afr(sda_pin % 8, sda_afr));
            scl_port.moder().modify(|w| w.set_moder(scl_pin, scl_moder));
            sda_port.moder().modify(|w| w.set_moder(sda_pin, sda_moder));
        }

        // Clear latched bus/arbitration/overrun/stop/nack flags.
        self.regs.icr().write(|w| {
            w.set_berrcf(true);
            w.set_arlocf(true);
            w.set_ovrcf(true);
            w.set_stopcf(true);
            w.set_nackcf(true);
        });

        self.regs.cr1().modify(|w| w.set_pe(true));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compute_timingr_fields_accepts_400k_and_1m_at_64mhz() {
        let f400 = compute_timingr_fields(64_000_000, 400_000).unwrap();
        let actual_400 = 64_000_000u64
            / (((f400.presc as u64) + 1) * ((f400.sclh as u64) + 1 + (f400.scll as u64) + 1));
        assert!((390_000..=410_000).contains(&actual_400));
        let t_scldel_400_ns = ((f400.scldel as u64) + 1) * ((f400.presc as u64) + 1) * 1000 / 64;
        assert!(t_scldel_400_ns >= 400, "t_scldel={t_scldel_400_ns}ns");

        let f1m = compute_timingr_fields(64_000_000, 1_000_000).unwrap();
        let actual_1m = 64_000_000u64
            / (((f1m.presc as u64) + 1) * ((f1m.sclh as u64) + 1 + (f1m.scll as u64) + 1));
        assert!((950_000..=1_050_000).contains(&actual_1m));
        let t_scldel_1m_ns = ((f1m.scldel as u64) + 1) * ((f1m.presc as u64) + 1) * 1000 / 64;
        assert!(t_scldel_1m_ns >= 170, "t_scldel={t_scldel_1m_ns}ns");
    }

    #[test]
    fn compute_timingr_fields_meets_100khz_setup_and_hold_bounds() {
        for &(clk, min_scldel_ns) in &[
            (64_000_000u32, 1250u64),
            (125_000_000u32, 1250u64),
            // At 250 MHz, hardware max presc=15 (16) gives 16*16/250e6 = 1024 ns max.
            (250_000_000u32, 1000u64),
        ] {
            let f = compute_timingr_fields(clk, 100_000).unwrap();
            let p = (f.presc as u64) + 1;
            let t_scldel_ns = ((f.scldel as u64) + 1) * p * 1_000_000_000 / (clk as u64);
            let t_sdadel_ns = (f.sdadel as u64) * p * 1_000_000_000 / (clk as u64);
            let actual_hz = (clk as u64) / (p * ((f.sclh as u64) + 1 + (f.scll as u64) + 1));
            assert!(
                t_scldel_ns >= min_scldel_ns,
                "clk={clk}: t_scldel={t_scldel_ns}ns < {min_scldel_ns}ns"
            );
            assert!(
                t_sdadel_ns >= 300,
                "clk={clk}: t_sdadel={t_sdadel_ns}ns < 300ns"
            );
            assert!(
                (95_000..=105_000).contains(&actual_hz),
                "clk={clk}: actual_hz={actual_hz}"
            );
        }
    }

    #[test]
    fn compute_timingr_fields_rejects_zero_and_overclock() {
        assert_eq!(
            compute_timingr_fields(64_000_000, 0),
            Err(BusConfigError::UnsupportedFrequency)
        );
        assert_eq!(
            compute_timingr_fields(64_000_000, 32_000_000),
            Err(BusConfigError::UnsupportedFrequency)
        );
    }
}
