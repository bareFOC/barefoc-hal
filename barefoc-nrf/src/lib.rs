//! # barefoc-nrf
//!
//! Nordic Semiconductor nRF52840 (ARM Cortex-M4F @ 64 MHz, `thumbv7em-none-eabihf`)
//! hardware abstraction bridges for [`barefoc`](https://crates.io/crates/barefoc).
//!
//! Mirrors the module shapes of `barefoc-stm32` / `barefoc-rp` / `barefoc-py32`:
//! `clock` ([`NrfClock`]), `uid` ([`NrfUid`] from `FICR->DEVICEID`), `bootloader`
//! (GPREGRET + SCB reset handoff), `driver_pwm` (EasyDMA `PWM` in center-aligned
//! `UpAndDown` mode), `adc` (12-bit `SAADC`), `i2c_bus` (`TWIM` `SensorBusControl`
//! capped at the nRF52840 silicon ceiling of 400 kHz), and `flash` (NVMC `ConfigStorage`
//! on the top two 4 KiB pages plus a host-testable in-memory backend).
//!
//! Hardware note: the nRF EasyDMA `PWM` peripheral has **no hardware dead-time
//! insertion and no break input**, so the drivers here target smart gate drivers
//! that enforce dead-time internally (e.g. DRV8311 3x-PWM, DRV8316, DRV8411A
//! H-bridge) rather than discrete complementary P/MOSFET stages.
//!
//! Verification status: host unit tests + `thumbv7em-none-eabihf` cross-checks;
//! on-hardware verification is pending (no nRF hardware in the development
//! environment when this crate was introduced).

#![cfg_attr(not(test), no_std)]

pub mod adc;
#[cfg(feature = "bareboot")]
pub mod bootloader;
pub mod clock;
pub mod driver_pwm;
pub mod flash;
pub mod i2c_bus;
pub mod uid;

pub use adc::{NrfAdcPin, NrfAdcPinFixed, SAADC_FULL_SCALE_V};
#[cfg(feature = "bareboot")]
pub use bootloader::{
    enter_bareboot, gpregret_requests_bootloader, NrfBootTarget, NrfBootloaderHandoff,
    BAREBOOT_GPREGRET_MAGIC, NRF_APP_BASE, NRF_FLASH_BASE, NRF_GUARD_ADDR, NRF_MAILBOX_ADDR,
    NRF_SRAM_TOP,
};
pub use clock::NrfClock;
pub use driver_pwm::{
    compute_countertop, duty_to_compare, NoEnablePin, NrfBldcDriver3Pwm, NrfDcDriver,
    NrfHwBldcDriver3Pwm, NrfPwmController, PWM0_BASE, PWM1_BASE, PWM2_BASE, PWM3_BASE,
    PWM_BASE_CLOCK_HZ,
};
pub use flash::{
    InMemoryNrfFlash, NrfConfigStorage, NrfFlashBackend, NrfFlashError, NRF_CONFIG_BASE,
    NRF_FLASH_SECTOR_SIZE, NRF_KINEMATICS_BASE,
};
pub use i2c_bus::{map_twim_frequency, NrfTwimBusControl, TwimFrequency, MAX_TWIM_FREQUENCY_HZ};
pub use uid::NrfUid;
