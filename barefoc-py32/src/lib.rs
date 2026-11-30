//! # barefoc-py32
//!
//! Official Puya PY32 (PY32F072 Cortex-M0+ and PY32F403 Cortex-M4) hardware
//! abstraction bridges for [`barefoc`](https://crates.io/crates/barefoc).

#![cfg_attr(not(test), no_std)]

pub mod adc;
#[cfg(feature = "bareboot")]
pub mod bootloader;
pub mod clock;
pub mod driver_pwm;
pub mod uid;

pub use adc::{Py32AdcPin, Py32AdcPinFixed};
#[cfg(feature = "bareboot")]
pub use bootloader::{
    enter_bareboot, Py32BootTarget, Py32BootloaderHandoff, PY32F072_SRAM_TOP, PY32F403_SRAM_TOP,
    PY32_APP_BASE, PY32_FLASH_BASE,
};
pub use clock::Py32Clock;
pub use driver_pwm::{Py32BldcDriver3Pwm, Py32BldcDriver6Pwm, TIM1_BASE};
pub use uid::Py32Uid;
