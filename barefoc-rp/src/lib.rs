//! # barefoc-rp
//!
//! Official Raspberry Pi RP2040 and RP2350 hardware abstraction bridges for
//! [`barefoc`](https://crates.io/crates/barefoc).

#![cfg_attr(not(test), no_std)]

pub mod adc;
#[cfg(feature = "bareboot")]
pub mod bootloader;
pub mod clock;
pub mod driver_pwm;
pub mod encoder;
pub mod flash;
pub mod uid;

pub use adc::{RpAdcPin, RpAdcPinFixed};
#[cfg(feature = "bareboot")]
pub use bootloader::{
    enter_bareboot, RpBootTarget, RpBootloaderHandoff, RP2040_SRAM_TOP, RP2350_SRAM_TOP,
    RP_APP_BASE, RP_FLASH_BASE,
};
pub use clock::RpClock;
pub use driver_pwm::{NoEnablePin, RpBldcDriver3Pwm, RpBldcDriver6Pwm};
pub use encoder::RpEncoder;
pub use flash::{
    InMemoryRpFlash, RpConfigStorage, RpFlashBackend, RpFlashError, RP_FLASH_SECTOR_SIZE,
    RP_XIP_BASE,
};
pub use uid::{Rp2040Uid, Rp2350Uid, RpUid};
