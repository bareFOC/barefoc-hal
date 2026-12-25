//! STM32G4 specific hardware bridges.

#[cfg(feature = "embassy-stm32")]
pub use crate::clock;
#[cfg(feature = "embassy-stm32")]
pub use crate::clock::DwtClock;
#[cfg(feature = "embassy-stm32")]
pub use crate::driver_6pwm;
#[cfg(feature = "embassy-stm32")]
pub use crate::driver_6pwm::Stm32BldcDriver6Pwm;
#[cfg(feature = "embassy-stm32")]
pub use crate::encoder;
#[cfg(feature = "embassy-stm32")]
pub use crate::encoder::Stm32Encoder;
#[cfg(feature = "embassy-stm32")]
pub use crate::foc_config::FocConfig;

#[cfg(all(feature = "embassy-stm32", feature = "_stm32g4"))]
pub use crate::cordic;
#[cfg(all(feature = "embassy-stm32", feature = "_stm32g4"))]
pub use crate::cordic::Stm32G4Cordic;

#[cfg(all(feature = "embassy-stm32", feature = "_stm32g4"))]
pub use crate::opamp;
#[cfg(all(feature = "embassy-stm32", feature = "_stm32g4"))]
pub use crate::opamp::Stm32G4OpAmp;

#[cfg(feature = "bareboot")]
pub mod bootloader;
#[cfg(feature = "bareboot")]
pub use bootloader::Stm32G4Bootloader;

/// Configure STM32G431 clocks (HSI 16 MHz / 4 * 85 / 2 = 170 MHz SYSCLK).
#[cfg(all(feature = "embassy-stm32", feature = "_stm32g4"))]
pub fn configure_g4_clocks() -> embassy_stm32::Config {
    use embassy_stm32::rcc::{
        AHBPrescaler, APBPrescaler, Pll, PllMul, PllPDiv, PllPreDiv, PllQDiv, PllRDiv, PllSource,
        Sysclk,
    };

    let mut cfg = embassy_stm32::Config::default();
    cfg.rcc.hsi = true;
    cfg.rcc.pll = Some(Pll {
        source: PllSource::Hsi,
        prediv: PllPreDiv::Div4,
        mul: PllMul::Mul85,
        divp: Some(PllPDiv::Div2),
        divq: Some(PllQDiv::Div2),
        divr: Some(PllRDiv::Div2),
    });
    cfg.rcc.sys = Sysclk::Pll1R;
    cfg.rcc.ahb_pre = AHBPrescaler::Div1;
    cfg.rcc.apb1_pre = APBPrescaler::Div1;
    cfg.rcc.apb2_pre = APBPrescaler::Div1;
    cfg
}
