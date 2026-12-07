//! STM32G4 Hardware CORDIC trigonometric acceleration.
//!
//! Provides hardware trigonometric calculation using the STM32G4 CORDIC coprocessor,
//! implementing [`barefoc_core::math::cordic::CordicTrig`] (the
//! `CordicMath` contract in the OpenSpec `optimize-foc-math-and-cordic`
//! spec; [`Stm32Cordic`] is the spec-named alias of [`Stm32G4Cordic`]).
//!
//! Register-level summary (RM0440, CORDIC chapter): the driver uses
//! `embassy-stm32`'s safe `Cordic` API over the peripheral — no raw
//! register access (and no `unsafe`) in this crate. Configuration:
//! `CSR.FUNC = COS`, `CSR.PRECISION` = 24 iterations (the RM-recommended
//! precision; see the precision note in [`Stm32G4Cordic::new`]),
//! `CSR.SCALE = Arg1Res1` (Q1.31 argument and results), `CSR.NARGS`
//! switched to 1 after `Cordic::new` seeds `ARG2 = +1.0` (magnitude),
//! `CSR.NRES` = 2 so one calculation yields `RES1 = cos(θ)·ARG2` and
//! `RES2 = sin(θ)·ARG2`. The angle argument is Q1.31 scaled by π
//! ([`angle_to_q1_31`]: `[-π, π]` → `[-1.0, 1.0)`), matching the
//! peripheral's angle convention. `blocking_calc` polls `CSR.RRDY`;
//! on any error the [`CordicTrig`] impl falls back to
//! `barefoc_core::math::sincos`.
//!
//! Upstream reference:
//! - STM32G4 Reference Manual RM0440 (CORDIC Co-processor)
//! - `source/Arduino-FOC/src/common/foc_utils.h`

use barefoc_core::math::cordic::{angle_to_q1_31, q1_31_to_f32, CordicTrig};
use dsp_fixedpoint::Q32;
use embassy_stm32::cordic::{AccessCount, Config, Cordic, Function, Instance, Precision, Scale};
use embassy_stm32::Peri;

/// STM32G4 hardware CORDIC driver for accelerated field oriented control trigonometric math.
pub struct Stm32G4Cordic<'d, T: Instance> {
    cordic: Cordic<'d, T>,
}

/// Spec-named alias (OpenSpec `optimize-foc-math-and-cordic`):
/// the STM32G4 hardware CORDIC backend.
pub type Stm32Cordic<'d, T> = Stm32G4Cordic<'d, T>;

impl<'d, T: Instance> Stm32G4Cordic<'d, T> {
    /// Create a new hardware CORDIC accelerator instance configured for sine/cosine computation.
    ///
    /// Precision note: 24 CORDIC iterations (`Precision::Iters24`, the
    /// RM0440-recommended default) — residual angle error ~2^-24,
    /// comfortably inside the 1e-5 `CordicTrig` contract. (An earlier
    /// revision used `Iters4`, whose ~2^-4 residual error could not
    /// meet that contract.)
    pub fn new(peri: Peri<'d, T>) -> Self {
        let config =
            Config::new(Function::Cos, Precision::Iters24, Scale::Arg1Res1).expect("valid CORDIC config");
        let cordic = Cordic::new(peri, &config);

        Self { cordic }
    }

    /// Access the underlying `embassy_stm32::cordic::Cordic` driver.
    pub fn inner_mut(&mut self) -> &mut Cordic<'d, T> {
        &mut self.cordic
    }
}

impl<'d, T: Instance> CordicTrig for Stm32G4Cordic<'d, T> {
    fn sincos(&mut self, angle_rad: f32) -> (f32, f32) {
        let q_angle = Q32::<31>::from_bits(angle_to_q1_31(angle_rad));
        // ARG1 = angle, ARG2 = 1.0 (magnitude, set by `Cordic::new`); with
        // `AccessCount::One` arguments are reused, and `AccessCount::Two`
        // results delivers RES1 = cos * mag, RES2 = sin * mag.
        let mut res = [Q32::<31>::from_bits(0); 2];
        if self
            .cordic
            .q1_31(AccessCount::One, AccessCount::Two)
            .blocking_calc(&[q_angle], &mut res)
            .is_ok()
        {
            let cos_f = q1_31_to_f32(res[0].into_bits());
            let sin_f = q1_31_to_f32(res[1].into_bits());
            (sin_f, cos_f)
        } else {
            barefoc_core::math::sincos(angle_rad)
        }
    }
}
