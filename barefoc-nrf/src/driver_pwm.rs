//! nRF52840 EasyDMA `PWM` 3-PWM BLDC and 2-PWM DC drivers.
//!
//! The nRF52840 `PWM` peripheral runs from a 16 MHz base clock with
//! `PRESCALER = DIV_1` and four independent 15-bit channels per instance.
//! This HAL configures it in `UpAndDown` (center-aligned symmetric) mode:
//! one PWM period spans `2 * COUNTERTOP` base-clock ticks, so e.g.
//! 25 kHz center-aligned PWM needs `COUNTERTOP = 16 MHz / (2 * 25 kHz) = 320`.
//!
//! Dead-time/BKIN limitation: nRF `PWM` has **no hardware dead-time insertion
//! and no break input**. [`NrfBldcDriver3Pwm`] therefore targets smart 3x-PWM
//! gate drivers that enforce dead-time internally (DRV8311, DRV8316) using
//! three channels of one `PWM` instance (`INH_A/B/C`) plus GPIO enables
//! (`INL_*` held static, or a single `nSLEEP`), and [`NrfDcDriver`] targets
//! H-bridge drivers with internal shoot-through protection (DRV8411A).
//! A discrete-FET 6-PWM variant is intentionally not provided: each `PWM`
//! instance has only four channels and no complementary/dead-time hardware.
//!
//! Upstream references:
//! `source/Arduino-FOC/src/drivers/BLDCDriver3PWM.cpp`,
//! `source/Arduino-FOC-drivers/src/drivers/dc/DCDriver2PWM.cpp`.

use barefoc_core::traits::driver::{
    BLDCDriver, DCDriver, DCDriverParams, DriverType, FOCDriver, FocDriverParams, PhaseState,
};
use embedded_hal::digital::OutputPin;
use embedded_hal::pwm::SetDutyCycle;

/// nRF `PWM` base clock in Hz (`PRESCALER = DIV_1`, HFCLK 16 MHz domain clock).
pub const PWM_BASE_CLOCK_HZ: u32 = 16_000_000;
/// Maximum `COUNTERTOP` value (15-bit register field).
pub const MAX_COUNTERTOP: u16 = 0x7FFF;

/// Compute the `COUNTERTOP` giving `pwm_frequency_hz` in center-aligned
/// (`UpAndDown`) mode: `COUNTERTOP = PWM_BASE_CLOCK_HZ / (2 * pwm_frequency_hz)`,
/// clamped to `1..=MAX_COUNTERTOP`. `pwm_frequency_hz == 0` yields the
/// 25 kHz default (320).
pub const fn compute_countertop(pwm_frequency_hz: u32) -> u16 {
    if pwm_frequency_hz == 0 {
        return 320;
    }
    let top = PWM_BASE_CLOCK_HZ / (2 * pwm_frequency_hz);
    if top == 0 {
        1
    } else if top > MAX_COUNTERTOP as u32 {
        MAX_COUNTERTOP
    } else {
        top as u16
    }
}

/// Convert phase voltage to a PWM compare count for the given `COUNTERTOP`.
pub fn duty_to_compare(
    voltage: f32,
    voltage_limit: f32,
    voltage_power_supply: f32,
    countertop: u16,
) -> u16 {
    if voltage_power_supply <= 0.0 || countertop == 0 {
        return 0;
    }
    let v_clamped = voltage.clamp(0.0, voltage_limit.max(0.0));
    let dc = (v_clamped / voltage_power_supply).clamp(0.0, 1.0);
    (dc * countertop as f32 + 0.5) as u16
}

/// Marker type when no hardware enable pin is used.
pub struct NoEnablePin;

impl embedded_hal::digital::ErrorType for NoEnablePin {
    type Error = core::convert::Infallible;
}

impl OutputPin for NoEnablePin {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
}

/// nRF52840 3-PWM BLDC driver over three `SetDutyCycle` channels (one EasyDMA
/// `PWM` instance in `UpAndDown` center-aligned mode) and an optional enable pin.
///
/// Pair with [`center_aligned_config`](self::center_aligned_config) when the
/// channels come from `embassy_nrf::pwm::SimplePwm::split`.
pub struct NrfBldcDriver3Pwm<PA, PB, PC, EN = NoEnablePin> {
    params: FocDriverParams,
    pwm_a: PA,
    pwm_b: PB,
    pwm_c: PC,
    enable_pin: Option<EN>,
    phase_state: [PhaseState; 3],
    #[allow(dead_code)]
    enabled: bool,
}

impl<PA, PB, PC, EN> NrfBldcDriver3Pwm<PA, PB, PC, EN>
where
    PA: SetDutyCycle,
    PB: SetDutyCycle,
    PC: SetDutyCycle,
    EN: OutputPin,
{
    /// Construct a new 3-PWM driver from three PWM channels and an optional enable pin.
    pub fn new(pwm_a: PA, pwm_b: PB, pwm_c: PC, enable_pin: Option<EN>) -> Self {
        let mut params = FocDriverParams::new();
        params.pwm_frequency = 25_000;
        params.voltage_power_supply = 12.0;
        params.voltage_limit = 12.0;
        Self {
            params,
            pwm_a,
            pwm_b,
            pwm_c,
            enable_pin,
            phase_state: [PhaseState::PHASE_OFF; 3],
            enabled: false,
        }
    }

    pub fn with_voltage_power_supply(mut self, v_supply: f32) -> Self {
        self.params.voltage_power_supply = v_supply;
        self
    }

    pub fn with_voltage_limit(mut self, v_limit: f32) -> Self {
        self.params.voltage_limit = v_limit;
        self
    }

    pub fn with_pwm_frequency(mut self, freq_hz: u32) -> Self {
        self.params.pwm_frequency = freq_hz;
        self
    }
}

impl<PA, PB, PC, EN> FOCDriver for NrfBldcDriver3Pwm<PA, PB, PC, EN>
where
    PA: SetDutyCycle,
    PB: SetDutyCycle,
    PC: SetDutyCycle,
    EN: OutputPin,
{
    type Error = core::convert::Infallible;

    fn init(&mut self) -> Result<(), Self::Error> {
        if self.params.voltage_limit <= 0.0
            || self.params.voltage_limit > self.params.voltage_power_supply
        {
            self.params.voltage_limit = self.params.voltage_power_supply;
        }
        self.params.initialized = true;
        Ok(())
    }

    fn enable(&mut self) {
        self.enabled = true;
        self.phase_state = [PhaseState::PHASE_ON; 3];
        if let Some(ref mut en) = self.enable_pin {
            if self.params.enable_active_high {
                let _ = en.set_high();
            } else {
                let _ = en.set_low();
            }
        }
        self.set_pwm(0.0, 0.0, 0.0);
    }

    fn disable(&mut self) {
        self.set_pwm(0.0, 0.0, 0.0);
        self.enabled = false;
        self.phase_state = [PhaseState::PHASE_OFF; 3];
        if let Some(ref mut en) = self.enable_pin {
            if self.params.enable_active_high {
                let _ = en.set_low();
            } else {
                let _ = en.set_high();
            }
        }
    }

    fn driver_type(&self) -> DriverType {
        DriverType::BLDC
    }

    fn params(&self) -> &FocDriverParams {
        &self.params
    }

    fn params_mut(&mut self) -> &mut FocDriverParams {
        &mut self.params
    }
}

impl<PA, PB, PC, EN> BLDCDriver for NrfBldcDriver3Pwm<PA, PB, PC, EN>
where
    PA: SetDutyCycle,
    PB: SetDutyCycle,
    PC: SetDutyCycle,
    EN: OutputPin,
{
    fn set_pwm(&mut self, ua: f32, ub: f32, uc: f32) {
        let max_a = self.pwm_a.max_duty_cycle();
        let max_b = self.pwm_b.max_duty_cycle();
        let max_c = self.pwm_c.max_duty_cycle();

        let da = if self.phase_state[0] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_compare(ua, self.params.voltage_limit, self.params.voltage_power_supply, max_a)
        };
        let db = if self.phase_state[1] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_compare(ub, self.params.voltage_limit, self.params.voltage_power_supply, max_b)
        };
        let dc = if self.phase_state[2] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_compare(uc, self.params.voltage_limit, self.params.voltage_power_supply, max_c)
        };

        let _ = self.pwm_a.set_duty_cycle(da);
        let _ = self.pwm_b.set_duty_cycle(db);
        let _ = self.pwm_c.set_duty_cycle(dc);
    }

    fn set_phase_state(&mut self, sa: PhaseState, sb: PhaseState, sc: PhaseState) {
        self.phase_state = [sa, sb, sc];
    }
}

/// nRF52840 2-PWM DC (H-bridge) driver over two `SetDutyCycle` channels.
///
/// Mirrors upstream `DCDriver2PWM`: positive voltage drives channel A,
/// negative voltage drives channel B (sign-magnitude), zero coasts both off.
pub struct NrfDcDriver<PA, PB, EN = NoEnablePin> {
    params: DCDriverParams,
    pwm_a: PA,
    pwm_b: PB,
    enable_pin: Option<EN>,
}

impl<PA, PB, EN> NrfDcDriver<PA, PB, EN>
where
    PA: SetDutyCycle,
    PB: SetDutyCycle,
    EN: OutputPin,
{
    /// Construct a new 2-PWM DC driver from two PWM channels and an optional enable pin.
    pub fn new(pwm_a: PA, pwm_b: PB, enable_pin: Option<EN>) -> Self {
        Self {
            params: DCDriverParams::new(),
            pwm_a,
            pwm_b,
            enable_pin,
        }
    }

    pub fn with_voltage_power_supply(mut self, v_supply: f32) -> Self {
        self.params.voltage_power_supply = v_supply;
        self
    }

    pub fn with_voltage_limit(mut self, v_limit: f32) -> Self {
        self.params.voltage_limit = v_limit;
        self
    }
}

impl<PA, PB, EN> DCDriver for NrfDcDriver<PA, PB, EN>
where
    PA: SetDutyCycle,
    PB: SetDutyCycle,
    EN: OutputPin,
{
    fn init(&mut self) -> Result<(), ()> {
        if self.params.voltage_limit <= 0.0
            || self.params.voltage_limit > self.params.voltage_power_supply
        {
            self.params.voltage_limit = self.params.voltage_power_supply;
        }
        self.params.initialized = true;
        if let Some(ref mut en) = self.enable_pin {
            if self.params.enable_active_high {
                let _ = en.set_low();
            } else {
                let _ = en.set_high();
            }
        }
        self.set_pwm(0.0);
        Ok(())
    }

    fn enable(&mut self) {
        if let Some(ref mut en) = self.enable_pin {
            if self.params.enable_active_high {
                let _ = en.set_high();
            } else {
                let _ = en.set_low();
            }
        }
        self.set_pwm(0.0);
    }

    fn disable(&mut self) {
        self.set_pwm(0.0);
        if let Some(ref mut en) = self.enable_pin {
            if self.params.enable_active_high {
                let _ = en.set_low();
            } else {
                let _ = en.set_high();
            }
        }
    }

    fn set_pwm(&mut self, voltage: f32) {
        let limit = self.params.voltage_limit.max(0.0);
        let supply = self.params.voltage_power_supply;
        let fwd = voltage.clamp(0.0, limit);
        let rev = (-voltage).clamp(0.0, limit);
        let da = duty_to_compare(fwd, limit, supply, self.pwm_a.max_duty_cycle());
        let db = duty_to_compare(rev, limit, supply, self.pwm_b.max_duty_cycle());
        let _ = self.pwm_a.set_duty_cycle(da);
        let _ = self.pwm_b.set_duty_cycle(db);
    }

    fn params(&self) -> &DCDriverParams {
        &self.params
    }

    fn params_mut(&mut self) -> &mut DCDriverParams {
        &mut self.params
    }
}

/// EasyDMA `PWM` instance bases on nRF52840 (PS §PWM).
pub const PWM0_BASE: u32 = 0x4001_C000;
/// `PWM1` instance base.
pub const PWM1_BASE: u32 = 0x4001_D000;
/// `PWM2` instance base.
pub const PWM2_BASE: u32 = 0x4001_E000;
/// `PWM3` instance base.
pub const PWM3_BASE: u32 = 0x4001_F000;

// Register offsets (nRF52840 PS, PWMn): TASKS_STOP 0x004, TASKS_SEQSTART0
// 0x008, EVENTS_SEQEND0 0x108, ENABLE 0x500, MODE 0x504, COUNTERTOP 0x508,
// LOOP 0x50C, DECODER 0x510, PRESCALER 0x514, SEQ0.PTR 0x520, SEQ0.CNT 0x524,
// SEQ0.REFRESH 0x528, SEQ0.ENDDELAY 0x52C, PSEL.OUT0..3 at 0x560 + 4*i.
const PWM_REG_ENABLE: u32 = 0x500;
const PWM_REG_MODE: u32 = 0x504;
const PWM_REG_COUNTERTOP: u32 = 0x508;
const PWM_REG_LOOP: u32 = 0x50C;
const PWM_REG_DECODER: u32 = 0x510;
const PWM_REG_PRESCALER: u32 = 0x514;
const PWM_REG_SEQ0_PTR: u32 = 0x520;
const PWM_REG_SEQ0_CNT: u32 = 0x524;
const PWM_REG_SEQ0_REFRESH: u32 = 0x528;
const PWM_REG_SEQ0_ENDDELAY: u32 = 0x52C;
const PWM_TASK_SEQSTART0: u32 = 0x008;
const PWM_EVENT_SEQEND0: u32 = 0x108;
const PWM_PSEL_OUT0: u32 = 0x560;

/// Register-level EasyDMA `PWM` controller in center-aligned (`UpAndDown`)
/// mode with `DIV_1` prescaling — the hardware path behind
/// [`NrfHwBldcDriver3Pwm`].
///
/// The compare buffer lives in this struct; every duty update rewrites
/// `SEQ0.PTR` to the buffer's current address before `TASKS_SEQSTART0`
/// (the same defensive pattern `embassy_nrf::pwm::SimplePwm` uses), so the
/// controller may be moved between driver construction and `init()`.
///
/// Register writes compile only on ARM targets; on host the pure
/// countertop/duty math is exercised by unit tests (Py32 TIM1 precedent).
pub struct NrfPwmController {
    base: u32,
    countertop: u16,
    duties: [u16; 4],
}

impl NrfPwmController {
    /// Create a controller for instance `base` (see `PWM*_BASE`) running
    /// `pwm_frequency_hz` center-aligned with four channels.
    pub const fn new(base: u32, pwm_frequency_hz: u32) -> Self {
        Self {
            base,
            countertop: compute_countertop(pwm_frequency_hz),
            duties: [0; 4],
        }
    }

    /// COUNTERTOP programmed for this controller.
    pub const fn countertop(&self) -> u16 {
        self.countertop
    }

    /// Configure `PSEL.OUT` for `pins` (raw PSEL encodings) and start the
    /// peripheral in `UpAndDown` mode. Call once before the first update.
    pub fn init(&self, pins: &[u32]) {
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: `self.base` is a documented PWM instance window and
            // `pins` carries at most four PSEL encodings; register offsets
            // are the fixed nRF52840 PWM map listed above.
            unsafe {
                for (i, &psel) in pins.iter().take(4).enumerate() {
                    // SAFETY: offset within the PWM instance window.
                    core::ptr::write_volatile(
                        (self.base + PWM_PSEL_OUT0 + 4 * i as u32) as *mut u32,
                        psel,
                    );
                }
                let w = |off: u32, v: u32| {
                    core::ptr::write_volatile((self.base + off) as *mut u32, v);
                };
                w(PWM_REG_ENABLE, 1);
                w(PWM_REG_MODE, 1); // UP_AND_DOWN
                w(PWM_REG_COUNTERTOP, self.countertop as u32);
                w(PWM_REG_PRESCALER, 0); // DIV_1
                w(PWM_REG_LOOP, 0); // LOOP disabled (continuous sequence)
                w(PWM_REG_DECODER, 2); // LOAD=Individual(2), MODE=RefreshCount(0)
                w(PWM_REG_SEQ0_PTR, self.duties.as_ptr() as u32);
                w(PWM_REG_SEQ0_CNT, 4);
                w(PWM_REG_SEQ0_REFRESH, 0);
                w(PWM_REG_SEQ0_ENDDELAY, 0);
            }
        }
        #[cfg(not(target_arch = "arm"))]
        let _ = pins;
    }

    /// Update one channel's compare value and restart SEQ0.
    pub fn set_duty(&mut self, channel: usize, duty: u16) {
        if channel >= 4 {
            return;
        }
        self.duties[channel] = duty & 0x7FFF;
        #[cfg(target_arch = "arm")]
        {
            // SAFETY: PWM instance window as in `init`; SEQEND wait bounds
            // the DMA reload window before the buffer may be rewritten.
            unsafe {
                core::ptr::write_volatile(
                    (self.base + PWM_REG_SEQ0_PTR) as *mut u32,
                    self.duties.as_ptr() as u32,
                );
                core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
                core::ptr::write_volatile((self.base + PWM_EVENT_SEQEND0) as *mut u32, 0);
                core::ptr::write_volatile((self.base + PWM_TASK_SEQSTART0) as *mut u32, 1);
                while core::ptr::read_volatile((self.base + PWM_EVENT_SEQEND0) as *const u32) == 0 {}
            }
        }
    }

    /// Current compare value for a channel.
    pub fn duty(&self, channel: usize) -> u16 {
        self.duties.get(channel).copied().unwrap_or(0)
    }
}

/// Concrete nRF52840 3-PWM BLDC driver over [`NrfPwmController`]
/// (channels 0/1/2 of one EasyDMA `PWM` instance) plus an optional enable pin.
pub struct NrfHwBldcDriver3Pwm<EN = NoEnablePin> {
    params: FocDriverParams,
    pwm: NrfPwmController,
    enable_pin: Option<EN>,
    phase_state: [PhaseState; 3],
}

impl<EN: OutputPin> NrfHwBldcDriver3Pwm<EN> {
    /// Create the hardware driver for instance `base` at `pwm_frequency_hz`.
    /// `pins` are the raw `PSEL.OUT` encodings for channels A/B/C
    /// (`port * 32 + pin`, bit 31 set when the pin connects to port P1).
    pub fn new(base: u32, pwm_frequency_hz: u32, pins: [u32; 3], enable_pin: Option<EN>) -> Self {
        let pwm = NrfPwmController::new(base, pwm_frequency_hz);
        pwm.init(&pins);
        let mut params = FocDriverParams::new();
        params.pwm_frequency = pwm_frequency_hz;
        params.voltage_power_supply = 12.0;
        params.voltage_limit = 12.0;
        Self {
            params,
            pwm,
            enable_pin,
            phase_state: [PhaseState::PHASE_OFF; 3],
        }
    }

    pub fn with_voltage_power_supply(mut self, v_supply: f32) -> Self {
        self.params.voltage_power_supply = v_supply;
        self
    }

    pub fn with_voltage_limit(mut self, v_limit: f32) -> Self {
        self.params.voltage_limit = v_limit;
        self
    }

    /// Borrow the underlying PWM controller.
    pub fn pwm(&self) -> &NrfPwmController {
        &self.pwm
    }
}

impl<EN: OutputPin> FOCDriver for NrfHwBldcDriver3Pwm<EN> {
    type Error = core::convert::Infallible;

    fn init(&mut self) -> Result<(), Self::Error> {
        if self.params.voltage_limit <= 0.0
            || self.params.voltage_limit > self.params.voltage_power_supply
        {
            self.params.voltage_limit = self.params.voltage_power_supply;
        }
        self.params.initialized = true;
        Ok(())
    }

    fn enable(&mut self) {
        self.phase_state = [PhaseState::PHASE_ON; 3];
        if let Some(ref mut en) = self.enable_pin {
            if self.params.enable_active_high {
                let _ = en.set_high();
            } else {
                let _ = en.set_low();
            }
        }
        self.set_pwm(0.0, 0.0, 0.0);
    }

    fn disable(&mut self) {
        self.set_pwm(0.0, 0.0, 0.0);
        self.phase_state = [PhaseState::PHASE_OFF; 3];
        if let Some(ref mut en) = self.enable_pin {
            if self.params.enable_active_high {
                let _ = en.set_low();
            } else {
                let _ = en.set_high();
            }
        }
    }

    fn driver_type(&self) -> DriverType {
        DriverType::BLDC
    }

    fn params(&self) -> &FocDriverParams {
        &self.params
    }

    fn params_mut(&mut self) -> &mut FocDriverParams {
        &mut self.params
    }
}

impl<EN: OutputPin> BLDCDriver for NrfHwBldcDriver3Pwm<EN> {
    fn set_pwm(&mut self, ua: f32, ub: f32, uc: f32) {
        let top = self.pwm.countertop();
        let vs = [ua, ub, uc];
        for (i, &v) in vs.iter().enumerate() {
            let duty = if self.phase_state[i] == PhaseState::PHASE_OFF {
                0
            } else {
                duty_to_compare(v, self.params.voltage_limit, self.params.voltage_power_supply, top)
            };
            self.pwm.set_duty(i, duty);
        }
    }

    fn set_phase_state(&mut self, sa: PhaseState, sb: PhaseState, sc: PhaseState) {
        self.phase_state = [sa, sb, sc];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embedded_hal::pwm::ErrorType;

    #[test]
    fn countertop_center_aligned_math() {
        // 16 MHz / (2 * 25 kHz) = 320; 20 kHz -> 400 (design.md §2.1).
        assert_eq!(compute_countertop(25_000), 320);
        assert_eq!(compute_countertop(20_000), 400);
        assert_eq!(compute_countertop(0), 320);
        assert_eq!(compute_countertop(1_000_000), 8);
        assert_eq!(compute_countertop(100), MAX_COUNTERTOP);
    }

    #[test]
    fn duty_to_compare_clamps() {
        assert_eq!(duty_to_compare(6.0, 12.0, 12.0, 320), 160);
        assert_eq!(duty_to_compare(99.0, 12.0, 12.0, 320), 320);
        assert_eq!(duty_to_compare(-1.0, 12.0, 12.0, 320), 0);
        assert_eq!(duty_to_compare(6.0, 12.0, 0.0, 320), 0);
    }

    /// Recording mock PWM channel for host tests.
    struct MockPwm {
        max: u16,
        last: u16,
    }

    impl MockPwm {
        fn new(max: u16) -> Self {
            Self { max, last: 0 }
        }
    }

    impl ErrorType for MockPwm {
        type Error = core::convert::Infallible;
    }

    impl SetDutyCycle for MockPwm {
        fn max_duty_cycle(&self) -> u16 {
            self.max
        }
        fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
            self.last = duty;
            Ok(())
        }
    }

    #[test]
    fn bldc_3pwm_maps_voltages_to_countertop() {
        let mut drv = NrfBldcDriver3Pwm::new(MockPwm::new(320), MockPwm::new(320), MockPwm::new(320), None::<NoEnablePin>);
        drv.init().unwrap();
        drv.enable();
        drv.set_pwm(12.0, 6.0, 0.0);
        assert_eq!(drv.pwm_a.last, 320);
        assert_eq!(drv.pwm_b.last, 160);
        assert_eq!(drv.pwm_c.last, 0);
        drv.disable();
        assert_eq!(drv.pwm_a.last, 0);
    }

    #[test]
    fn dc_driver_sign_magnitude() {
        let mut drv = NrfDcDriver::new(MockPwm::new(400), MockPwm::new(400), None::<NoEnablePin>);
        drv.init().unwrap();
        drv.enable();
        drv.set_pwm(6.0);
        assert_eq!(drv.pwm_a.last, 200);
        assert_eq!(drv.pwm_b.last, 0);
        drv.set_pwm(-12.0);
        assert_eq!(drv.pwm_a.last, 0);
        assert_eq!(drv.pwm_b.last, 400);
    }
}
