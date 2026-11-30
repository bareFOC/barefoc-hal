//! RP2040 / RP2350 slice-based 3-PWM and dead-time-aware 6-PWM BLDC drivers.

use barefoc_core::traits::driver::{
    BLDCDriver, DriverType, FOCDriver, FocDriverParams, PhaseState,
};
use embedded_hal::digital::OutputPin;
use embedded_hal::pwm::SetDutyCycle;

/// Compute PWM compare value from phase voltage, voltage limit, supply voltage, and `max_duty`.
pub fn duty_to_compare(
    voltage: f32,
    voltage_limit: f32,
    voltage_power_supply: f32,
    max_duty: u16,
) -> u16 {
    if voltage_power_supply <= 0.0 || max_duty == 0 {
        return 0;
    }
    let v_clamped = voltage.clamp(0.0, voltage_limit.max(0.0));
    let dc = (v_clamped / voltage_power_supply).clamp(0.0, 1.0);
    (dc * max_duty as f32 + 0.5) as u16
}

/// Convert a dead-time in nanoseconds to PWM counter ticks for a given `sys_clock_hz`.
pub fn dead_time_ticks(dead_time_ns: u32, sys_clock_hz: u32) -> u16 {
    if dead_time_ns == 0 || sys_clock_hz == 0 {
        return 0;
    }
    let ticks = (dead_time_ns as u64 * sys_clock_hz as u64) / 1_000_000_000;
    ticks.min(u16::MAX as u64) as u16
}

/// Apply symmetric dead-time margin to high/low complementary compare counts.
///
/// In center-aligned (phase-correct) mode on an RP PWM slice, the high-side
/// channel is shortened by `dt_ticks` and the low-side channel is lengthened
/// (with active-low inversion on channel B) so neither switch conducts during
/// the transition window.
pub fn complementary_compares(duty: u16, max_duty: u16, dt_ticks: u16) -> (u16, u16) {
    let half_dt = dt_ticks / 2;
    let hi = duty.saturating_sub(half_dt).min(max_duty);
    let lo = duty.saturating_add(half_dt).min(max_duty);
    (hi, lo)
}

/// RP2040 / RP2350 3-PWM BLDC driver over three `SetDutyCycle` channels and an optional enable pin.
pub struct RpBldcDriver3Pwm<PA, PB, PC, EN = NoEnablePin> {
    params: FocDriverParams,
    pwm_a: PA,
    pwm_b: PB,
    pwm_c: PC,
    enable_pin: Option<EN>,
    phase_state: [PhaseState; 3],
    enabled: bool,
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

impl<PA, PB, PC, EN> RpBldcDriver3Pwm<PA, PB, PC, EN>
where
    PA: SetDutyCycle,
    PB: SetDutyCycle,
    PC: SetDutyCycle,
    EN: OutputPin,
{
    /// Construct a new 3-PWM driver from three PWM channels and an optional enable pin.
    pub fn new(pwm_a: PA, pwm_b: PB, pwm_c: PC, enable_pin: Option<EN>) -> Self {
        let mut params = FocDriverParams::new();
        params.pwm_frequency = 24_000;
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

impl<PA, PB, PC, EN> FOCDriver for RpBldcDriver3Pwm<PA, PB, PC, EN>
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

impl<PA, PB, PC, EN> BLDCDriver for RpBldcDriver3Pwm<PA, PB, PC, EN>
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
            duty_to_compare(
                ua,
                self.params.voltage_limit,
                self.params.voltage_power_supply,
                max_a,
            )
        };
        let db = if self.phase_state[1] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_compare(
                ub,
                self.params.voltage_limit,
                self.params.voltage_power_supply,
                max_b,
            )
        };
        let dc = if self.phase_state[2] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_compare(
                uc,
                self.params.voltage_limit,
                self.params.voltage_power_supply,
                max_c,
            )
        };

        let _ = self.pwm_a.set_duty_cycle(da);
        let _ = self.pwm_b.set_duty_cycle(db);
        let _ = self.pwm_c.set_duty_cycle(dc);
    }

    fn set_phase_state(&mut self, sa: PhaseState, sb: PhaseState, sc: PhaseState) {
        self.phase_state = [sa, sb, sc];
    }
}

/// RP2040 / RP2350 dead-time-aware 6-PWM BLDC driver using 3 slice channel pairs (AH/AL, BH/BL, CH/CL).
pub struct RpBldcDriver6Pwm<AH, AL, BH, BL, CH, CL, EN = NoEnablePin> {
    params: FocDriverParams,
    ah: AH,
    al: AL,
    bh: BH,
    bl: BL,
    ch: CH,
    cl: CL,
    enable_pin: Option<EN>,
    dead_time_ns: u32,
    sys_clock_hz: u32,
    phase_state: [PhaseState; 3],
    enabled: bool,
}

impl<AH, AL, BH, BL, CH, CL, EN> RpBldcDriver6Pwm<AH, AL, BH, BL, CH, CL, EN>
where
    AH: SetDutyCycle,
    AL: SetDutyCycle,
    BH: SetDutyCycle,
    BL: SetDutyCycle,
    CH: SetDutyCycle,
    CL: SetDutyCycle,
    EN: OutputPin,
{
    /// Construct a new 6-PWM driver from 3 complementary slice channel pairs.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        ah: AH,
        al: AL,
        bh: BH,
        bl: BL,
        ch: CH,
        cl: CL,
        enable_pin: Option<EN>,
        dead_time_ns: u32,
        sys_clock_hz: u32,
    ) -> Self {
        let mut params = FocDriverParams::new();
        params.pwm_frequency = 24_000;
        params.voltage_power_supply = 12.0;
        params.voltage_limit = 12.0;
        Self {
            params,
            ah,
            al,
            bh,
            bl,
            ch,
            cl,
            enable_pin,
            dead_time_ns,
            sys_clock_hz,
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

    pub fn dead_time_ns(&self) -> u32 {
        self.dead_time_ns
    }

    pub fn set_dead_time_ns(&mut self, dead_time_ns: u32) {
        self.dead_time_ns = dead_time_ns;
    }
}

impl<AH, AL, BH, BL, CH, CL, EN> FOCDriver for RpBldcDriver6Pwm<AH, AL, BH, BL, CH, CL, EN>
where
    AH: SetDutyCycle,
    AL: SetDutyCycle,
    BH: SetDutyCycle,
    BL: SetDutyCycle,
    CH: SetDutyCycle,
    CL: SetDutyCycle,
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

impl<AH, AL, BH, BL, CH, CL, EN> BLDCDriver for RpBldcDriver6Pwm<AH, AL, BH, BL, CH, CL, EN>
where
    AH: SetDutyCycle,
    AL: SetDutyCycle,
    BH: SetDutyCycle,
    BL: SetDutyCycle,
    CH: SetDutyCycle,
    CL: SetDutyCycle,
    EN: OutputPin,
{
    fn set_pwm(&mut self, ua: f32, ub: f32, uc: f32) {
        let dt = dead_time_ticks(self.dead_time_ns, self.sys_clock_hz);

        let apply_pair = |u: f32,
                          state: PhaseState,
                          hi_ch: &mut dyn FnMut(u16),
                          lo_ch: &mut dyn FnMut(u16),
                          max_duty: u16| {
            if state == PhaseState::PHASE_OFF || !self.enabled {
                hi_ch(0);
                lo_ch(0);
            } else {
                let target = duty_to_compare(
                    u,
                    self.params.voltage_limit,
                    self.params.voltage_power_supply,
                    max_duty,
                );
                let (hi, lo) = complementary_compares(target, max_duty, dt);
                hi_ch(hi);
                lo_ch(lo);
            }
        };

        let max_a = self.ah.max_duty_cycle().min(self.al.max_duty_cycle());
        apply_pair(
            ua,
            self.phase_state[0],
            &mut |d| {
                let _ = self.ah.set_duty_cycle(d);
            },
            &mut |d| {
                let _ = self.al.set_duty_cycle(d);
            },
            max_a,
        );

        let max_b = self.bh.max_duty_cycle().min(self.bl.max_duty_cycle());
        apply_pair(
            ub,
            self.phase_state[1],
            &mut |d| {
                let _ = self.bh.set_duty_cycle(d);
            },
            &mut |d| {
                let _ = self.bl.set_duty_cycle(d);
            },
            max_b,
        );

        let max_c = self.ch.max_duty_cycle().min(self.cl.max_duty_cycle());
        apply_pair(
            uc,
            self.phase_state[2],
            &mut |d| {
                let _ = self.ch.set_duty_cycle(d);
            },
            &mut |d| {
                let _ = self.cl.set_duty_cycle(d);
            },
            max_c,
        );
    }

    fn set_phase_state(&mut self, sa: PhaseState, sb: PhaseState, sc: PhaseState) {
        self.phase_state = [sa, sb, sc];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::Cell;

    struct MockPwm<'a> {
        max: u16,
        duty: &'a Cell<u16>,
    }

    impl embedded_hal::pwm::ErrorType for MockPwm<'_> {
        type Error = core::convert::Infallible;
    }

    impl SetDutyCycle for MockPwm<'_> {
        fn max_duty_cycle(&self) -> u16 {
            self.max
        }

        fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
            self.duty.set(duty);
            Ok(())
        }
    }

    #[test]
    fn test_duty_and_deadtime_math() {
        assert_eq!(duty_to_compare(6.0, 12.0, 12.0, 1000), 500);
        assert_eq!(duty_to_compare(15.0, 10.0, 12.0, 1200), 1000);
        assert_eq!(dead_time_ticks(200, 150_000_000), 30);
        assert_eq!(complementary_compares(500, 1000, 30), (485, 515));
    }

    #[test]
    fn test_3pwm_driver_sets_channels() {
        let da = Cell::new(0);
        let db = Cell::new(0);
        let dc = Cell::new(0);
        let mut drv = RpBldcDriver3Pwm::new(
            MockPwm { max: 1000, duty: &da },
            MockPwm { max: 1000, duty: &db },
            MockPwm { max: 1000, duty: &dc },
            None::<NoEnablePin>,
        );
        drv.init().unwrap();
        drv.enable();
        drv.set_pwm(3.0, 6.0, 12.0);
        assert_eq!(da.get(), 250);
        assert_eq!(db.get(), 500);
        assert_eq!(dc.get(), 1000);
        drv.disable();
        assert_eq!(da.get(), 0);
    }

    #[test]
    fn test_6pwm_driver_applies_deadtime() {
        let ahi = Cell::new(0);
        let alo = Cell::new(0);
        let bhi = Cell::new(0);
        let blo = Cell::new(0);
        let chi = Cell::new(0);
        let clo = Cell::new(0);
        let mut drv = RpBldcDriver6Pwm::new(
            MockPwm { max: 1000, duty: &ahi },
            MockPwm { max: 1000, duty: &alo },
            MockPwm { max: 1000, duty: &bhi },
            MockPwm { max: 1000, duty: &blo },
            MockPwm { max: 1000, duty: &chi },
            MockPwm { max: 1000, duty: &clo },
            None::<NoEnablePin>,
            200,
            150_000_000,
        );
        drv.init().unwrap();
        drv.enable();
        drv.set_pwm(6.0, 6.0, 6.0);
        assert_eq!(ahi.get(), 485);
        assert_eq!(alo.get(), 515);
    }
}
