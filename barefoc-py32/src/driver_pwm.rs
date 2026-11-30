//! Puya PY32 (PY32F072 / PY32F403) TIM1 3-PWM and complementary 6-PWM BLDC drivers.

use barefoc_core::traits::driver::{
    BLDCDriver, DriverType, FOCDriver, FocDriverParams, PhaseState,
};

/// Base address of TIM1 advanced-control timer on PY32F072 / PY32F403.
pub const TIM1_BASE: usize = 0x4001_2C00;

const TIM_CR1_OFF: usize = 0x00;
const TIM_CCER_OFF: usize = 0x20;
const TIM_PSC_OFF: usize = 0x28;
const TIM_ARR_OFF: usize = 0x2C;
const TIM_CCR1_OFF: usize = 0x34;
const TIM_CCR2_OFF: usize = 0x38;
const TIM_CCR3_OFF: usize = 0x3C;
const TIM_BDTR_OFF: usize = 0x44;

/// Convert phase voltage to TIM1 CCR compare count.
pub fn duty_to_ccr(
    voltage: f32,
    voltage_limit: f32,
    voltage_power_supply: f32,
    arr: u16,
) -> u16 {
    if voltage_power_supply <= 0.0 || arr == 0 {
        return 0;
    }
    let v_clamped = voltage.clamp(0.0, voltage_limit.max(0.0));
    let dc = (v_clamped / voltage_power_supply).clamp(0.0, 1.0);
    (dc * arr as f32 + 0.5) as u16
}

/// Encode dead-time in nanoseconds into STM32/PY32 `TIM1_BDTR.DTG[7:0]`.
pub fn encode_bdtr_dtg(dead_time_ns: u32, timer_clock_hz: u32) -> u8 {
    if dead_time_ns == 0 || timer_clock_hz == 0 {
        return 0;
    }
    // t_DTS = 1 / timer_clock_hz (in ns = 1e9 / timer_clock_hz)
    let ticks = (dead_time_ns as u64 * timer_clock_hz as u64) / 1_000_000_000;
    if ticks <= 127 {
        ticks as u8
    } else if ticks <= 254 {
        0x80 | (((ticks / 2).saturating_sub(64)).min(63) as u8)
    } else if ticks <= 504 {
        0xC0 | (((ticks / 8).saturating_sub(32)).min(31) as u8)
    } else {
        0xE0 | (((ticks / 16).saturating_sub(32)).min(31) as u8)
    }
}

/// Compute center-aligned `ARR` for a given `timer_clock_hz` and `pwm_frequency_hz`.
pub fn compute_center_aligned_arr(timer_clock_hz: u32, pwm_frequency_hz: u32) -> u16 {
    if pwm_frequency_hz == 0 {
        return 1000;
    }
    let arr = timer_clock_hz / (2 * pwm_frequency_hz);
    arr.clamp(1, u16::MAX as u32) as u16
}

#[inline]
unsafe fn write_tim1(offset: usize, val: u32) {
    #[cfg(target_arch = "arm")]
    // SAFETY: Caller ensures `TIM1_BASE + offset` is a valid TIM1 register and TIM1 clock is enabled.
    core::ptr::write_volatile((TIM1_BASE + offset) as *mut u32, val);
    #[cfg(not(target_arch = "arm"))]
    let _ = (offset, val);
}

#[inline]
unsafe fn read_tim1(offset: usize) -> u32 {
    #[cfg(target_arch = "arm")]
    // SAFETY: Caller ensures `TIM1_BASE + offset` is a valid TIM1 register and TIM1 clock is enabled.
    {
        core::ptr::read_volatile((TIM1_BASE + offset) as *const u32)
    }
    #[cfg(not(target_arch = "arm"))]
    {
        let _ = offset;
        0
    }
}

/// PY32 TIM1 3-PWM BLDC driver (channels CH1, CH2, CH3).
pub struct Py32BldcDriver3Pwm {
    params: FocDriverParams,
    timer_clock_hz: u32,
    arr: u16,
    phase_state: [PhaseState; 3],
    last_ccr: [u16; 3],
}

impl Py32BldcDriver3Pwm {
    pub fn new(timer_clock_hz: u32, pwm_frequency_hz: u32) -> Self {
        let mut params = FocDriverParams::new();
        params.pwm_frequency = pwm_frequency_hz;
        params.voltage_power_supply = 12.0;
        params.voltage_limit = 12.0;
        let arr = compute_center_aligned_arr(timer_clock_hz, pwm_frequency_hz);
        Self {
            params,
            timer_clock_hz,
            arr,
            phase_state: [PhaseState::PHASE_OFF; 3],
            last_ccr: [0; 3],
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

    pub fn arr(&self) -> u16 {
        self.arr
    }

    pub fn last_ccr(&self) -> [u16; 3] {
        self.last_ccr
    }
}

impl FOCDriver for Py32BldcDriver3Pwm {
    type Error = core::convert::Infallible;

    fn init(&mut self) -> Result<(), Self::Error> {
        if self.params.voltage_limit <= 0.0
            || self.params.voltage_limit > self.params.voltage_power_supply
        {
            self.params.voltage_limit = self.params.voltage_power_supply;
        }
        self.arr = compute_center_aligned_arr(self.timer_clock_hz, self.params.pwm_frequency);
        // SAFETY: Configure TIM1 PSC=0, ARR=self.arr, center-aligned mode (CMS=01), MOE=1.
        unsafe {
            write_tim1(TIM_PSC_OFF, 0);
            write_tim1(TIM_ARR_OFF, self.arr as u32);
            write_tim1(TIM_CR1_OFF, (1 << 5) | 1); // CMS=01, CEN=1
            write_tim1(TIM_BDTR_OFF, 1 << 15); // MOE=1
        }
        self.params.initialized = true;
        Ok(())
    }

    fn enable(&mut self) {
        self.phase_state = [PhaseState::PHASE_ON; 3];
        self.set_pwm(0.0, 0.0, 0.0);
        // SAFETY: Enable CC1E, CC2E, CC3E in TIM1_CCER and set MOE in TIM1_BDTR.
        unsafe {
            let ccer = read_tim1(TIM_CCER_OFF);
            write_tim1(TIM_CCER_OFF, ccer | (1 << 0) | (1 << 4) | (1 << 8));
            let bdtr = read_tim1(TIM_BDTR_OFF);
            write_tim1(TIM_BDTR_OFF, bdtr | (1 << 15));
        }
    }

    fn disable(&mut self) {
        self.set_pwm(0.0, 0.0, 0.0);
        self.phase_state = [PhaseState::PHASE_OFF; 3];
        // SAFETY: Clear MOE and CCxE bits to put outputs in safe off state.
        unsafe {
            let bdtr = read_tim1(TIM_BDTR_OFF);
            write_tim1(TIM_BDTR_OFF, bdtr & !(1 << 15));
            let ccer = read_tim1(TIM_CCER_OFF);
            write_tim1(TIM_CCER_OFF, ccer & !((1 << 0) | (1 << 4) | (1 << 8)));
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

impl BLDCDriver for Py32BldcDriver3Pwm {
    fn set_pwm(&mut self, ua: f32, ub: f32, uc: f32) {
        let c1 = if self.phase_state[0] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_ccr(ua, self.params.voltage_limit, self.params.voltage_power_supply, self.arr)
        };
        let c2 = if self.phase_state[1] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_ccr(ub, self.params.voltage_limit, self.params.voltage_power_supply, self.arr)
        };
        let c3 = if self.phase_state[2] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_ccr(uc, self.params.voltage_limit, self.params.voltage_power_supply, self.arr)
        };
        self.last_ccr = [c1, c2, c3];
        // SAFETY: Update TIM1 CCR1..CCR3 compare registers.
        unsafe {
            write_tim1(TIM_CCR1_OFF, c1 as u32);
            write_tim1(TIM_CCR2_OFF, c2 as u32);
            write_tim1(TIM_CCR3_OFF, c3 as u32);
        }
    }

    fn set_phase_state(&mut self, sa: PhaseState, sb: PhaseState, sc: PhaseState) {
        self.phase_state = [sa, sb, sc];
    }
}

/// PY32 TIM1 complementary 6-PWM BLDC driver with hardware BDTR dead-time.
pub struct Py32BldcDriver6Pwm {
    params: FocDriverParams,
    timer_clock_hz: u32,
    arr: u16,
    dead_time_ns: u32,
    phase_state: [PhaseState; 3],
    last_ccr: [u16; 3],
}

impl Py32BldcDriver6Pwm {
    pub fn new(timer_clock_hz: u32, pwm_frequency_hz: u32, dead_time_ns: u32) -> Self {
        let mut params = FocDriverParams::new();
        params.pwm_frequency = pwm_frequency_hz;
        params.voltage_power_supply = 12.0;
        params.voltage_limit = 12.0;
        let arr = compute_center_aligned_arr(timer_clock_hz, pwm_frequency_hz);
        Self {
            params,
            timer_clock_hz,
            arr,
            dead_time_ns,
            phase_state: [PhaseState::PHASE_OFF; 3],
            last_ccr: [0; 3],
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

    pub fn arr(&self) -> u16 {
        self.arr
    }

    pub fn dead_time_ns(&self) -> u32 {
        self.dead_time_ns
    }

    pub fn last_ccr(&self) -> [u16; 3] {
        self.last_ccr
    }
}

impl FOCDriver for Py32BldcDriver6Pwm {
    type Error = core::convert::Infallible;

    fn init(&mut self) -> Result<(), Self::Error> {
        if self.params.voltage_limit <= 0.0
            || self.params.voltage_limit > self.params.voltage_power_supply
        {
            self.params.voltage_limit = self.params.voltage_power_supply;
        }
        self.arr = compute_center_aligned_arr(self.timer_clock_hz, self.params.pwm_frequency);
        let dtg = encode_bdtr_dtg(self.dead_time_ns, self.timer_clock_hz) as u32;
        // SAFETY: Configure TIM1 PSC=0, ARR=self.arr, center-aligned CMS=01, BDTR DTG + MOE.
        unsafe {
            write_tim1(TIM_PSC_OFF, 0);
            write_tim1(TIM_ARR_OFF, self.arr as u32);
            write_tim1(TIM_CR1_OFF, (1 << 5) | 1);
            write_tim1(TIM_BDTR_OFF, (1 << 15) | dtg);
        }
        self.params.initialized = true;
        Ok(())
    }

    fn enable(&mut self) {
        self.phase_state = [PhaseState::PHASE_ON; 3];
        self.set_pwm(0.0, 0.0, 0.0);
        // SAFETY: Enable CC1E, CC1NE, CC2E, CC2NE, CC3E, CC3NE and MOE.
        unsafe {
            let ccer = read_tim1(TIM_CCER_OFF);
            write_tim1(
                TIM_CCER_OFF,
                ccer | (1 << 0) | (1 << 2) | (1 << 4) | (1 << 6) | (1 << 8) | (1 << 10),
            );
            let bdtr = read_tim1(TIM_BDTR_OFF);
            write_tim1(TIM_BDTR_OFF, bdtr | (1 << 15));
        }
    }

    fn disable(&mut self) {
        self.set_pwm(0.0, 0.0, 0.0);
        self.phase_state = [PhaseState::PHASE_OFF; 3];
        // SAFETY: Clear MOE and all CCxE/CCxNE bits.
        unsafe {
            let bdtr = read_tim1(TIM_BDTR_OFF);
            write_tim1(TIM_BDTR_OFF, bdtr & !(1 << 15));
            let ccer = read_tim1(TIM_CCER_OFF);
            write_tim1(
                TIM_CCER_OFF,
                ccer & !((1 << 0) | (1 << 2) | (1 << 4) | (1 << 6) | (1 << 8) | (1 << 10)),
            );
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

impl BLDCDriver for Py32BldcDriver6Pwm {
    fn set_pwm(&mut self, ua: f32, ub: f32, uc: f32) {
        let c1 = if self.phase_state[0] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_ccr(ua, self.params.voltage_limit, self.params.voltage_power_supply, self.arr)
        };
        let c2 = if self.phase_state[1] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_ccr(ub, self.params.voltage_limit, self.params.voltage_power_supply, self.arr)
        };
        let c3 = if self.phase_state[2] == PhaseState::PHASE_OFF {
            0
        } else {
            duty_to_ccr(uc, self.params.voltage_limit, self.params.voltage_power_supply, self.arr)
        };
        self.last_ccr = [c1, c2, c3];
        // SAFETY: Update TIM1 CCR1..CCR3 compare registers.
        unsafe {
            write_tim1(TIM_CCR1_OFF, c1 as u32);
            write_tim1(TIM_CCR2_OFF, c2 as u32);
            write_tim1(TIM_CCR3_OFF, c3 as u32);
        }
    }

    fn set_phase_state(&mut self, sa: PhaseState, sb: PhaseState, sc: PhaseState) {
        self.phase_state = [sa, sb, sc];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_py32_tim1_math_and_drivers() {
        assert_eq!(compute_center_aligned_arr(72_000_000, 24_000), 1500);
        assert_eq!(duty_to_ccr(6.0, 12.0, 12.0, 1500), 750);
        assert_eq!(encode_bdtr_dtg(500, 72_000_000), 36);

        let mut drv3 = Py32BldcDriver3Pwm::new(72_000_000, 24_000);
        drv3.init().unwrap();
        drv3.enable();
        drv3.set_pwm(3.0, 6.0, 12.0);
        assert_eq!(drv3.last_ccr(), [375, 750, 1500]);

        let mut drv6 = Py32BldcDriver6Pwm::new(144_000_000, 24_000, 250);
        drv6.init().unwrap();
        drv6.enable();
        drv6.set_pwm(6.0, 6.0, 6.0);
        assert_eq!(drv6.arr(), 3000);
        assert_eq!(drv6.last_ccr(), [1500, 1500, 1500]);
    }
}
