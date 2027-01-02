//! STM32H5 `I2C2` / `I3C2` target ISR servicing and watchdog recovery glue.
//!
//! Extracted from the thin firmware runner (`bareFOC/src/runners/comms.rs`) so
//! target interrupt drain loops, deferred write-frame handling, stuck-bus
//! detection, and idle-ISR soft recovery live in the HAL crate with zero
//! hardcoded statics.

use crate::bus_target_i2c::{I2cTargetRegs, ServiceOutcome, Stm32I2cTarget};
use crate::bus_target_i3c::Stm32I3cTarget;
use crate::stm32h5::platform;
use barefoc_multibus::table::RegMap;

/// Default maximum `service_once()` drain iterations per ISR invocation.
pub const MAX_ISR_SERVICE_ITERS: usize = 16;

/// Default `I3C2` stuck-SDA threshold (milliseconds) before triggering `RCC_APB3RSTR`.
pub const I3C2_STUCK_SDA_THRESHOLD_MS: u32 = 50;

/// Default `I3C2` zero-activity window (milliseconds) before soft recovery.
pub const I3C2_IDLE_RECOVER_MS: u32 = 150;

/// Default `I2C2` stuck-bus threshold (milliseconds) before triggering `RCC_APB1LRSTR`.
pub const I2C2_STUCK_BUS_THRESHOLD_MS: u32 = 50;

/// Drain pending `I3C2` target events from hardware ISR context (`I3C2_EV`/`I3C2_ER`).
///
/// Runs up to [`MAX_ISR_SERVICE_ITERS`] calls to `service_once()`, invoking
/// `on_activity` on read/write phases and `on_write_latch` on multi-byte writes
/// (`bytes > 2`), then unmasks `I3C2` interrupts.
pub fn service_i3c2_target_isr<C, const CAP: usize, const MAX_ENTRIES: usize>(
    target: &mut Stm32I3cTarget<'static, C, CAP, MAX_ENTRIES>,
    mut on_activity: impl FnMut(),
    mut on_write_latch: impl FnMut(&mut RegMap<C, CAP, MAX_ENTRIES>),
) {
    for _ in 0..MAX_ISR_SERVICE_ITERS {
        match target.service_once() {
            Ok(ServiceOutcome::Idle) => {
                if !target.irq_events_pending() {
                    break;
                }
            }
            Ok(ServiceOutcome::WritePhase { bytes }) => {
                on_activity();
                if bytes > 2 {
                    on_write_latch(target.server_mut().map_mut());
                }
            }
            Ok(ServiceOutcome::ReadPhase { .. }) => {
                on_activity();
            }
            Ok(ServiceOutcome::WriteRejected { .. }) => {}
            Err(_) => break,
        }
    }
    target.unmask_irqs();
}

/// Outcome of a single `I3C2` target-task watchdog poll.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct I3c2WatchdogOutcome {
    /// `true` when stuck-SDA recovery ran via `RCC_APB3RSTR`.
    pub recovered: bool,
    /// `true` when SDA remained low after recovery (withhold IWDG feed).
    pub still_wedged: bool,
    /// `true` if SDA is currently sampled low.
    pub sda_low: bool,
    /// `true` when the idle-ISR window elapsed and soft recovery fired.
    pub soft_recovered: bool,
    /// New bus-healthy flag override, if it should be updated.
    pub health_override: Option<bool>,
}

/// State tracked by the 1 ms `I3C2` target watchdog loop.
#[derive(Clone, Copy, Debug, Default)]
pub struct I3c2WatchdogState {
    pub sda_low_ms: u32,
    pub last_isr_seq: u32,
    pub last_isr_ms: u32,
    pub last_sda_check_ms: u32,
    pub last_telemetry_sync_ms: u32,
}

impl I3c2WatchdogState {
    /// Initialize watchdog state from the current ISR sequence and timestamp (ms).
    #[inline]
    pub const fn new(initial_isr_seq: u32, now_ms: u32) -> Self {
        Self {
            sda_low_ms: 0,
            last_isr_seq: initial_isr_seq,
            last_isr_ms: now_ms,
            last_sda_check_ms: now_ms,
            last_telemetry_sync_ms: now_ms,
        }
    }

    /// Determine whether a 1 ms stuck-SDA poll is due.
    #[inline]
    pub fn should_check_sda(&mut self, now_ms: u32) -> bool {
        if now_ms.wrapping_sub(self.last_sda_check_ms) >= 1 {
            self.last_sda_check_ms = now_ms;
            true
        } else {
            false
        }
    }

    /// Determine whether a 1 ms telemetry sync attempt is due.
    #[inline]
    pub fn should_sync_telemetry(&self, now_ms: u32) -> bool {
        now_ms.wrapping_sub(self.last_telemetry_sync_ms) >= 1
    }

    /// Record that telemetry sync succeeded while the bus was frame-idle.
    #[inline]
    pub fn mark_telemetry_synced(&mut self, now_ms: u32) {
        self.last_telemetry_sync_ms = now_ms;
    }

    /// Check whether `I3C2_EV`/`I3C2_ER` activity has been silent for
    /// [`I3C2_IDLE_RECOVER_MS`] and needs an unconditional soft recovery.
    #[inline]
    pub fn check_idle_soft_recover(&mut self, isr_seq: u32, now_ms: u32) -> bool {
        if isr_seq != self.last_isr_seq {
            self.last_isr_seq = isr_seq;
            self.last_isr_ms = now_ms;
            false
        } else if now_ms.wrapping_sub(self.last_isr_ms) >= I3C2_IDLE_RECOVER_MS {
            self.last_isr_ms = now_ms;
            true
        } else {
            false
        }
    }

    /// Run one stuck-SDA check against `target` and return the resulting health update.
    pub fn poll_stuck_sda<C, const CAP: usize, const MAX_ENTRIES: usize>(
        &mut self,
        target: &mut Stm32I3cTarget<'static, C, CAP, MAX_ENTRIES>,
    ) -> (bool, bool, bool, Option<bool>) {
        let (recovered, still_wedged) =
            target.check_and_recover_stuck_sda(&mut self.sda_low_ms, I3C2_STUCK_SDA_THRESHOLD_MS);
        if recovered {
            target.unmask_irqs();
        }
        let sda_low = target.is_sda_low();
        let health_override = if recovered {
            Some(!still_wedged)
        } else if !sda_low {
            Some(true)
        } else {
            None
        };
        (recovered, still_wedged, sda_low, health_override)
    }
}

/// Service `I2C2` target byte-pump and fast protocol/error paths from P0 ISR context
/// (`I2C2_EV`/`I2C2_ER`).
///
/// Multi-byte write frames (`bytes > 2`) invoke `on_defer_write_frame` so the caller
/// can pend `TIM7` (P1) and keep `RegMap` write hooks out of the P0 interrupt.
#[inline(never)]
pub fn service_i2c2_target_isr<R: I2cTargetRegs, C, const CAP: usize, const MAX_ENTRIES: usize>(
    target: &mut Stm32I2cTarget<'static, C, CAP, MAX_ENTRIES>,
    mut on_activity: impl FnMut(),
    mut on_defer_write_frame: impl FnMut(),
) {
    target.pump_isr::<R>();
    if target.stage_write_frame::<R>() {
        on_activity();
        on_defer_write_frame();
    }
    for _ in 0..MAX_ISR_SERVICE_ITERS {
        match target.service_once::<R>() {
            Ok(ServiceOutcome::Idle) => break,
            Ok(ServiceOutcome::WritePhase { bytes }) => {
                on_activity();
                if bytes > 2 {
                    on_defer_write_frame();
                }
            }
            Ok(ServiceOutcome::ReadPhase { .. }) => {
                on_activity();
            }
            Ok(ServiceOutcome::WriteRejected { .. }) => {}
            Err(_) => {
                platform::reset_i2c2(false);
                target.rearm_pump::<R>();
                break;
            }
        }
    }
    target.speculative_prefill_from_rx2::<R>();
    platform::arm_i2c2_irqs();
}

/// Complete a deferred multi-byte `I2C2` write frame from P1 (`TIM7`) context,
/// drain any follow-up events, and re-arm `I2C2` protocol/error interrupts.
pub fn service_i2c2_deferred_write<
    R: I2cTargetRegs,
    C,
    const CAP: usize,
    const MAX_ENTRIES: usize,
>(
    target: &mut Stm32I2cTarget<'static, C, CAP, MAX_ENTRIES>,
    mut on_activity: impl FnMut(),
) {
    if let Some(res) = target.apply_staged_write_frame::<R>() {
        match res {
            Ok(ServiceOutcome::WritePhase { .. }) | Ok(ServiceOutcome::ReadPhase { .. }) => {
                on_activity();
            }
            Ok(ServiceOutcome::WriteRejected { .. }) | Ok(ServiceOutcome::Idle) => {}
            Err(_) => {
                platform::reset_i2c2(false);
                target.rearm_pump::<R>();
            }
        }
    }
    for _ in 0..MAX_ISR_SERVICE_ITERS {
        match target.service_once::<R>() {
            Ok(ServiceOutcome::Idle) => break,
            Ok(ServiceOutcome::WritePhase { .. }) | Ok(ServiceOutcome::ReadPhase { .. }) => {
                on_activity();
            }
            Ok(ServiceOutcome::WriteRejected { .. }) => {}
            Err(_) => {
                platform::reset_i2c2(false);
                target.rearm_pump::<R>();
                break;
            }
        }
    }
    target.speculative_prefill_from_rx2::<R>();
    platform::arm_i2c2_irqs();
}

/// State tracked by the 1 ms `I2C2` target watchdog loop.
#[derive(Clone, Copy, Debug, Default)]
pub struct I2c2WatchdogState {
    pub stuck_ms: u32,
    pub tick: u32,
}

impl I2c2WatchdogState {
    /// Create a new `I2C2` watchdog state with zeroed counters.
    #[inline]
    pub const fn new() -> Self {
        Self {
            stuck_ms: 0,
            tick: 0,
        }
    }

    /// Advance the 1 ms tick and poll `I2C2` stuck-bus detection/recovery.
    ///
    /// Returns `(health_override, should_sync_telemetry)`. Telemetry sync is
    /// throttled to every `sync_period_ticks` (e.g., 10 ticks = 10 ms).
    pub fn step(
        &mut self,
        sync_period_ticks: u32,
        on_reset: impl FnOnce(),
    ) -> (Option<bool>, bool) {
        let (_recovered, healthy) = platform::check_and_recover_i2c2_stuck_bus(
            &mut self.stuck_ms,
            I2C2_STUCK_BUS_THRESHOLD_MS,
            on_reset,
        );
        self.tick = self.tick.wrapping_add(1);
        let do_sync = sync_period_ticks > 0 && self.tick % sync_period_ticks == 0;
        let health_override = if healthy { Some(true) } else { None };
        (health_override, do_sync)
    }
}
