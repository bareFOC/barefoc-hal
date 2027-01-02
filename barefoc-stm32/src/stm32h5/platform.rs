//! STM32H5 low-level PAC helpers extracted from the thin firmware runner.
//!
//! Centralizes ICACHE-guarded flash reads, DBGMCU freeze configuration,
//! non-blocking USART1 polling, I2C2 IRQ/reset recovery, and GPIO analog muxing
//! so `bareFOC/src/runners/` stays free of direct PAC register manipulation.

#[cfg(feature = "embassy-stm32")]
use embassy_stm32::pac;

/// Read a 32-bit word from internal flash at `flash_offset` (relative to
/// `0x0800_0000`) while temporarily disabling `ICACHE` so blank/erased sectors
/// never trigger stale hits or cache faults.
#[cfg(feature = "embassy-stm32")]
pub fn read_flash_u32_uncached(flash_offset: u32) -> u32 {
    let icache_was_en = pac::ICACHE.cr().read().en();
    if icache_was_en {
        pac::ICACHE.cr().modify(|w| w.set_en(false));
        while pac::ICACHE.sr().read().busyf() {}
    }
    // SAFETY: Caller supplies a valid aligned internal flash offset within the
    // STM32H5 flash address space (`0x0800_0000 + offset`).
    let word = unsafe { core::ptr::read_volatile((0x0800_0000u32 + flash_offset) as *const u32) };
    if icache_was_en {
        pac::ICACHE.cr().modify(|w| w.set_en(true));
    }
    word
}

/// Enable STM32H5 debug access across sleep/stop/standby and freeze watchdog/timers
/// during debugger halts.
#[cfg(feature = "embassy-stm32")]
pub fn enable_dbgmcu_debug_freeze() {
    pac::DBGMCU.cr().modify(|w| {
        w.set_stop(true);
        w.set_standby(true);
    });
    // SAFETY: STM32H5 DBGMCU_CR (`0x4402_4004`) and DBGMCU_APB1LFZR (`0x4402_4008`)
    // are memory-mapped debug registers; RMW sets debug-in-low-power and timer freeze bits.
    unsafe {
        let dbgmcu_cr = 0x4402_4004 as *mut u32;
        core::ptr::write_volatile(dbgmcu_cr, core::ptr::read_volatile(dbgmcu_cr) | 0x07);
        let dbgmcu_apb1lfzr = 0x4402_4008 as *mut u32;
        core::ptr::write_volatile(
            dbgmcu_apb1lfzr,
            core::ptr::read_volatile(dbgmcu_apb1lfzr) | (1 << 11) | (1 << 12),
        );
    }
}

/// Non-blocking single-byte read from `USART1` `RDR` when `RXNE` is asserted.
#[cfg(feature = "embassy-stm32")]
#[inline]
pub fn usart1_try_read_byte() -> Option<u8> {
    let regs = pac::USART1;
    if regs.isr().read().rxne() {
        Some((regs.rdr().read().dr() & 0xFF) as u8)
    } else {
        None
    }
}

/// Re-arm `I2C2` protocol/error interrupts (`ADDRIE`, `RXIE`, `STOPIE`, `ERRIE`)
/// under a critical section so lower-priority recovery never races `I2C2_EV`.
/// `TXIE` is owned by the byte pump and is intentionally preserved.
#[cfg(feature = "embassy-stm32")]
#[inline(always)]
pub fn arm_i2c2_irqs() {
    cortex_m::interrupt::free(|_| {
        pac::I2C2.cr1().modify(|w| {
            w.set_addrie(true);
            w.set_rxie(true);
            w.set_stopie(true);
            w.set_errie(true);
        });
    });
}

/// Mask `I2C2` protocol/error interrupts (`ADDRIE`, `STOPIE`, `ERRIE`) while
/// leaving the byte-pump interrupts (`RXIE`, `TXIE`) enabled so P0 can keep
/// servicing `RXDR`/`TXDR` while `TIM7` (P1) waits for `RegMap` ownership.
#[cfg(feature = "embassy-stm32")]
#[inline(always)]
pub fn mask_i2c2_protocol_irqs() {
    cortex_m::interrupt::free(|_| {
        pac::I2C2.cr1().modify(|w| {
            w.set_addrie(false);
            w.set_stopie(false);
            w.set_errie(false);
        });
    });
}

/// Return `true` when any `I2C2` protocol or error flag (`ADDR`, `NACKF`,
/// `STOPF`, `BERR`, `ARLO`, `OVR`, `PECERR`, `TIMEOUT`) is asserted.
#[cfg(feature = "embassy-stm32")]
#[inline(always)]
pub fn i2c2_protocol_event_pending() -> bool {
    let isr = pac::I2C2.isr().read().0;
    (isr & 0x1F38) != 0
}

/// PAC-only `I2C2` recovery: disables `PE`, optionally pulses `RCC.APB1LRSTR.I2C2RST`
/// while preserving `TIMINGR`/`OAR1`, clears pending flags, re-enables `PE`, and
/// re-arms protocol/error interrupts.
#[cfg(feature = "embassy-stm32")]
#[inline(never)]
pub fn reset_i2c2(full_rcc_reset: bool) {
    let i2c = pac::I2C2;
    let oar1 = i2c.oar1().read();
    let timingr = i2c.timingr().read();
    i2c.cr1().modify(|w| w.set_pe(false));
    if full_rcc_reset {
        pac::RCC.apb1lrstr().modify(|w| w.set_i2c2rst(true));
        pac::RCC.apb1lrstr().modify(|w| w.set_i2c2rst(false));
        i2c.timingr().write_value(timingr);
        i2c.oar1().write_value(oar1);
    }
    i2c.icr().write(|w| w.0 = 0xFFFF_FFFF);
    i2c.cr1().modify(|w| w.set_pe(true));
    arm_i2c2_irqs();
}

/// Snapshot `(GPIOB.IDR, I2C2.ISR)` for `I2C2` bus diagnostics.
#[cfg(feature = "embassy-stm32")]
#[inline]
pub fn read_i2c2_bus_diag() -> (u32, u32) {
    (pac::GPIOB.idr().read().0, pac::I2C2.isr().read().0)
}

/// Configure `PA4`, `PA5`, and `PA6` to analog mode (used for BEMF / current-sense ADC inputs).
#[cfg(feature = "embassy-stm32")]
#[inline]
pub fn configure_pa4_pa5_pa6_analog() {
    pac::GPIOA.moder().modify(|w| {
        w.set_moder(4, pac::gpio::vals::Moder::Analog);
        w.set_moder(5, pac::gpio::vals::Moder::Analog);
        w.set_moder(6, pac::gpio::vals::Moder::Analog);
    });
}

/// Demote every IRQ whose priority is still at reset default (`0x00`) or `0x10`
/// to `min_prio_byte` (e.g., `0x20` = P2) so latency-critical host bus ISRs
/// (`I2C2_EV`/`I2C2_ER` at P0, `TIM7` at P1) always preempt peripheral tasks.
///
/// # Safety
/// Must be called during cold boot before enabling the high-priority host bus
/// interrupts (or while interrupts are masked).
#[cfg(feature = "embassy-stm32")]
pub unsafe fn demote_default_irq_priorities(min_prio_byte: u8) {
    // SAFETY: NVIC IPR (`0xE000_E400`) is the standard ARMv8-M byte-accessible
    // interrupt priority register bank; STM32H5 implements 128 IRQ lines.
    let nvic_ipr_base: *mut u8 = 0xE000_E400 as *mut u8;
    for irq in 0..128usize {
        let cur = core::ptr::read_volatile(nvic_ipr_base.add(irq));
        if cur == 0 || cur == 0x10 {
            core::ptr::write_volatile(nvic_ipr_base.add(irq), min_prio_byte);
        }
    }
}

/// Execute `f` with `BASEPRI` raised to at least `floor`, leaving higher-priority
/// interrupts (numeric priority `< floor`, e.g., P0 `I2C2_EV`/`I2C2_ER`) unmasked.
#[inline]
pub fn with_basepri_floor<R>(floor: u8, f: impl FnOnce() -> R) -> R {
    let prev = cortex_m::register::basepri::read();
    if prev == 0 || prev > floor {
        // SAFETY: Raising BASEPRI masks only interrupts with priority >= `floor`
        // and is restored verbatim before returning.
        unsafe { cortex_m::register::basepri::write(floor) };
    }
    let out = f();
    // SAFETY: Restores the caller's prior BASEPRI value.
    unsafe { cortex_m::register::basepri::write(prev) };
    out
}

/// Check `I2C2` (`PB3`/`PB4`) for a stuck-low line or wedged `BUSY` flag with no
/// forward progress (`ADDR`/`RXNE`/`STOPF`/`NACKF` = `0x2E`). If stuck for at
/// least `threshold_ms` consecutive 1 ms polls, resets `stuck_ms` and triggers a
/// full `RCC` reset via [`reset_i2c2(true)`], returning `(true, false)`.
///
/// Returns `(recovered, healthy)` so the caller knows whether to re-arm the
/// software byte pump and update its bus-health flag.
#[cfg(feature = "embassy-stm32")]
pub fn check_and_recover_i2c2_stuck_bus(
    stuck_ms: &mut u32,
    threshold_ms: u32,
    on_reset: impl FnOnce(),
) -> (bool, bool) {
    let (gpio_b, isr) = read_i2c2_bus_diag();
    let line_low = (gpio_b & ((1 << 3) | (1 << 4))) != ((1 << 3) | (1 << 4));
    let bus_progress = (isr & 0x2E) != 0;
    let bus_busy = (isr & (1 << 15)) != 0;
    if (line_low || bus_busy) && !bus_progress {
        *stuck_ms = stuck_ms.saturating_add(1);
        if *stuck_ms >= threshold_ms {
            on_reset();
            *stuck_ms = 0;
            return (true, false);
        }
        (false, false)
    } else {
        *stuck_ms = 0;
        (false, true)
    }
}

/// 4-byte `I2C1` runtime error diagnostic counters mirrored to `REG_I2C1_DIAG` (`0x03EC..=0x03EF`):
/// - `[0]`: wrapping count of non-timeout `I2C1` bus errors (NACK / Bus / Arbitration / Overrun)
/// - `[1]`: wrapping count of `read_sensor_async` timeout errors
/// - `[2]`: wrapping count of runtime `i2c1_bus.recover_bus()` calls
/// - `[3]`: last error tag (`bits [1:0]` = slot `0..=3`, `bits [3:2]` = kind `0=None, 1=Timeout, 2=BusErr, 3=Invalid`)
pub static I2C1_DIAG_BYTES: [core::sync::atomic::AtomicU8; 4] = [
    core::sync::atomic::AtomicU8::new(0),
    core::sync::atomic::AtomicU8::new(0),
    core::sync::atomic::AtomicU8::new(0),
    core::sync::atomic::AtomicU8::new(0),
];

/// Record one `I2C1` sensor read error (`kind`: `1=Timeout, 2=BusErr, 3=Invalid`).
#[inline]
pub fn record_i2c1_error(slot: u8, kind: u8) {
    use core::sync::atomic::Ordering;
    match kind {
        1 => {
            I2C1_DIAG_BYTES[1].fetch_add(1, Ordering::Relaxed);
        }
        2 => {
            I2C1_DIAG_BYTES[0].fetch_add(1, Ordering::Relaxed);
        }
        _ => {}
    }
    I2C1_DIAG_BYTES[3].store((slot & 0x03) | ((kind & 0x03) << 2), Ordering::Relaxed);
}

/// Record one runtime `i2c1_bus.recover_bus()` invocation.
#[inline]
pub fn record_i2c1_recover() {
    I2C1_DIAG_BYTES[2].fetch_add(1, core::sync::atomic::Ordering::Relaxed);
}

/// Snapshot the 4-byte `I2C1` runtime error diagnostic array.
#[inline]
pub fn read_i2c1_diag() -> [u8; 4] {
    use core::sync::atomic::Ordering;
    [
        I2C1_DIAG_BYTES[0].load(Ordering::Relaxed),
        I2C1_DIAG_BYTES[1].load(Ordering::Relaxed),
        I2C1_DIAG_BYTES[2].load(Ordering::Relaxed),
        I2C1_DIAG_BYTES[3].load(Ordering::Relaxed),
    ]
}
