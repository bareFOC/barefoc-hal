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
