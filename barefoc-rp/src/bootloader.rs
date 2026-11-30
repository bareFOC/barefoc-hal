//! BareBoot handsfree re-entry for RP2040 / RP2350 (Cortex-M0+ / Cortex-M33).

use barefoc_core::boot::{BootTarget, REQUEST_BOOTLOADER};
use barefoc_core::traits::bootloader::{BootTargetProvider, BootloaderHandoff};

/// Default RP2350 XIP flash base.
pub const RP_FLASH_BASE: u32 = 0x1000_0000;
/// Default BareBoot RP2350/RP2040 application base (32 KiB bootloader).
pub const RP_APP_BASE: u32 = 0x1000_8000;
/// Default RP2350 SRAM top (520 KiB).
pub const RP2350_SRAM_TOP: u32 = 0x2008_2000;
/// Default RP2040 SRAM top (264 KiB).
pub const RP2040_SRAM_TOP: u32 = 0x2004_2000;

const SCB_AIRCR: *mut u32 = 0xE000_ED0C as *mut u32;
const AIRCR_VECTKEY_SYSRESETREQ: u32 = 0x05FA_0004;

/// RP2040 / RP2350 `BootTargetProvider` implementation.
pub struct RpBootTarget {
    target: BootTarget,
}

impl RpBootTarget {
    pub const fn rp2350() -> Self {
        Self {
            target: BootTarget::new(RP_FLASH_BASE, RP_APP_BASE, RP2350_SRAM_TOP),
        }
    }

    pub const fn rp2040() -> Self {
        Self {
            target: BootTarget::new(RP_FLASH_BASE, RP_APP_BASE, RP2040_SRAM_TOP),
        }
    }

    pub const fn custom(flash_base: u32, app_base: u32, sram_top: u32) -> Self {
        Self {
            target: BootTarget::new(flash_base, app_base, sram_top),
        }
    }
}

impl BootTargetProvider for RpBootTarget {
    fn boot_target(&self) -> BootTarget {
        self.target
    }
}

/// Perform handsfree BareBoot entry on RP2040 / RP2350. Never returns.
pub fn enter_bareboot(target: BootTarget) -> ! {
    cortex_m::interrupt::disable();
    let mailbox = if target.is_present() {
        target.mailbox_addr()
    } else {
        target.fallback_mailbox_addr()
    };
    // SAFETY: `mailbox` is the 8-byte aligned SRAM slot at the top of SRAM reserved
    // for the cross-reset BareBoot cookie.
    unsafe {
        core::ptr::write_volatile(mailbox as *mut u64, REQUEST_BOOTLOADER);
    }
    core::sync::atomic::compiler_fence(core::sync::atomic::Ordering::SeqCst);
    cortex_m::asm::dsb();
    // SAFETY: Writing VECTKEY + SYSRESETREQ to SCB_AIRCR triggers a Cortex-M system reset.
    unsafe {
        core::ptr::write_volatile(SCB_AIRCR, AIRCR_VECTKEY_SYSRESETREQ);
    }
    loop {
        core::hint::spin_loop();
    }
}

/// Convenience `BootloaderHandoff` adapter wrapping a `BootTarget` and disarm hook.
pub struct RpBootloaderHandoff {
    target: BootTarget,
    disarm: Option<fn()>,
}

impl RpBootloaderHandoff {
    pub const fn new(target: BootTarget, disarm: Option<fn()>) -> Self {
        Self { target, disarm }
    }
}

impl BootloaderHandoff for RpBootloaderHandoff {
    fn enter_bootloader(&mut self) -> ! {
        if let Some(hook) = self.disarm {
            hook();
        }
        enter_bareboot(self.target)
    }
}
