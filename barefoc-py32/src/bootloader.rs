//! BareBoot handsfree re-entry for Puya PY32 (PY32F072 / PY32F403).

use barefoc_core::boot::{BootTarget, REQUEST_BOOTLOADER};
use barefoc_core::traits::bootloader::{BootTargetProvider, BootloaderHandoff};

pub const PY32_FLASH_BASE: u32 = 0x0800_0000;
pub const PY32_APP_BASE: u32 = 0x0800_4000;
pub const PY32F072_SRAM_TOP: u32 = 0x2000_4000; // 16 KiB
pub const PY32F403_SRAM_TOP: u32 = 0x2001_0000; // 64 KiB

const SCB_AIRCR: *mut u32 = 0xE000_ED0C as *mut u32;
const AIRCR_VECTKEY_SYSRESETREQ: u32 = 0x05FA_0004;

/// Puya PY32 `BootTargetProvider` implementation.
pub struct Py32BootTarget {
    target: BootTarget,
}

impl Py32BootTarget {
    pub const fn py32f072() -> Self {
        Self {
            target: BootTarget::new(PY32_FLASH_BASE, PY32_APP_BASE, PY32F072_SRAM_TOP),
        }
    }

    pub const fn py32f403() -> Self {
        Self {
            target: BootTarget::new(PY32_FLASH_BASE, PY32_APP_BASE, PY32F403_SRAM_TOP),
        }
    }
}

impl BootTargetProvider for Py32BootTarget {
    fn boot_target(&self) -> BootTarget {
        self.target
    }
}

/// Perform handsfree BareBoot entry on PY32. Never returns.
pub fn enter_bareboot(target: BootTarget) -> ! {
    cortex_m::interrupt::disable();
    let mailbox = if target.is_present() {
        target.mailbox_addr()
    } else {
        target.fallback_mailbox_addr()
    };
    // SAFETY: `mailbox` is the 8-byte aligned SRAM slot reserved for the BareBoot cookie.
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

pub struct Py32BootloaderHandoff {
    target: BootTarget,
    disarm: Option<fn()>,
}

impl Py32BootloaderHandoff {
    pub const fn new(target: BootTarget, disarm: Option<fn()>) -> Self {
        Self { target, disarm }
    }
}

impl BootloaderHandoff for Py32BootloaderHandoff {
    fn enter_bootloader(&mut self) -> ! {
        if let Some(hook) = self.disarm {
            hook();
        }
        enter_bareboot(self.target)
    }
}
