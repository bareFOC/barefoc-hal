//! BareBoot handsfree re-entry for Nordic nRF52840 (Cortex-M4F).
//!
//! Handoff contract (see `openspec/changes/add-nordic-nrf52840-support/design.md`):
//! the application disables interrupts, arms **three** equivalent requests and
//! resets the core:
//!
//! 1. `NRF_POWER->GPREGRET` (`0x4000_051C`) := [`BAREBOOT_GPREGRET_MAGIC`]
//!    (`0xB0`) — hardware-retained across `SCB::sys_reset()` and watchdog resets;
//!    this is the nRF-primary trigger the bootloader checks first.
//! 2. The universal SRAM mailbox at `RAM_END - 32` ([`NRF_MAILBOX_ADDR`]) :=
//!    `REQUEST_BOOTLOADER`, so the shared `bareboot-core` mailbox path also fires.
//! 3. The legacy top-of-SRAM slot at `RAM_END - 8` (`0x2003_FFF8`) :=
//!    `REQUEST_BOOTLOADER` (the design's secondary fallback slot, kept for
//!    bootloader builds predating universal mailbox placement).
//!
//! The bootloader clears `GPREGRET` before jumping to the application so a
//! reset after an interrupted update never loops back into bootloader mode
//! unless explicitly requested again (or the app slot is blank/invalid).

use bareboot_helper::{BootTarget, REQUEST_BOOTLOADER};
use bareboot_helper::BootloaderHandoff;

/// nRF52840 internal flash base (bootloader vector table).
pub const NRF_FLASH_BASE: u32 = 0x0000_0000;
/// nRF52840 application slot base under the universal partition contract:
/// `[bootloader 32 KiB][commit journal 4 KiB][application]…` — the commit
/// journal sector sits between bootloader and app, so the app links at
/// `0x0000_9000`, not `0x0000_8000`.
pub const NRF_APP_BASE: u32 = 0x0000_9000;
/// nRF52840 SRAM top (256 KiB at `0x2000_0000`).
pub const NRF_SRAM_TOP: u32 = 0x2004_0000;
/// Boot-loop guard record address (`RAM_END - 48`, universal contract).
pub const NRF_GUARD_ADDR: u32 = NRF_SRAM_TOP - 48;
/// Soft-reset mailbox address (`RAM_END - 32`, universal contract).
pub const NRF_MAILBOX_ADDR: u32 = NRF_SRAM_TOP - 32;
/// Legacy top-of-SRAM cookie slot (`RAM_END - 8`, design secondary fallback).
pub const NRF_LEGACY_COOKIE_ADDR: u32 = NRF_SRAM_TOP - 8;
/// `NRF_POWER->GPREGRET` register address.
pub const NRF_GPREGRET_ADDR: usize = 0x4000_051C;
/// GPREGRET magic requesting BareBoot mode (`0xB0`, design.md §1).
pub const BAREBOOT_GPREGRET_MAGIC: u8 = 0xB0;

const SCB_AIRCR: *mut u32 = 0xE000_ED0C as *mut u32;
const AIRCR_VECTKEY_SYSRESETREQ: u32 = 0x05FA_0004;

/// Pure GPREGRET boot-decision predicate (host-testable).
///
/// Returns `true` iff the retained GPREGRET byte equals the BareBoot magic.
pub const fn gpregret_requests_bootloader(gpregret: u8) -> bool {
    gpregret == BAREBOOT_GPREGRET_MAGIC
}

/// Combined boot decision (host-testable): stay in the bootloader when the
/// GPREGRET handoff flag is armed, when either SRAM cookie slot requests it,
/// or when the application image itself does not validate.
pub const fn should_enter_bootloader(
    gpregret: u8,
    mailbox_token: u64,
    legacy_token: u64,
    app_valid: bool,
) -> bool {
    gpregret_requests_bootloader(gpregret)
        || mailbox_token == REQUEST_BOOTLOADER
        || legacy_token == REQUEST_BOOTLOADER
        || !app_valid
}

/// nRF52840 bootloader-layout wrapper.
pub struct NrfBootTarget {
    target: BootTarget,
}

impl NrfBootTarget {
    /// Default nRF52840 layout (32 KiB bootloader, app at `0x0000_9000`).
    pub const fn nrf52840() -> Self {
        Self {
            target: BootTarget::new(NRF_FLASH_BASE, NRF_APP_BASE, NRF_SRAM_TOP),
        }
    }

    pub const fn custom(flash_base: u32, app_base: u32, sram_top: u32) -> Self {
        Self {
            target: BootTarget::new(flash_base, app_base, sram_top),
        }
    }
}

impl NrfBootTarget {
    /// The wrapped [`BootTarget`] (presence/layout queries).
    pub fn boot_target(&self) -> BootTarget {
        self.target
    }
}

/// Perform handsfree BareBoot entry on nRF52840. Never returns.
///
/// Arms GPREGRET + both SRAM cookie slots, then triggers `SCB::sys_reset()`.
pub fn enter_bareboot() -> ! {
    cortex_m::interrupt::disable();
    // SAFETY: GPREGRET is the mapped POWER peripheral register; the byte write
    // is retained across the system reset issued below.
    unsafe {
        core::ptr::write_volatile(NRF_GPREGRET_ADDR as *mut u8, BAREBOOT_GPREGRET_MAGIC);
    }
    // SAFETY: `NRF_MAILBOX_ADDR` / `NRF_LEGACY_COOKIE_ADDR` are the 8-byte
    // aligned SRAM slots at the top of SRAM reserved for the cross-reset
    // BareBoot cookie; the guard record at RAM_END-48 is left untouched.
    unsafe {
        core::ptr::write_volatile(NRF_MAILBOX_ADDR as *mut u64, REQUEST_BOOTLOADER);
        core::ptr::write_volatile(NRF_LEGACY_COOKIE_ADDR as *mut u64, REQUEST_BOOTLOADER);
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

/// Convenience `BootloaderHandoff` adapter wrapping the nRF52840 layout and an
/// optional disarm hook (PWM-safe shutdown runs before the reset).
pub struct NrfBootloaderHandoff {
    disarm: Option<fn()>,
}

impl NrfBootloaderHandoff {
    pub const fn new(disarm: Option<fn()>) -> Self {
        Self { disarm }
    }
}

impl BootloaderHandoff for NrfBootloaderHandoff {
    fn enter_bootloader(&mut self) -> ! {
        if let Some(hook) = self.disarm {
            hook();
        }
        enter_bareboot()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gpregret_magic_decision() {
        assert!(gpregret_requests_bootloader(0xB0));
        assert!(!gpregret_requests_bootloader(0x00));
        assert!(!gpregret_requests_bootloader(0xB1));
        assert!(!gpregret_requests_bootloader(0xFF));
    }

    #[test]
    fn combined_boot_decision_matrix() {
        // Clean boot: no flags, valid app.
        assert!(!should_enter_bootloader(0, 0, 0, true));
        // GPREGRET handoff wins over a valid app.
        assert!(should_enter_bootloader(BAREBOOT_GPREGRET_MAGIC, 0, 0, true));
        // Either SRAM cookie wins.
        assert!(should_enter_bootloader(0, REQUEST_BOOTLOADER, 0, true));
        assert!(should_enter_bootloader(0, 0, REQUEST_BOOTLOADER, true));
        // Invalid app forces recovery regardless of flags.
        assert!(should_enter_bootloader(0, 0, 0, false));
    }

    #[test]
    fn layout_constants_match_universal_contract() {
        assert_eq!(NRF_FLASH_BASE, 0x0000_0000);
        assert_eq!(NRF_APP_BASE, 0x0000_9000);
        assert_eq!(NRF_MAILBOX_ADDR, NRF_SRAM_TOP - 32);
        assert_eq!(NRF_GUARD_ADDR, NRF_SRAM_TOP - 48);
        assert_eq!(NRF_LEGACY_COOKIE_ADDR, 0x2003_FFF8);
        assert_eq!(BAREBOOT_GPREGRET_MAGIC, 0xB0);
    }
}
