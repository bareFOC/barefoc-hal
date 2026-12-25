//! STM32G4 BareBoot hands-free bootloader handoff driver.
//!
//! Mirrors the STM32H5 driver: the family-specific part is only the driver
//! name, while the reset/mailbox sequence lives in the shared
//! [`crate::bootloader`] helpers.

use bareboot_helper::BootloaderHandoff;
use crate::bootloader::{default_target, enter_bareboot};

/// STM32G4 bootloader hand-off driver implementing [`BootloaderHandoff`].
pub struct Stm32G4Bootloader {
    disarm_hook: Option<fn()>,
}

impl Default for Stm32G4Bootloader {
    fn default() -> Self {
        Self { disarm_hook: None }
    }
}

impl Stm32G4Bootloader {
    pub const fn new() -> Self {
        Self { disarm_hook: None }
    }

    pub fn with_disarm_hook(disarm_hook: fn()) -> Self {
        Self {
            disarm_hook: Some(disarm_hook),
        }
    }
}

impl BootloaderHandoff for Stm32G4Bootloader {
    fn enter_bootloader(&mut self) -> ! {
        if let Some(hook) = self.disarm_hook {
            hook();
        }
        enter_bareboot(default_target())
    }

    fn enter_bootloader_checked(&mut self) -> Result<(), bareboot_helper::NotPresent> {
        if let Some(hook) = self.disarm_hook {
            hook();
        }
        crate::bootloader::request_bootloader_checked(default_target())
            .map_err(|_| bareboot_helper::NotPresent)
    }

    fn set_active_bus(&mut self, bus_type: u8, node_id: u8) {
        crate::bootloader::set_active_bus_type(bus_type);
        crate::bootloader::set_active_dynamic_node_id(node_id);
    }
}
