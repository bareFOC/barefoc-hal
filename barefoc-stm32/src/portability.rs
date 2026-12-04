//! Hardware-agnostic `MultiBusTarget` implementations for the STM32H5 bus
//! target adapters.
//!
//! Maps each target's native `ServiceOutcome` onto the canonical
//! [`barefoc_multibus::BusServiceOutcome`] so `bareFOC` comms runners can poll
//! I2C, I3C and SPI targets through one trait. The `ControlTable` argument is
//! the runner's shared mirror: the concrete target owns a `RegServer` whose
//! handler context keeps it in sync (design D4), so `poll_service` only needs
//! to drive the bus and report the outcome.
//!
//! Contract source: `openspec/changes/hal-portability-traits` (Requirement:
//! Hardware-Agnostic `MultiBusTarget` Trait).

use barefoc_core::boot::BootTarget;
use barefoc_core::ControlTable;
use barefoc_multibus::{BusServiceOutcome, MultiBusTarget};

use crate::bus_target_i2c::{Stm32I2cTarget, ServiceOutcome as I2cOutcome};
use crate::bus_target_i3c::{Stm32I3cTarget, ServiceOutcome as I3cOutcome};
use crate::bus_target_spi::{Stm32SpiTarget, ServiceOutcome as SpiOutcome};

// H5 runner wiring uses I2C2 and SPI2 as the host target instances; the I3C
// target is hard-wired to I3C2. Using the concrete instance here keeps the
// `MultiBusTarget` impl's type parameters constrained by `Self`.
type HostI2c = embassy_stm32::peripherals::I2C2;
type HostSpi = embassy_stm32::peripherals::SPI2;

impl<C, const CAP: usize, const MAX_ENTRIES: usize> MultiBusTarget
    for Stm32I2cTarget<'_, C, CAP, MAX_ENTRIES>
{
    fn poll_service(&mut self, _table: &mut ControlTable) -> BusServiceOutcome {
        match self.service_once::<HostI2c>() {
            Ok(I2cOutcome::Idle) => BusServiceOutcome::Idle,
            Ok(I2cOutcome::WritePhase { bytes }) => BusServiceOutcome::WritePhase { bytes },
            Ok(I2cOutcome::WriteRejected { bytes, .. }) => BusServiceOutcome::WriteRejected { bytes },
            Ok(I2cOutcome::ReadPhase { requested, delivered }) => BusServiceOutcome::ReadPhase {
                requested,
                delivered,
            },
            Err(_) => BusServiceOutcome::Error,
        }
    }

    fn enable_bootloader(&mut self, target: BootTarget) {
        Stm32I2cTarget::enable_bootloader(self, target);
    }

    fn disable_bootloader(&mut self) {
        Stm32I2cTarget::disable_bootloader(self);
    }
}

impl<C, const CAP: usize, const MAX_ENTRIES: usize> MultiBusTarget
    for Stm32I3cTarget<'_, C, CAP, MAX_ENTRIES>
{
    fn poll_service(&mut self, _table: &mut ControlTable) -> BusServiceOutcome {
        match self.service_once() {
            Ok(I3cOutcome::Idle) => BusServiceOutcome::Idle,
            Ok(I3cOutcome::WritePhase { bytes }) => BusServiceOutcome::WritePhase { bytes },
            Ok(I3cOutcome::WriteRejected { bytes, .. }) => BusServiceOutcome::WriteRejected { bytes },
            Ok(I3cOutcome::ReadPhase { requested, delivered }) => BusServiceOutcome::ReadPhase {
                requested,
                delivered,
            },
            Err(_) => BusServiceOutcome::Error,
        }
    }

    fn enable_bootloader(&mut self, target: BootTarget) {
        Stm32I3cTarget::enable_bootloader(self, target);
    }
}

impl<C, const CAP: usize, const MAX_ENTRIES: usize> MultiBusTarget
    for Stm32SpiTarget<'_, C, CAP, MAX_ENTRIES>
{
    fn poll_service(&mut self, _table: &mut ControlTable) -> BusServiceOutcome {
        match self.service_once::<HostSpi>() {
            Ok(SpiOutcome::Idle) => BusServiceOutcome::Idle,
            Ok(SpiOutcome::WriteFrame { bytes, applied }) => {
                if applied.is_ok() {
                    BusServiceOutcome::WritePhase { bytes }
                } else {
                    BusServiceOutcome::WriteRejected { bytes }
                }
            }
            Ok(SpiOutcome::ReadFrame { clocked, served }) => BusServiceOutcome::ReadPhase {
                requested: clocked,
                delivered: served,
            },
            Err(_) => BusServiceOutcome::Error,
        }
    }

    fn enable_bootloader(&mut self, _target: BootTarget) {
        // SPI target has no bootloader strobe hook.
    }
}
