//! CH32 bxCAN **target** adapter for the [`barefoc_multibus`] CAN framing
//! core, with hands-free BareBoot entry.
//!
//! [`Ch32CanMultibusTarget`] wraps
//! [`CanMultibusTarget<Ch32CanHw, RegServer<..>>`](barefoc_multibus::can_target::CanMultibusTarget):
//! the portable adapter reassembles the servo-protocol stream from Classic
//! CAN packets (bxCAN is 8-byte only) and dispatches it into the register map.
//! This module supplies the chip glue:
//!
//! - [`Ch32CanHw`] implements [`CanHw`] over the CH32 bxCAN driver in
//!   non-blocking mode (`embedded_can::nb::Can`).
//! - [`Ch32CanMultibusTarget::poll_service`] watches for a reboot request and,
//!   when armed, enters BareBoot preserving the node id with `BUS_TYPE_CAN`.
//!
//! Upstream reference: `bareBoot/ref/ch32-hal/src/can/` (`can.rs`,
//! `frame.rs`), `bareBoot/docs/handsfree-app-updates.md` sections 3, 4.1, 6.

use barefoc_multibus::can_target::{CanHw, CanMultibusTarget, CanServiceOutcome};
use barefoc_multibus::transport::RegServer;
use ch32_hal::can::{Can, CanFrame, Id};
use ch32_hal::mode::NonBlocking;

#[cfg(feature = "bareboot")]
use bareboot_helper::{BootTarget, BUS_TYPE_CAN};

/// Default maximum number of servo-protocol parameters per frame.
pub const DEFAULT_MAX_PARAMS: usize = 128;

/// CH32 bxCAN hardware bridge implementing [`CanHw`].
///
/// Owns a bxCAN instance in [`NonBlocking`] mode. bxCAN is Classic CAN only
/// (8-byte payloads); CAN-FD is not available on these parts.
pub struct Ch32CanHw<'d, T: ch32_hal::can::Instance> {
    can: Can<'d, T, NonBlocking>,
}

impl<'d, T: ch32_hal::can::Instance> Ch32CanHw<'d, T> {
    /// Wrap a non-blocking bxCAN driver.
    pub fn new(can: Can<'d, T, NonBlocking>) -> Self {
        Self { can }
    }

    /// Shared access to the underlying bxCAN driver.
    pub fn can(&self) -> &Can<'d, T, NonBlocking> {
        &self.can
    }

    /// Mutable access to the underlying bxCAN driver.
    pub fn can_mut(&mut self) -> &mut Can<'d, T, NonBlocking> {
        &mut self.can
    }
}

impl<T: ch32_hal::can::Instance> CanHw for Ch32CanHw<'_, T> {
    fn send(&mut self, id: u32, data: &[u8]) -> Result<(), ()> {
        if data.len() > 8 {
            return Err(());
        }
        let frame = CanFrame::new(can_id(id)?, data).ok_or(())?;
        match embedded_can::nb::Can::transmit(&mut self.can, &frame) {
            Ok(_) => Ok(()),
            Err(_) => Err(()),
        }
    }

    fn try_recv(&mut self, id: &mut u32, data: &mut [u8]) -> Result<usize, ()> {
        let frame = self.can.try_recv().map_err(|_| ())?;
        *id = raw_id(frame.id());
        let payload = frame.data();
        if data.len() < payload.len() {
            return Err(());
        }
        data[..payload.len()].copy_from_slice(payload);
        Ok(payload.len())
    }
}

/// Build a standard or extended bxCAN id from a raw 11/29-bit value.
fn can_id(id: u32) -> Result<Id, ()> {
    if id <= 0x7FF {
        ch32_hal::can::StandardId::new(id as u16)
            .map(Id::Standard)
            .ok_or(())
    } else {
        ch32_hal::can::ExtendedId::new(id)
            .map(Id::Extended)
            .ok_or(())
    }
}

/// Extract the raw 11/29-bit id.
fn raw_id(id: &Id) -> u32 {
    match id {
        Id::Standard(id) => id.as_raw() as u32,
        Id::Extended(id) => id.as_raw(),
    }
}

/// CH32 CAN target: portable framing adapter + BareBoot handoff.
pub struct Ch32CanMultibusTarget<
    'd,
    T: ch32_hal::can::Instance,
    C,
    const CAP: usize,
    const MAX_ENTRIES: usize,
    const MAX_PARAMS: usize = DEFAULT_MAX_PARAMS,
> {
    target: CanMultibusTarget<Ch32CanHw<'d, T>, RegServer<C, CAP, MAX_ENTRIES>, MAX_PARAMS>,
    #[cfg(feature = "bareboot")]
    bootloader_target: Option<BootTarget>,
}

impl<
        'd,
        T: ch32_hal::can::Instance,
        C,
        const CAP: usize,
        const MAX_ENTRIES: usize,
        const MAX_PARAMS: usize,
    > Ch32CanMultibusTarget<'d, T, C, CAP, MAX_ENTRIES, MAX_PARAMS>
{
    /// Wrap a non-blocking bxCAN driver and register server as node `node_id`.
    pub fn new(
        can: Can<'d, T, NonBlocking>,
        server: RegServer<C, CAP, MAX_ENTRIES>,
        node_id: u8,
    ) -> Self {
        Self {
            target: CanMultibusTarget::new(Ch32CanHw::new(can), server, node_id),
            #[cfg(feature = "bareboot")]
            bootloader_target: None,
        }
    }

    /// Current node id.
    pub fn node_id(&self) -> u8 {
        self.target.node_id()
    }

    /// Re-assign the node id (CAN filter ids follow).
    pub fn set_node_id(&mut self, node_id: u8) {
        self.target.set_node_id(node_id);
    }

    /// Receive CAN id for this node (`0x100 + (node << 1)`).
    pub fn rx_id(&self) -> u32 {
        self.target.rx_id()
    }

    /// Transmit CAN id for this node (`0x100 + (node << 1) + 1`).
    pub fn tx_id(&self) -> u32 {
        self.target.tx_id()
    }

    /// Borrow the register transport.
    pub fn transport(&self) -> &RegServer<C, CAP, MAX_ENTRIES> {
        self.target.transport()
    }

    /// Mutably borrow the register transport (telemetry publishing).
    pub fn transport_mut(&mut self) -> &mut RegServer<C, CAP, MAX_ENTRIES> {
        self.target.transport_mut()
    }

    /// Borrow the bxCAN hardware bridge.
    pub fn hw(&self) -> &Ch32CanHw<'d, T> {
        self.target.hw()
    }

    /// Mutably borrow the bxCAN hardware bridge.
    pub fn hw_mut(&mut self) -> &mut Ch32CanHw<'d, T> {
        self.target.hw_mut()
    }

    /// Reset the stream parser (e.g. after a bus error or node-id change).
    pub fn reset(&mut self) {
        self.target.reset();
    }

    /// Arm hands-free BareBoot entry for reboot strobes.
    #[cfg(feature = "bareboot")]
    pub fn enable_bootloader(&mut self, target: BootTarget) {
        self.bootloader_target = Some(target);
    }

    /// Disarm hands-free BareBoot entry.
    #[cfg(feature = "bareboot")]
    pub fn disable_bootloader(&mut self) {
        self.bootloader_target = None;
    }

    /// Poll bxCAN once and service the first complete frame.
    ///
    /// On `INST_REBOOT`, or a bootloader-command write to `REG_REBOOT_CMD` /
    /// `REG_CMD_REBOOT_BOOTLOADER`, and with an armed [`BootTarget`], this
    /// enters BareBoot (`BUS_TYPE_CAN`, current node id) and never returns.
    pub fn poll_service(&mut self) -> CanServiceOutcome {
        let outcome = self.target.poll_service();

        #[cfg(feature = "bareboot")]
        if let Some(boot_target) = self.bootloader_target {
            let reboot = matches!(outcome, CanServiceOutcome::RebootRequested)
                || matches!(
                    outcome,
                    CanServiceOutcome::RegisterWrite {
                        applied: Ok(()),
                        ..
                    } if self.reboot_register_strobe()
                );
            if reboot {
                crate::bootloader::enter_bareboot_with_node_id(
                    boot_target,
                    self.target.node_id(),
                    BUS_TYPE_CAN,
                );
            }
        }

        outcome
    }

    /// Whether the register map now holds a bootloader reboot command.
    #[cfg(feature = "bareboot")]
    fn reboot_register_strobe(&self) -> bool {
        use barefoc_core::control_table::{
            CMD_BOOTLOADER_REBOOT, CMD_REBOOT_BOOTLOADER, REG_CMD_REBOOT_BOOTLOADER, REG_REBOOT_CMD,
        };
        let map = self.target.transport().map();
        let mut value = [0u8; 1];
        if map.get(REG_REBOOT_CMD as u16, &mut value).is_ok() && value[0] == CMD_REBOOT_BOOTLOADER {
            return true;
        }
        if map
            .get(REG_CMD_REBOOT_BOOTLOADER as u16, &mut value)
            .is_ok()
            && value[0] == CMD_BOOTLOADER_REBOOT
        {
            return true;
        }
        false
    }
}
