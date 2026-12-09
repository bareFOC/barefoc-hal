//! STM32 FDCAN **target** adapter for the [`barefoc_multibus`] CAN framing
//! core, with hands-free BareBoot entry.
//!
//! [`Stm32CanMultibusTarget`] wraps
//! [`CanMultibusTarget<Stm32FdcanHw, RegServer<..>>`](barefoc_multibus::can_target::CanMultibusTarget):
//! the portable adapter (in `barefoc-comms/barefoc-multibus/src/can_target.rs`)
//! reassembles the servo-protocol byte stream from Classic CAN (8-byte) or
//! CAN-FD (64-byte) packets and dispatches it into the same register map used
//! by the I2C / I3C / SPI targets. This module only supplies the chip glue:
//!
//! - [`Stm32FdcanHw`] implements [`CanHw`] over the embassy FDCAN driver
//!   (`embassy_stm32::can::Can`), bridging its async `read`/`write` API to the
//!   non-blocking synchronous trait by polling each future exactly once.
//! - [`Stm32CanMultibusTarget::poll_service`] additionally watches for a
//!   reboot request (`INST_REBOOT`, or a `0xF0` write to `REG_REBOOT_CMD` /
//!   `0x01` to `REG_CMD_REBOOT_BOOTLOADER`) and, when a [`BootTarget`] has been
//!   armed with [`Stm32CanMultibusTarget::enable_bootloader`], hands off to
//!   BareBoot with `BUS_TYPE_CAN` and the current node id preserved.
//!
//! Upstream references:
//! `bareBoot/docs/handsfree-app-updates.md` (sections 3, 4.1, 6),
//! `source/Arduino-FOC/src/communication/...` (servo protocol framing; the
//! portable adapter is the single source of truth), and
//! `ref/embassy/embassy-stm32/src/can/fdcan.rs` (FDCAN driver).

use barefoc_multibus::can_target::{CanHw, CanMultibusTarget, CanServiceOutcome};
use barefoc_multibus::transport::RegServer;
use embassy_stm32::can::frame::{Envelope, FdEnvelope, FdFrame};
use embassy_stm32::can::{Can, Frame};

#[cfg(feature = "bareboot")]
use bareboot_helper::{BootTarget, BUS_TYPE_CAN};

/// Default maximum number of servo-protocol parameters per frame.
pub const DEFAULT_MAX_PARAMS: usize = 128;

/// STM32 FDCAN hardware bridge implementing [`CanHw`].
///
/// Owns an already-configured embassy FDCAN instance. In Classic mode it
/// exchanges 8-byte `Frame`s; with [`Stm32FdcanHw::set_fd`] enabled it uses
/// 64-byte `FdFrame`s (CAN-FD with bit-rate switching).
pub struct Stm32FdcanHw<'d> {
    can: Can<'d>,
    fd: bool,
}

impl<'d> Stm32FdcanHw<'d> {
    /// Wrap a Classic-CAN FDCAN driver.
    pub fn new(can: Can<'d>) -> Self {
        Self { can, fd: false }
    }

    /// Wrap an FDCAN driver and select CAN-FD frames.
    pub fn new_fd(can: Can<'d>) -> Self {
        Self { can, fd: true }
    }

    /// Select CAN-FD (64-byte) or Classic (8-byte) frames.
    pub fn set_fd(&mut self, enabled: bool) {
        self.fd = enabled;
    }

    /// Whether CAN-FD frames are enabled.
    pub fn is_fd(&self) -> bool {
        self.fd
    }

    /// Shared access to the underlying embassy driver (filters, properties).
    pub fn can(&self) -> &Can<'d> {
        &self.can
    }

    /// Mutable access to the underlying embassy driver.
    pub fn can_mut(&mut self) -> &mut Can<'d> {
        &mut self.can
    }

    fn send_frame(&mut self, id: u32, data: &[u8]) -> Result<(), ()> {
        if self.fd {
            let frame = if id <= 0x7FF {
                FdFrame::new_standard(id as u16, data)
            } else {
                FdFrame::new_extended(id, data)
            }
            .map_err(|_| ())?;
            match poll_once(self.can.write_fd(&frame)) {
                Some(_) => Ok(()),
                None => Err(()),
            }
        } else {
            let frame = if id <= 0x7FF {
                Frame::new_standard(id as u16, data)
            } else {
                Frame::new_extended(id, data)
            }
            .map_err(|_| ())?;
            match poll_once(self.can.write(&frame)) {
                Some(_) => Ok(()),
                None => Err(()),
            }
        }
    }

    fn recv_frame(&mut self, id: &mut u32, data: &mut [u8]) -> Result<usize, ()> {
        if self.fd {
            let envelope: FdEnvelope = match poll_once(self.can.read_fd()) {
                Some(Ok(envelope)) => envelope,
                _ => return Err(()),
            };
            copy_out_fd(&envelope.frame, id, data)
        } else {
            let envelope: Envelope = match poll_once(self.can.read()) {
                Some(Ok(envelope)) => envelope,
                _ => return Err(()),
            };
            copy_out(&envelope.frame, id, data)
        }
    }
}

impl CanHw for Stm32FdcanHw<'_> {
    fn send(&mut self, id: u32, data: &[u8]) -> Result<(), ()> {
        self.send_frame(id, data)
    }

    fn try_recv(&mut self, id: &mut u32, data: &mut [u8]) -> Result<usize, ()> {
        self.recv_frame(id, data)
    }
}

/// Copy a classic frame's id/payload into the [`CanHw`] buffers.
fn copy_out(frame: &Frame, id: &mut u32, data: &mut [u8]) -> Result<usize, ()> {
    *id = raw_id(frame.id());
    let payload = frame.data();
    if data.len() < payload.len() {
        return Err(());
    }
    data[..payload.len()].copy_from_slice(payload);
    Ok(payload.len())
}

/// Copy an FD frame's id/payload into the [`CanHw`] buffers.
fn copy_out_fd(frame: &FdFrame, id: &mut u32, data: &mut [u8]) -> Result<usize, ()> {
    *id = raw_id(frame.id());
    let payload = frame.data();
    if data.len() < payload.len() {
        return Err(());
    }
    data[..payload.len()].copy_from_slice(payload);
    Ok(payload.len())
}

/// Extract the raw 11/29-bit id from an embedded-can id.
fn raw_id(id: &embedded_can::Id) -> u32 {
    match id {
        embedded_can::Id::Standard(id) => id.as_raw() as u32,
        embedded_can::Id::Extended(id) => id.as_raw(),
    }
}

/// STM32 CAN/CAN-FD target: portable framing adapter + BareBoot handoff.
///
/// Construct with [`Stm32CanMultibusTarget::new`] (Classic) or
/// [`Stm32CanMultibusTarget::new_fd`] (CAN-FD), then arm bootloader entry with
/// [`Stm32CanMultibusTarget::enable_bootloader`]. The application drives
/// [`Stm32CanMultibusTarget::poll_service`] from its duty loop (or an
/// interrupt-backed task) and interleaves telemetry publishes through
/// [`Stm32CanMultibusTarget::transport_mut`].
pub struct Stm32CanMultibusTarget<
    'd,
    C,
    const CAP: usize,
    const MAX_ENTRIES: usize,
    const MAX_PARAMS: usize = DEFAULT_MAX_PARAMS,
> {
    target: CanMultibusTarget<Stm32FdcanHw<'d>, RegServer<C, CAP, MAX_ENTRIES>, MAX_PARAMS>,
    #[cfg(feature = "bareboot")]
    bootloader_target: Option<BootTarget>,
}

impl<'d, C, const CAP: usize, const MAX_ENTRIES: usize, const MAX_PARAMS: usize>
    Stm32CanMultibusTarget<'d, C, CAP, MAX_ENTRIES, MAX_PARAMS>
{
    /// Wrap an FDCAN driver and register server as node `node_id` (Classic).
    pub fn new(can: Can<'d>, server: RegServer<C, CAP, MAX_ENTRIES>, node_id: u8) -> Self {
        Self::from_hw(Stm32FdcanHw::new(can), server, node_id)
    }

    /// Wrap an FDCAN driver and register server as node `node_id` (CAN-FD).
    pub fn new_fd(can: Can<'d>, server: RegServer<C, CAP, MAX_ENTRIES>, node_id: u8) -> Self {
        Self::from_hw(Stm32FdcanHw::new_fd(can), server, node_id)
    }

    /// Wrap an already-built hardware bridge.
    pub fn from_hw(
        hw: Stm32FdcanHw<'d>,
        server: RegServer<C, CAP, MAX_ENTRIES>,
        node_id: u8,
    ) -> Self {
        let fd = hw.is_fd();
        let mut target = CanMultibusTarget::new(hw, server, node_id);
        target.set_fd(fd);
        Self {
            target,
            #[cfg(feature = "bareboot")]
            bootloader_target: None,
        }
    }

    /// Select CAN-FD (64-byte) or Classic (8-byte) framing on both the hardware
    /// bridge and the multibus segmenter.
    pub fn set_fd(&mut self, enabled: bool) {
        self.target.hw_mut().set_fd(enabled);
        self.target.set_fd(enabled);
    }

    /// Whether CAN-FD framing is enabled.
    pub fn is_fd(&self) -> bool {
        self.target.hw().is_fd()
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

    /// Borrow the FDCAN hardware bridge.
    pub fn hw(&self) -> &Stm32FdcanHw<'d> {
        self.target.hw()
    }

    /// Mutably borrow the FDCAN hardware bridge.
    pub fn hw_mut(&mut self) -> &mut Stm32FdcanHw<'d> {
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

    /// Poll the CAN hardware once and service the first complete frame.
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

/// Poll `future` exactly once with a no-op waker.
///
/// The embassy CAN read/write futures only register a waker and inspect
/// hardware state on first poll, so dropping a `Pending` future is safe;
/// returning `None` maps to the non-blocking [`CanHw`] `Err(())` contract.
fn poll_once<F: core::future::Future>(future: F) -> Option<F::Output> {
    use core::task::{Context, Poll};

    let mut future = core::pin::pin!(future);
    let waker = noop_waker();
    let mut cx = Context::from_waker(&waker);
    match future.as_mut().poll(&mut cx) {
        Poll::Ready(value) => Some(value),
        Poll::Pending => None,
    }
}

/// Build a no-op waker without allocating.
fn noop_waker() -> core::task::Waker {
    use core::task::{RawWaker, Waker};

    // SAFETY: every vtable entry ignores its data pointer (always null), so no
    // pointer is ever dereferenced and no resources need releasing.
    unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &NOOP_WAKER_VTABLE)) }
}

static NOOP_WAKER_VTABLE: core::task::RawWakerVTable =
    core::task::RawWakerVTable::new(noop_clone, noop, noop, noop);

unsafe fn noop_clone(_: *const ()) -> core::task::RawWaker {
    // SAFETY: the data pointer is null by construction and never dereferenced.
    core::task::RawWaker::new(core::ptr::null(), &NOOP_WAKER_VTABLE)
}

unsafe fn noop(_: *const ()) {}
