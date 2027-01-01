//! Configurable Wi-Fi UDP and multi-bus passthrough helpers for ESP32-S3 apps.
//!
//! This module is intentionally **configuration-driven**: no SSID, password,
//! IP address, UDP port, or GPIO pin assignment is hardcoded here. Integrating
//! firmware supplies [`WifiPassthroughConfig`] and [`DownstreamBusConfig`]
//! descriptors and binds concrete `esp-hal` I2C/UART peripherals via
//! [`I2cBusPort`] and [`UartBusPort`].
//!
//! Single-wire UART uses **separate `TX` and `RX` pins** tied externally
//! (open-drain TX or diode/resistor tie) with TX-echo discard via
//! [`bareboot_passthrough::verify_and_strip_tx_echo`] — no runtime pin-mux
//! switching is required.
//!
//! # Integrating with `esp-radio` / `embassy-net` and USB CDC-ACM
//!
//! ```ignore
//! use bareboot_passthrough::{PassthroughServer, StatusCode};
//! use barefoc_esp32::passthrough::{
//!     PassthroughBusRouter, PeerTransport, UdpPeerGuard, WifiPassthroughConfig,
//! };
//!
//! // In an async task owning the shared router + peer guard:
//! // 1. Receive a datagram from `embassy_net::udp::UdpSocket` bound to `config.listen_port`
//! //    (or a frame from USB CDC-ACM).
//! // 2. Check `peer_guard.acquire(peer, now_ms, config.watchdog_ms)`:
//! //    if Err(StatusCode::BusBusy), reply with BusBusy without touching buses.
//! // 3. Pass the frame to `server.handle_frame(rx, now_ms, tx)`.
//! // 4. On OP_EXIT / watchdog expiry (`!server.is_active()`), call `peer_guard.release()`.
//! ```

use bareboot_passthrough::{
    bus_kind, BusAccess, BusDescriptor, BusKind, BusMode, HostOtaPort, LocalControlTable,
    StatusCode, BUS_CAP_HOST_OTA, MAX_FRAME_LEN,
};

/// Wi-Fi operating mode configured by the integrating application.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WifiPassthroughMode<'a> {
    /// Host an access point with app-supplied credentials and subnet.
    SoftAp {
        /// Access-point SSID.
        ssid: &'a str,
        /// WPA2 passphrase (empty string for open AP during bench testing).
        password: &'a str,
        /// Static IPv4 address for the ESP32-S3 AP interface.
        ip: [u8; 4],
        /// IPv4 prefix length (e.g. `24` for `/24`).
        prefix_len: u8,
        /// Whether to serve DHCP leases to connecting clients.
        dhcp_enabled: bool,
    },
    /// Join an existing Wi-Fi network as a station.
    Sta {
        /// Target network SSID.
        ssid: &'a str,
        /// Target network passphrase.
        password: &'a str,
    },
}

/// Top-level Wi-Fi UDP passthrough configuration (no hardcoded defaults).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WifiPassthroughConfig<'a> {
    /// AP or station mode configuration.
    pub mode: WifiPassthroughMode<'a>,
    /// UDP port on which the integrating app binds `embassy-net` socket I/O.
    pub listen_port: u16,
    /// Passthrough watchdog timeout in milliseconds.
    pub watchdog_ms: u16,
    /// Maximum accepted UDP datagram length (normally [`MAX_FRAME_LEN`]).
    pub max_datagram_len: usize,
}

impl<'a> WifiPassthroughConfig<'a> {
    /// Construct a new configuration with explicit network and timing settings.
    pub const fn new(
        mode: WifiPassthroughMode<'a>,
        listen_port: u16,
        watchdog_ms: u16,
    ) -> Self {
        Self {
            mode,
            listen_port,
            watchdog_ms,
            max_datagram_len: MAX_FRAME_LEN,
        }
    }

    /// Override the maximum accepted UDP datagram length.
    pub const fn with_max_datagram_len(mut self, max_datagram_len: usize) -> Self {
        self.max_datagram_len = max_datagram_len;
        self
    }
}

/// Configurable downstream bus descriptor with app-supplied GPIO numbers.
///
/// No board-specific pins are assumed by `barefoc-esp32`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DownstreamBusConfig {
    /// I2C controller slot (`bus_id` in `0x00..=0x0F`).
    I2c {
        /// Passthrough bus ID.
        bus_id: u8,
        /// GPIO number for `SDA`.
        sda_pin: u8,
        /// GPIO number for `SCL`.
        scl_pin: u8,
        /// I2C clock frequency in Hz.
        freq_hz: u32,
    },
    /// Full-duplex TTL UART slot (`bus_id` in `0x10..=0x1F`).
    UartFullDuplex {
        /// Passthrough bus ID.
        bus_id: u8,
        /// GPIO number for `TX`.
        tx_pin: u8,
        /// GPIO number for `RX`.
        rx_pin: u8,
        /// Initial baud rate.
        baud: u32,
        /// Per-transaction timeout in milliseconds.
        timeout_ms: u16,
    },
    /// Half-duplex RS-485 transceiver slot (`bus_id` in `0x10..=0x1F`).
    Rs485 {
        /// Passthrough bus ID.
        bus_id: u8,
        /// GPIO number for `TX`.
        tx_pin: u8,
        /// GPIO number for `RX`.
        rx_pin: u8,
        /// GPIO number for transceiver direction enable (`DE` / `!RE`).
        de_pin: u8,
        /// Initial baud rate.
        baud: u32,
        /// DE/RE turnaround guard delay in microseconds.
        turnaround_us: u32,
        /// Per-transaction timeout in milliseconds.
        timeout_ms: u16,
    },
    /// Dual-pin single-wire UART (`TX` + `RX` externally tied, TX-echo discarded).
    UartSingleWire {
        /// Passthrough bus ID.
        bus_id: u8,
        /// GPIO number for open-drain / diode-tied `TX`.
        tx_pin: u8,
        /// GPIO number for `RX` (externally tied to `TX` line).
        rx_pin: u8,
        /// Initial baud rate.
        baud: u32,
        /// Per-transaction timeout in milliseconds.
        timeout_ms: u16,
    },
}

impl DownstreamBusConfig {
    /// Returns the passthrough bus ID assigned to this slot.
    pub const fn bus_id(&self) -> u8 {
        match *self {
            Self::I2c { bus_id, .. }
            | Self::UartFullDuplex { bus_id, .. }
            | Self::Rs485 { bus_id, .. }
            | Self::UartSingleWire { bus_id, .. } => bus_id,
        }
    }

    /// Returns the corresponding [`BusMode`] reported over `BUS_LOCAL`.
    pub const fn mode(&self) -> BusMode {
        match *self {
            Self::I2c { .. } => BusMode::I2c,
            Self::UartFullDuplex { .. } => BusMode::UartFullDuplex,
            Self::Rs485 { .. } => BusMode::Rs485,
            Self::UartSingleWire { .. } => BusMode::UartSingleWire,
        }
    }
}

/// Identifies the upstream peer currently holding an active passthrough session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PeerTransport {
    /// Native USB CDC-ACM host connection.
    UsbCdc,
    /// Remote UDP client (`IPv4`, `port`).
    Udp {
        /// Remote IPv4 address bytes.
        ip: [u8; 4],
        /// Remote UDP source port.
        port: u16,
    },
}

/// Single-owner session guard preventing a second USB or UDP peer from
/// hijacking an active passthrough session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UdpPeerGuard {
    owner: Option<PeerTransport>,
    last_activity_ms: u32,
}

impl UdpPeerGuard {
    /// Create an idle peer guard with no active owner.
    pub const fn new() -> Self {
        Self {
            owner: None,
            last_activity_ms: 0,
        }
    }

    /// Returns the active peer owner, if any.
    pub const fn owner(&self) -> Option<PeerTransport> {
        self.owner
    }

    /// Attempt to acquire or refresh ownership for `peer` at `now_ms`.
    ///
    /// If the previous session exceeded `watchdog_ms`, ownership is cleared and
    /// granted to `peer`. If another peer is actively within the watchdog
    /// window, returns `Err(StatusCode::BusBusy)`.
    pub fn acquire(
        &mut self,
        peer: PeerTransport,
        now_ms: u32,
        watchdog_ms: u16,
    ) -> Result<(), StatusCode> {
        if let Some(current) = self.owner {
            if current != peer {
                let expired =
                    watchdog_ms > 0 && now_ms.wrapping_sub(self.last_activity_ms) >= watchdog_ms as u32;
                if !expired {
                    return Err(StatusCode::BusBusy);
                }
            }
        }
        self.owner = Some(peer);
        self.last_activity_ms = now_ms;
        Ok(())
    }

    /// Release ownership immediately (e.g. on `OP_EXIT` or emergency stop).
    pub fn release(&mut self) {
        self.owner = None;
    }

    /// Clear ownership if `now_ms` has passed `watchdog_ms` since last activity.
    /// Returns `true` if an active owner was expired and cleared.
    pub fn poll_expire(&mut self, now_ms: u32, watchdog_ms: u16) -> bool {
        if self.owner.is_some()
            && watchdog_ms > 0
            && now_ms.wrapping_sub(self.last_activity_ms) >= watchdog_ms as u32
        {
            self.owner = None;
            true
        } else {
            false
        }
    }
}

impl Default for UdpPeerGuard {
    fn default() -> Self {
        Self::new()
    }
}

/// Hardware seam for downstream I2C buses (`0x00..=0x0F`).
pub trait I2cBusPort {
    /// Write `bytes` to `reg` of 7-bit target `node` on `bus`.
    fn write(&mut self, bus: u8, node: u8, reg: u16, bytes: &[u8]) -> Result<(), StatusCode>;
    /// Read `out.len()` bytes from `reg` of 7-bit target `node` on `bus`.
    fn read(&mut self, bus: u8, node: u8, reg: u16, out: &mut [u8]) -> Result<(), StatusCode>;
    /// Dispatch a prebuilt raw packet on `bus`.
    fn send_packet(&mut self, bus: u8, packet: &[u8]) -> Result<(), StatusCode>;
    /// Populate a 128-address I2C scan bitmask for `bus`.
    fn scan(&mut self, bus: u8, mask: &mut [u8; 16]) -> Result<(), StatusCode>;
    /// Write raw bytes without a register pointer prefix.
    fn raw_write(&mut self, bus: u8, node: u8, payload: &[u8]) -> Result<(), StatusCode>;
    /// Read raw bytes without a register pointer prefix.
    fn raw_read(&mut self, bus: u8, node: u8, out: &mut [u8]) -> Result<usize, StatusCode>;
    /// Report the [`BusMode`] for `bus`, or `None` if unpopulated.
    fn mode(&self, bus: u8) -> Option<BusMode> {
        let _ = bus;
        None
    }
    /// Set transaction timeout (ms) for `bus`.
    fn set_timeout_ms(&mut self, bus: u8, timeout_ms: u16) -> Result<(), StatusCode> {
        let _ = (bus, timeout_ms);
        Err(StatusCode::UnsupportedOpcode)
    }
    /// Query transaction timeout (ms) for `bus`.
    fn timeout_ms(&self, bus: u8) -> Option<u16> {
        let _ = bus;
        None
    }
    /// Emit [`BusDescriptor`] entries for all populated I2C buses.
    fn descriptors(&self, _out: &mut [BusDescriptor]) -> usize {
        0
    }
}

/// Hardware seam for downstream UART / RS-485 / dual-pin single-wire buses (`0x10..=0x1F`).
pub trait UartBusPort {
    /// Write `bytes` to `reg` of `node` on `bus`.
    fn write(&mut self, bus: u8, node: u8, reg: u16, bytes: &[u8]) -> Result<(), StatusCode>;
    /// Read `out.len()` bytes from `reg` of `node` on `bus`.
    fn read(&mut self, bus: u8, node: u8, reg: u16, out: &mut [u8]) -> Result<(), StatusCode>;
    /// Dispatch a prebuilt raw packet on `bus`.
    fn send_packet(&mut self, bus: u8, packet: &[u8]) -> Result<(), StatusCode>;
    /// Write raw bytes on `bus` (implementations for single-wire discard TX echo).
    fn raw_write(&mut self, bus: u8, node: u8, payload: &[u8]) -> Result<(), StatusCode>;
    /// Read raw bytes on `bus`.
    fn raw_read(&mut self, bus: u8, node: u8, out: &mut [u8]) -> Result<usize, StatusCode>;
    /// Report the [`BusMode`] for `bus`, or `None` if unpopulated.
    fn mode(&self, bus: u8) -> Option<BusMode>;
    /// Reconfigure baud rate for `bus`.
    fn set_baud(&mut self, bus: u8, baud: u32) -> Result<(), StatusCode>;
    /// Query configured baud rate for `bus`.
    fn baud(&self, bus: u8) -> Option<u32>;
    /// Reconfigure transaction timeout (ms) for `bus`.
    fn set_timeout_ms(&mut self, bus: u8, timeout_ms: u16) -> Result<(), StatusCode>;
    /// Query configured transaction timeout (ms) for `bus`.
    fn timeout_ms(&self, bus: u8) -> Option<u16>;
    /// Emit [`BusDescriptor`] entries for all populated UART/RS-485/single-wire buses.
    fn descriptors(&self, _out: &mut [BusDescriptor]) -> usize {
        0
    }
}

/// Default no-op [`HostOtaPort`] used when an application does not enable host OTA.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct NoHostOta;

impl HostOtaPort for NoHostOta {
    fn ota_max_chunk(&self) -> u16 {
        0
    }
    fn ota_begin(&mut self, _total_size: u32, _crc32: u32, _target_slot: u8) -> Result<(), StatusCode> {
        Err(StatusCode::UnsupportedOpcode)
    }
    fn ota_write(&mut self, _offset: u32, _chunk: &[u8]) -> Result<(), StatusCode> {
        Err(StatusCode::UnsupportedOpcode)
    }
    fn ota_commit(&mut self, _crc32: u32) -> Result<(), StatusCode> {
        Err(StatusCode::UnsupportedOpcode)
    }
    fn ota_reboot(&mut self) -> Result<(), StatusCode> {
        Err(StatusCode::UnsupportedOpcode)
    }
}

/// Multi-bus [`BusAccess`] router for ESP32-S3/P4 passthrough bridges (protocol v2).
///
/// Routes:
/// - `0x00..=0x0F` to [`I2cBusPort`]
/// - `0x10..=0x1F` to [`UartBusPort`]
/// - `0xF0` to [`LocalControlTable`]
/// - `OP_GET_INFO` / `OP_DISCOVER` manifest via [`BusAccess::bus_descriptors`]
/// - `OP_SET_BUS_CONFIG` via [`BusAccess::configure_bus`]
/// - `OP_OTA_*` to optional [`HostOtaPort`]
pub struct PassthroughBusRouter<I, U, O = NoHostOta> {
    i2c: Option<I>,
    uart: Option<U>,
    ota: Option<O>,
    local: LocalControlTable,
    supported_buses: u32,
    firmware_version: u32,
    passthrough_active: bool,
}

impl<I, U> PassthroughBusRouter<I, U, NoHostOta> {
    /// Construct a new router with app-supplied bus ports and identity metadata.
    pub const fn new(
        i2c: Option<I>,
        uart: Option<U>,
        local: LocalControlTable,
        supported_buses: u32,
        firmware_version: u32,
    ) -> Self {
        Self {
            i2c,
            uart,
            ota: None,
            local,
            supported_buses,
            firmware_version,
            passthrough_active: false,
        }
    }
}

impl<I, U, O> PassthroughBusRouter<I, U, O> {
    /// Attach a [`HostOtaPort`] backend and advertise [`BUS_CAP_HOST_OTA`].
    pub fn with_ota<N: HostOtaPort>(self, ota: N) -> PassthroughBusRouter<I, U, N> {
        PassthroughBusRouter {
            i2c: self.i2c,
            uart: self.uart,
            ota: Some(ota),
            local: self.local,
            supported_buses: self.supported_buses | BUS_CAP_HOST_OTA,
            firmware_version: self.firmware_version,
            passthrough_active: self.passthrough_active,
        }
    }

    /// True while passthrough mode is active.
    pub const fn is_passthrough_active(&self) -> bool {
        self.passthrough_active
    }

    /// Borrow the local control table.
    pub const fn local(&self) -> &LocalControlTable {
        &self.local
    }

    /// Mutably borrow the local control table.
    pub fn local_mut(&mut self) -> &mut LocalControlTable {
        &mut self.local
    }
}

impl<I: I2cBusPort, U: UartBusPort, O: HostOtaPort> BusAccess for PassthroughBusRouter<I, U, O> {
    fn supported_buses(&self) -> u32 {
        self.supported_buses
    }

    fn firmware_version(&self) -> u32 {
        self.firmware_version
    }

    fn local_read(&mut self, reg: u16, out: &mut [u8]) -> Result<(), StatusCode> {
        self.local.read(reg, out)
    }

    fn local_write(&mut self, reg: u16, bytes: &[u8]) -> Result<(), StatusCode> {
        self.local.write(reg, bytes)
    }

    fn write(&mut self, bus: u8, node: u8, reg: u16, bytes: &[u8]) -> Result<(), StatusCode> {
        match bus_kind(bus) {
            BusKind::I2c => self
                .i2c
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .write(bus, node, reg, bytes),
            BusKind::Uart => self
                .uart
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .write(bus, node, reg, bytes),
            BusKind::Local => self.local_write(reg, bytes),
            _ => Err(StatusCode::InvalidBus),
        }
    }

    fn read(&mut self, bus: u8, node: u8, reg: u16, out: &mut [u8]) -> Result<(), StatusCode> {
        match bus_kind(bus) {
            BusKind::I2c => self
                .i2c
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .read(bus, node, reg, out),
            BusKind::Uart => self
                .uart
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .read(bus, node, reg, out),
            BusKind::Local => self.local_read(reg, out),
            _ => Err(StatusCode::InvalidBus),
        }
    }

    fn send_packet(&mut self, bus: u8, packet: &[u8]) -> Result<(), StatusCode> {
        match bus_kind(bus) {
            BusKind::I2c => self
                .i2c
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .send_packet(bus, packet),
            BusKind::Uart => self
                .uart
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .send_packet(bus, packet),
            _ => Err(StatusCode::InvalidBus),
        }
    }

    fn scan_i2c(&mut self, bus: u8, mask: &mut [u8; 16]) -> Result<(), StatusCode> {
        if bus_kind(bus) != BusKind::I2c {
            return Err(StatusCode::InvalidBus);
        }
        self.i2c
            .as_mut()
            .ok_or(StatusCode::InvalidBus)?
            .scan(bus, mask)
    }

    fn broadcast_disarm(&mut self) -> Result<(), StatusCode> {
        self.local.set_fc_armed(false);
        Ok(())
    }

    fn all_disarmed(&mut self) -> bool {
        !self.local.fc_armed()
    }

    fn set_passthrough_active(&mut self, active: bool) {
        self.passthrough_active = active;
        self.local.set_mode_state(active);
    }

    fn raw_write(&mut self, bus: u8, node: u8, payload: &[u8]) -> Result<(), StatusCode> {
        match bus_kind(bus) {
            BusKind::I2c => self
                .i2c
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .raw_write(bus, node, payload),
            BusKind::Uart => self
                .uart
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .raw_write(bus, node, payload),
            _ => Err(StatusCode::InvalidBus),
        }
    }

    fn raw_read(&mut self, bus: u8, node: u8, out: &mut [u8]) -> Result<usize, StatusCode> {
        match bus_kind(bus) {
            BusKind::I2c => self
                .i2c
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .raw_read(bus, node, out),
            BusKind::Uart => self
                .uart
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .raw_read(bus, node, out),
            _ => Err(StatusCode::InvalidBus),
        }
    }

    fn bus_mode(&self, bus: u8) -> Option<BusMode> {
        match bus_kind(bus) {
            BusKind::I2c => self.i2c.as_ref()?.mode(bus),
            BusKind::Uart => self.uart.as_ref()?.mode(bus),
            _ => None,
        }
    }

    fn set_bus_baud(&mut self, bus: u8, baud: u32) -> Result<(), StatusCode> {
        match bus_kind(bus) {
            BusKind::Uart => self
                .uart
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .set_baud(bus, baud),
            _ => Err(StatusCode::InvalidBus),
        }
    }

    fn bus_baud(&self, bus: u8) -> Option<u32> {
        match bus_kind(bus) {
            BusKind::Uart => self.uart.as_ref()?.baud(bus),
            _ => None,
        }
    }

    fn set_bus_timeout_ms(&mut self, bus: u8, timeout_ms: u16) -> Result<(), StatusCode> {
        match bus_kind(bus) {
            BusKind::I2c => self
                .i2c
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .set_timeout_ms(bus, timeout_ms),
            BusKind::Uart => self
                .uart
                .as_mut()
                .ok_or(StatusCode::InvalidBus)?
                .set_timeout_ms(bus, timeout_ms),
            _ => Err(StatusCode::InvalidBus),
        }
    }

    fn bus_timeout_ms(&self, bus: u8) -> Option<u16> {
        match bus_kind(bus) {
            BusKind::I2c => self.i2c.as_ref()?.timeout_ms(bus),
            BusKind::Uart => self.uart.as_ref()?.timeout_ms(bus),
            _ => None,
        }
    }

    fn bus_descriptors(&self, out: &mut [BusDescriptor]) -> usize {
        let mut count = 0usize;
        if let Some(i2c) = self.i2c.as_ref() {
            count += i2c.descriptors(&mut out[count..]);
        }
        if let Some(uart) = self.uart.as_ref() {
            count += uart.descriptors(&mut out[count..]);
        }
        count
    }

    fn configure_bus(&mut self, bus: u8, baud: u32, timeout_ms: u16) -> Result<(), StatusCode> {
        match bus_kind(bus) {
            BusKind::I2c => {
                let i2c = self.i2c.as_mut().ok_or(StatusCode::InvalidBus)?;
                i2c.set_timeout_ms(bus, timeout_ms)
            }
            BusKind::Uart => {
                let uart = self.uart.as_mut().ok_or(StatusCode::InvalidBus)?;
                if baud > 0 {
                    uart.set_baud(bus, baud)?;
                }
                if timeout_ms > 0 {
                    uart.set_timeout_ms(bus, timeout_ms)?;
                }
                Ok(())
            }
            _ => Err(StatusCode::InvalidBus),
        }
    }

    fn ota_max_chunk(&self) -> u16 {
        self.ota.as_ref().map(HostOtaPort::ota_max_chunk).unwrap_or(0)
    }

    fn ota_begin(
        &mut self,
        total_size: u32,
        crc32: u32,
        target_slot: u8,
    ) -> Result<(), StatusCode> {
        self.ota
            .as_mut()
            .ok_or(StatusCode::UnsupportedOpcode)?
            .ota_begin(total_size, crc32, target_slot)
    }

    fn ota_write(&mut self, offset: u32, chunk: &[u8]) -> Result<(), StatusCode> {
        self.ota
            .as_mut()
            .ok_or(StatusCode::UnsupportedOpcode)?
            .ota_write(offset, chunk)
    }

    fn ota_commit(&mut self, crc32: u32) -> Result<(), StatusCode> {
        self.ota
            .as_mut()
            .ok_or(StatusCode::UnsupportedOpcode)?
            .ota_commit(crc32)
    }

    fn ota_reboot(&mut self) -> Result<(), StatusCode> {
        self.ota
            .as_mut()
            .ok_or(StatusCode::UnsupportedOpcode)?
            .ota_reboot()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bareboot_passthrough::{verify_and_strip_tx_echo, BUS_CAP_I2C, BUS_CAP_LOCAL, BUS_CAP_UART};

    struct MockI2c {
        last_bus: u8,
        timeout_ms: u16,
    }

    impl I2cBusPort for MockI2c {
        fn write(&mut self, bus: u8, _node: u8, _reg: u16, _bytes: &[u8]) -> Result<(), StatusCode> {
            self.last_bus = bus;
            Ok(())
        }
        fn read(&mut self, bus: u8, _node: u8, _reg: u16, out: &mut [u8]) -> Result<(), StatusCode> {
            self.last_bus = bus;
            out.fill(0x11);
            Ok(())
        }
        fn send_packet(&mut self, bus: u8, _packet: &[u8]) -> Result<(), StatusCode> {
            self.last_bus = bus;
            Ok(())
        }
        fn scan(&mut self, bus: u8, mask: &mut [u8; 16]) -> Result<(), StatusCode> {
            self.last_bus = bus;
            mask[4] = 0x01; // 0x20
            Ok(())
        }
        fn raw_write(&mut self, bus: u8, _node: u8, _payload: &[u8]) -> Result<(), StatusCode> {
            self.last_bus = bus;
            Ok(())
        }
        fn raw_read(&mut self, bus: u8, _node: u8, out: &mut [u8]) -> Result<usize, StatusCode> {
            self.last_bus = bus;
            out[0] = 0xA5;
            Ok(1)
        }
        fn mode(&self, bus: u8) -> Option<BusMode> {
            (bus == 0x00).then_some(BusMode::I2c)
        }
        fn set_timeout_ms(&mut self, _bus: u8, timeout_ms: u16) -> Result<(), StatusCode> {
            self.timeout_ms = timeout_ms;
            Ok(())
        }
        fn timeout_ms(&self, _bus: u8) -> Option<u16> {
            Some(self.timeout_ms)
        }
        fn descriptors(&self, out: &mut [BusDescriptor]) -> usize {
            out[0] = BusDescriptor {
                bus_id: 0x00,
                mode: BusMode::I2c,
                default_baud: 400_000,
                flags: 0,
            };
            1
        }
    }

    struct MockUart {
        baud: [u32; 3],
        timeout_ms: [u16; 3],
        last_bus: u8,
        last_rx: [u8; 8],
        last_rx_len: usize,
    }

    impl UartBusPort for MockUart {
        fn write(&mut self, bus: u8, _node: u8, _reg: u16, _bytes: &[u8]) -> Result<(), StatusCode> {
            self.last_bus = bus;
            Ok(())
        }
        fn read(&mut self, bus: u8, _node: u8, _reg: u16, out: &mut [u8]) -> Result<(), StatusCode> {
            self.last_bus = bus;
            out.fill(0x22);
            Ok(())
        }
        fn send_packet(&mut self, bus: u8, _packet: &[u8]) -> Result<(), StatusCode> {
            self.last_bus = bus;
            Ok(())
        }
        fn raw_write(&mut self, bus: u8, _node: u8, payload: &[u8]) -> Result<(), StatusCode> {
            self.last_bus = bus;
            if bus == 0x12 {
                // Simulate externally tied TX+RX single-wire loopback + 2-byte reply.
                let mut wire = [0u8; 16];
                let n = payload.len().min(8);
                wire[..n].copy_from_slice(&payload[..n]);
                wire[n..n + 2].copy_from_slice(&[0xCA, 0xFE]);
                let clean = verify_and_strip_tx_echo(&payload[..n], &wire[..n + 2])
                    .map_err(|_| StatusCode::ExecutionFault)?;
                self.last_rx[..clean.len()].copy_from_slice(clean);
                self.last_rx_len = clean.len();
            }
            Ok(())
        }
        fn raw_read(&mut self, bus: u8, _node: u8, out: &mut [u8]) -> Result<usize, StatusCode> {
            self.last_bus = bus;
            let n = out.len().min(self.last_rx_len);
            out[..n].copy_from_slice(&self.last_rx[..n]);
            Ok(n)
        }
        fn mode(&self, bus: u8) -> Option<BusMode> {
            match bus {
                0x10 => Some(BusMode::UartFullDuplex),
                0x11 => Some(BusMode::Rs485),
                0x12 => Some(BusMode::UartSingleWire),
                _ => None,
            }
        }
        fn set_baud(&mut self, bus: u8, baud: u32) -> Result<(), StatusCode> {
            let idx = bus.checked_sub(0x10).ok_or(StatusCode::InvalidBus)? as usize;
            *self.baud.get_mut(idx).ok_or(StatusCode::InvalidBus)? = baud;
            Ok(())
        }
        fn baud(&self, bus: u8) -> Option<u32> {
            let idx = (bus.checked_sub(0x10))? as usize;
            self.baud.get(idx).copied()
        }
        fn set_timeout_ms(&mut self, bus: u8, timeout_ms: u16) -> Result<(), StatusCode> {
            let idx = bus.checked_sub(0x10).ok_or(StatusCode::InvalidBus)? as usize;
            *self.timeout_ms.get_mut(idx).ok_or(StatusCode::InvalidBus)? = timeout_ms;
            Ok(())
        }
        fn timeout_ms(&self, bus: u8) -> Option<u16> {
            let idx = (bus.checked_sub(0x10))? as usize;
            self.timeout_ms.get(idx).copied()
        }
        fn descriptors(&self, out: &mut [BusDescriptor]) -> usize {
            out[0] = BusDescriptor {
                bus_id: 0x10,
                mode: BusMode::UartFullDuplex,
                default_baud: self.baud[0],
                flags: 0,
            };
            out[1] = BusDescriptor {
                bus_id: 0x11,
                mode: BusMode::Rs485,
                default_baud: self.baud[1],
                flags: 0,
            };
            out[2] = BusDescriptor {
                bus_id: 0x12,
                mode: BusMode::UartSingleWire,
                default_baud: self.baud[2],
                flags: 0,
            };
            3
        }
    }

    struct MockOta {
        begun: Option<(u32, u32, u8)>,
        written: usize,
        committed: bool,
        rebooted: bool,
    }

    impl HostOtaPort for MockOta {
        fn ota_max_chunk(&self) -> u16 {
            480
        }
        fn ota_begin(&mut self, total: u32, crc: u32, slot: u8) -> Result<(), StatusCode> {
            self.begun = Some((total, crc, slot));
            Ok(())
        }
        fn ota_write(&mut self, _offset: u32, chunk: &[u8]) -> Result<(), StatusCode> {
            self.written += chunk.len();
            Ok(())
        }
        fn ota_commit(&mut self, _crc: u32) -> Result<(), StatusCode> {
            self.committed = true;
            Ok(())
        }
        fn ota_reboot(&mut self) -> Result<(), StatusCode> {
            self.rebooted = true;
            Ok(())
        }
    }

    #[test]
    fn peer_guard_rejects_second_peer_until_release_or_expiry() {
        let mut guard = UdpPeerGuard::new();
        let udp_a = PeerTransport::Udp {
            ip: [192, 168, 4, 2],
            port: 50000,
        };
        let udp_b = PeerTransport::Udp {
            ip: [192, 168, 4, 3],
            port: 50001,
        };
        assert_eq!(guard.acquire(udp_a, 100, 500), Ok(()));
        assert_eq!(guard.acquire(udp_b, 200, 500), Err(StatusCode::BusBusy));
        assert_eq!(guard.acquire(PeerTransport::UsbCdc, 300, 500), Err(StatusCode::BusBusy));
        // Refresh by owner extends window.
        assert_eq!(guard.acquire(udp_a, 400, 500), Ok(()));
        assert_eq!(guard.acquire(udp_b, 899, 500), Err(StatusCode::BusBusy));
        // Expiry clears ownership and grants to the new peer.
        assert_eq!(guard.acquire(udp_b, 900, 500), Ok(()));
        assert_eq!(guard.owner(), Some(udp_b));
        guard.release();
        assert_eq!(guard.owner(), None);
        assert_eq!(guard.acquire(PeerTransport::UsbCdc, 910, 500), Ok(()));
    }

    #[test]
    fn router_dispatches_v2_manifest_config_single_wire_and_ota() {
        let i2c = MockI2c {
            last_bus: 0xFF,
            timeout_ms: 50,
        };
        let uart = MockUart {
            baud: [250_000, 1_000_000, 1_000_000],
            timeout_ms: [40, 40, 40],
            last_bus: 0xFF,
            last_rx: [0; 8],
            last_rx_len: 0,
        };
        let ota = MockOta {
            begun: None,
            written: 0,
            committed: false,
            rebooted: false,
        };
        let local = LocalControlTable::new(0x0001_0203, BUS_CAP_I2C | BUS_CAP_UART | BUS_CAP_LOCAL);
        let mut router = PassthroughBusRouter::new(
            Some(i2c),
            Some(uart),
            local,
            BUS_CAP_I2C | BUS_CAP_UART | BUS_CAP_LOCAL,
            0x0001_0203,
        )
        .with_ota(ota);

        assert_ne!(router.supported_buses() & BUS_CAP_HOST_OTA, 0);
        assert_eq!(router.ota_max_chunk(), 480);

        let mut descs = [BusDescriptor {
            bus_id: 0,
            mode: BusMode::I2c,
            default_baud: 0,
            flags: 0,
        }; 8];
        let count = router.bus_descriptors(&mut descs);
        assert_eq!(count, 4);
        assert_eq!((descs[0].bus_id, descs[0].mode), (0x00, BusMode::I2c));
        assert_eq!((descs[1].bus_id, descs[1].mode), (0x10, BusMode::UartFullDuplex));
        assert_eq!((descs[2].bus_id, descs[2].mode), (0x11, BusMode::Rs485));
        assert_eq!((descs[3].bus_id, descs[3].mode), (0x12, BusMode::UartSingleWire));

        // Configure UART0 atomically via v2 configure_bus.
        router.configure_bus(0x10, 921_600, 120).unwrap();
        assert_eq!(router.bus_baud(0x10), Some(921_600));
        assert_eq!(router.bus_timeout_ms(0x10), Some(120));

        // Single-wire raw write strips echoed TX prefix and keeps response bytes.
        router.raw_write(0x12, 1, &[0xAA, 0xBB]).unwrap();
        let mut rx = [0u8; 4];
        let n = router.raw_read(0x12, 1, &mut rx).unwrap();
        assert_eq!(&rx[..n], &[0xCA, 0xFE]);

        // Host OTA delegation.
        router.ota_begin(64, 0x1234_5678, 1).unwrap();
        router.ota_write(0, &[0x55; 16]).unwrap();
        router.ota_commit(0x1234_5678).unwrap();
        router.ota_reboot().unwrap();
    }
}
