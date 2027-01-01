//! STM32H5 UART Multibus **target** adapter (uart-multibus-transport task 3.2).
//!
//! App-side counterpart of the bootloader's `UartMultibusTransport`
//! (`bareboot-framing`): the same shared envelope parser
//! (`bare_commons::multibus_wire::EnvelopeParser`) and channel-0 payload
//! codecs, with channel-0 discovery/baud handling at transport level and
//! the `barefoc-multibus` [`RegServer`] served over envelope channel 2 on
//! the split two-wire profile (DOWN = PB7/USART1 RX, UP = PB6/USART1 TX
//! GPIO-switched floating/open-drain/push-pull, mirroring
//! [`crate::bus_target_uart`] register setup).
//!
//! # Either/or linking on STM32H503 (design D-F)
//!
//! The STM32H503 app image fills its 90,112 B slot (89,876 B measured), so
//! this target is **feature-selected per board profile** (`uart-multibus`)
//! and must never be co-linked with `bus_target_i2c` (`multibus`) on
//! STM32H503 — enforced by a `compile_error!` in `lib.rs` until the
//! FishyServo flash trims land.
//!
//! # Channel-2 register semantics (datagram form of the pointer idiom)
//!
//! The envelope is a request/response datagram, unlike I2C phases:
//! - payload of exactly 2 bytes = pointer latch + read request: the server
//!   replies with one channel-2 envelope containing up to
//!   [`READ_WINDOW`] bytes from the latched pointer (the I2C read-prefill
//!   policy), or a single `0xFF` byte when the latch was rejected.
//! - longer payload = write phase via `TargetTransport::on_write`; the
//!   reply is one channel-2 byte: `0` applied, `1` rejected.
//!
//! # Mailbox adoption
//!
//! [`Stm32UartMultibusTarget::new_with_mailbox`] adopts `(addr, baud)` from
//! a CRC-valid `BUS_TYPE_UART_MULTIBUS` handoff (consumed by the caller via
//! `crate::bootloader::read_soft_reset_mailbox` + clear), falling back to
//! the slot address / 115200 defaults. The bootloader clears the mailbox
//! on POR/watchdog entry, so adoption across a plain app reset is also
//! CRC-gated.
//!
//! References: `reports/uart_multibus_transport_assessment.md` sections
//! 3-4, `openspec/changes/uart-multibus-transport/{design.md,specs/multibus-bus-target/spec.md}`.

#[cfg(feature = "bareboot")]
use bareboot_helper::BootTarget;
use bare_commons::multibus_wire::{
    control as mc, ctrl, ctrl_dir, EnvelopeEvent, EnvelopeParser, CHANNEL_APP, CHANNEL_CONTROL,
    CTRL_ALERT_PENDING,
};
use barefoc_multibus::transport::{RegServer, TargetTransport};
use embassy_stm32::pac;

/// Prefetch window for a channel-2 read-request reply (matches the I2C
/// target adapter's read-prefill policy).
pub const READ_WINDOW: usize = 32;

/// One serviced UART Multibus event.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MultibusServiceOutcome {
    /// No complete envelope for this node in this poll.
    Idle,
    /// A channel-1 (bootloader) envelope was ignored: the app is
    /// envelope-only and never surfaces bareBoot payloads.
    Ignored { bytes: usize },
    /// A channel-0 control frame for this node was handled at transport
    /// level (discovery handled internally; any reply already sent).
    ControlHandled,
    /// A channel-2 write phase was applied/rejected by the register server.
    RegisterWrite {
        bytes: usize,
        applied: Result<(), barefoc_multibus::table::Error>,
    },
    /// A channel-2 pointer-latch read request was served (`bytes` data
    /// bytes in the reply envelope).
    RegisterRead { bytes: usize },
}

/// Raw-frame observer invoked with the stripped channel-2 payload before
/// the register server sees it (mirrors `bus_target_i2c`'s write hook;
/// may legitimately never return, e.g. a bootloader-entry hook).
pub type WriteFrameHook = fn(&[u8]);

/// GPIO block base for the active STM32 family (each port is 0x400 apart).
#[cfg(feature = "_stm32h5")]
const GPIO_BASE: u32 = 0x4202_0000;
#[cfg(feature = "_stm32g4")]
const GPIO_BASE: u32 = 0x4800_0000;

fn gpio_port_base(port: char) -> u32 {
    GPIO_BASE + ((port.to_ascii_uppercase() as u32) - ('A' as u32)) * 0x0400
}

fn enable_gpio_clock(port: char) {
    let _ = port;
    // SAFETY: RCC AHB2ENR clock-gates every GPIO port used here; enabling a
    // few extra ports is harmless in a boot-time one-shot init.
    pac::RCC.ahb2enr().modify(|w| {
        w.set_gpioaen(true);
        w.set_gpioben(true);
        w.set_gpiocen(true);
    });
}

/// Adopt `(addr, baud)` from a CRC-valid UART Multibus mailbox handoff,
/// else the supplied fallbacks. Pure logic (host-testable in principle):
/// requires `bus_type == BUS_TYPE_UART_MULTIBUS` under the protocol CRC +
/// magic validity, a session-range address, and a nonzero session baud
/// (zero baud means "not handed off" -> fallback baud).
pub fn adopt_mailbox(
    mailbox: Option<&bare_commons::SoftResetMailbox>,
    fallback_addr: u8,
    fallback_baud: u32,
) -> (u8, u32) {
    match mailbox {
        Some(mb)
            if mb.is_valid()
                && mb.bus_type == bare_commons::SoftResetMailbox::BUS_TYPE_UART_MULTIBUS
                && bare_commons::multibus_wire::is_session_addr(mb.dynamic_node_id) =>
        {
            let baud = mb.session_baud();
            (
                mb.dynamic_node_id,
                if baud == 0 {
                    fallback_baud
                } else {
                    baud
                },
            )
        }
        _ => (fallback_addr, fallback_baud),
    }
}

/// Register-strobe detection on a stripped channel-2 payload, mirroring
/// the I2C target's ISR strobe patterns (`[0xF0]`, or a `0xF0` write to
/// register `0x63` in its 1- and 2-byte pointer forms).
pub fn uart_multibus_strobe(payload: &[u8]) -> bool {
    payload == [bareboot_helper::I2C_CMD_ENTER_BOOTLOADER]
        || (payload.len() >= 2
            && payload[0] == 0x63
            && payload[1] == bareboot_helper::I2C_CMD_ENTER_BOOTLOADER)
        || (payload.len() >= 3
            && payload[0] == 0x00
            && payload[1] == 0x63
            && payload[2] == bareboot_helper::I2C_CMD_ENTER_BOOTLOADER)
        || (payload.len() >= 3
            && payload[0] == 0x01
            && payload[1] == 0x23
            && payload[2] == bareboot_helper::I2C_CMD_ENTER_BOOTLOADER)
}

/// Apply the piggybacked [`CTRL_ALERT_PENDING`] flag to an outgoing CTRL byte.
///
/// Only node -> host frames (`DIR == 1`) carry the alert bit.
pub const fn apply_alert_flag(ctrl_byte: u8, alert: bool) -> u8 {
    if ctrl_dir(ctrl_byte) && alert {
        ctrl_byte | CTRL_ALERT_PENDING
    } else {
        ctrl_byte
    }
}

/// Drive modes re-declared locally to avoid a `bareboot-framing` dependency
/// in the app HAL crate (the parser/codecs are shared through
/// `bare-commons`; session logic is mirrored from the bootloader
/// transport and covered by its mock-HAL tests).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum UpMode {
    RxIdle,
    TxOpenDrain,
    TxPushPull,
}

fn configure_af_pin(port: char, pin: u8, af: u8) {
    let base = gpio_port_base(port);
    let moder = base as *mut u32;
    let ospeedr = (base + 0x08) as *mut u32;
    let pupdr = (base + 0x0C) as *mut u32;
    let afr = (base + if pin < 8 { 0x20 } else { 0x24 }) as *mut u32;
    let shift2 = (pin as u32) * 2;
    let shift4 = ((pin % 8) as u32) * 4;
    // SAFETY: registers of a clock-enabled GPIO port; every access touches
    // only this pin's MODER/OSPEEDR/PUPDR/AFR field.
    unsafe {
        core::ptr::write_volatile(
            pupdr,
            core::ptr::read_volatile(pupdr) & !(0x03 << shift2),
        );
        core::ptr::write_volatile(
            ospeedr,
            (core::ptr::read_volatile(ospeedr) & !(0x03 << shift2)) | (0x01 << shift2),
        );
        core::ptr::write_volatile(
            afr,
            (core::ptr::read_volatile(afr) & !(0x0F << shift4)) | ((af as u32) << shift4),
        );
        core::ptr::write_volatile(
            moder,
            (core::ptr::read_volatile(moder) & !(0x03 << shift2)) | (0x02 << shift2),
        );
    }
}

/// Configure and park a push-pull output at the idle (receive) level of an
/// active-high or active-low DE pin.
fn configure_output_pin(port: char, pin: u8, active_low: bool) {
    let base = gpio_port_base(port);
    let moder = base as *mut u32;
    let pupdr = (base + 0x0C) as *mut u32;
    let bsrr = (base + 0x18) as *mut u32;
    let shift2 = (pin as u32) * 2;
    let idle_high = active_low;
    // SAFETY: registers of a clock-enabled GPIO port; BSRR is atomic and only
    // this pin's MODER/PUPDR fields are rewritten.
    unsafe {
        core::ptr::write_volatile(
            bsrr,
            if idle_high {
                1u32 << pin
            } else {
                1u32 << (pin + 16)
            },
        );
        core::ptr::write_volatile(
            pupdr,
            core::ptr::read_volatile(pupdr) & !(0x03 << shift2),
        );
        core::ptr::write_volatile(
            moder,
            (core::ptr::read_volatile(moder) & !(0x03 << shift2)) | (0x01 << shift2),
        );
    }
}

/// Drive the TX/UP pin for the split two-wire profile (floating RX idle,
/// open-drain discovery replies, push-pull unicast replies).
fn set_tx_pin_mode(port: char, pin: u8, af: u8, mode: UpMode) {
    let base = gpio_port_base(port);
    let moder = base as *mut u32;
    let otyper = (base + 0x04) as *mut u32;
    let ospeedr = (base + 0x08) as *mut u32;
    let pupdr = (base + 0x0C) as *mut u32;
    let afr = (base + if pin < 8 { 0x20 } else { 0x24 }) as *mut u32;
    let shift2 = (pin as u32) * 2;
    let shift4 = ((pin % 8) as u32) * 4;
    // SAFETY: registers of a clock-enabled GPIO port; every access touches
    // only this pin's field. PUPDR is always cleared (floating-only RxIdle).
    unsafe {
        core::ptr::write_volatile(
            pupdr,
            core::ptr::read_volatile(pupdr) & !(0x03 << shift2),
        );
        match mode {
            UpMode::RxIdle => {
                core::ptr::write_volatile(
                    moder,
                    core::ptr::read_volatile(moder) & !(0x03 << shift2),
                );
                core::ptr::write_volatile(
                    otyper,
                    core::ptr::read_volatile(otyper) & !(1u32 << pin),
                );
            }
            UpMode::TxOpenDrain | UpMode::TxPushPull => {
                let od = matches!(mode, UpMode::TxOpenDrain);
                core::ptr::write_volatile(
                    afr,
                    (core::ptr::read_volatile(afr) & !(0x0F << shift4)) | ((af as u32) << shift4),
                );
                let otyper_val = core::ptr::read_volatile(otyper);
                core::ptr::write_volatile(
                    otyper,
                    if od {
                        otyper_val | (1u32 << pin)
                    } else {
                        otyper_val & !(1u32 << pin)
                    },
                );
                core::ptr::write_volatile(
                    ospeedr,
                    (core::ptr::read_volatile(ospeedr) & !(0x03 << shift2)) | (0x01 << shift2),
                );
                core::ptr::write_volatile(
                    moder,
                    (core::ptr::read_volatile(moder) & !(0x03 << shift2)) | (0x02 << shift2),
                );
            }
        }
    }
}

/// Physical wiring topology for [`Stm32UartMultibusTarget`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireMode {
    /// Two-wire split multi-drop (`uart-multibus`): separate RX and TX pins,
    /// TX switched `RxIdle` / `TxOpenDrain` / `TxPushPull`.
    SplitTwoWire,
    /// Single-wire half-duplex using STM32 `USART_CR3.HDSEL = 1`: only
    /// `tx_port`/`tx_pin` (from `data_pin`) is configured; RX pin stays free.
    SingleWireHdsel,
    /// Single-wire half-duplex with external TX/RX tie: both pins configured,
    /// `RE` muted and `RDR` flushed after `TC` to suppress local echo.
    SingleWireTied,
    /// RS-485 half-duplex (`rs485`): TX stays AF push-pull; `de` owns direction.
    Rs485,
}

impl WireMode {
    fn echo_suppress(self) -> bool {
        matches!(self, Self::SingleWireHdsel | Self::SingleWireTied)
    }
}

// ---------------------------------------------------------------------------
// IRQ-driven USART1 RX ring buffer (prevents ORE at 115,200–1,000,000 baud)
// ---------------------------------------------------------------------------

const RX_RING_CAP: usize = 512;
static mut RX_RING_BUF: [u8; RX_RING_CAP] = [0u8; RX_RING_CAP];
static RX_RING_HEAD: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
static RX_RING_TAIL: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);

#[inline(always)]
fn rx_ring_push(byte: u8) {
    use core::sync::atomic::Ordering;
    let head = RX_RING_HEAD.load(Ordering::Relaxed);
    let next = (head + 1) & (RX_RING_CAP - 1);
    if next != RX_RING_TAIL.load(Ordering::Acquire) {
        // SAFETY: single producer (USART1 ISR); consumer only reads slots strictly before HEAD.
        unsafe {
            let base = core::ptr::addr_of_mut!(RX_RING_BUF) as *mut u8;
            core::ptr::write_volatile(base.add(head), byte);
        }
        RX_RING_HEAD.store(next, Ordering::Release);
    }
}

#[inline(always)]
fn rx_ring_pop() -> Option<u8> {
    use core::sync::atomic::Ordering;
    let tail = RX_RING_TAIL.load(Ordering::Relaxed);
    if tail == RX_RING_HEAD.load(Ordering::Acquire) {
        return None;
    }
    // SAFETY: single consumer (uart_multibus_task); producer never overwrites slot at TAIL.
    let byte = unsafe {
        let base = core::ptr::addr_of!(RX_RING_BUF) as *const u8;
        core::ptr::read_volatile(base.add(tail))
    };
    RX_RING_TAIL.store((tail + 1) & (RX_RING_CAP - 1), Ordering::Release);
    Some(byte)
}

#[inline(always)]
fn rx_ring_clear() {
    use core::sync::atomic::Ordering;
    let head = RX_RING_HEAD.load(Ordering::Acquire);
    RX_RING_TAIL.store(head, Ordering::Release);
}

/// Drain `USART1` RX FIFO into the lock-free ring buffer and clear line errors.
/// Call from the `#[interrupt] unsafe fn USART1()` handler.
pub fn service_usart1_rx_isr() {
    let usart = pac::USART1;
    let mut spins = 0u32;
    loop {
        let isr = usart.isr().read();
        let errs = isr.0 & 0x0F;
        if errs != 0 {
            usart.icr().write(|w| w.0 = errs);
        }
        if isr.rxne() && spins < 32 {
            let b = (usart.rdr().read().dr() & 0xFF) as u8;
            rx_ring_push(b);
            spins += 1;
        } else {
            break;
        }
    }
}

/// Pin/direction configuration for [`Stm32UartMultibusTarget`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UartMultibusPins {
    pub tx_port: char,
    pub tx_pin: u8,
    pub rx_port: char,
    pub rx_pin: u8,
    pub af: u8,
    /// Optional RS-485 `DE` (`/RE`-tied) pin: `(port, pin, active_low)`.
    pub de: Option<(char, u8, bool)>,
    /// Physical UART topology (split, HDSEL single-wire, tied single-wire, RS-485).
    pub wire_mode: WireMode,
}

impl Default for UartMultibusPins {
    fn default() -> Self {
        // H5 multibus profile: PB6 = TX, PB7 = RX. G4 RS-485 default:
        // PA9 = TX, PA10 = RX.
        #[cfg(feature = "_stm32h5")]
        let (tx_port, tx_pin, rx_port, rx_pin) = ('B', 6, 'B', 7);
        #[cfg(feature = "_stm32g4")]
        let (tx_port, tx_pin, rx_port, rx_pin) = ('A', 9, 'A', 10);
        Self {
            tx_port,
            tx_pin,
            rx_port,
            rx_pin,
            af: 7,
            de: None,
            wire_mode: WireMode::SplitTwoWire,
        }
    }
}

/// STM32H5 UART Multibus app target: shared envelope parser + channel-0 at
/// transport level + `RegServer` over channel 2. Drive it from the single
/// application task: publish telemetry between [`Self::service_once`]
/// calls, and call [`Self::tick_1ms`] once per millisecond (parser idle
/// resync + baud-revert watchdog), exactly like the bootloader transport.
pub struct Stm32UartMultibusTarget<C, const CAP: usize, const MAX_ENTRIES: usize> {
    server: RegServer<C, CAP, MAX_ENTRIES>,
    parser: EnvelopeParser,
    own_addr: u8,
    node_uid: u64,
    muted: bool,
    baud: u32,
    pending_baud: Option<u32>,
    pending_ms: u32,
    revert_ms: Option<u32>,
    last_persist_request: Option<u8>,
    alert_pending: bool,
    write_hook: Option<WriteFrameHook>,
    pins: UartMultibusPins,
    #[cfg(feature = "bareboot")]
    bootloader_target: Option<BootTarget>,
}

impl<C, const CAP: usize, const MAX_ENTRIES: usize> Stm32UartMultibusTarget<C, CAP, MAX_ENTRIES> {
    /// Initialize USART1 at `baud` with the family-default pins (H5 split
    /// PB6/PB7; G4 PA9/PA10) and no DE pin.
    pub fn new(
        server: RegServer<C, CAP, MAX_ENTRIES>,
        addr: u8,
        baud: u32,
        node_uid: u64,
    ) -> Self {
        Self::new_with_pins(server, addr, baud, node_uid, UartMultibusPins::default())
    }

    /// Initialize USART1 at `baud` with explicit pins, including the optional
    /// RS-485 `DE` direction-enable (asserted before TX, released after `TC`).
    pub fn new_with_pins(
        server: RegServer<C, CAP, MAX_ENTRIES>,
        addr: u8,
        baud: u32,
        node_uid: u64,
        pins: UartMultibusPins,
    ) -> Self {
        let pclk2_hz = embassy_stm32::rcc::frequency::<embassy_stm32::peripherals::USART1>().0;
        let brr = (pclk2_hz / baud.max(1200)).max(16);

        enable_gpio_clock(pins.tx_port);
        if pins.wire_mode != WireMode::SingleWireHdsel {
            enable_gpio_clock(pins.rx_port);
        }
        if let Some((port, _, _)) = pins.de {
            enable_gpio_clock(port);
        }
        pac::RCC.apb2enr().modify(|w| w.set_usart1en(true));
        cortex_m::asm::dsb();

        match pins.wire_mode {
            WireMode::SingleWireHdsel => {
                // Only data_pin (tx_port/tx_pin) is configured; RX pin stays free.
                // Single-wire HDSEL: keep pin on USART AF open-drain so RX
                // stays connected while idle-HIGH releases the bus (Hi-Z).
                set_tx_pin_mode(pins.tx_port, pins.tx_pin, pins.af, UpMode::TxOpenDrain);
            }
            WireMode::SplitTwoWire | WireMode::SingleWireTied => {
                configure_af_pin(pins.rx_port, pins.rx_pin, pins.af);
                // Single-wire HDSEL: keep pin on USART AF open-drain so RX
                // stays connected while idle-HIGH releases the bus (Hi-Z).
                set_tx_pin_mode(pins.tx_port, pins.tx_pin, pins.af, UpMode::TxOpenDrain);
            }
            WireMode::Rs485 => {
                configure_af_pin(pins.rx_port, pins.rx_pin, pins.af);
                configure_af_pin(pins.tx_port, pins.tx_pin, pins.af);
                if let Some((port, pin, active_low)) = pins.de {
                    configure_output_pin(port, pin, active_low);
                }
            }
        }

        let usart = pac::USART1;
        usart.cr1().write(|w| w.0 = 0);
        usart.cr2().write(|w| w.0 = 0);
        usart.cr3().write(|w| {
            w.0 = 0;
            if pins.wire_mode == WireMode::SingleWireHdsel {
                w.set_hdsel(true);
            }
        });
        usart.brr().write(|w| w.set_brr(brr as u16));
        usart.icr().write(|w| w.0 = 0xFFFF_FFFF);
        usart.cr1().write(|w| {
            w.set_ue(true);
            w.set_re(true);
            w.set_te(true);
            w.set_rxneie(true);
            #[cfg(feature = "_stm32h5")]
            w.set_fifoen(true);
        });
        rx_ring_clear();
        // SAFETY: NVIC unmask of USART1 after ring buffer & peripheral init.
        unsafe {
            cortex_m::peripheral::NVIC::unmask(embassy_stm32::pac::Interrupt::USART1);
        }

        Self {
            server,
            parser: EnvelopeParser::new(addr, 50),
            own_addr: addr,
            node_uid,
            muted: addr == bare_commons::multibus_wire::ADDR_UNASSIGNED,
            baud,
            pending_baud: None,
            pending_ms: 0,
            revert_ms: None,
            last_persist_request: None,
            alert_pending: false,
            write_hook: None,
            pins,
            #[cfg(feature = "bareboot")]
            bootloader_target: None,
        }
    }

    /// Construct with mailbox `(addr, baud)` adoption (CRC-gated, slot +
    /// 115200 fallbacks). The caller owns consuming/clearing the mailbox.
    pub fn new_with_mailbox(
        server: RegServer<C, CAP, MAX_ENTRIES>,
        fallback_addr: u8,
        fallback_baud: u32,
        mailbox: Option<&bare_commons::SoftResetMailbox>,
        node_uid: u64,
    ) -> Self {
        Self::new_with_mailbox_pins(
            server,
            fallback_addr,
            fallback_baud,
            mailbox,
            node_uid,
            UartMultibusPins::default(),
        )
    }

    /// [`Self::new_with_mailbox`] with explicit pin/DE configuration.
    pub fn new_with_mailbox_pins(
        server: RegServer<C, CAP, MAX_ENTRIES>,
        fallback_addr: u8,
        fallback_baud: u32,
        mailbox: Option<&bare_commons::SoftResetMailbox>,
        node_uid: u64,
        pins: UartMultibusPins,
    ) -> Self {
        let (addr, baud) = adopt_mailbox(mailbox, fallback_addr, fallback_baud);
        Self::new_with_pins(server, addr, baud, node_uid, pins)
    }

    pub fn server(&self) -> &RegServer<C, CAP, MAX_ENTRIES> {
        &self.server
    }

    pub fn server_mut(&mut self) -> &mut RegServer<C, CAP, MAX_ENTRIES> {
        &mut self.server
    }

    pub fn address(&self) -> u8 {
        self.own_addr
    }

    pub fn baud(&self) -> u32 {
        self.baud
    }

    pub fn node_uid(&self) -> u64 {
        self.node_uid
    }

    pub fn take_persist_request(&mut self) -> Option<u8> {
        self.last_persist_request.take()
    }

    /// Set whether outgoing node -> host reply envelopes advertise `CTRL_ALERT_PENDING`.
    pub fn set_alert_pending(&mut self, alert: bool) {
        self.alert_pending = alert;
    }

    /// Current piggybacked alert-pending state advertised on node -> host replies.
    pub fn alert_pending(&self) -> bool {
        self.alert_pending
    }

    pub fn set_write_frame_hook(&mut self, hook: Option<WriteFrameHook>) {
        self.write_hook = hook;
    }

    /// Arm handsfree bootloader entry on a register strobe inside a
    /// channel-2 payload (see [`uart_multibus_strobe`]); entry goes through
    /// `enter_bareboot_with_node_id(.., BUS_TYPE_UART_MULTIBUS)` so the
    /// bootloader re-listens at 115200 on this same segment.
    #[cfg(feature = "bareboot")]
    pub fn enable_bootloader(&mut self, target: BootTarget) {
        self.bootloader_target = Some(target);
    }

    #[cfg(feature = "bareboot")]
    pub fn disable_bootloader(&mut self) {
        self.bootloader_target = None;
    }

    fn hw_set_baud(&mut self, baud: u32) {
        self.baud = baud;
        let pclk2_hz = embassy_stm32::rcc::frequency::<embassy_stm32::peripherals::USART1>().0;
        let brr = (pclk2_hz / baud.max(1200)).max(16);
        let usart = pac::USART1;
        usart.cr1().modify(|w| w.set_ue(false));
        usart.brr().write(|w| w.set_brr(brr as u16));
        usart.cr1().modify(|w| w.set_ue(true));
    }

    fn hw_try_read_byte(&mut self) -> Option<u8> {
        if let Some(b) = rx_ring_pop() {
            return Some(b);
        }
        let usart = pac::USART1;
        let isr = usart.isr().read();
        let errs = isr.0 & 0x0F;
        if errs != 0 {
            usart.icr().write(|w| w.0 = errs);
        }
        if isr.rxne() {
            Some((usart.rdr().read().dr() & 0xFF) as u8)
        } else {
            None
        }
    }

    fn hw_write_byte_blocking(&mut self, byte: u8) {
        let usart = pac::USART1;
        let mut spins = 0u32;
        while !usart.isr().read().txe() && spins < 200_000 {
            spins += 1;
        }
        usart.tdr().write(|w| w.set_dr(byte as u16));
    }

    fn hw_wait_tx_complete(&mut self) {
        let usart = pac::USART1;
        let mut spins = 0u32;
        while !usart.isr().read().tc() && spins < 500_000 {
            spins += 1;
        }
    }

    fn de_write(&mut self, enable: bool) {
        if let Some((port, pin, active_low)) = self.pins.de {
            let bsrr = (gpio_port_base(port) + 0x18) as *mut u32;
            let drive_high = enable ^ active_low;
            let val = if drive_high {
                1u32 << pin
            } else {
                1u32 << (pin + 16)
            };
            // SAFETY: BSRR of a clock-enabled GPIO port; atomic single-pin drive.
            unsafe { core::ptr::write_volatile(bsrr, val) }
        }
    }

    fn hw_set_rx_enabled(&mut self, enable: bool) {
        pac::USART1.cr1().modify(|w| w.set_re(enable));
    }

    fn hw_flush_rx(&mut self) {
        let usart = pac::USART1;
        let mut spins = 0u32;
        while usart.isr().read().rxne() && spins < 64 {
            let _ = usart.rdr().read().dr();
            spins += 1;
        }
        rx_ring_clear();
    }

    fn hw_clear_rx_errors(&mut self) {
        let usart = pac::USART1;
        let errs = usart.isr().read().0 & 0x0F;
        if errs != 0 {
            usart.icr().write(|w| w.0 = errs);
        }
    }

    fn set_tx_mode(&mut self, mode: UpMode) {
        // On an RS-485 port the TX pin stays in AF push-pull and DE owns the
        // bus direction; split and single-wire profiles switch pin modes.
        if self.pins.wire_mode != WireMode::Rs485 && self.pins.de.is_none() {
            let hw_mode = if self.pins.wire_mode == WireMode::SingleWireHdsel && mode == UpMode::RxIdle {
                UpMode::TxOpenDrain
            } else {
                mode
            };
            set_tx_pin_mode(self.pins.tx_port, self.pins.tx_pin, self.pins.af, hw_mode);
        }
    }

    fn send_envelope(&mut self, addr: u8, ctrl_byte: u8, payload: &[u8], mode: UpMode) {
        let ctrl_byte = apply_alert_flag(ctrl_byte, self.alert_pending);
        let mut frame = [0u8; bare_commons::multibus_wire::MAX_ENVELOPE_FRAME_BYTES];
        let Ok(n) = bare_commons::multibus_wire::encode_envelope(addr, ctrl_byte, payload, &mut frame) else {
            return;
        };
        let suppress = self.pins.wire_mode.echo_suppress();
        if suppress {
            self.hw_set_rx_enabled(false);
        }
        self.de_write(true);
        self.set_tx_mode(mode);
        for &b in &frame[..n] {
            self.hw_write_byte_blocking(b);
        }
        self.hw_wait_tx_complete();
        self.set_tx_mode(UpMode::RxIdle);
        self.de_write(false);
        if suppress {
            self.hw_flush_rx();
            self.hw_clear_rx_errors();
            self.hw_set_rx_enabled(true);
        }
    }

    fn handle_control(&mut self, frame_addr: u8, payload: &[u8]) -> bool {
        let Some(&opcode) = payload.first() else {
            return false;
        };
        match opcode {
            mc::DISC_UNMUTE => {
                let mode = payload.get(1).copied().unwrap_or(0);
                if mode == 1 || self.own_addr == bare_commons::multibus_wire::ADDR_UNASSIGNED {
                    self.muted = false;
                    true
                } else {
                    false
                }
            }
            mc::DISC_BRANCH => {
                let Some((lo, hi)) = mc::parse_disc_branch(payload) else {
                    return false;
                };
                if self.muted || self.node_uid < lo || self.node_uid > hi {
                    return false;
                }
                let mut reply = [0u8; 16];
                let Ok(n) = mc::build_disc_branch_reply(
                    self.node_uid,
                    mc::NODE_STATE_APP,
                    &mut reply,
                ) else {
                    return false;
                };
                self.send_envelope(
                    self.own_addr,
                    ctrl(CHANNEL_CONTROL, true),
                    &reply[..n],
                    UpMode::TxOpenDrain,
                );
                true
            }
            mc::ASSIGN_ADDR => {
                let Some((uid, new_addr, persist)) = mc::parse_assign_addr(payload) else {
                    return false;
                };
                if uid != self.node_uid
                    || !bare_commons::multibus_wire::is_session_addr(new_addr)
                {
                    return false;
                }
                self.own_addr = new_addr;
                self.parser.set_own_addr(new_addr);
                self.muted = true;
                if persist {
                    // App-side commissioning record: the bootloader entry
                    // path (enter_bareboot_with_node_id) hands this addr to
                    // the bootloader mailbox on the next entry; the flash
                    // slot itself is patched by the SWD commissioning flow.
                    self.last_persist_request = Some(new_addr);
                    #[cfg(feature = "bareboot")]
                    crate::bootloader::set_active_dynamic_node_id(new_addr);
                }
                let mut reply = [0u8; 16];
                let Ok(n) = mc::build_assign_addr_reply(uid, new_addr, 0, &mut reply) else {
                    return false;
                };
                self.send_envelope(
                    new_addr,
                    ctrl(CHANNEL_CONTROL, true),
                    &reply[..n],
                    UpMode::TxPushPull,
                );
                true
            }
            mc::SET_BAUD => {
                let Some(baud) = mc::parse_set_baud(payload) else {
                    return false;
                };
                if !bare_commons::multibus_wire::is_valid_baud(baud) {
                    return false;
                }
                if frame_addr != bare_commons::multibus_wire::ADDR_BROADCAST {
                    let mut reply = [0u8; 8];
                    if let Ok(n) = mc::build_set_baud(baud, &mut reply) {
                        self.send_envelope(
                            self.own_addr,
                            ctrl(CHANNEL_CONTROL, true),
                            &reply[..n],
                            UpMode::TxPushPull,
                        );
                    }
                }
                self.pending_baud = Some(baud);
                self.pending_ms = bare_commons::multibus_wire::BAUD_COMMIT_DELAY_MS;
                true
            }
            mc::EMERGENCY_SILENCE => {
                let target = payload
                    .get(1)
                    .copied()
                    .unwrap_or(bare_commons::multibus_wire::ADDR_BROADCAST);
                if target != bare_commons::multibus_wire::ADDR_BROADCAST
                    && target != self.own_addr
                {
                    return false;
                }
                self.set_tx_mode(UpMode::RxIdle);
                self.de_write(false);
                self.parser.reset();
                true
            }
            mc::PING => {
                let mut reply = [0u8; 16];
                let Ok(n) = mc::build_ping_reply(
                    self.node_uid,
                    mc::NODE_STATE_APP,
                    self.own_addr,
                    &mut reply,
                ) else {
                    return false;
                };
                self.send_envelope(
                    self.own_addr,
                    ctrl(CHANNEL_CONTROL, true),
                    &reply[..n],
                    UpMode::TxPushPull,
                );
                true
            }
            _ => false,
        }
    }

    fn handle_app_channel(&mut self, payload: &[u8]) -> MultibusServiceOutcome {
        #[cfg(feature = "bareboot")]
        if let Some(target) = self.bootloader_target {
            if uart_multibus_strobe(payload) {
                crate::bootloader::enter_bareboot_with_node_id(
                    target,
                    self.own_addr,
                    bare_commons::SoftResetMailbox::BUS_TYPE_UART_MULTIBUS,
                );
            }
        }
        if let Some(hook) = self.write_hook {
            hook(payload);
        }
        if payload.len() < 2 {
            return MultibusServiceOutcome::Ignored { bytes: payload.len() };
        }
        let applied = self.server.on_write(payload);
        if payload.len() == 2 {
            if applied.is_ok() {
                let ptr = usize::from(self.server.map().pointer());
                let extent = self.server.map().extent();
                let requested = extent.saturating_sub(ptr).min(READ_WINDOW);
                let mut buf = [0u8; READ_WINDOW];
                let n = self
                    .server
                    .on_read(requested, &mut buf[..requested])
                    .unwrap_or(0);
                self.send_envelope(
                    self.own_addr,
                    ctrl(CHANNEL_APP, true),
                    &buf[..n],
                    UpMode::TxPushPull,
                );
                return MultibusServiceOutcome::RegisterRead { bytes: n };
            }
            self.send_envelope(
                self.own_addr,
                ctrl(CHANNEL_APP, true),
                &[0xFF],
                UpMode::TxPushPull,
            );
            return MultibusServiceOutcome::RegisterWrite {
                bytes: payload.len(),
                applied,
            };
        }
        let status = if applied.is_ok() { 0u8 } else { 1u8 };
        self.send_envelope(
            self.own_addr,
            ctrl(CHANNEL_APP, true),
            &[status],
            UpMode::TxPushPull,
        );
        MultibusServiceOutcome::RegisterWrite {
            bytes: payload.len(),
            applied,
        }
    }

    /// Poll RX once (all available bytes): returns the first completed
    /// event for this node, or `Idle`. Channel-0 frames are fully handled
    /// internally (replies already transmitted).
    pub fn service_once(&mut self) -> MultibusServiceOutcome {
        loop {
            let Some(byte) = self.hw_try_read_byte() else {
                return MultibusServiceOutcome::Idle;
            };
            match self.parser.feed(byte) {
                EnvelopeEvent::Frame => {
                    self.revert_ms = None;
                    let addr = self.parser.addr();
                    let ctrl_byte = self.parser.ctrl();
                    let mut payload =
                        [0u8; bare_commons::multibus_wire::MAX_ENVELOPE_PAYLOAD];
                    let plen = self.parser.payload().len();
                    payload[..plen].copy_from_slice(self.parser.payload());
                    return match bare_commons::multibus_wire::ctrl_channel(ctrl_byte) {
                        CHANNEL_CONTROL => {
                            if self.handle_control(addr, &payload[..plen]) {
                                MultibusServiceOutcome::ControlHandled
                            } else {
                                MultibusServiceOutcome::Idle
                            }
                        }
                        CHANNEL_APP => self.handle_app_channel(&payload[..plen]),
                        _ => MultibusServiceOutcome::Ignored { bytes: plen },
                    };
                }
                _ => continue,
            }
        }
    }

    /// 1 ms tick (parser idle resync + baud commit/revert watchdog).
    /// Mirrors the bootloader transport: a switched baud with no valid
    /// envelope within [`bare_commons::multibus_wire::BAUD_REVERT_WINDOW_MS`]
    /// reverts to 115200, retaining the address. Boot-verification only:
    /// once a valid envelope arrives the watchdog is satisfied.
    pub fn tick_1ms(&mut self) {
        self.parser.on_tick_1ms();
        if self.pending_baud.is_some() {
            self.pending_ms = self.pending_ms.saturating_sub(1);
            if self.pending_ms == 0 {
                let baud = self.pending_baud.take().unwrap();
                self.hw_set_baud(baud);
                if baud != bare_commons::multibus_wire::BOOT_BAUD {
                    self.revert_ms = Some(bare_commons::multibus_wire::BAUD_REVERT_WINDOW_MS);
                }
            }
        } else if let Some(remaining) = self.revert_ms {
            let left = remaining.saturating_sub(1);
            if left == 0 {
                self.revert_ms = None;
                self.hw_set_baud(bare_commons::multibus_wire::BOOT_BAUD);
            } else {
                self.revert_ms = Some(left);
            }
        }
    }

    /// Release UP to floating input (e.g. before handing the bus back).
    pub fn silence(&mut self) {
        self.set_tx_mode(UpMode::RxIdle);
        self.de_write(false);
        self.parser.reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bare_commons::{SoftResetMailbox, REQUEST_APP};

    #[test]
    fn adopt_mailbox_handoff_and_fallbacks() {
        // Valid multibus handoff wins (addr + session baud).
        let mb = SoftResetMailbox::new_uart_multibus(REQUEST_APP, 0x30, 1_000_000);
        assert_eq!(adopt_mailbox(Some(&mb), 0x40, 115_200), (0x30, 1_000_000));

        // Zero session baud in the mailbox means "not handed off" for baud.
        let mb0 = SoftResetMailbox::new_uart_multibus(REQUEST_APP, 0x31, 0);
        assert_eq!(adopt_mailbox(Some(&mb0), 0x40, 115_200), (0x31, 115_200));

        // CRC-corrupted mailbox: full fallback.
        let mut bad = mb;
        bad.reserved[0] ^= 1;
        assert_eq!(adopt_mailbox(Some(&bad), 0x40, 115_200), (0x40, 115_200));

        // Wrong bus type: full fallback.
        let other = SoftResetMailbox::new(REQUEST_APP, 0x30, SoftResetMailbox::BUS_TYPE_I2C);
        assert_eq!(adopt_mailbox(Some(&other), 0x40, 115_200), (0x40, 115_200));

        // No mailbox at all.
        assert_eq!(adopt_mailbox(None, 0x40, 115_200), (0x40, 115_200));
    }

    #[test]
    fn strobe_patterns() {
        assert!(uart_multibus_strobe(&[0xF0]));
        assert!(uart_multibus_strobe(&[0x63, 0xF0]));
        assert!(uart_multibus_strobe(&[0x00, 0x63, 0xF0, 0xAA]));
        assert!(uart_multibus_strobe(&[0x01, 0x23, 0xF0]));
        assert!(!uart_multibus_strobe(&[0x63, 0x01]));
        assert!(!uart_multibus_strobe(&[0xF0, 0x00]));
        assert!(!uart_multibus_strobe(&[]));
    }

    #[test]
    fn apply_alert_flag_only_sets_on_node_to_host() {
        assert_eq!(apply_alert_flag(ctrl(CHANNEL_APP, true), false), 0x21);
        assert_eq!(apply_alert_flag(ctrl(CHANNEL_APP, true), true), 0x25);
        assert_eq!(apply_alert_flag(ctrl(CHANNEL_APP, false), true), 0x20);
        assert_eq!(apply_alert_flag(ctrl(CHANNEL_CONTROL, true), true), 0x05);
    }
}
