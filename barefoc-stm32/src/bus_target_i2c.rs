//! STM32 I2C **target** (slave) adapter for the `barefoc-multibus`
//! register-pointer server core.
//!
//! Binds the upstream embassy `i2c::v2` slave `listen()` API
//! (`ref/embassy/embassy-stm32/src/i2c/v2.rs`: `I2c::into_slave_multimaster`,
//! `blocking_listen()`, `blocking_respond_to_write()`, `blocking_respond_to_read()`)
//! to the bus-agnostic [`barefoc_multibus::transport::TargetTransport`] event
//! surface of the [`barefoc_multibus::transport::RegServer`], so an STM32H5
//! acts as a register-map server on the wire. The duty loop stays in the
//! **application's single task** — the adapter is "service bytes into the
//! map", not an extra executor task (design D4).
//!
//! # CRITICAL: handsfree bootloader entry requires interrupt context
//!
//! When the `bareboot` feature is enabled, [`Stm32I2cTarget::enable_bootloader`]
//! arms a one-byte `0xF0` strobe decoder. **You MUST drive
//! [`Stm32I2cTarget::service_once`] from interrupt context** — i.e. from an
//! Embassy `InterruptExecutor`-backed task or a real I2C event ISR — for the
//! strobe to be reliable under a starved motor task. A cooperative
//! (non-interrupt) Embassy task can be indefinitely starved by a non-yielding
//! duty-cycle loop; the host's `0xF0` write is then silently missed and
//! handsfree entry fails exactly when it is most needed. An interrupt handler
//! preempts a busy task (provided interrupts remain enabled) and makes entry
//! deterministic.
//!
//! This requirement comes from `bareBoot/docs/handsfree-app-updates.md`
//! section 6 ("Application-Side Trigger Robustness"). Decode exactly a
//! one-byte write `[0xF0]` — multi-byte frames are normal register traffic and
//! must never be consumed as a trigger. The stale pattern of reserving an
//! application register at offset `0xF0` for this purpose is explicitly
//! rejected by that section; the raw-frame hook path here keeps the trigger
//! ahead of the register server regardless of register-map health.
//!
//! # Katapult pin / address compatibility (Protocol Sync Rule)
//!
//! The production profile on STM32H503 is **I2C1, PB6 = SCL, PB7 = SDA, target
//! address `0x30`** — the identical pins and address the Katapult-I2C
//! bootloader targets (`ref/katapult/src/i2c_target.c`). The two modes
//! coexist because the bootloader only owns the pins during its boot window;
//! once the application initializes the target after the boot window has
//! expired it answers at `0x30` with the application's register-pointer
//! protocol, while the bootloader's Klipper-flashed flashing protocol remains
//! reachable via the boot signature path
//! (`crate::katapult::request_bootloader`).
//!
//! # Concurrency contract (design D4, as implemented)
//!
//! The slave runs **no-stretch** (`CR1.NOSTRETCH = 1`, set via PAC in
//! [`Stm32I2cTarget::new`] because embassy's `into_slave_multimaster`
//! hardcodes `set_nostretch(false)` and `SlaveAddrConfig` has no knob):
//! if the application cannot service a transfer in time (e.g. during a
//! sensor scan) the peripheral NAKs promptly instead of holding SCL low, so
//! peer nodes on the shared bus remain unaffected.
//!
//! Bench evidence (2026-12-08) proved the NOSTRETCH bit alone breaks the
//! embassy *blocking* listen/respond path (it polls RXDR/TXDR directly and
//! is starved by application critical sections at 400 kHz–1 MHz), so byte
//! movement is owned by an **IRQ pump**: [`Stm32I2cTarget::pump_isr`] drains
//! RXDR into a ring and refills TXDR from a staging ring (0xFF pad when
//! staging empties, matching the old filler semantics), and
//! [`Stm32I2cTarget::service_once`] consumes STOPF/repeated-START-delimited
//! ring frames and queues read prefills into staging. Embassy remains the
//! owner of peripheral init/address configuration only; its blocking
//! listen/respond calls are **not** used on the pump path (they would race
//! the ISR). ADDR/STOPF/error flags stay owned by `service_once` via ICR —
//! the pump never clears them. The register map is still only touched from
//! the single application/ISR service context (D4): the pump moves bytes,
//! it never interprets them.
//!
//! # Read prefill policy
//!
//! On a read command the adapter prefills the response with
//! `min(READ_WINDOW, extent − latched pointer)` bytes (default window `32`)
//! before letting the hardware clock the reply (no-stretch: the prefill
//! happens before the transfer is released); the master then controls how many bytes it actually takes via its
//! final NACK. Upstream `SLAVE_READ_FILLER` semantics cover both directions:
//!
//! - a **short master** (reads fewer bytes than were prefetched) is detected
//!   when the pump finalizes the read phase at STOPF/NACKF (or a superseding
//!   repeated START): the surplus was already streamed off the server's read
//!   window, so the adapter re-latches the register pointer to
//!   `start + bytes_actually_delivered` (pointer-only phase, no register
//!   state moves) and the *next* read transaction continues the stream at the
//!   exact byte where this one ended;
//! - a **long master** (reads past the prefetched window) under-runs the
//!   slave; the wire then reads the `0xFF` filler (upstream constant
//!   `i2c::v2::SLAVE_READ_FILLER`), so the host must issue a fresh pointer
//!   latch — the same convention as an out-of-extent pointer read.
//!
//! # Rejected writes (NAK-cover behavior)
//!
//! The pump has no server-level NACK support either, so a write phase the
//! server rejects (`Unmapped`, `ReadOnly`) is
//! **consumed and ignored on the wire** — no register byte moves (`RegMap`
//! whole-phase validation guarantees this). The rejection stays visible to
//! the application through [`ServiceOutcome::WriteRejected`] and is logged via
//! `defmt` when that feature is enabled. Hosts that need a hard NAK must poll
//! the server state instead (the map also stays untouched on rejection).
//!
//! # Doc-level porting reference (katapult `i2c_target.c`)
//!
//! ```ignore
//! // Production profile: I2C1, PB6=SCL, PB7=SDA, target address 0x30.
//! let i2c = I2c::new_blocking(p.I2C1, p.PB6, p.PB7, i2c::Config::default());
//! let server = RegServer::new(miniata_map()); // RegMap descriptor set
//! let mut target = Stm32I2cTarget::new::<I2C1>(i2c, 0x30, server)?;
//! loop {
//!     // Application duty cycle first: publish telemetry, step the motor loop.
//!     target.server_mut().map_mut().set(REG_PRESENT_OUT_POS, &pos).ok();
//!     // One bus event; immediate when the bus is idle, otherwise serviced
//!     // while a transaction is on the wire (no-stretch).
//!     match target.service_once::<I2C1>() {
//!         Ok(ServiceOutcome::WriteRejected { .. }) => {} // logged above the fold
//!         Ok(_) => {}
//!         Err(_) => break, // unrecoverable bus-level fault; re-init required
//!     }
//! }
//! ```

#[cfg(feature = "bareboot")]
use bareboot_helper::BootTarget;
use barefoc_multibus::transport::{RegServer, TargetTransport};
use embassy_stm32::i2c::{self, I2c, Master, MultiMaster, SlaveAddrConfig};
use embassy_stm32::mode::Blocking;
use embassy_stm32::pac;

/// Maximum write-phase frame staged by the adapter (pointer byte + payload).
const WRITE_BUF_LEN: usize = 64;
/// Default read-prefill window in bytes (bounded by the map extent as well).
pub const READ_WINDOW: usize = 32;
/// IRQ pump RX ring capacity (one slot spent on full/empty discrimination).
/// Sized to hold several maximal write frames plus strobes while the
/// application task is busy; the register server only ever consumes the
/// first [`WRITE_BUF_LEN`] bytes of a frame.
const PUMP_RX_CAP: usize = 256;
/// IRQ pump TX staging capacity (read prefills are ≤ [`READ_WINDOW`]).
const PUMP_TX_CAP: usize = 128;

/// Callback invoked with the raw bytes of every received write frame, *before*
/// [`TargetTransport::on_write`] interprets the first byte as a register pointer.
///
/// The callback runs in the exact context that calls
/// [`Stm32I2cTarget::service_once`]. When that method is driven from an Embassy
/// `InterruptExecutor`, the hook therefore runs in interrupt context and can
/// preempt a starved cooperative task. It may legitimately never return (e.g. a
/// bootloader-request hook that performs a system reset).
pub type WriteFrameHook = fn(&[u8]);

/// Context-capable variant of [`WriteFrameHook`]: receives the map handler
/// context (`C` from [`RegServer`]) alongside the raw frame.
///
/// Like [`WriteFrameHook`], this runs in the caller's context (so under an
/// interrupt executor it is interrupt context) and may never return. It is
/// invoked after the context-free hook and before the register server.
pub type WriteFrameHookCtx<C> = fn(&[u8], &mut C);

// `defmt-optional` logging: compiles to nothing without the `defmt` feature.
#[cfg(feature = "defmt")]
macro_rules! log_error {
    ($($arg:tt)*) => {
        ::defmt::error!($($arg)*)
    };
}
#[cfg(not(feature = "defmt"))]
macro_rules! log_error {
    ($($arg:tt)*) => {{}};
}

/// Adapter-level error.
///
/// Register-map (server-level) errors are *not* carried here: they are
/// surfaced per event through [`ServiceOutcome`] (read-phase errors cannot
/// occur under the bounded prefill policy; write-phase rejections are
/// reported there).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The requested target address lies in the reserved I2C/I3C address space
    /// (general call, CBUS / low reserved, I3C fixed/legacy block, device-ID
    /// range, I3C broadcast / controller-start range). Binding is refused
    /// (spec: *Address Validation for Manual Assignment*).
    ReservedAddress,
    /// Bus-level fault surfaced by the upstream embassy driver (arbitration,
    /// bus error, timeout).
    Bus(i2c::Error),
}

impl From<i2c::Error> for Error {
    fn from(value: i2c::Error) -> Self {
        Error::Bus(value)
    }
}

/// One I2C slave event serviced by [`Stm32I2cTarget::service_once`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServiceOutcome {
    /// No master transaction matched this poll cycle (address flag clear).
    Idle,
    /// A write phase was applied to the server (pointer latch and/or payload).
    WritePhase {
        /// Byte count received from the controller.
        bytes: usize,
    },
    /// A write phase was **rejected by the server** (`Unmapped`, `ReadOnly`) —
    /// consumed and ignored on the wire; no register byte moved.
    WriteRejected {
        /// Byte count received from the controller.
        bytes: usize,
        /// Server-side rejection reason.
        error: barefoc_multibus::table::Error,
    },
    /// A read phase was served. `requested` is the prefetched length,
    /// `delivered` the bytes the controller clocked before its final NACK; a
    /// short controller leaves the register pointer re-latched so the next
    /// read transaction continues the stream seamlessly.
    ReadPhase {
        /// Prefetched (window-limited) response length.
        requested: usize,
        /// Bytes actually delivered to the controller.
        delivered: usize,
    },
}

/// Access to the PAC register block behind an embassy I2C instance, so the
/// adapter can *probe* the address-match flag between duty-cycle iterations —
/// making [`Stm32I2cTarget::service_once`] non-blocking while the bus is idle
/// (without the probe, `blocking_listen()` would park in the address-wait
/// loop indefinitely on an idle bus).
///
/// Embassy's `SealedInstance` internals are crate-private, so the mapping is
/// declared per concrete instance (H5 profile: I2C1 / I2C2).
pub trait I2cTargetRegs: i2c::Instance {
    /// PAC register block for this instance.
    fn target_regs() -> pac::i2c::I2c;
}

macro_rules! impl_i2c_target_regs {
    ($peri:ident) => {
        impl I2cTargetRegs for embassy_stm32::peripherals::$peri {
            fn target_regs() -> pac::i2c::I2c {
                // Same register block the embassy driver itself uses; reading
                // STATUS flags is side-effect-free.
                pac::$peri
            }
        }
    };
}

impl_i2c_target_regs!(I2C1);
impl_i2c_target_regs!(I2C2);

/// Apply the pump CR1 configuration: `PE | NOSTRETCH | ADDRIE | TXIE |
/// RXIE | STOPIE | ERRIE` with **SBC clear**, sequenced as
/// `PE = 0 → set bits → PE = 1` mirroring embassy's own `init_slave` enable
/// sequence. Embassy's `into_slave_multimaster` hardcodes
/// `set_nostretch(false)` and `SlaveAddrConfig` has no knob, so this PAC
/// write is the no-stretch configuration. Callers must invoke it only while
/// the bus is idle (no address match / BUSY) — at construction the
/// peripheral has just been enabled by embassy and no interrupt is armed
/// yet; the idle re-apply in `service_once` and the runner's post-reset
/// rearm rely on the same gate.
///
/// SBC rationale: slave byte control only has meaning when firmware
/// programs `CR2.NBYTES` (embassy's `slave_start` pattern — the path the
/// pump replaces). The pump ignores NBYTES entirely and must reproduce the
/// bench-proven PE-only polled timing (SBC=0, NBYTES=0, RXNE/TXIS per
/// byte); with SBC=1 and NBYTES=0 the peripheral can stretch after every
/// byte, which is one of the shapes bench-proven dead on the polled path.
fn apply_no_stretch<R: I2cTargetRegs>() {
    let regs = R::target_regs();
    regs.cr1().modify(|w| w.set_pe(false));
    regs.cr1().modify(|w| {
        w.set_nostretch(true);
        w.set_sbc(false);
        w.set_addrie(true);
        w.set_txie(true);
        w.set_rxie(true);
        w.set_stopie(true);
        w.set_errie(true);
        w.set_pe(true);
    });
}

/// Flush a stale TXDR preload (STM32H5 quirk: write 1 to TXE in ISR).
fn flush_hw_txdr<R: I2cTargetRegs>() {
    R::target_regs().isr().write(|w| w.set_txe(true));
}

/// Pump transaction phase tracked by `service_once` (the pump ISR itself is
/// phase-blind: it only moves bytes).
#[derive(Clone, Copy, PartialEq, Eq)]
enum PumpPhase {
    /// No transaction in flight.
    Idle,
    /// ADDR(write) consumed; ring bytes accumulate until STOPF or the next
    /// ADDR (repeated START) completes the frame.
    WriteInFlight,
}

/// Blocking-first STM32H5 I2C target adapter around the register-pointer
/// server.
///
/// Owns the embassy `I2c` driver in slave/multimaster mode (no-stretch,
/// SBC mode on) and a [`RegServer`] by value; the application task
/// interleaves duty-cycle work with [`Stm32I2cTarget::service_once`] calls and
/// publishes telemetry between them via [`Stm32I2cTarget::server_mut`]
/// (design D4: the table is only touched from the single application task).
///
/// Upstream Reference: `ref/embassy/embassy-stm32/src/i2c/v2.rs`
/// (`into_slave_multimaster` / `blocking_listen` /
/// `blocking_respond_to_{write,read}`), `ref/katapult/src/i2c_target.c`
/// (pin/profile-compatible boot-window coexistence).
pub struct Stm32I2cTarget<'d, C, const CAP: usize, const MAX_ENTRIES: usize> {
    i2c: I2c<'d, Blocking, MultiMaster>,
    server: RegServer<C, CAP, MAX_ENTRIES>,
    write_buf: [u8; WRITE_BUF_LEN],
    pending_write_len: usize,
    read_buf: [u8; READ_WINDOW],
    addr7: u8,
    /// IRQ pump RX ring (ISR producer, `service_once` consumer).
    rx_ring: [u8; PUMP_RX_CAP],
    rx_head: usize,
    rx_tail: usize,
    /// IRQ pump TX staging ring (`service_once` producer, ISR consumer).
    tx_ring: [u8; PUMP_TX_CAP],
    tx_head: usize,
    tx_tail: usize,
    /// Arming flag for [`Stm32I2cTarget::pump_isr`]: cleared by
    /// `rearm_pump`'s callers around peripheral resets; set once the pump
    /// CR1 configuration is in place.
    pump_active: bool,
    phase: PumpPhase,
    /// A read prefill is staged and being clocked out by the master.
    tx_active: bool,
    /// Prefill length of the in-flight read (see read prefill policy).
    tx_requested: usize,
    /// Register pointer latched at prefill time (short-master re-latch base).
    tx_ptr: usize,
    /// Map extent captured at prefill time (re-latch bound).
    tx_extent: usize,
    /// Staged bytes the ISR has moved into TXDR for the in-flight read;
    /// the delivered count at finalization clamps this to `tx_requested`.
    tx_sent: usize,
    /// Set by `prefill_read` after preloading TXDR + `tx_ring`, cleared when
    /// `ADDR(Read)` claims the prefill or `pump_isr` begins popping bytes.
    tx_fresh: bool,
    /// Optional raw-frame observer invoked before the register server sees a
    /// write frame (see [`WriteFrameHook`]).
    write_hook: Option<WriteFrameHook>,
    /// Optional context-capable raw-frame observer (see
    /// [`WriteFrameHookCtx`]).
    write_hook_ctx: Option<WriteFrameHookCtx<C>>,
    /// Armed BareBoot target: when set, a one-byte `0xF0` write triggers
    /// handsfree entry before any hook or register-server processing.
    #[cfg(feature = "bareboot")]
    bootloader_target: Option<BootTarget>,
}

impl<'d, C, const CAP: usize, const MAX_ENTRIES: usize> Stm32I2cTarget<'d, C, CAP, MAX_ENTRIES> {
    /// Binds the (already master-initialized) I2C driver to the target address,
    /// switching it into slave/multimaster mode **no-stretch**.
    ///
    /// `addr7` is validated against the reserved I2C/I3C address space *before*
    /// any bus state changes (spec: *Address Validation for Manual
    /// Assignment*); the general-call address is always disabled. The
    /// peripheral instance `R` identifies the PAC register block used to set
    /// `CR1.NOSTRETCH` (and by [`Stm32I2cTarget::service_once`]'s idle probe):
    /// embassy's `into_slave_multimaster` hardcodes `set_nostretch(false)`
    /// and its `SlaveAddrConfig` exposes no no-stretch knob, so the bit is
    /// set via PAC here, sequenced `PE = 0 → NOSTRETCH/SBC → PE = 1` before
    /// this constructor returns (i.e. before the caller enables the I2C
    /// event/error interrupts), so it cannot race peripheral enable or a
    /// live transaction.
    pub fn new<R: I2cTargetRegs>(
        i2c: I2c<'d, Blocking, Master>,
        addr7: u8,
        server: RegServer<C, CAP, MAX_ENTRIES>,
    ) -> Result<Self, Error> {
        validate_address(addr7)?;
        let i2c = i2c.into_slave_multimaster(SlaveAddrConfig::basic(addr7));
        apply_no_stretch::<R>();
        Ok(Self {
            i2c,
            server,
            write_buf: [0u8; WRITE_BUF_LEN],
            pending_write_len: 0,
            read_buf: [0u8; READ_WINDOW],
            addr7,
            rx_ring: [0u8; PUMP_RX_CAP],
            rx_head: 0,
            rx_tail: 0,
            tx_ring: [0u8; PUMP_TX_CAP],
            tx_head: 0,
            tx_tail: 0,
            // `apply_no_stretch` above already installed the pump CR1
            // (interrupt enables included), so the pump is live on return.
            pump_active: true,
            phase: PumpPhase::Idle,
            tx_active: false,
            tx_requested: 0,
            tx_ptr: 0,
            tx_extent: 0,
            tx_sent: 0,
            tx_fresh: false,
            write_hook: None,
            write_hook_ctx: None,
            #[cfg(feature = "bareboot")]
            bootloader_target: None,
        })
    }

    /// The validated 7-bit target address the bus answers at.
    pub fn address(&self) -> u8 {
        self.addr7
    }

    /// Installs (or clears with `None`) a raw write-frame callback that is
    /// invoked before the register server interprets the frame.
    ///
    /// See [`WriteFrameHook`] for the calling-context contract.
    pub fn set_write_frame_hook(&mut self, hook: Option<WriteFrameHook>) {
        self.write_hook = hook;
    }

    /// Installs (or clears with `None`) a context-capable raw write-frame
    /// callback. It is invoked after [`WriteFrameHook`] and before the register
    /// server, with a mutable reference to the map handler context.
    ///
    /// See [`WriteFrameHookCtx`] for the calling-context contract.
    pub fn set_write_frame_hook_ctx(&mut self, hook: Option<WriteFrameHookCtx<C>>) {
        self.write_hook_ctx = hook;
    }

    /// Arms BareBoot handsfree entry on a one-byte `0xF0` write frame.
    ///
    /// When armed, [`Stm32I2cTarget::service_once`] checks every received write
    /// frame with `barefoc_boot::trigger_i2c` **before** the user hooks and
    /// before `TargetTransport::on_write`. On a match it writes the cross-reset
    /// cookie and resets (never returns).
    ///
    /// # Interrupt context required
    ///
    /// `service_once` must be driven from interrupt context (see the loud note
    /// in the module docs and section 6 of
    /// `bareBoot/docs/handsfree-app-updates.md`); otherwise the strobe can be
    /// missed while a motor task monopolizes the cooperative executor.
    #[cfg(feature = "bareboot")]
    pub fn enable_bootloader(&mut self, target: BootTarget) {
        self.bootloader_target = Some(target);
    }

    /// Disarms BareBoot handsfree entry previously enabled via
    /// [`Stm32I2cTarget::enable_bootloader`].
    #[cfg(feature = "bareboot")]
    pub fn disable_bootloader(&mut self) {
        self.bootloader_target = None;
    }

    /// Shared view of the register server (telemetry publishing etc.).
    pub fn server(&self) -> &RegServer<C, CAP, MAX_ENTRIES> {
        &self.server
    }

    /// Mutable view of the register server — only between bus events, from
    /// the single application task (design D4).
    pub fn server_mut(&mut self) -> &mut RegServer<C, CAP, MAX_ENTRIES> {
        &mut self.server
    }

    /// Number of unconsumed RX bytes buffered in the IRQ pump ring.
    pub fn rx_buffered(&self) -> usize {
        (self.rx_head + PUMP_RX_CAP - self.rx_tail) % PUMP_RX_CAP
    }

    /// `true` when the pump is currently mid-write-frame (`WriteInFlight`).
    pub fn in_write_phase(&self) -> bool {
        self.phase == PumpPhase::WriteInFlight
    }

    /// `true` when a master transaction is in flight: ADDR pending, or the
    /// pump is tracking a write phase / staged read. (The pump clears ADDRF
    /// as soon as `service_once` consumes the match, so the flag alone
    /// under-reports in-flight state.)
    pub fn match_pending<R: I2cTargetRegs>(&self) -> bool {
        let _ = &self.i2c;
        R::target_regs().isr().read().addr()
            || self.phase != PumpPhase::Idle
            || self.tx_active
    }

    fn pump_reset(&mut self) {
        self.rx_head = 0;
        self.rx_tail = 0;
        self.tx_head = 0;
        self.tx_tail = 0;
        self.phase = PumpPhase::Idle;
        self.tx_active = false;
        self.tx_requested = 0;
        self.tx_ptr = 0;
        self.tx_extent = 0;
        self.tx_sent = 0;
        self.tx_fresh = false;
    }

    fn rx_push(&mut self, b: u8) -> bool {
        let next = (self.rx_head + 1) % PUMP_RX_CAP;
        if next == self.rx_tail {
            return false; // full: byte dropped (frame CRC/sync recovers)
        }
        self.rx_ring[self.rx_head] = b;
        self.rx_head = next;
        true
    }

    fn rx_pop(&mut self) -> Option<u8> {
        if self.rx_head == self.rx_tail {
            return None;
        }
        let b = self.rx_ring[self.rx_tail];
        self.rx_tail = (self.rx_tail + 1) % PUMP_RX_CAP;
        Some(b)
    }

    fn tx_pop(&mut self) -> Option<u8> {
        if self.tx_head == self.tx_tail {
            return None;
        }
        let b = self.tx_ring[self.tx_tail];
        self.tx_tail = (self.tx_tail + 1) % PUMP_TX_CAP;
        Some(b)
    }

    /// IRQ pump body: drain RXDR into the RX ring and refill TXDR from TX
    /// staging (0xFF pad once staging empties — the old filler semantics).
    /// ADDR/STOPF/NACKF/error flags are deliberately NOT cleared here;
    /// [`Stm32I2cTarget::service_once`] owns them via ICR.
    ///
    /// The caller must invoke this from the peripheral's EV/ER ISR (highest
    /// priority) and must guarantee it never runs concurrently with
    /// `service_once` — the runner serializes both through the same static
    /// target store with the task-side accessor masking interrupts.
    pub fn pump_isr<R: I2cTargetRegs>(&mut self) {
        if !self.pump_active {
            return;
        }
        let regs = R::target_regs();
        let isr0 = regs.isr().read().0;
        // Whenever a new Write ADDR is pending, discard any orphaned bytes
        // from a prior incomplete transaction before draining the new RXDR.
        if (isr0 & ((1 << 3) | (1 << 16))) == (1 << 3) {
            self.rx_head = self.rx_tail;
        }
        let mut guard = 0u32;
        while regs.isr().read().rxne() && guard < 300 {
            let b = regs.rxdr().read().rxdata();
            let _ = self.rx_push(b);
            guard += 1;
        }
        // TX refill gated on CR1.TXIE: the prefill staging swap in
        // `service_once` runs with TXIE briefly off and must not interleave
        // with a pad/stale-byte refill.
        if regs.cr1().read().txie() {
            let mut guard = 0u32;
            while regs.isr().read().txis() && guard < 300 {
                match self.tx_pop() {
                    Some(b) => {
                        self.tx_sent += 1;
                        regs.txdr().write(|w| w.set_txdata(b));
                    }
                    None if self.tx_active && self.tx_sent >= self.tx_requested => {
                        regs.txdr().write(|w| w.set_txdata(0xFF));
                    }
                    None => {
                        // Mask TXIE so TXIS=1 does not re-trigger I2C2_EV at P0
                        // and starve P1/main before prefill_read() runs.
                        regs.cr1().modify(|w| w.set_txie(false));
                        break;
                    }
                }
                guard += 1;
            }
        }
    }

    /// Re-install the pump CR1 configuration and clear all pump state.
    /// Call after any out-of-band peripheral reset (e.g. the runner's RCC
    /// stuck-bus recovery, which restores only PE/TIMINGR/OAR1) — the
    /// immediate counterpart of `service_once`'s idle re-apply; the bus
    /// must be idle.
    pub fn rearm_pump<R: I2cTargetRegs>(&mut self) {
        apply_no_stretch::<R>();
        self.pump_reset();
        flush_hw_txdr::<R>();
        self.pump_active = true;
    }

    /// Stage a completed multi-byte write frame (`STOPF` with `> 2` RX bytes)
    /// from the RX ring into `write_buf` and clear `STOPF` immediately in P0,
    /// deferring hook/register-server application to [`apply_staged_write_frame`]
    /// in P1. Returns `true` if a frame was staged.
    #[inline(never)]
    fn clear_isr_flag<R: I2cTargetRegs>(mask: u32) {
        let regs = R::target_regs();
        regs.icr().write(|w| w.0 = mask);
        for _ in 0..64 {
            if (regs.isr().read().0 & mask) == 0 {
                break;
            }
        }
    }

    pub fn stage_write_frame<R: I2cTargetRegs>(&mut self) -> bool {
        let regs = R::target_regs();
        let isr = regs.isr().read();
        if !isr.stopf() || self.phase != PumpPhase::WriteInFlight || self.rx_buffered() <= 2 {
            return false;
        }
        Self::clear_isr_flag::<R>(1 << 5);
        if self.tx_active {
            self.clear_tx_staging::<R>();
        }
        self.phase = PumpPhase::Idle;
        self.pending_write_len = self.drain_rx_to_write_buf();
        true
    }

    #[inline(never)]
    fn drain_rx_to_write_buf(&mut self) -> usize {
        let mut bytes = 0usize;
        while bytes < self.write_buf.len() {
            match self.rx_pop() {
                Some(b) => {
                    self.write_buf[bytes] = b;
                    bytes += 1;
                }
                None => break,
            }
        }
        while self.rx_pop().is_some() {}
        bytes
    }

    /// Apply a write frame previously staged by [`stage_write_frame`].
    pub fn apply_staged_write_frame<R: I2cTargetRegs>(
        &mut self,
    ) -> Option<Result<ServiceOutcome, Error>> {
        let bytes = self.pending_write_len;
        if bytes == 0 {
            return None;
        }
        self.pending_write_len = 0;
        Some(self.process_write_buf::<R>(bytes))
    }

    /// Apply one completed write frame from the RX ring: strobe hook, user
    /// hooks, then the register server — exactly the old blocking ordering.
    /// Frames longer than the staging buffer keep the old drain semantics
    /// (first [`WRITE_BUF_LEN`] bytes applied, remainder discarded).
    fn apply_rx_frame<R: I2cTargetRegs>(&mut self) -> Result<ServiceOutcome, Error> {
        let bytes = self.drain_rx_to_write_buf();
        self.process_write_buf::<R>(bytes)
    }

    fn process_write_buf<R: I2cTargetRegs>(&mut self, bytes: usize) -> Result<ServiceOutcome, Error> {
        let frame = &self.write_buf[..bytes];

        // BareBoot handsfree strobe. Checked BEFORE the user hooks and
        // before the register server so an in-band strobe is never
        // mistaken for a register-pointer latch. `enter_bareboot`
        // diverges (system reset), so no register state is touched on
        // a match. MUST be serviced in interrupt context (see module
        // docs / doc section 6).
        #[cfg(feature = "bareboot")]
        if let Some(target) = self.bootloader_target {
            i2c_isr_strobe_hook(frame, target);
        }

        // Raw-frame observer (e.g. handsfree bootloader trigger). Runs in
        // the caller's context, before the register server would mistake
        // a one-byte command frame for a register-pointer latch. A hook
        // may reset the MCU and never return.
        let hook = self.write_hook;
        if let Some(hook) = hook {
            hook(frame);
        }

        // Context-capable observer, after the plain hook and before
        // the register server interprets the pointer byte.
        let hook_ctx = self.write_hook_ctx;
        if let Some(hook_ctx) = hook_ctx {
            let ctx = self.server.map_mut().handler();
            hook_ctx(frame, ctx);
        }

        match self.server.on_write(frame) {
            Ok(()) => {
                // In NOSTRETCH mode, preload TXDR immediately after a register-
                // pointer write (<= 2 bytes) so the following READ transaction
                // has byte 0 already in TXDR before SLA+R arrives. For payload
                // writes (> 2 bytes), invalidate any speculative prefill taken
                // at byte 2 so a following repeated-START read cannot serve
                // stale pre-write bytes.
                if bytes <= 2 {
                    let _ = self.prefill_read::<R>();
                } else if self.tx_active || self.tx_fresh {
                    self.clear_tx_staging::<R>();
                }
                Ok(ServiceOutcome::WritePhase { bytes })
            }
            // Rejected phase: consumed, error kept visible to the app.
            Err(error) => {
                if self.tx_active {
                    self.clear_tx_staging::<R>();
                }
                log_error!("i2c target: server rejected write phase (bytes={})", bytes);
                Ok(ServiceOutcome::WriteRejected { bytes, error })
            }
        }
    }

    /// Prefetch the read window from the latched pointer and stage it for
    /// clock-out by the pump ISR. Returns the preliminary `ReadPhase`
    /// (`delivered: 0`); the delivered count is finalized by
    /// `finalize_read` at STOPF/NACKF or a superseding repeated START.
    #[inline(never)]
    fn prefill_read<R: I2cTargetRegs>(&mut self) -> Result<ServiceOutcome, Error> {
        // Prefill policy (module docs): bounded by the map extent from the
        // latched pointer, so on_read cannot fail — BufferTooSmall is
        // structurally impossible and out-of-extent requests are
        // window-clamped to 0 (the 0xFF filler then covers the wire).
        let ptr = usize::from(self.server.map().pointer());
        let extent = self.server.map().extent();
        let requested = extent.saturating_sub(ptr).min(self.read_buf.len());
        let _ = self
            .server
            .on_read(requested, &mut self.read_buf[..requested])
            .unwrap_or(0);

        let regs = R::target_regs();
        // Staging swap under a critical section (masks P0 byte pump) + TXIE-off
        // window: the ISR must not refill TXDR or race CR1/ring pointers
        // mid-swap. The HW TXDR flush drops any byte preloaded by an earlier
        // aborted read.
        cortex_m::interrupt::free(|_| {
            regs.cr1().modify(|w| w.set_txie(false));
            self.tx_head = self.tx_tail;
            self.tx_sent = 0;
            flush_hw_txdr::<R>();
            // Inlined staging push (disjoint-field borrows: `read_buf` is read
            // while `tx_ring/head/tail` are written). `requested` ≤ READ_WINDOW
            // ≪ PUMP_TX_CAP, so the full case is unreachable here.
            let mut staged = 0usize;
            if requested > 0 {
                // Preload byte 0 directly into TXDR so NOSTRETCH mode does not
                // underrun (OVR) on the first clock before TXIS ISR fires.
                regs.txdr().write(|w| w.set_txdata(self.read_buf[0]));
                self.tx_sent = 1;
                staged = 1;
            }
            while staged < requested {
                let next = (self.tx_head + 1) % PUMP_TX_CAP;
                if next == self.tx_tail {
                    break;
                }
                self.tx_ring[self.tx_head] = self.read_buf[staged];
                self.tx_head = next;
                staged += 1;
            }
            self.tx_requested = requested;
            self.tx_ptr = ptr;
            self.tx_extent = extent;
            self.tx_active = true;
            self.tx_fresh = true;
            regs.cr1().modify(|w| w.set_txie(true));
        });
        Ok(ServiceOutcome::ReadPhase {
            requested,
            delivered: 0,
        })
    }

    /// Finalize the in-flight read at STOPF/NACKF (or a superseding repeated
    /// START): re-latch the pointer for a short master per the prefill
    /// policy and report the delivered count.
    /// Speculatively prefill TXDR + `tx_ring` from the first 2 buffered RX
    /// bytes (without consuming `rx_ring`) so a following Repeated START
    /// `ADDR(Read)` already has byte 0 in `TXDR` before `ADDR` arrives.
    pub fn speculative_prefill_from_rx2<R: I2cTargetRegs>(&mut self) {
        if self.phase != PumpPhase::WriteInFlight || self.tx_fresh || self.rx_buffered() != 2 {
            return;
        }
        let b0 = self.rx_ring[self.rx_tail];
        let b1 = self.rx_ring[(self.rx_tail + 1) % PUMP_RX_CAP];
        if self.server.on_write(&[b0, b1]).is_ok() {
            let _ = self.prefill_read::<R>();
        }
    }

    #[inline(never)]
    fn clear_tx_staging<R: I2cTargetRegs>(&mut self) {
        let regs = R::target_regs();
        cortex_m::interrupt::free(|_| {
            regs.cr1().modify(|w| w.set_txie(false));
            self.tx_head = self.tx_tail;
            flush_hw_txdr::<R>();
            regs.icr().write(|w| w.set_nackcf(true));
        });
        self.tx_active = false;
        self.tx_requested = 0;
        self.tx_sent = 0;
        self.tx_fresh = false;
    }

    /// Finalize the in-flight read at STOPF/NACKF (or a superseding repeated
    /// START): re-latch the pointer for a short master per the prefill
    /// policy and report the delivered count.
    fn finalize_read<R: I2cTargetRegs>(&mut self) -> ServiceOutcome {
        let requested = self.tx_requested;
        let regs = R::target_regs();
        // `tx_sent` counts bytes written to TXDR. When TXDR is still occupied
        // at finalization, that last write was never clocked out by the
        // master and must not be counted as delivered. This is exactly the
        // pointer-write-then-STOP case: the speculative prefill loaded byte 0
        // but no read phase followed, and the old `tx_sent` count made the
        // pointer advance by one for a read that never happened.
        let unclocked = if regs.isr().read().txe() { 0 } else { 1 };
        let delivered = self.tx_sent.saturating_sub(unclocked).min(requested);
        if delivered == 0 {
            // Nothing reached the wire: keep the staged window armed for the
            // read transaction that normally follows the pointer write. A
            // subsequent write address finalizes/re-stages it, so the staged
            // bytes can never be served against a stale pointer.
            cortex_m::interrupt::free(|_| {
                regs.icr().write(|w| w.set_nackcf(true));
            });
            return ServiceOutcome::ReadPhase { requested, delivered: 0 };
        }
        let mut clear = true;
        if delivered < requested {
            // Short master: reposition the register pointer and prefill the
            // next window into TXDR so a following standalone ADDR(Read)
            // does not underrun in NOSTRETCH mode.
            let next = self.tx_ptr + delivered;
            if next < self.tx_extent
                && usize::from(self.server.map().pointer()) == self.tx_ptr + requested
            {
                let ptr_bytes = [(next >> 8) as u8, next as u8];
                if self.server.on_write(&ptr_bytes).is_ok() {
                    let _ = self.prefill_read::<R>();
                    clear = false;
                }
            }
        }
        if clear {
            self.clear_tx_staging::<R>();
        }
        ServiceOutcome::ReadPhase { requested, delivered }
    }

    /// Consumes at most one completed pump event (non-blocking): address
    /// matches are consumed into the phase state, write frames are applied
    /// when STOPF or a repeated START completes them, and read prefills are
    /// staged for the pump ISR (their `delivered` count is finalized at
    /// STOPF/NACKF by a later call — the prefill call itself reports
    /// `delivered: 0`). Drive it from the same ISR context as
    /// [`Stm32I2cTarget::pump_isr`] after pumping bytes, looping until
    /// `Idle` (a repeated-START write→read sequence needs two calls:
    /// `WritePhase`, then the `ReadPhase` prefill).
    ///
    /// # Interrupt context (BareBoot strobe)
    ///
    /// If [`Stm32I2cTarget::enable_bootloader`] was called, this method MUST be
    /// driven from interrupt context (InterruptExecutor / I2C event ISR) so the
    /// one-byte `0xF0` strobe preempts a starved motor task. See the module
    /// docs and section 6 of `bareBoot/docs/handsfree-app-updates.md`.
    ///
    /// - No event pending → [`ServiceOutcome::Idle`] immediately.
    /// - Completed write frame → applied via [`TargetTransport::on_write`]
    ///   (strobe/hooks first, exactly as the old blocking path); a server
    ///   rejection is consumed on the wire and surfaced via
    ///   [`ServiceOutcome::WriteRejected`].
    /// - Read address → the response window is prefetched under the documented
    ///   policy and staged via [`TargetTransport::on_read`].
    pub fn service_once<R: I2cTargetRegs>(&mut self) -> Result<ServiceOutcome, Error> {
        // ISR snapshot: side-effect-free; ADDR/STOPF/NACKF/error bits are
        // owned by this function (cleared via ICR below), never by the pump.
        let regs = R::target_regs();
        let isr = regs.isr().read();
        // Re-apply the pump CR1 if an out-of-band peripheral reset (e.g. the
        // runner's RCC stuck-SDA recovery, which only restores
        // PE/TIMINGR/OAR1) cleared it. Only on an idle bus (!ADDR && !BUSY)
        // so the PE toggle cannot abort a live transaction; the config is
        // normally already in place (see `new`) and this is then just the
        // CR1 read. Pump state resets with it (the reset dropped any
        // in-flight bytes anyway).
        if !regs.cr1().read().nostretch() && !isr.addr() && !isr.busy() {
            apply_no_stretch::<R>();
            self.pump_reset();
            self.pump_active = true;
        }
        // In NOSTRETCH mode, OVR latches on TX underrun when a master clocks
        // a read before TXDR is loaded; clear OVRCF without resetting the bus.
        if isr.ovr() {
            if (isr.0 & (1 << 16)) == 0 {
                self.rx_head = self.rx_tail;
                self.phase = PumpPhase::Idle;
            }
            regs.icr().write(|w| w.set_ovrcf(true));
        }
        let bus_err = isr.berr() || isr.arlo() || isr.pecerr() || isr.timeout();
        if bus_err && !isr.addr() && self.phase == PumpPhase::Idle && !self.tx_active {
            // Latched bus-error flags (BERR/ARLO/OVR/PECERR/TIMEOUT) must be
            // cleared even when nothing else is pending: with ERRIE armed
            // they re-trigger I2C_EV/I2C_ER forever (the loop breaks on Idle
            // without ever consuming them), starving every lower-priority
            // context until the watchdog resets the chip — observed on
            // hardware after a bootloader->app takeover glitch latched BERR.
            regs.icr().write(|w| w.0 = 0xFFFF_FFFF);
            self.rx_head = self.rx_tail;
            return Ok(ServiceOutcome::Idle);
        }

        if isr.addr() {
            if bus_err {
                // Error latched against a live match: discard the transaction
                // (the all-ones ICR write also clears ADDRF) and surface the
                // bus fault, mirroring the old blocking-path `Err` that made
                // the runner reinitialize the peripheral.
                regs.icr().write(|w| w.0 = 0xFFFF_FFFF);
                self.pump_reset();
                return Err(Error::Bus(i2c::Error::Bus));
            }
            let read_dir = isr.dir() == pac::i2c::vals::Dir::Read;
            if read_dir && (self.phase == PumpPhase::WriteInFlight || self.rx_head != self.rx_tail) {
                // Repeated START terminates a write phase (pointer latch).
                // Prepare/keep TXDR preloaded BEFORE clearing ADDRCF so
                // NOSTRETCH mode does not clock out an underrun 0xFF while the
                // write frame is applied.
                self.phase = PumpPhase::Idle;
                if self.tx_fresh && self.rx_buffered() == 2 {
                    self.tx_fresh = false;
                    let bytes = self.drain_rx_to_write_buf();
                    Self::clear_isr_flag::<R>(1 << 3);
                    return Ok(ServiceOutcome::WritePhase { bytes });
                }
                let write_outcome = self.apply_rx_frame::<R>()?;
                if !self.tx_fresh {
                    // Only prefill when `process_write_buf` did not already
                    // prefill (e.g. write frames longer than 2 bytes). Calling
                    // `prefill_read` twice would advance the auto-increment
                    // pointer past the target register and flush TXDR mid-read.
                    let _ = self.prefill_read::<R>()?;
                }
                self.tx_fresh = false;
                Self::clear_isr_flag::<R>(1 << 3);
                return Ok(write_outcome);
            }
            Self::clear_isr_flag::<R>(1 << 3);
            if read_dir && self.tx_active {
                if self.tx_fresh {
                    self.tx_fresh = false;
                    return Ok(ServiceOutcome::ReadPhase {
                        requested: self.tx_requested,
                        delivered: 0,
                    });
                }
                let _ = self.finalize_read::<R>();
                return self.prefill_read::<R>();
            }
            if read_dir {
                return self.prefill_read::<R>();
            }
            if self.tx_active {
                self.clear_tx_staging::<R>();
            }
            self.phase = PumpPhase::WriteInFlight;
            return Ok(ServiceOutcome::Idle);
        }

        if isr.stopf() {
            Self::clear_isr_flag::<R>(1 << 5);
            if self.phase == PumpPhase::WriteInFlight {
                if self.tx_active {
                    if self.rx_buffered() > 2 {
                        self.clear_tx_staging::<R>();
                    } else {
                        let _ = self.finalize_read::<R>();
                    }
                }
                self.phase = PumpPhase::Idle;
                return self.apply_rx_frame::<R>();
            }
            if self.tx_active {
                return Ok(self.finalize_read::<R>());
            }
        } else if isr.nackf() {
            Self::clear_isr_flag::<R>(1 << 4);
            if self.tx_active {
                return Ok(self.finalize_read::<R>());
            }
        }
        Ok(ServiceOutcome::Idle)
    }

    /// Convenience blocking loop for the simplest apps: drives
    /// [`service_once`] forever, logging (when `defmt` is enabled) per-event
    /// bus faults. For motor-duty integration prefer the granular
    /// [`service_once`] inside the single application task loop instead.
    pub fn run_forever<R: I2cTargetRegs>(mut self) -> ! {
        loop {
            if self.service_once::<R>().is_err() {
                // Bus-level fault: pump state already reset by `service_once`;
                // log and keep listening (a wedged bus needs a re-init task).
                log_error!("i2c target: bus-level fault in service loop");
            }
        }
    }
}

/// Rejects reserved I2C/I3C addresses at bind time (spec: *Address Validation
/// for Manual Assignment*):
///
/// - `0x00` — general call (also always disabled on the wire),
/// - `0x01`–`0x07` — CBUS / reserved low addresses,
/// - `0x78`–`0x7B` — I3C fixed/legacy block (10-bit header range),
/// - `0x7C`–`0x7D` — I3C device-ID range,
/// - `0x7E` / `0x7F` — I3C broadcast / controller-start addresses.
pub(crate) fn validate_address(addr7: u8) -> Result<(), Error> {
    match addr7 {
        0x00 | 0x01..=0x07 | 0x78..=0x7B | 0x7C..=0x7D | 0x7E..=0x7F => Err(Error::ReservedAddress),
        _ => Ok(()),
    }
}

/// Peripheral ISR strobe hook for I2C targets.
///
/// Evaluates an incoming write frame immediately in ISR context. If the frame is
/// a single-byte `0xF0` or a write of `0xF0` to `RebootCommand` (`0x63` / `0x0063` / `0x0123`),
/// this invokes `enter_bareboot` directly, preempting cooperative application tasks.
#[cfg(feature = "bareboot")]
pub fn i2c_isr_strobe_hook(frame: &[u8], target: BootTarget) -> bool {
    if bareboot_helper::trigger_i2c(frame)
        || (frame.len() >= 2 && frame[0] == 0x63 && frame[1] == bareboot_helper::I2C_CMD_ENTER_BOOTLOADER)
        || (frame.len() >= 3 && frame[0] == 0x00 && frame[1] == 0x63 && frame[2] == bareboot_helper::I2C_CMD_ENTER_BOOTLOADER)
        || (frame.len() >= 3 && frame[0] == 0x01 && frame[1] == 0x23 && frame[2] == bareboot_helper::I2C_CMD_ENTER_BOOTLOADER)
    {
        crate::bootloader::enter_bareboot(target);
    }
    false
}

/// Peripheral ISR strobe hook for I3C CCC and data frames.
#[cfg(feature = "bareboot")]
pub fn i3c_isr_strobe_hook(byte_or_ccc: u8, defining: Option<u8>, target: BootTarget) -> bool {
    let triggered = match defining {
        Some(def) => bareboot_helper::trigger_i3c_ccc(byte_or_ccc, def),
        None => bareboot_helper::trigger_i3c_byte(byte_or_ccc),
    };
    if triggered {
        crate::bootloader::enter_bareboot(target);
    }
    false
}
