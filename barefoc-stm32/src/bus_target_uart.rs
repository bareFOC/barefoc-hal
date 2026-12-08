//! STM32H5 hardware USART1 target driver with BareBoot in-band bootloader
//! detection (`bareboot_helper::trigger_uart` and BareBoot `CONNECT` frame)
//! and ASCII line reception for Commander/host diagnostics.
//!
//! Hardened against UART lockouts:
//! - Enables the 8-byte hardware RX/TX FIFO (`FIFOEN = 1`) so motor/ISR jitter
//!   never causes overrun (`ORE`) at 250 kbaud or higher.
//! - Clears `PE | FE | NE | ORE` on every poll/ISR so line noise or baud
//!   glitches can never wedge `RXNE`.
//! - Detects both `bareboot_helper::SERIAL_BL_REQ` and the 8-byte BareBoot
//!   `CONNECT` frame (`01 88 11 00 F1 7C 99 03`) so any host flasher can
//!   re-enter the bootloader without SWD.

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_stm32::pac;

/// BareBoot / Katapult 8-byte `CONNECT` frame (`[0x01, 0x88, 0x11, 0x00, CRC16, 0x99, 0x03]`).
const CONNECT_FRAME: [u8; 8] = [0x01, 0x88, 0x11, 0x00, 0xF1, 0x7C, 0x99, 0x03];

/// Outcome of polling the hardware UART target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UartServiceOutcome {
    /// No complete line or bootloader trigger yet.
    None,
    /// Complete ASCII command line available in `line_buf()[..len]`.
    Line(usize),
    /// In-band bootloader entry request (`SERIAL_BL_REQ` or `CONNECT` frame) detected.
    EnterBootloader,
}

static BOOTLOADER_REQUESTED: AtomicBool = AtomicBool::new(false);

/// Returns `true` if the UART ISR/driver has latched an in-band bootloader request.
#[inline]
pub fn bootloader_requested() -> bool {
    BOOTLOADER_REQUESTED.load(Ordering::Acquire)
}

/// Hardware USART1 target on `PB6` (TX, AF7) / `PB7` (RX, AF7) for STM32H5.
pub struct Stm32UartTarget {
    bl_window: [u8; 32],
    bl_len: usize,
    line_buf: [u8; 64],
    line_len: usize,
    error_count: u32,
}

impl Stm32UartTarget {
    /// Initialize USART1 on PB6 (TX, AF7) / PB7 (RX, AF7) at `bitrate` bps.
    pub fn new(bitrate: u32) -> Self {
        let pclk2_hz = embassy_stm32::rcc::frequency::<embassy_stm32::peripherals::USART1>().0;
        let brr = (pclk2_hz / bitrate.max(1200)).max(16);

        // Enable GPIOB and USART1 clocks.
        pac::RCC.ahb2enr().modify(|w| w.set_gpioben(true));
        pac::RCC.apb2enr().modify(|w| w.set_usart1en(true));
        cortex_m::asm::dsb();

        // Configure PB6 (TX) and PB7 (RX) as AF7, push-pull, very-high speed, pull-up.
        let gpiob = pac::GPIOB;
        gpiob.otyper().modify(|w| {
            w.set_ot(6, pac::gpio::vals::Ot::PushPull);
            w.set_ot(7, pac::gpio::vals::Ot::PushPull);
        });
        gpiob.ospeedr().modify(|w| {
            w.set_ospeedr(6, pac::gpio::vals::Ospeedr::VeryHighSpeed);
            w.set_ospeedr(7, pac::gpio::vals::Ospeedr::VeryHighSpeed);
        });
        gpiob.pupdr().modify(|w| {
            w.set_pupdr(6, pac::gpio::vals::Pupdr::PullUp);
            w.set_pupdr(7, pac::gpio::vals::Pupdr::PullUp);
        });
        gpiob.afr(0).modify(|w| {
            w.set_afr(6, 7);
            w.set_afr(7, 7);
        });
        gpiob.moder().modify(|w| {
            w.set_moder(6, pac::gpio::vals::Moder::Alternate);
            w.set_moder(7, pac::gpio::vals::Moder::Alternate);
        });

        let usart = pac::USART1;
        // Disable USART before writing BRR.
        usart.cr1().write(|w| w.0 = 0);
        usart.cr2().write(|w| w.0 = 0);
        usart.cr3().write(|w| w.0 = 0);
        usart.brr().write(|w| w.set_brr(brr as u16));
        usart.icr().write(|w| w.0 = 0xFFFF_FFFF);
        // Enable UE | RE | TE | FIFOEN (bit 29). (Polled by task; no RXNEIE so embassy bind_interrupts doesn't contend.)
        usart.cr1().write(|w| {
            w.set_ue(true);
            w.set_re(true);
            w.set_te(true);
            w.set_fifoen(true);
        });

        BOOTLOADER_REQUESTED.store(false, Ordering::Release);

        Self {
            bl_window: [0; 32],
            bl_len: 0,
            line_buf: [0; 64],
            line_len: 0,
            error_count: 0,
        }
    }

    /// Borrow the latest complete ASCII line buffer.
    pub fn line_buf(&self) -> &[u8] {
        &self.line_buf
    }

    /// Number of cleared framing/overrun/noise/parity errors since boot.
    pub fn error_count(&self) -> u32 {
        self.error_count
    }

    /// Write raw bytes out of USART1 TX.
    pub fn write_bytes(&mut self, data: &[u8]) {
        let usart = pac::USART1;
        for &b in data {
            let mut spins = 0u32;
            while !usart.isr().read().txe() && spins < 200_000 {
                spins += 1;
            }
            usart.tdr().write(|w| w.set_dr(b as u16));
        }
    }

    /// Poll RX FIFO, clear any sticky line errors, and detect bootloader triggers or ASCII lines.
    pub fn poll(&mut self) -> UartServiceOutcome {
        let usart = pac::USART1;
        let isr = usart.isr().read();
        let errs = isr.0 & 0x0F; // PE | FE | NE | ORE
        if errs != 0 {
            usart.icr().write(|w| w.0 = errs);
            self.error_count = self.error_count.saturating_add(1);
        }

        let mut completed_line: Option<usize> = None;
        while usart.isr().read().rxne() {
            let b = (usart.rdr().read().dr() & 0xFF) as u8;

            // Update 32-byte sliding window for in-band bootloader detection.
            if self.bl_len < self.bl_window.len() {
                self.bl_window[self.bl_len] = b;
                self.bl_len += 1;
            } else {
                self.bl_window.copy_within(1.., 0);
                self.bl_window[31] = b;
            }
            let win = &self.bl_window[..self.bl_len];
            if bareboot_helper::trigger_uart(win)
                || (win.len() >= CONNECT_FRAME.len()
                    && win[win.len() - CONNECT_FRAME.len()..] == CONNECT_FRAME)
            {
                BOOTLOADER_REQUESTED.store(true, Ordering::Release);
                return UartServiceOutcome::EnterBootloader;
            }

            // Accumulate ASCII Commander line (ignore binary non-printable noise).
            if b == b'\r' || b == b'\n' {
                if self.line_len > 0 && completed_line.is_none() {
                    completed_line = Some(self.line_len);
                    self.line_len = 0;
                }
            } else if b.is_ascii_graphic() || b == b' ' {
                if self.line_len < self.line_buf.len() {
                    self.line_buf[self.line_len] = b;
                    self.line_len += 1;
                } else {
                    self.line_len = 0;
                }
            }
        }

        match completed_line {
            Some(n) => UartServiceOutcome::Line(n),
            None => UartServiceOutcome::None,
        }
    }
}
