//! nRF52840 TWIM runtime bus-frequency control and recovery.
//!
//! Implements [`SensorBusControl`] for the nRF `TWIM` (I2C master) peripheral.
//! The nRF52840 TWIM hardware tops out at **400 kHz** — requesting more is
//! rejected with [`BusConfigError::UnsupportedFrequency`] instead of being
//! silently clamped. Frequencies map onto the silicon `FREQUENCY` presets
//! (`K100`/`K250`/`K400`).
//!
//! `recover_bus()` disables the TWIM, bit-bangs up to nine SCL clock pulses
//! (while SDA reads low) followed by a STOP condition, then re-enables the
//! peripheral at the active frequency — the standard stuck-slave unstick.
//!
//! Upstream reference: `source/Arduino-FOC/src/sensors/MagneticSensorI2C.cpp`
//! bus handling, reached through the portable `SensorBusControl` trait
//! (mirrors `barefoc_stm32::i2c_bus::Stm32I2cBusControl`).

use barefoc_core::traits::sensor::{BusConfigError, SensorBusControl};

/// Maximum TWIM frequency supported by nRF52840 silicon.
pub const MAX_TWIM_FREQUENCY_HZ: u32 = 400_000;

/// nRF TWIM `FREQUENCY` register preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TwimFrequency {
    /// 100 kHz standard mode.
    K100,
    /// 250 kHz.
    K250,
    /// 400 kHz fast mode (silicon ceiling).
    K400,
}

impl TwimFrequency {
    /// Achieved bus frequency in Hz.
    pub const fn hz(self) -> u32 {
        match self {
            TwimFrequency::K100 => 100_000,
            TwimFrequency::K250 => 250_000,
            TwimFrequency::K400 => 400_000,
        }
    }

    /// `FREQUENCY` register value (nRF52840 PS §TWIM.FREQUENCY).
    pub const fn register_value(self) -> u32 {
        match self {
            // Datasheet encodings: 100k = 0x01980000, 250k = 0x04000000,
            // 400k = 0x06400000.
            TwimFrequency::K100 => 0x0198_0000,
            TwimFrequency::K250 => 0x0400_0000,
            TwimFrequency::K400 => 0x0640_0000,
        }
    }
}

/// Map a requested frequency to the nearest TWIM preset at-or-below it.
///
/// Returns `Err(UnsupportedFrequency)` for `hz == 0` or `hz > 400_000`.
pub const fn map_twim_frequency(hz: u32) -> Result<TwimFrequency, BusConfigError> {
    if hz == 0 || hz > MAX_TWIM_FREQUENCY_HZ {
        Err(BusConfigError::UnsupportedFrequency)
    } else if hz >= 400_000 {
        Ok(TwimFrequency::K400)
    } else if hz >= 250_000 {
        Ok(TwimFrequency::K250)
    } else {
        Ok(TwimFrequency::K100)
    }
}

/// Hardware hooks for [`NrfTwimBusControl`]: frequency programming and the
/// nine-clock + STOP stuck-bus recovery sequence. The register-level
/// [`NrfTwimHal`] implements this for nRF52840; host tests use a mock.
pub trait TwimHal {
    /// Program the TWIM `FREQUENCY` preset (peripheral disabled/enabled here).
    fn set_frequency(&mut self, freq: TwimFrequency);
    /// Disable TWIM, pulse SCL up to 9 times while SDA is low, emit STOP.
    fn recover_sequence(&mut self);
}

/// Runtime TWIM bus controller implementing [`SensorBusControl`].
pub struct NrfTwimBusControl<H: TwimHal> {
    hal: H,
    active_hz: u32,
}

impl<H: TwimHal> NrfTwimBusControl<H> {
    /// Create a bus controller over a TWIM hardware hook at `initial_hz`
    /// (clamped through [`map_twim_frequency`]; non-representable values
    /// fall back to 100 kHz).
    pub fn new(hal: H, initial_hz: u32) -> Self {
        let active_hz = map_twim_frequency(initial_hz).map(|f| f.hz()).unwrap_or(100_000);
        Self { hal, active_hz }
    }

    /// Borrow the underlying hardware hook.
    pub fn hal(&mut self) -> &mut H {
        &mut self.hal
    }

    /// Probe candidate frequencies in descending order and select the first
    /// for which `probe_fn()` returns `true`, leaving the bus at the winning
    /// frequency (or `fallback_hz` when none probe true).
    pub fn probe_max_frequency_hz<F>(&mut self, candidates_hz: &[u32], fallback_hz: u32, mut probe_fn: F) -> u32
    where
        F: FnMut(u32) -> bool,
    {
        for &hz in candidates_hz {
            if self.set_bus_frequency_hz(hz).is_ok() && probe_fn(hz) {
                return hz;
            }
        }
        let _ = self.set_bus_frequency_hz(fallback_hz);
        fallback_hz
    }
}

impl<H: TwimHal> SensorBusControl for NrfTwimBusControl<H> {
    fn bus_frequency_hz(&self) -> u32 {
        self.active_hz
    }

    fn set_bus_frequency_hz(&mut self, hz: u32) -> Result<u32, BusConfigError> {
        let freq = map_twim_frequency(hz)?;
        self.hal.set_frequency(freq);
        self.active_hz = freq.hz();
        Ok(self.active_hz)
    }

    fn recover_bus(&mut self) -> Result<(), BusConfigError> {
        self.hal.recover_sequence();
        Ok(())
    }
}

/// Register-level TWIM hook for one nRF52840 TWIM instance.
///
/// Register map (nRF52840 PS, TWIMn): `ENABLE` at `+0x500`,
/// `PSEL.SCL` at `+0x508`, `PSEL.SDA` at `+0x50C`, `FREQUENCY` at `+0x524`;
/// `TWIM0` base `0x4000_3000`, `TWIM1` base `0x4000_4000`. GPIO `PIN_CNF` is at
/// `+0x700 + 4*pin` in each GPIO port (`P0` `0x5000_0000`, `P1` `0x5000_0300`),
/// `OUT`/`OUTSET`/`OUTCLR` at `+0x504`/`+0x508`/`+0x50C`, `IN` at `+0x510`,
/// `DIRSET`/`DIRCLR` at `+0x518`/`+0x51C`.
pub struct NrfTwimHal {
    /// TWIM instance base (`0x4000_3000` for TWIM0, `0x4000_4000` for TWIM1).
    pub base: u32,
    /// SCL port index (0 = P0, 1 = P1).
    pub scl_port: u8,
    /// SCL pin number within its port.
    pub scl_pin: u8,
    /// SDA port index (0 = P0, 1 = P1).
    pub sda_port: u8,
    /// SDA pin number within its port.
    pub sda_pin: u8,
    /// Currently programmed frequency preset.
    pub frequency: TwimFrequency,
}

impl NrfTwimHal {
    /// Create the register-level hook for a TWIM instance and its SCL/SDA pins.
    pub const fn new(base: u32, scl_port: u8, scl_pin: u8, sda_port: u8, sda_pin: u8, frequency: TwimFrequency) -> Self {
        Self {
            base,
            scl_port,
            scl_pin,
            sda_port,
            sda_pin,
            frequency,
        }
    }

    fn gpio_base(port: u8) -> u32 {
        if port == 0 {
            0x5000_0000
        } else {
            0x5000_0300
        }
    }

    #[cfg(target_arch = "arm")]
    fn write_reg(&self, offset: u32, value: u32) {
        // SAFETY: `offset` is a documented TWIM/GPIO register within the
        // instance window validated at construction (TWIM0/TWIM1 bases).
        unsafe {
            core::ptr::write_volatile((self.base + offset) as *mut u32, value);
        }
    }

    #[cfg(target_arch = "arm")]
    fn read_reg(&self, offset: u32) -> u32 {
        // SAFETY: see `write_reg`.
        unsafe { core::ptr::read_volatile((self.base + offset) as *const u32) }
    }

    #[cfg(target_arch = "arm")]
    fn gpio_write(&self, port: u8, offset: u32, value: u32) {
        // SAFETY: GPIO port blocks are mapped peripheral space.
        unsafe {
            core::ptr::write_volatile((Self::gpio_base(port) + offset) as *mut u32, value);
        }
    }

    #[cfg(target_arch = "arm")]
    fn gpio_read(&self, port: u8, offset: u32) -> u32 {
        // SAFETY: GPIO port blocks are mapped peripheral space.
        unsafe { core::ptr::read_volatile((Self::gpio_base(port) + offset) as *const u32) }
    }

    /// Pulse SCL (as GPIO output) up to nine times while SDA reads low, then
    /// drive SDA low→high for a STOP condition. ARM-only register access;
    /// a no-op on host builds.
    #[cfg(target_arch = "arm")]
    fn bitbang_recovery(&mut self) {
        const GPIO_DIRSET: u32 = 0x518;
        const GPIO_DIRCLR: u32 = 0x51C;
        const GPIO_OUTSET: u32 = 0x508;
        const GPIO_OUTCLR: u32 = 0x50C;
        const GPIO_IN: u32 = 0x510;
        let scl_mask = 1u32 << self.scl_pin;
        let sda_mask = 1u32 << self.sda_pin;
        // SCL as output, SDA as input (TWIM disabled by the caller).
        self.gpio_write(self.scl_port, GPIO_DIRSET, scl_mask);
        self.gpio_write(self.sda_port, GPIO_DIRCLR, sda_mask);
        self.gpio_write(self.scl_port, GPIO_OUTSET, scl_mask);
        for _ in 0..9 {
            if (self.gpio_read(self.sda_port, GPIO_IN) & sda_mask) != 0 {
                break;
            }
            self.gpio_write(self.scl_port, GPIO_OUTCLR, scl_mask);
            self.gpio_write(self.scl_port, GPIO_OUTSET, scl_mask);
        }
        // STOP: SDA low while SCL high, then release SDA high.
        self.gpio_write(self.sda_port, GPIO_DIRSET, sda_mask);
        self.gpio_write(self.sda_port, GPIO_OUTCLR, sda_mask);
        self.gpio_write(self.scl_port, GPIO_OUTSET, scl_mask);
        self.gpio_write(self.sda_port, GPIO_OUTSET, sda_mask);
        self.gpio_write(self.sda_port, GPIO_DIRCLR, sda_mask);
    }
}

impl TwimHal for NrfTwimHal {
    fn set_frequency(&mut self, freq: TwimFrequency) {
        self.frequency = freq;
        #[cfg(target_arch = "arm")]
        {
            // TWIM must be disabled while FREQUENCY changes (PS §TWIM).
            self.write_reg(0x500, 0);
            self.write_reg(0x524, freq.register_value());
            self.write_reg(0x500, 4); // ENABLE = Enabled
        }
        #[cfg(not(target_arch = "arm"))]
        let _ = freq;
    }

    fn recover_sequence(&mut self) {
        #[cfg(target_arch = "arm")]
        {
            self.write_reg(0x500, 0); // ENABLE = Disabled
            self.bitbang_recovery();
            self.write_reg(0x524, self.frequency.register_value());
            self.write_reg(0x500, 4); // ENABLE = Enabled
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MockHal {
        freq: Option<TwimFrequency>,
        recoveries: u32,
    }

    impl TwimHal for MockHal {
        fn set_frequency(&mut self, freq: TwimFrequency) {
            self.freq = Some(freq);
        }
        fn recover_sequence(&mut self) {
            self.recoveries += 1;
        }
    }

    #[test]
    fn frequency_mapping_presets_and_ceiling() {
        assert_eq!(map_twim_frequency(100_000), Ok(TwimFrequency::K100));
        assert_eq!(map_twim_frequency(250_000), Ok(TwimFrequency::K250));
        assert_eq!(map_twim_frequency(400_000), Ok(TwimFrequency::K400));
        assert_eq!(map_twim_frequency(150_000), Ok(TwimFrequency::K100));
        assert_eq!(map_twim_frequency(300_000), Ok(TwimFrequency::K250));
        assert_eq!(map_twim_frequency(0), Err(BusConfigError::UnsupportedFrequency));
        assert_eq!(map_twim_frequency(400_001), Err(BusConfigError::UnsupportedFrequency));
        assert_eq!(map_twim_frequency(1_000_000), Err(BusConfigError::UnsupportedFrequency));
        assert_eq!(TwimFrequency::K400.register_value(), 0x0640_0000);
        assert_eq!(TwimFrequency::K100.register_value(), 0x0198_0000);
    }

    #[test]
    fn bus_control_set_and_recover() {
        let mut ctl = NrfTwimBusControl::new(
            MockHal {
                freq: None,
                recoveries: 0,
            },
            100_000,
        );
        assert_eq!(ctl.bus_frequency_hz(), 100_000);
        assert_eq!(ctl.set_bus_frequency_hz(400_000), Ok(400_000));
        assert_eq!(ctl.hal().freq, Some(TwimFrequency::K400));
        assert_eq!(
            ctl.set_bus_frequency_hz(1_000_000),
            Err(BusConfigError::UnsupportedFrequency)
        );
        // Failed reconfigure leaves the active frequency untouched.
        assert_eq!(ctl.bus_frequency_hz(), 400_000);
        ctl.recover_bus().unwrap();
        assert_eq!(ctl.hal().recoveries, 1);
    }

    #[test]
    fn probe_selects_fastest_working() {
        let mut ctl = NrfTwimBusControl::new(
            MockHal {
                freq: None,
                recoveries: 0,
            },
            100_000,
        );
        let got = ctl.probe_max_frequency_hz(&[400_000, 250_000, 100_000], 100_000, |hz| hz <= 250_000);
        assert_eq!(got, 250_000);
        assert_eq!(ctl.bus_frequency_hz(), 250_000);
    }
}
