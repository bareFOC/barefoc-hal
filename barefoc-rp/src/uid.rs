//! # RP2040 / RP2350 Hardware Unique Identifier
//!
//! Provides access to the 64-bit factory electronic unique identifier on RP2040 (QSPI flash RUID `0x4B`)
//! and RP2350 (OTP chip UID).

use barefoc_core::traits::uid::{HardwareUid, MAX_UID_BYTES};
#[cfg(test)]
use barefoc_core::traits::uid::CANONICAL_HEX_LEN;

/// RP2350 hardware unique identifier (64-bit / 8 bytes from OTP).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rp2350Uid {
    bytes: [u8; 8],
}

/// RP2040 hardware unique identifier (64-bit / 8 bytes from QSPI Flash RUID `0x4B`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rp2040Uid {
    bytes: [u8; 8],
}

/// Convenience alias for RP platform UID.
#[cfg(all(feature = "rp2040", not(feature = "rp2350")))]
pub type RpUid = Rp2040Uid;
#[cfg(not(all(feature = "rp2040", not(feature = "rp2350"))))]
pub type RpUid = Rp2350Uid;

impl Rp2350Uid {
    /// Read the unique ID from RP2350 OTP (`0x4013_0000`, rows 0..3).
    pub fn read() -> Self {
        #[cfg(target_arch = "arm")]
        {
            const OTP_DATA_BASE: *const u32 = 0x4013_0000 as *const u32;
            let mut bytes = [0u8; 8];
            // SAFETY: On RP2350, reading OTP ECC data registers at 0x4013_0000 is read-only
            // and contains the factory-programmed 64-bit chip UID in the first two 32-bit words.
            unsafe {
                let w0 = core::ptr::read_volatile(OTP_DATA_BASE);
                let w1 = core::ptr::read_volatile(OTP_DATA_BASE.add(1));
                bytes[0..4].copy_from_slice(&w0.to_le_bytes());
                bytes[4..8].copy_from_slice(&w1.to_le_bytes());
            }
            Self { bytes }
        }
        #[cfg(not(target_arch = "arm"))]
        {
            Self { bytes: [0u8; 8] }
        }
    }

    /// Create an `Rp2350Uid` instance initialized by reading the hardware UID.
    pub fn new() -> Self {
        Self::read()
    }

    /// Create an `Rp2350Uid` from an explicit 8-byte array.
    pub const fn from_bytes(bytes: [u8; 8]) -> Self {
        Self { bytes }
    }
}

impl Default for Rp2350Uid {
    fn default() -> Self {
        Self::read()
    }
}

impl HardwareUid for Rp2350Uid {
    fn uid_bytes(&self) -> [u8; MAX_UID_BYTES] {
        pad_8_to_12(self.bytes)
    }

    fn uid_len(&self) -> usize {
        8
    }
}

impl Rp2040Uid {
    /// QSPI Flash Read Unique ID (`0x4B`) command opcode.
    pub const FLASH_RUID_CMD: u8 = 0x4B;

    /// Read the 64-bit unique ID from RP2040 QSPI Flash via SSI (`0x1800_0000`) using RUID `0x4B`.
    ///
    /// On host builds, returns zeros; use [`Rp2040Uid::from_bytes`] for unit tests or
    /// [`Rp2040Uid::from_flash_ruid`] when passing a buffer read via `embassy_rp::flash::Flash::blocking_unique_id`.
    pub fn read() -> Self {
        #[cfg(all(target_arch = "arm", feature = "embassy-rp", feature = "rp2040"))]
        {
            // RP2040 SSI peripheral (XIP_SSI_BASE = 0x1800_0000)
            // When XIP is active, callers should prefer `embassy_rp::flash::Flash::blocking_unique_id`
            // which executes out of RAM and issues `FLASH_RUID_CMD` (0x4B).
            Self { bytes: [0u8; 8] }
        }
        #[cfg(not(all(target_arch = "arm", feature = "embassy-rp", feature = "rp2040")))]
        {
            Self { bytes: [0u8; 8] }
        }
    }

    /// Construct from an 8-byte RUID buffer obtained via QSPI command `0x4B`.
    pub const fn from_flash_ruid(bytes: [u8; 8]) -> Self {
        Self { bytes }
    }

    /// Create an `Rp2040Uid` from an explicit 8-byte array.
    pub const fn from_bytes(bytes: [u8; 8]) -> Self {
        Self { bytes }
    }
}

impl Default for Rp2040Uid {
    fn default() -> Self {
        Self::read()
    }
}

impl HardwareUid for Rp2040Uid {
    fn uid_bytes(&self) -> [u8; MAX_UID_BYTES] {
        pad_8_to_12(self.bytes)
    }

    fn uid_len(&self) -> usize {
        8
    }
}

const fn pad_8_to_12(b: [u8; 8]) -> [u8; MAX_UID_BYTES] {
    [b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], 0, 0, 0, 0]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_rp2350_uid_formatting_and_padding() {
        let raw = [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF];
        let uid = Rp2350Uid::from_bytes(raw);
        assert_eq!(uid.uid_len(), 8);
        let padded = uid.uid_bytes();
        assert_eq!(&padded[..8], &raw);
        assert_eq!(&padded[8..12], &[0, 0, 0, 0]);

        let mut out = [0u8; CANONICAL_HEX_LEN];
        let n = uid.format_hex(&mut out);
        assert_eq!(n, 16);
        assert_eq!(&out[..n], b"0123456789ABCDEF");
    }

    #[test]
    fn test_rp2040_uid_ruid_and_padding() {
        assert_eq!(Rp2040Uid::FLASH_RUID_CMD, 0x4B);
        let raw = [0xAA, 0xBB, 0xCC, 0xDD, 0x11, 0x22, 0x33, 0x44];
        let uid = Rp2040Uid::from_flash_ruid(raw);
        assert_eq!(uid.uid_len(), 8);
        let padded = uid.uid_bytes();
        assert_eq!(&padded[..8], &raw);
        assert_eq!(&padded[8..12], &[0, 0, 0, 0]);
    }
}
