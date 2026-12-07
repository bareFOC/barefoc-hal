//! # nRF52840 Hardware Unique Identifier
//!
//! The nRF52840 factory DEVICEID lives in `FICR` (`DEVICEID[0..2]` at
//! `0x1000_0060`), a 64-bit hardware-unique value. On host builds
//! [`NrfUid::read`] returns zeros; use [`NrfUid::from_bytes`] for tests.

use barefoc_core::traits::uid::{HardwareUid, MAX_UID_BYTES};
#[cfg(test)]
use barefoc_core::traits::uid::CANONICAL_HEX_LEN;

/// Base address of the nRF52840 `FICR` DEVICEID registers.
pub const FICR_DEVICEID_BASE: usize = 0x1000_0060;

/// nRF52840 hardware unique identifier (64-bit / 8 bytes from `FICR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NrfUid {
    bytes: [u8; 8],
}

impl NrfUid {
    /// Read the unique ID from `FICR->DEVICEID[0..2]` (`0x1000_0060`).
    pub fn read() -> Self {
        #[cfg(target_arch = "arm")]
        {
            let mut bytes = [0u8; 8];
            // SAFETY: FICR DEVICEID at 0x1000_0060..0x1000_0068 is a read-only
            // factory-programmed register pair on nRF52840; aligned volatile
            // reads of mapped peripheral space.
            unsafe {
                let w0 = core::ptr::read_volatile(FICR_DEVICEID_BASE as *const u32);
                let w1 = core::ptr::read_volatile((FICR_DEVICEID_BASE + 4) as *const u32);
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

    /// Create an `NrfUid` initialized by reading the hardware UID.
    pub fn new() -> Self {
        Self::read()
    }

    /// Create an `NrfUid` from an explicit 8-byte array.
    pub const fn from_bytes(bytes: [u8; 8]) -> Self {
        Self { bytes }
    }
}

impl Default for NrfUid {
    fn default() -> Self {
        Self::read()
    }
}

impl HardwareUid for NrfUid {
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
    fn nrf_uid_formatting_and_padding() {
        let raw = [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF];
        let uid = NrfUid::from_bytes(raw);
        assert_eq!(uid.uid_len(), 8);
        let padded = uid.uid_bytes();
        assert_eq!(&padded[..8], &raw);
        assert_eq!(&padded[8..12], &[0, 0, 0, 0]);

        let mut out = [0u8; CANONICAL_HEX_LEN];
        let n = uid.format_hex(&mut out);
        assert_eq!(n, 16);
        assert_eq!(&out[..n], b"0123456789ABCDEF");
    }
}
