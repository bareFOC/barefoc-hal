//! Puya PY32 (PY32F072 / PY32F403) 96-bit hardware unique identifier.

use barefoc_core::traits::uid::{HardwareUid, MAX_UID_BYTES};
#[cfg(test)]
use barefoc_core::traits::uid::CANONICAL_HEX_LEN;

/// Factory 96-bit UID base address on PY32F072.
pub const PY32F072_UID_BASE: usize = 0x1FFF_0E00;
/// Factory 96-bit UID base address on PY32F403.
pub const PY32F403_UID_BASE: usize = 0x1FFF_F7E8;

/// Puya PY32 96-bit (12-byte) hardware unique identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Py32Uid {
    bytes: [u8; 12],
}

impl Py32Uid {
    /// Read the 96-bit factory UID from the target's system memory.
    pub fn read() -> Self {
        #[cfg(target_arch = "arm")]
        {
            #[cfg(feature = "py32f403")]
            let base = PY32F403_UID_BASE as *const u32;
            #[cfg(not(feature = "py32f403"))]
            let base = PY32F072_UID_BASE as *const u32;

            let mut bytes = [0u8; 12];
            // SAFETY: Factory-programmed 96-bit UID registers in system memory are read-only.
            unsafe {
                let w0 = core::ptr::read_volatile(base);
                let w1 = core::ptr::read_volatile(base.add(1));
                let w2 = core::ptr::read_volatile(base.add(2));
                bytes[0..4].copy_from_slice(&w0.to_le_bytes());
                bytes[4..8].copy_from_slice(&w1.to_le_bytes());
                bytes[8..12].copy_from_slice(&w2.to_le_bytes());
            }
            Self { bytes }
        }
        #[cfg(not(target_arch = "arm"))]
        {
            Self { bytes: [0u8; 12] }
        }
    }

    pub const fn from_bytes(bytes: [u8; 12]) -> Self {
        Self { bytes }
    }
}

impl Default for Py32Uid {
    fn default() -> Self {
        Self::read()
    }
}

impl HardwareUid for Py32Uid {
    fn uid_bytes(&self) -> [u8; MAX_UID_BYTES] {
        self.bytes
    }

    fn uid_len(&self) -> usize {
        12
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_py32_uid_formatting() {
        let raw = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80, 0x90, 0xA0, 0xB0, 0xC0];
        let uid = Py32Uid::from_bytes(raw);
        assert_eq!(uid.uid_len(), 12);
        assert_eq!(uid.uid_bytes(), raw);
        let mut out = [0u8; CANONICAL_HEX_LEN];
        let n = uid.format_hex(&mut out);
        assert_eq!(n, 24);
        assert_eq!(&out[..n], b"102030405060708090A0B0C0");
    }
}
