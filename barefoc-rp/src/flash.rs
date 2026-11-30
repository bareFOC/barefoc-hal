//! RP2040 / RP2350 QSPI XIP Flash NVM persistence (`ConfigStorage`).

use barefoc_core::control_table::{
    ControlTable, EEPROM_AREA_SIZE, REG_HARDWARE_ERROR_STATUS,
};
use barefoc_core::traits::storage::ConfigStorage;

/// RP2040 / RP2350 flash sector size (4 KiB).
pub const RP_FLASH_SECTOR_SIZE: usize = 4096;

/// RP2040 / RP2350 XIP flash base address.
pub const RP_XIP_BASE: u32 = 0x1000_0000;

/// Magic header for persisted BareFOC NVM records (`"BFOC"`).
const NVM_MAGIC: u32 = 0x4246_4F43;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RpFlashError {
    InvalidAddress,
    FlashError,
    CorruptData,
}

/// Abstract 4 KiB sector flash backend for RP2040 / RP2350.
pub trait RpFlashBackend {
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), RpFlashError>;
    fn erase_sector(&mut self, offset: u32) -> Result<(), RpFlashError>;
    fn write_page(&mut self, offset: u32, data: &[u8]) -> Result<(), RpFlashError>;
}

/// In-memory 4 KiB sector backend for host testing.
pub struct InMemoryRpFlash {
    pub sector: [u8; RP_FLASH_SECTOR_SIZE],
}

impl InMemoryRpFlash {
    pub const fn new() -> Self {
        Self {
            sector: [0xFF; RP_FLASH_SECTOR_SIZE],
        }
    }
}

impl Default for InMemoryRpFlash {
    fn default() -> Self {
        Self::new()
    }
}

impl RpFlashBackend for InMemoryRpFlash {
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), RpFlashError> {
        let start = offset as usize;
        let end = start.checked_add(buf.len()).ok_or(RpFlashError::InvalidAddress)?;
        if end > self.sector.len() {
            return Err(RpFlashError::InvalidAddress);
        }
        buf.copy_from_slice(&self.sector[start..end]);
        Ok(())
    }

    fn erase_sector(&mut self, offset: u32) -> Result<(), RpFlashError> {
        if offset as usize >= self.sector.len() {
            return Err(RpFlashError::InvalidAddress);
        }
        self.sector.fill(0xFF);
        Ok(())
    }

    fn write_page(&mut self, offset: u32, data: &[u8]) -> Result<(), RpFlashError> {
        let start = offset as usize;
        let end = start.checked_add(data.len()).ok_or(RpFlashError::InvalidAddress)?;
        if end > self.sector.len() {
            return Err(RpFlashError::InvalidAddress);
        }
        for (dst, &src) in self.sector[start..end].iter_mut().zip(data.iter()) {
            *dst &= src;
        }
        Ok(())
    }
}

/// NVM configuration storage backed by an RP2040 / RP2350 4 KiB flash sector.
pub struct RpConfigStorage<B> {
    backend: B,
    sector_offset: u32,
}

impl<B: RpFlashBackend> RpConfigStorage<B> {
    pub const fn new(backend: B, sector_offset: u32) -> Self {
        Self {
            backend,
            sector_offset,
        }
    }
}

fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

impl<B: RpFlashBackend> ConfigStorage for RpConfigStorage<B> {
    type Error = RpFlashError;

    fn load_config(&mut self, table: &mut ControlTable) -> Result<(), Self::Error> {
        let mut buf = [0u8; 8 + EEPROM_AREA_SIZE];
        self.backend.read(self.sector_offset, &mut buf)?;
        let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
        let stored_crc = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]);
        let payload = &buf[8..];
        if magic != NVM_MAGIC || crc32_ieee(payload) != stored_crc {
            let err = table.read_u8(REG_HARDWARE_ERROR_STATUS) | (1 << 7);
            table.write_u8(REG_HARDWARE_ERROR_STATUS, err);
            return Err(RpFlashError::CorruptData);
        }
        table.eeprom_bytes_mut().copy_from_slice(payload);
        Ok(())
    }

    fn save_config(&mut self, table: &ControlTable) -> Result<(), Self::Error> {
        let mut page = [0xFFu8; 256];
        let payload = table.eeprom_bytes();
        let crc = crc32_ieee(payload);
        page[0..4].copy_from_slice(&NVM_MAGIC.to_le_bytes());
        page[4..8].copy_from_slice(&crc.to_le_bytes());
        page[8..8 + EEPROM_AREA_SIZE].copy_from_slice(payload);

        self.backend.erase_sector(self.sector_offset)?;
        self.backend.write_page(self.sector_offset, &page)?;
        Ok(())
    }

    fn factory_reset(&mut self, table: &mut ControlTable) -> Result<(), Self::Error> {
        self.backend.erase_sector(self.sector_offset)?;
        *table = ControlTable::new();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use barefoc_core::control_table::REG_NODE_ID;

    #[test]
    fn test_rp_config_storage_roundtrip() {
        let backend = InMemoryRpFlash::new();
        let mut storage = RpConfigStorage::new(backend, 0);
        let mut table = ControlTable::new();
        table.write_u8(REG_NODE_ID, 42);
        storage.save_config(&table).unwrap();

        let mut loaded = ControlTable::new();
        storage.load_config(&mut loaded).unwrap();
        assert_eq!(loaded.read_u8(REG_NODE_ID), 42);

        storage.factory_reset(&mut loaded).unwrap();
        assert!(storage.load_config(&mut loaded).is_err());
    }
}
