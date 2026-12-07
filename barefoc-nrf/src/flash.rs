//! nRF52840 NVMC flash NVM persistence (`ConfigStorage` + `BlobStorage`).
//!
//! Internal flash erase granularity is one 4 KiB NVMC page; programming is
//! 4-byte word aligned. The NVM reserve is the top two pages
//! (`0x000F_E000..0x0010_0000`): page 0 holds the `ControlTable` record,
//! page 1 holds kinematics/calibration blobs via `BlobStorage` (fixed
//! 256-byte keyed slots, mirroring `barefoc-rp`).
//!
//! The hardware backend wraps `embassy_nrf::nvmc::Nvmc` (the
//! `embedded-storage` `NorFlash` impl, word-aligned writes) behind the same
//! [`NrfFlashBackend`] trait as the host [`InMemoryNrfFlash`], so alignment
//! and CRC round-trips are host-testable.

use barefoc_core::control_table::{
    ControlTable, EEPROM_AREA_SIZE, REG_HARDWARE_ERROR_STATUS,
};
use barefoc_core::traits::storage::{BlobStorage, ConfigStorage};

/// nRF52840 NVMC page (erase sector) size: 4 KiB.
pub const NRF_FLASH_SECTOR_SIZE: usize = 4096;
/// Base of the NVM reserve (first of the top two 4 KiB pages).
pub const NRF_CONFIG_BASE: u32 = 0x000F_E000;
/// Base of the second NVM page (kinematics blobs live here via `BlobStorage`
/// slots in page 1's sector image — see `blob_offset`). Kept as the
/// documented reserve boundary for board code that manages kinematics
/// records outside the blob-keyed area.
pub const NRF_KINEMATICS_BASE: u32 = 0x000F_F000;

/// Magic header for persisted BareFOC NVM records (`"BFOC"`).
const NVM_MAGIC: u32 = 0x4246_4F43;

/// Offset within the sector reserved for keyed `BlobStorage` records.
const BLOB_AREA_OFFSET: u32 = 0x0800;
/// Per-key blob slot size (magic + length + payload + CRC32).
const BLOB_SLOT_SIZE: u32 = 256;
/// Maximum blob payload length accepted by this backend.
const MAX_BLOB_LEN: usize = 244;
/// Magic identifying a valid blob slot (`"BLB1"`).
const BLOB_MAGIC: u32 = 0x424C_4231;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NrfFlashError {
    InvalidAddress,
    FlashError,
    CorruptData,
}

/// Abstract 4 KiB NVMC page flash backend (offsets are absolute flash addresses).
///
/// `write_page` requires a 4-byte-aligned offset and a multiple-of-4 length
/// (the NVMC word-programming contract); violations return
/// [`NrfFlashError::InvalidAddress`].
pub trait NrfFlashBackend {
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NrfFlashError>;
    fn erase_sector(&mut self, offset: u32) -> Result<(), NrfFlashError>;
    fn write_page(&mut self, offset: u32, data: &[u8]) -> Result<(), NrfFlashError>;
}

/// In-memory two-page (8 KiB) backend for host testing.
pub struct InMemoryNrfFlash {
    pub pages: [u8; 2 * NRF_FLASH_SECTOR_SIZE],
}

impl InMemoryNrfFlash {
    pub const fn new() -> Self {
        Self {
            pages: [0xFF; 2 * NRF_FLASH_SECTOR_SIZE],
        }
    }

    fn check_aligned(offset: u32, len: usize) -> Result<(), NrfFlashError> {
        if (offset & 3) != 0 || (len & 3) != 0 {
            return Err(NrfFlashError::InvalidAddress);
        }
        Ok(())
    }
}

impl Default for InMemoryNrfFlash {
    fn default() -> Self {
        Self::new()
    }
}

impl NrfFlashBackend for InMemoryNrfFlash {
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NrfFlashError> {
        let start = (offset.wrapping_sub(NRF_CONFIG_BASE)) as usize;
        let end = start
            .checked_add(buf.len())
            .ok_or(NrfFlashError::InvalidAddress)?;
        if end > self.pages.len() {
            return Err(NrfFlashError::InvalidAddress);
        }
        buf.copy_from_slice(&self.pages[start..end]);
        Ok(())
    }

    fn erase_sector(&mut self, offset: u32) -> Result<(), NrfFlashError> {
        let start = (offset.wrapping_sub(NRF_CONFIG_BASE)) as usize;
        let end = start
            .checked_add(NRF_FLASH_SECTOR_SIZE)
            .ok_or(NrfFlashError::InvalidAddress)?;
        if end > self.pages.len() || (offset & 0xFFF) != 0 {
            return Err(NrfFlashError::InvalidAddress);
        }
        self.pages[start..end].fill(0xFF);
        Ok(())
    }

    fn write_page(&mut self, offset: u32, data: &[u8]) -> Result<(), NrfFlashError> {
        Self::check_aligned(offset, data.len())?;
        let start = (offset.wrapping_sub(NRF_CONFIG_BASE)) as usize;
        let end = start
            .checked_add(data.len())
            .ok_or(NrfFlashError::InvalidAddress)?;
        if end > self.pages.len() {
            return Err(NrfFlashError::InvalidAddress);
        }
        // NOR flash programming can only clear bits (1 -> 0).
        for (dst, &src) in self.pages[start..end].iter_mut().zip(data.iter()) {
            *dst &= src;
        }
        Ok(())
    }
}

/// Hardware NVMC backend over `embassy_nrf::nvmc::Nvmc`.
///
/// Available with the `embassy-nrf` feature on nRF52840 targets.
#[cfg(feature = "embassy-nrf")]
pub struct NvmcFlashBackend {
    nvmc: embassy_nrf::nvmc::Nvmc<'static>,
}

#[cfg(feature = "embassy-nrf")]
impl NvmcFlashBackend {
    /// Wrap the embassy NVMC driver (constructed from the `NVMC`
    /// peripheral token taken at `embassy_nrf::init` time).
    pub fn new(nvmc: embassy_nrf::nvmc::Nvmc<'static>) -> Self {
        Self { nvmc }
    }
}

#[cfg(feature = "embassy-nrf")]
impl NrfFlashBackend for NvmcFlashBackend {
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), NrfFlashError> {
        use embedded_storage::nor_flash::ReadNorFlash;
        self.nvmc.read(offset, buf).map_err(|_| NrfFlashError::FlashError)
    }

    fn erase_sector(&mut self, offset: u32) -> Result<(), NrfFlashError> {
        use embedded_storage::nor_flash::NorFlash;
        if (offset & 0xFFF) != 0 {
            return Err(NrfFlashError::InvalidAddress);
        }
        self.nvmc
            .erase(offset, offset + NRF_FLASH_SECTOR_SIZE as u32)
            .map_err(|_| NrfFlashError::FlashError)
    }

    fn write_page(&mut self, offset: u32, data: &[u8]) -> Result<(), NrfFlashError> {
        use embedded_storage::nor_flash::NorFlash;
        InMemoryNrfFlash::check_aligned(offset, data.len())?;
        self.nvmc
            .write(offset, data)
            .map_err(|_| NrfFlashError::FlashError)
    }
}

/// NVM configuration storage backed by one 4 KiB NVMC page.
pub struct NrfConfigStorage<B> {
    backend: B,
    sector_offset: u32,
}

impl<B: NrfFlashBackend> NrfConfigStorage<B> {
    /// Create storage over `backend` with the config record at `sector_offset`
    /// (default [`NRF_CONFIG_BASE`]; tests commonly use a relative offset
    /// against [`InMemoryNrfFlash`] via [`Self::new_at`]).
    pub const fn new(backend: B, sector_offset: u32) -> Self {
        Self {
            backend,
            sector_offset,
        }
    }

    /// Create storage anchored at the default NVM reserve base.
    pub const fn new_default(backend: B) -> Self {
        Self::new(backend, NRF_CONFIG_BASE)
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

impl<B: NrfFlashBackend> ConfigStorage for NrfConfigStorage<B> {
    type Error = NrfFlashError;

    fn load_config(&mut self, table: &mut ControlTable) -> Result<(), Self::Error> {
        let mut buf = [0u8; 8 + EEPROM_AREA_SIZE];
        self.backend.read(self.sector_offset, &mut buf)?;
        let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
        let stored_crc = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]);
        let payload = &buf[8..];
        if magic != NVM_MAGIC || crc32_ieee(payload) != stored_crc {
            let err = table.read_u8(REG_HARDWARE_ERROR_STATUS) | (1 << 7);
            table.write_u8(REG_HARDWARE_ERROR_STATUS, err);
            return Err(NrfFlashError::CorruptData);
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

/// Implement [`BlobStorage`] for [`NrfConfigStorage`].
///
/// Blob keys map to fixed 256-byte slots in the upper half of the config
/// sector, leaving the config record at offset 0 untouched. Each slot
/// carries a magic, a little-endian length, the payload and a CRC32.
impl<B: NrfFlashBackend> BlobStorage for NrfConfigStorage<B> {
    type Error = NrfFlashError;

    fn load_blob(&mut self, key: u8, buf: &mut [u8]) -> Result<usize, Self::Error> {
        let offset = self.blob_offset(key)?;
        let mut slot = [0u8; BLOB_SLOT_SIZE as usize];
        self.backend.read(offset, &mut slot)?;

        let magic = u32::from_le_bytes([slot[0], slot[1], slot[2], slot[3]]);
        if magic != BLOB_MAGIC {
            return Err(NrfFlashError::CorruptData);
        }
        let len = u32::from_le_bytes([slot[4], slot[5], slot[6], slot[7]]) as usize;
        if len > MAX_BLOB_LEN || buf.len() < len {
            return Err(NrfFlashError::CorruptData);
        }
        let payload = &slot[8..8 + len];
        let stored_crc = u32::from_le_bytes([
            slot[8 + len],
            slot[9 + len],
            slot[10 + len],
            slot[11 + len],
        ]);
        if crc32_ieee(payload) != stored_crc {
            return Err(NrfFlashError::CorruptData);
        }
        buf[..len].copy_from_slice(payload);
        Ok(len)
    }

    fn save_blob(&mut self, key: u8, data: &[u8]) -> Result<(), Self::Error> {
        let offset = self.blob_offset(key)?;
        if data.len() > MAX_BLOB_LEN {
            return Err(NrfFlashError::InvalidAddress);
        }
        let mut slot = [0xFFu8; BLOB_SLOT_SIZE as usize];
        slot[0..4].copy_from_slice(&BLOB_MAGIC.to_le_bytes());
        slot[4..8].copy_from_slice(&(data.len() as u32).to_le_bytes());
        slot[8..8 + data.len()].copy_from_slice(data);
        let crc = crc32_ieee(data);
        slot[8 + data.len()..12 + data.len()].copy_from_slice(&crc.to_le_bytes());

        // Erase the whole sector (NVMC erase granularity is one page) then
        // write the cached sector image back with the new slot. The caller
        // is expected to re-save config via `ConfigStorage` after a blob
        // write (the cached image already preserves it here).
        let mut sector = [0xFFu8; NRF_FLASH_SECTOR_SIZE];
        self.backend.read(self.sector_offset, &mut sector)?;
        self.backend.erase_sector(self.sector_offset)?;
        let local = (offset - self.sector_offset) as usize;
        sector[local..local + BLOB_SLOT_SIZE as usize].copy_from_slice(&slot);
        self.backend.write_page(self.sector_offset, &sector)?;
        Ok(())
    }

    fn erase_blob(&mut self, key: u8) -> Result<(), Self::Error> {
        let offset = self.blob_offset(key)?;
        let mut sector = [0xFFu8; NRF_FLASH_SECTOR_SIZE];
        self.backend.read(self.sector_offset, &mut sector)?;
        self.backend.erase_sector(self.sector_offset)?;
        let local = (offset - self.sector_offset) as usize;
        sector[local..local + BLOB_SLOT_SIZE as usize].fill(0xFF);
        self.backend.write_page(self.sector_offset, &sector)?;
        Ok(())
    }
}

impl<B: NrfFlashBackend> NrfConfigStorage<B> {
    /// Validate a blob key and return its absolute flash offset.
    fn blob_offset(&self, key: u8) -> Result<u32, NrfFlashError> {
        if BLOB_AREA_OFFSET + (key as u32 + 1) * BLOB_SLOT_SIZE > NRF_FLASH_SECTOR_SIZE as u32 {
            return Err(NrfFlashError::InvalidAddress);
        }
        Ok(self.sector_offset + BLOB_AREA_OFFSET + (key as u32) * BLOB_SLOT_SIZE)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use barefoc_core::control_table::REG_NODE_ID;

    fn storage() -> NrfConfigStorage<InMemoryNrfFlash> {
        NrfConfigStorage::new_default(InMemoryNrfFlash::new())
    }

    #[test]
    fn config_round_trip_survives_page_erase_write() {
        let mut s = storage();
        let mut table = ControlTable::new();
        table.write_u8(REG_NODE_ID, 42);
        s.save_config(&table).unwrap();

        let mut loaded = ControlTable::new();
        s.load_config(&mut loaded).unwrap();
        assert_eq!(loaded.read_u8(REG_NODE_ID), 42);

        // Re-save after a simulated erase-write cycle keeps CRC validity.
        loaded.write_u8(REG_NODE_ID, 7);
        s.save_config(&loaded).unwrap();
        let mut again = ControlTable::new();
        s.load_config(&mut again).unwrap();
        assert_eq!(again.read_u8(REG_NODE_ID), 7);

        s.factory_reset(&mut again).unwrap();
        assert!(s.load_config(&mut again).is_err());
    }

    #[test]
    fn blob_round_trip() {
        let mut s = storage();
        s.save_blob(2, b"kinematics-lut").unwrap();
        let mut buf = [0u8; 32];
        let n = s.load_blob(2, &mut buf).unwrap();
        assert_eq!(&buf[..n], b"kinematics-lut");
        s.erase_blob(2).unwrap();
        assert!(s.load_blob(2, &mut buf).is_err());
    }

    #[test]
    fn write_page_rejects_unaligned() {
        let mut flash = InMemoryNrfFlash::new();
        // Unaligned offset.
        assert_eq!(
            flash.write_page(NRF_CONFIG_BASE + 2, &[0xAA; 4]),
            Err(NrfFlashError::InvalidAddress)
        );
        // Length not a multiple of 4.
        assert_eq!(
            flash.write_page(NRF_CONFIG_BASE, &[0xAA; 3]),
            Err(NrfFlashError::InvalidAddress)
        );
        // Out of reserve.
        assert_eq!(
            flash.write_page(NRF_CONFIG_BASE - NRF_FLASH_SECTOR_SIZE as u32, &[0xAA; 4]),
            Err(NrfFlashError::InvalidAddress)
        );
        // Erase must be page aligned.
        assert_eq!(
            flash.erase_sector(NRF_CONFIG_BASE + 512),
            Err(NrfFlashError::InvalidAddress)
        );
    }

    #[test]
    fn nor_programming_only_clears_bits() {
        let mut flash = InMemoryNrfFlash::new();
        flash.write_page(NRF_CONFIG_BASE, &[0xF0; 4]).unwrap();
        flash.write_page(NRF_CONFIG_BASE, &[0x0F; 4]).unwrap();
        let mut buf = [0u8; 4];
        flash.read(NRF_CONFIG_BASE, &mut buf).unwrap();
        assert_eq!(buf, [0x00; 4]);
    }
}
