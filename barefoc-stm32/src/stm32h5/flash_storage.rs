//! STM32H5 non-volatile Flash configuration persistence driver.
//!
//! Implements atomic dual-sector ping-pong storage using STM32H5 Bank 2 Sectors 14 & 15
//! (`0x0801_C000 .. 0x0802_0000`, 16 KiB total) with a 32-byte header, sequence counter,
//! and IEEE 802.3 CRC32 verification.
//!
//! Because Sectors 14 & 15 reside in Bank 2, erase and write operations can proceed
//! while firmware executes from Bank 1 without CPU stalling.

use barefoc_core::control_table::{
    error_flags, ControlTable, EEPROM_AREA_SIZE, REG_MAX_POSITION_LIMIT, REG_MIN_POSITION_LIMIT,
};
use barefoc_core::kinematics::KinematicsConfig;
use barefoc_core::sensors::lut::SensorLut1D;
use barefoc_core::traits::storage::{BlobStorage, ConfigStorage};

/// Magic identifier for valid flash configuration headers ("FISH" in ASCII / hex).
pub const FLASH_MAGIC: u32 = 0x4649_5348;

/// Configuration schema version (v4: adds 2-DOF polar `BoundaryLut2D<16>`, `HomingMode`,
/// `m_zero`, and `corner_stop`).
pub const FLASH_SCHEMA_VERSION: u16 = 4;

/// Byte offset of Bank 2 Sector 14 relative to `FLASH_BASE` (`0x0800_0000`).
pub const SECTOR_14_OFFSET: u32 = 0x0001_C000;

/// Byte offset of Bank 2 Sector 15 relative to `FLASH_BASE` (`0x0800_0000`).
pub const SECTOR_15_OFFSET: u32 = 0x0001_E000;

/// Size of each STM32H5 flash sector in bytes (8 KiB).
pub const SECTOR_SIZE: u32 = 8192;

/// Offset within Sector 15 reserved for keyed `BlobStorage` records.
///
/// The ping-pong `ConfigStorage` record lives at the sector start (`RECORD_SIZE`
/// bytes); blobs occupy a fixed region after it so the two never alias.
pub const BLOB_AREA_OFFSET: u32 = 0x1000;
/// Per-key blob slot size (one 4-byte magic, 4-byte length, up to 504 bytes
/// payload and a 4-byte trailing CRC32 fit comfortably in one 512-byte slot).
pub const BLOB_SLOT_SIZE: u32 = 512;
/// Maximum payload length accepted by [`BlobStorage`] on this backend.
pub const MAX_BLOB_LEN: usize = 504;
/// Magic identifying a valid blob slot ("BLOB").
pub const BLOB_MAGIC: u32 = 0x424C_4F42;

/// Size of the flash persistence header in bytes.
pub const HEADER_SIZE: usize = 32;

/// Maximum number of LUT points persisted in flash.
pub const MAX_FLASH_LUT_POINTS: usize = 16;

/// Size of the serialized kinematics configuration area in bytes (multiple of 16 bytes).
pub const KINEMATICS_AREA_SIZE: usize = 288;

/// Combined payload size (ControlTable EEPROM + `KinematicsFlashConfig`).
pub const PAYLOAD_V2_SIZE: usize = EEPROM_AREA_SIZE + KINEMATICS_AREA_SIZE;

/// Total stored record size (32-byte header + 512-byte payload = 544 bytes).
pub const RECORD_SIZE: usize = HEADER_SIZE + PAYLOAD_V2_SIZE;

/// Maximum knot count per persisted [`SensorLut1D`].
pub const SENSOR_LUT_KNOTS: usize = 16;

/// Number of per-motor [`SensorLut1D`] slots persisted in each sector.
pub const SENSOR_LUT_COUNT: usize = 4;

/// Maximum serialized byte size of one `SensorLut1D<16>` (`8 + 16 * 8 = 136` bytes).
pub const SENSOR_LUT_SLOT_SIZE: usize =
    SensorLut1D::<SENSOR_LUT_KNOTS>::serialized_size(SENSOR_LUT_KNOTS);

/// Offset within Sector 14/15 reserved for the `SLUT`-magic sensor LUT block.
///
/// Positioned after `RECORD_SIZE` (544 B) and well before `BLOB_AREA_OFFSET` (4096 B),
/// aligned to STM32H5 16-byte flash quad-word boundaries.
pub const LUT_BLOCK_OFFSET: u32 = 0x0400;

/// Header size for the persisted sensor LUT block (`magic + ver + count + len + crc32 + rsv`).
pub const LUT_BLOCK_HEADER_SIZE: usize = 16;

/// Payload size for all 4 serialized `SensorLut1D<16>` slots (`4 * 136 = 544` bytes).
pub const LUT_BLOCK_PAYLOAD_SIZE: usize = SENSOR_LUT_COUNT * SENSOR_LUT_SLOT_SIZE;

/// Total size of the persisted sensor LUT block (`16 + 544 = 560` bytes, 16-byte aligned).
pub const LUT_BLOCK_SIZE: usize = LUT_BLOCK_HEADER_SIZE + LUT_BLOCK_PAYLOAD_SIZE;

/// Magic header for the multi-motor persisted sensor LUT block.
pub const LUT_BLOCK_MAGIC: [u8; 4] = *b"SLUT";

/// Format version for the multi-motor persisted sensor LUT block.
pub const LUT_BLOCK_VERSION: u8 = 1;

const _: () = assert!(RECORD_SIZE <= LUT_BLOCK_OFFSET as usize);
const _: () = assert!(LUT_BLOCK_OFFSET as usize + LUT_BLOCK_SIZE <= BLOB_AREA_OFFSET as usize);
const _: () = assert!(LUT_BLOCK_SIZE % 16 == 0);

/// Flash-persisted runtime kinematics configuration (`coupling_mask`, `sensor_map`,
/// `DynamicTransmission` and outer PIDs).
///
/// The in-memory model lives in [`barefoc_core::kinematics::KinematicsConfig`];
/// this record only adds the STM32H5 byte serialization boundary.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KinematicsFlashConfig {
    /// Portable kinematics configuration carried by this flash record.
    pub config: KinematicsConfig<MAX_FLASH_LUT_POINTS>,
}

impl Default for KinematicsFlashConfig {
    fn default() -> Self {
        Self::default_const()
    }
}

impl core::ops::Deref for KinematicsFlashConfig {
    type Target = KinematicsConfig<MAX_FLASH_LUT_POINTS>;

    fn deref(&self) -> &Self::Target {
        &self.config
    }
}

impl core::ops::DerefMut for KinematicsFlashConfig {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.config
    }
}

impl KinematicsFlashConfig {
    /// Const-evaluable factory default kinematics configuration.
    pub const fn default_const() -> Self {
        Self {
            config: KinematicsConfig::default_const(),
        }
    }

    /// Wrap a portable configuration into this flash record.
    pub const fn from_config(config: KinematicsConfig<MAX_FLASH_LUT_POINTS>) -> Self {
        Self { config }
    }

    /// Borrow the portable configuration carried by this flash record.
    pub const fn to_config(&self) -> KinematicsConfig<MAX_FLASH_LUT_POINTS> {
        self.config
    }
    /// Serialize kinematics configuration to 288 little-endian bytes.
    pub fn to_bytes(&self) -> [u8; KINEMATICS_AREA_SIZE] {
        let cfg = &self.config;
        let mut buf = [0u8; KINEMATICS_AREA_SIZE];
        buf[0] = cfg.coupling_mask;
        buf[1..5].copy_from_slice(&cfg.sensor_map);
        // buf[5] is intentionally reserved (zero) to keep later offsets stable.
        // NOTE: the ADRC outer-loop fields (outer_controller_*/adrc_*) are
        // intentionally not persisted in this v2 layout — no contiguous
        // span remains (34 bytes needed, 8-byte tail free); they are
        // carried by the runtime INI profile / registers instead.
        buf[6] = cfg.transmission_type;
        buf[7] = cfg.outer_downsample;
        buf[8..12].copy_from_slice(&cfg.gear_ratio.to_le_bytes());
        buf[12..16].copy_from_slice(&cfg.backlash_delta.to_le_bytes());
        buf[16..20].copy_from_slice(&cfg.omega_thresh.to_le_bytes());
        buf[20..24].copy_from_slice(&cfg.torsional_stiffness.to_le_bytes());
        buf[24..28].copy_from_slice(&cfg.joint_offset_alpha.to_le_bytes());
        buf[28..32].copy_from_slice(&cfg.joint_offset_beta.to_le_bytes());
        for (i, &v) in cfg.diff_matrix.iter().enumerate() {
            buf[32 + i * 4..36 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        for (i, &v) in cfg.linkage_lengths.iter().enumerate() {
            buf[48 + i * 4..52 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        buf[64..68].copy_from_slice(&cfg.lut_mot_min.to_le_bytes());
        buf[68..72].copy_from_slice(&cfg.lut_mot_max.to_le_bytes());
        buf[72..74].copy_from_slice(&cfg.lut_points.to_le_bytes());
        for (i, &v) in cfg.lut_table.iter().enumerate() {
            buf[76 + i * 4..80 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        for (i, &v) in cfg.outer_pid_alpha.iter().enumerate() {
            buf[140 + i * 4..144 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        for (i, &v) in cfg.outer_pid_beta.iter().enumerate() {
            buf[160 + i * 4..164 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        buf[180] = if cfg.boundary_enabled { 1 } else { 0 };
        buf[181] = cfg.homing_mode;
        buf[184..188].copy_from_slice(&cfg.boundary_center[0].to_le_bytes());
        buf[188..192].copy_from_slice(&cfg.boundary_center[1].to_le_bytes());
        buf[192..196].copy_from_slice(&cfg.boundary_margin.to_le_bytes());
        for (i, &v) in cfg.boundary_r_max.iter().enumerate() {
            buf[196 + i * 4..200 + i * 4].copy_from_slice(&v.to_le_bytes());
        }
        buf[260..264].copy_from_slice(&cfg.m_zero[0].to_le_bytes());
        buf[264..268].copy_from_slice(&cfg.m_zero[1].to_le_bytes());
        buf[268..272].copy_from_slice(&cfg.corner_phi.to_le_bytes());
        buf[272..276].copy_from_slice(&cfg.corner_stop[0].to_le_bytes());
        buf[276..280].copy_from_slice(&cfg.corner_stop[1].to_le_bytes());
        buf
    }

    /// Deserialize kinematics configuration from a 288-byte slice.
    pub fn from_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() < KINEMATICS_AREA_SIZE {
            return None;
        }
        let read_f32 = |off: usize| -> f32 {
            f32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
        };
        let mut diff_matrix = [0.0f32; 4];
        for i in 0..4 {
            diff_matrix[i] = read_f32(32 + i * 4);
        }
        let mut linkage_lengths = [0.0f32; 4];
        for i in 0..4 {
            linkage_lengths[i] = read_f32(48 + i * 4);
        }
        let mut lut_table = [0.0f32; MAX_FLASH_LUT_POINTS];
        for i in 0..MAX_FLASH_LUT_POINTS {
            lut_table[i] = read_f32(76 + i * 4);
        }
        let mut outer_pid_alpha = [0.0f32; 5];
        for i in 0..5 {
            outer_pid_alpha[i] = read_f32(140 + i * 4);
        }
        let mut outer_pid_beta = [0.0f32; 5];
        for i in 0..5 {
            outer_pid_beta[i] = read_f32(160 + i * 4);
        }
        let mut boundary_r_max = [0.0f32; MAX_FLASH_LUT_POINTS];
        for i in 0..MAX_FLASH_LUT_POINTS {
            boundary_r_max[i] = read_f32(196 + i * 4);
        }
        Some(Self {
            config: KinematicsConfig {
                coupling_mask: if buf[0] & !0x3F != 0 {
                    0
                } else {
                    barefoc_core::control_table::clamp_coupling_mask(buf[0])
                },
                sensor_map: [buf[1], buf[2], buf[3], buf[4]],
                // buf[5] is reserved; every later offset is unchanged from v2.
                transmission_type: buf[6],
                outer_downsample: buf[7],
                gear_ratio: read_f32(8),
                backlash_delta: read_f32(12),
                omega_thresh: read_f32(16),
                torsional_stiffness: read_f32(20),
                joint_offset_alpha: read_f32(24),
                joint_offset_beta: read_f32(28),
                diff_matrix,
                linkage_lengths,
                lut_mot_min: read_f32(64),
                lut_mot_max: read_f32(68),
                lut_points: u16::from_le_bytes([buf[72], buf[73]]),
                lut_table,
                outer_pid_alpha,
                outer_pid_beta,
                // The v2 flash layout predates the ADRC outer-loop fields
                // (no contiguous span remains in the 288-byte area); they
                // repopulate from the runtime profile / registers at boot
                // (DEFAULT_ADRC_* staging, PID selected).
                outer_controller_alpha: 0,
                outer_controller_beta: 0,
                adrc_alpha: [15.0, 60.0, 1.0, 50.0],
                adrc_beta: [15.0, 60.0, 1.0, 50.0],
                boundary_enabled: buf[180] != 0,
                homing_mode: buf[181],
                boundary_center: [read_f32(184), read_f32(188)],
                boundary_margin: read_f32(192),
                boundary_r_max,
                m_zero: [read_f32(260), read_f32(264)],
                corner_phi: read_f32(268),
                corner_stop: [read_f32(272), read_f32(276)],
            },
        })
    }
}

/// Standard IEEE 802.3 CRC32 calculation.
///
/// Canonical implementation in `bare_commons::crc::crc32_ieee`
/// (extract-bare-commons), re-exported here.
pub use bare_commons::crc::crc32_ieee;

/// 32-byte sector header structure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SectorHeader {
    pub magic: u32,
    pub version: u16,
    pub payload_len: u16,
    pub seq: u32,
    pub crc32: u32,
}

impl SectorHeader {
    /// Serialize header to 32 bytes (little-endian).
    pub fn to_bytes(&self) -> [u8; HEADER_SIZE] {
        let mut buf = [0u8; HEADER_SIZE];
        buf[0..4].copy_from_slice(&self.magic.to_le_bytes());
        buf[4..6].copy_from_slice(&self.version.to_le_bytes());
        buf[6..8].copy_from_slice(&self.payload_len.to_le_bytes());
        buf[8..12].copy_from_slice(&self.seq.to_le_bytes());
        buf[12..16].copy_from_slice(&self.crc32.to_le_bytes());
        // Remaining 16 bytes are reserved zeros
        buf
    }

    /// Parse header from a 32-byte slice.
    pub fn from_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() < HEADER_SIZE {
            return None;
        }
        let magic = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
        let version = u16::from_le_bytes([buf[4], buf[5]]);
        let payload_len = u16::from_le_bytes([buf[6], buf[7]]);
        let seq = u32::from_le_bytes([buf[8], buf[9], buf[10], buf[11]]);
        let crc32 = u32::from_le_bytes([buf[12], buf[13], buf[14], buf[15]]);

        Some(Self {
            magic,
            version,
            payload_len,
            seq,
            crc32,
        })
    }

    /// Check if this header matches the expected magic, schema version, and payload length.
    pub fn is_valid_structure(&self) -> bool {
        self.magic == FLASH_MAGIC
            && self.version == FLASH_SCHEMA_VERSION
            && self.payload_len == (PAYLOAD_V2_SIZE as u16)
    }
}

/// Abstract flash storage backend trait to allow both Embassy Flash hardware driver
/// and host test memory buffers.
pub trait FlashBackend {
    /// Read `bytes` starting at flash `offset`.
    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), ()>;

    /// Erase flash region `[from, to)`.
    fn erase(&mut self, from: u32, to: u32) -> Result<(), ()>;

    /// Program `bytes` starting at flash `offset`.
    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), ()>;
}

#[cfg(feature = "embassy-stm32")]
impl<'d> FlashBackend for embassy_stm32::flash::Flash<'d, embassy_stm32::mode::Blocking> {
    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), ()> {
        self.blocking_read(offset, bytes).map_err(|_| ())
    }

    fn erase(&mut self, from: u32, to: u32) -> Result<(), ()> {
        self.blocking_erase(from, to).map_err(|_| ())
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), ()> {
        self.blocking_write(offset, bytes).map_err(|_| ())
    }
}

/// Errors returned by [`H5FlashStorage`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashStorageError {
    /// Read operation from Flash failed.
    ReadError,
    /// Erase operation on Flash sector failed.
    EraseError,
    /// Program / write operation to Flash failed.
    WriteError,
    /// Verification failed after programming.
    VerifyError,
}

/// STM32H5 Dual-Sector Ping-Pong Flash Storage Driver.
pub struct H5FlashStorage<B: FlashBackend> {
    backend: B,
    active_slot: Option<u8>, // 0 for Sector 14, 1 for Sector 15
    next_seq: u32,
}

impl<B: FlashBackend> H5FlashStorage<B> {
    /// Create a new flash storage instance wrapping `backend`.
    pub fn new(backend: B) -> Self {
        Self {
            backend,
            active_slot: None,
            next_seq: 1,
        }
    }

    /// Return the currently active ping-pong slot (0 = Sector 14, 1 = Sector 15).
    pub fn active_slot(&self) -> Option<u8> {
        self.active_slot
    }

    /// Return the next sequence counter to be assigned.
    pub fn next_seq(&self) -> u32 {
        self.next_seq
    }

    fn slot_offset(slot: u8) -> u32 {
        if slot == 0 {
            SECTOR_14_OFFSET
        } else {
            SECTOR_15_OFFSET
        }
    }

    /// Read and validate a schema-v3 slot record.
    fn inspect_slot(&mut self, slot: u8, payload_out: &mut [u8; PAYLOAD_V2_SIZE]) -> Option<u32> {
        let offset = Self::slot_offset(slot);
        let mut record = [0u8; RECORD_SIZE];
        if self.backend.read(offset, &mut record).is_err() {
            return None;
        }

        let header = SectorHeader::from_bytes(&record[0..HEADER_SIZE])?;
        if !header.is_valid_structure() {
            return None;
        }

        let payload = &record[HEADER_SIZE..RECORD_SIZE];
        let computed_crc = crc32_ieee(payload);
        if computed_crc != header.crc32 {
            return None;
        }

        payload_out.copy_from_slice(payload);
        Some(header.seq)
    }

    /// Load both `ControlTable` EEPROM and `KinematicsFlashConfig` from Sector 14/15.
    pub fn load_config_v2(
        &mut self,
        table: &mut ControlTable,
        kin: &mut KinematicsFlashConfig,
    ) -> Result<(), FlashStorageError> {
        let mut payload_0 = [0u8; PAYLOAD_V2_SIZE];
        let mut payload_1 = [0u8; PAYLOAD_V2_SIZE];

        let valid_0 = self.inspect_slot(0, &mut payload_0);
        let valid_1 = self.inspect_slot(1, &mut payload_1);

        let chosen = match (valid_0, valid_1) {
            (Some(seq_0), Some(seq_1)) => {
                if seq_0 >= seq_1 {
                    self.active_slot = Some(0);
                    self.next_seq = seq_0.wrapping_add(1);
                    Some(&payload_0)
                } else {
                    self.active_slot = Some(1);
                    self.next_seq = seq_1.wrapping_add(1);
                    Some(&payload_1)
                }
            }
            (Some(seq_0), None) => {
                self.active_slot = Some(0);
                self.next_seq = seq_0.wrapping_add(1);
                Some(&payload_0)
            }
            (None, Some(seq_1)) => {
                self.active_slot = Some(1);
                self.next_seq = seq_1.wrapping_add(1);
                Some(&payload_1)
            }
            (None, None) => None,
        };

        if let Some(payload) = chosen {
            table
                .eeprom_bytes_mut()
                .copy_from_slice(&payload[..EEPROM_AREA_SIZE]);
            if let Some(decoded) =
                KinematicsFlashConfig::from_bytes(&payload[EEPROM_AREA_SIZE..PAYLOAD_V2_SIZE])
            {
                *kin = decoded;
            }
            let kin_slice = &payload[EEPROM_AREA_SIZE..PAYLOAD_V2_SIZE];
            let min_p = f32::from_le_bytes([
                kin_slice[280],
                kin_slice[281],
                kin_slice[282],
                kin_slice[283],
            ]);
            let max_p = f32::from_le_bytes([
                kin_slice[284],
                kin_slice[285],
                kin_slice[286],
                kin_slice[287],
            ]);
            if min_p.is_finite() && max_p.is_finite() && min_p < max_p {
                table.write_f32(REG_MIN_POSITION_LIMIT, min_p);
                table.write_f32(REG_MAX_POSITION_LIMIT, max_p);
            }
            table.clear_error_flag(error_flags::FLASH_CORRUPT);
        } else {
            table.load_factory_defaults();
            *kin = KinematicsFlashConfig::default();
            table.set_error_flag(error_flags::FLASH_CORRUPT);
            self.active_slot = None;
            self.next_seq = 1;
        }
        Ok(())
    }

    /// Save both `ControlTable` EEPROM and `KinematicsFlashConfig` atomically to the inactive sector.
    pub fn save_config_v2(
        &mut self,
        table: &ControlTable,
        kin: &KinematicsFlashConfig,
    ) -> Result<(), FlashStorageError> {
        let target_slot = match self.active_slot {
            Some(0) => 1,
            _ => 0,
        };

        let target_offset = Self::slot_offset(target_slot);
        let mut payload = [0u8; PAYLOAD_V2_SIZE];
        payload[..EEPROM_AREA_SIZE].copy_from_slice(table.eeprom_bytes());
        let mut kin_bytes = kin.to_bytes();
        kin_bytes[280..284].copy_from_slice(&table.min_position_limit().to_le_bytes());
        kin_bytes[284..288].copy_from_slice(&table.max_position_limit().to_le_bytes());
        payload[EEPROM_AREA_SIZE..PAYLOAD_V2_SIZE].copy_from_slice(&kin_bytes);
        let crc = crc32_ieee(&payload);

        let header = SectorHeader {
            magic: FLASH_MAGIC,
            version: FLASH_SCHEMA_VERSION,
            payload_len: PAYLOAD_V2_SIZE as u16,
            seq: self.next_seq,
            crc32: crc,
        };

        let mut record = [0u8; RECORD_SIZE];
        record[0..HEADER_SIZE].copy_from_slice(&header.to_bytes());
        record[HEADER_SIZE..RECORD_SIZE].copy_from_slice(&payload);

        self.backend
            .erase(target_offset, target_offset + SECTOR_SIZE)
            .map_err(|_| FlashStorageError::EraseError)?;

        self.backend
            .write(target_offset, &record)
            .map_err(|_| FlashStorageError::WriteError)?;

        let mut readback = [0u8; RECORD_SIZE];
        self.backend
            .read(target_offset, &mut readback)
            .map_err(|_| FlashStorageError::ReadError)?;

        if readback != record {
            return Err(FlashStorageError::VerifyError);
        }

        self.active_slot = Some(target_slot);
        self.next_seq = self.next_seq.wrapping_add(1);
        Ok(())
    }

    /// Encode all 4 per-motor [`SensorLut1D<16>`] entries into a 16-byte-aligned `SLUT` block.
    pub fn encode_sensor_luts(
        luts: &[SensorLut1D<SENSOR_LUT_KNOTS>; SENSOR_LUT_COUNT],
    ) -> [u8; LUT_BLOCK_SIZE] {
        let mut block = [0u8; LUT_BLOCK_SIZE];
        for (i, lut) in luts.iter().enumerate() {
            let start = LUT_BLOCK_HEADER_SIZE + i * SENSOR_LUT_SLOT_SIZE;
            let _ = lut.serialize(&mut block[start..start + SENSOR_LUT_SLOT_SIZE]);
        }
        let crc = crc32_ieee(&block[LUT_BLOCK_HEADER_SIZE..LUT_BLOCK_SIZE]);
        block[0..4].copy_from_slice(&LUT_BLOCK_MAGIC);
        block[4] = LUT_BLOCK_VERSION;
        block[5] = SENSOR_LUT_COUNT as u8;
        block[6..8].copy_from_slice(&(LUT_BLOCK_PAYLOAD_SIZE as u16).to_le_bytes());
        block[8..12].copy_from_slice(&crc.to_le_bytes());
        block
    }

    /// Decode a 4-motor `SLUT` block. Returns `None` on bad magic, version, length, or CRC32.
    pub fn decode_sensor_luts(
        block: &[u8],
    ) -> Option<[SensorLut1D<SENSOR_LUT_KNOTS>; SENSOR_LUT_COUNT]> {
        if block.len() < LUT_BLOCK_SIZE {
            return None;
        }
        if block[0..4] != LUT_BLOCK_MAGIC
            || block[4] != LUT_BLOCK_VERSION
            || block[5] != (SENSOR_LUT_COUNT as u8)
        {
            return None;
        }
        let payload_len = u16::from_le_bytes([block[6], block[7]]) as usize;
        if payload_len != LUT_BLOCK_PAYLOAD_SIZE {
            return None;
        }
        let stored_crc = u32::from_le_bytes([block[8], block[9], block[10], block[11]]);
        let payload = &block[LUT_BLOCK_HEADER_SIZE..LUT_BLOCK_SIZE];
        if crc32_ieee(payload) != stored_crc {
            return None;
        }
        let mut out = [SensorLut1D::<SENSOR_LUT_KNOTS>::disabled(); SENSOR_LUT_COUNT];
        for (i, dst) in out.iter_mut().enumerate() {
            let start = i * SENSOR_LUT_SLOT_SIZE;
            *dst = SensorLut1D::<SENSOR_LUT_KNOTS>::deserialize(
                &payload[start..start + SENSOR_LUT_SLOT_SIZE],
            )
            .unwrap_or_else(SensorLut1D::disabled);
        }
        Some(out)
    }

    /// Load `ControlTable`, `KinematicsFlashConfig`, and per-motor `SensorLut1D<16>` array.
    ///
    /// Legacy records whose `LUT_BLOCK_OFFSET` region is still erased (`0xFF`) or lacks a
    /// valid `SLUT` header/CRC default cleanly to `[SensorLut1D::disabled(); 4]` without
    /// setting `FLASH_CORRUPT`.
    pub fn load_config_v2_with_luts(
        &mut self,
        table: &mut ControlTable,
        kin: &mut KinematicsFlashConfig,
        luts: &mut [SensorLut1D<SENSOR_LUT_KNOTS>; SENSOR_LUT_COUNT],
    ) -> Result<(), FlashStorageError> {
        *luts = [SensorLut1D::<SENSOR_LUT_KNOTS>::disabled(); SENSOR_LUT_COUNT];
        self.load_config_v2(table, kin)?;
        if let Some(slot) = self.active_slot {
            let offset = Self::slot_offset(slot) + LUT_BLOCK_OFFSET;
            let mut block = [0u8; LUT_BLOCK_SIZE];
            if self.backend.read(offset, &mut block).is_ok() {
                if let Some(decoded) = Self::decode_sensor_luts(&block) {
                    *luts = decoded;
                }
            }
        }
        Ok(())
    }

    /// Save `ControlTable`, `KinematicsFlashConfig`, and per-motor `SensorLut1D<16>` array
    /// atomically into the inactive ping-pong sector.
    pub fn save_config_v2_with_luts(
        &mut self,
        table: &ControlTable,
        kin: &KinematicsFlashConfig,
        luts: &[SensorLut1D<SENSOR_LUT_KNOTS>; SENSOR_LUT_COUNT],
    ) -> Result<(), FlashStorageError> {
        let target_slot = match self.active_slot {
            Some(0) => 1,
            _ => 0,
        };

        let target_offset = Self::slot_offset(target_slot);
        let mut payload = [0u8; PAYLOAD_V2_SIZE];
        payload[..EEPROM_AREA_SIZE].copy_from_slice(table.eeprom_bytes());
        let mut kin_bytes = kin.to_bytes();
        kin_bytes[280..284].copy_from_slice(&table.min_position_limit().to_le_bytes());
        kin_bytes[284..288].copy_from_slice(&table.max_position_limit().to_le_bytes());
        payload[EEPROM_AREA_SIZE..PAYLOAD_V2_SIZE].copy_from_slice(&kin_bytes);
        let crc = crc32_ieee(&payload);

        let header = SectorHeader {
            magic: FLASH_MAGIC,
            version: FLASH_SCHEMA_VERSION,
            payload_len: PAYLOAD_V2_SIZE as u16,
            seq: self.next_seq,
            crc32: crc,
        };

        let mut record = [0u8; RECORD_SIZE];
        record[0..HEADER_SIZE].copy_from_slice(&header.to_bytes());
        record[HEADER_SIZE..RECORD_SIZE].copy_from_slice(&payload);

        let lut_block = Self::encode_sensor_luts(luts);
        let lut_offset = target_offset + LUT_BLOCK_OFFSET;

        self.backend
            .erase(target_offset, target_offset + SECTOR_SIZE)
            .map_err(|_| FlashStorageError::EraseError)?;

        self.backend
            .write(target_offset, &record)
            .map_err(|_| FlashStorageError::WriteError)?;

        self.backend
            .write(lut_offset, &lut_block)
            .map_err(|_| FlashStorageError::WriteError)?;

        let mut readback = [0u8; RECORD_SIZE];
        self.backend
            .read(target_offset, &mut readback)
            .map_err(|_| FlashStorageError::ReadError)?;

        if readback != record {
            return Err(FlashStorageError::VerifyError);
        }

        let mut lut_readback = [0u8; LUT_BLOCK_SIZE];
        self.backend
            .read(lut_offset, &mut lut_readback)
            .map_err(|_| FlashStorageError::ReadError)?;

        if lut_readback != lut_block {
            return Err(FlashStorageError::VerifyError);
        }

        self.active_slot = Some(target_slot);
        self.next_seq = self.next_seq.wrapping_add(1);
        Ok(())
    }
}

impl<B: FlashBackend> ConfigStorage for H5FlashStorage<B> {
    type Error = FlashStorageError;

    fn load_config(&mut self, table: &mut ControlTable) -> Result<(), Self::Error> {
        let mut kin = KinematicsFlashConfig::default();
        self.load_config_v2(table, &mut kin)
    }

    fn save_config(&mut self, table: &ControlTable) -> Result<(), Self::Error> {
        self.save_config_v2(table, &KinematicsFlashConfig::default())
    }

    fn factory_reset(&mut self, table: &mut ControlTable) -> Result<(), Self::Error> {
        table.load_factory_defaults();
        table.clear_error_flag(error_flags::FLASH_CORRUPT);

        // Erase both persistence sectors
        let _ = self.backend.erase(SECTOR_14_OFFSET, SECTOR_14_OFFSET + SECTOR_SIZE);
        let _ = self.backend.erase(SECTOR_15_OFFSET, SECTOR_15_OFFSET + SECTOR_SIZE);

        self.active_slot = None;
        self.next_seq = 1;
        Ok(())
    }
}

/// Implement [`BlobStorage`] for [`H5FlashStorage`].
///
/// Blob keys map to fixed 512-byte slots in a reserved region of Sector 15,
/// leaving the ping-pong configuration record at the sector start untouched.
/// Each slot carries a magic, a little-endian length, the payload and a
/// trailing IEEE CRC32 so partially-programmed slots are rejected.
impl<B: FlashBackend> BlobStorage for H5FlashStorage<B> {
    type Error = FlashStorageError;

    fn load_blob(&mut self, key: u8, buf: &mut [u8]) -> Result<usize, Self::Error> {
        Self::validate_blob_key(key)?;
        let offset = Self::blob_offset(key);
        let mut slot = [0u8; BLOB_SLOT_SIZE as usize];
        self.backend.read(offset, &mut slot).map_err(|_| FlashStorageError::ReadError)?;

        let magic = u32::from_le_bytes([slot[0], slot[1], slot[2], slot[3]]);
        if magic != BLOB_MAGIC {
            return Err(FlashStorageError::VerifyError);
        }
        let len = u32::from_le_bytes([slot[4], slot[5], slot[6], slot[7]]) as usize;
        if len > MAX_BLOB_LEN || buf.len() < len {
            return Err(FlashStorageError::VerifyError);
        }
        let payload = &slot[8..8 + len];
        let stored_crc = u32::from_le_bytes([
            slot[8 + len],
            slot[9 + len],
            slot[10 + len],
            slot[11 + len],
        ]);
        if crc32_ieee(payload) != stored_crc {
            return Err(FlashStorageError::VerifyError);
        }
        buf[..len].copy_from_slice(payload);
        Ok(len)
    }

    fn save_blob(&mut self, key: u8, data: &[u8]) -> Result<(), Self::Error> {
        Self::validate_blob_key(key)?;
        if data.len() > MAX_BLOB_LEN {
            return Err(FlashStorageError::WriteError);
        }
        let offset = Self::blob_offset(key);
        let mut slot = [0xFFu8; BLOB_SLOT_SIZE as usize];
        slot[0..4].copy_from_slice(&BLOB_MAGIC.to_le_bytes());
        slot[4..8].copy_from_slice(&(data.len() as u32).to_le_bytes());
        slot[8..8 + data.len()].copy_from_slice(data);
        let crc = crc32_ieee(data);
        slot[8 + data.len()..12 + data.len()].copy_from_slice(&crc.to_le_bytes());

        self.backend.erase(offset, offset + BLOB_SLOT_SIZE).map_err(|_| FlashStorageError::EraseError)?;
        self.backend.write(offset, &slot).map_err(|_| FlashStorageError::WriteError)?;

        let mut readback = [0u8; BLOB_SLOT_SIZE as usize];
        self.backend.read(offset, &mut readback).map_err(|_| FlashStorageError::ReadError)?;
        if readback != slot {
            return Err(FlashStorageError::VerifyError);
        }
        Ok(())
    }

    fn erase_blob(&mut self, key: u8) -> Result<(), Self::Error> {
        Self::validate_blob_key(key)?;
        let offset = Self::blob_offset(key);
        self.backend.erase(offset, offset + BLOB_SLOT_SIZE).map_err(|_| FlashStorageError::EraseError)
    }
}

impl<B: FlashBackend> H5FlashStorage<B> {
    /// Reject keys whose slot would run past the end of Sector 15.
    fn validate_blob_key(key: u8) -> Result<(), FlashStorageError> {
        if BLOB_AREA_OFFSET + (key as u32 + 1) * BLOB_SLOT_SIZE > SECTOR_SIZE {
            Err(FlashStorageError::WriteError)
        } else {
            Ok(())
        }
    }

    /// Flash offset of the slot for a `BlobStorage` key.
    fn blob_offset(key: u8) -> u32 {
        SECTOR_15_OFFSET + BLOB_AREA_OFFSET + (key as u32) * BLOB_SLOT_SIZE
    }
}

/// In-memory mock Flash storage backend for host testing.
#[derive(Debug)]
pub struct MockFlashBackend<const SIZE: usize = 0x20000> {
    pub memory: [u8; SIZE],
}

impl<const SIZE: usize> Default for MockFlashBackend<SIZE> {
    fn default() -> Self {
        Self {
            memory: [0xFF; SIZE],
        }
    }
}

impl<const SIZE: usize> MockFlashBackend<SIZE> {
    pub fn new() -> Self {
        Self::default()
    }
}

impl<const SIZE: usize> FlashBackend for MockFlashBackend<SIZE> {
    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), ()> {
        let start = offset as usize;
        let end = start + bytes.len();
        if end <= SIZE {
            bytes.copy_from_slice(&self.memory[start..end]);
            Ok(())
        } else {
            Err(())
        }
    }

    fn erase(&mut self, from: u32, to: u32) -> Result<(), ()> {
        let start = from as usize;
        let end = to as usize;
        if end <= SIZE && start <= end {
            self.memory[start..end].fill(0xFF);
            Ok(())
        } else {
            Err(())
        }
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), ()> {
        let start = offset as usize;
        let end = start + bytes.len();
        if end <= SIZE {
            // Flash programming can only clear 1s to 0s
            for (i, &b) in bytes.iter().enumerate() {
                self.memory[start + i] &= b;
            }
            Ok(())
        } else {
            Err(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_crc32_known_vector() {
        // Standard check: CRC32("123456789") == 0xCBF43926
        let input = b"123456789";
        let crc = crc32_ieee(input);
        assert_eq!(crc, 0xCBF4_3926);
    }

    #[test]
    fn test_ping_pong_slot_rotation_and_recovery() {
        let mock = MockFlashBackend::<0x20000>::new();
        let mut storage = H5FlashStorage::new(mock);
        let mut table = ControlTable::new();

        // 1. Initial boot on blank flash -> loads defaults, sets FLASH_CORRUPT
        storage.load_config(&mut table).unwrap();
        assert_eq!(storage.active_slot(), None);
        assert_eq!(storage.next_seq(), 1);
        assert_ne!(table.hardware_error_status() & error_flags::FLASH_CORRUPT, 0);

        // 2. Modify table and save -> should write to Slot 0
        table.set_node_id(0x42);
        table.set_motor_phase_resistance(0, 2.5);
        storage.save_config(&table).unwrap();

        assert_eq!(storage.active_slot(), Some(0));
        assert_eq!(storage.next_seq(), 2);

        // 3. Second save -> should ping-pong to Slot 1
        table.set_node_id(0x43);
        storage.save_config(&table).unwrap();

        assert_eq!(storage.active_slot(), Some(1));
        assert_eq!(storage.next_seq(), 3);

        // 4. Simulate reboot: new storage instance reading from same flash backend
        let mut new_storage = H5FlashStorage::new(storage.backend);
        let mut boot_table = ControlTable::new();
        new_storage.load_config(&mut boot_table).unwrap();

        assert_eq!(new_storage.active_slot(), Some(1));
        assert_eq!(boot_table.node_id(), 0x43);
        assert_eq!(boot_table.motor_phase_resistance(0), 2.5);
        assert_eq!(boot_table.hardware_error_status() & error_flags::FLASH_CORRUPT, 0);

        // 5. Corrupt active slot header CRC and verify fallback to older valid slot 0
        let slot_1_offset = SECTOR_15_OFFSET as usize;
        new_storage.backend.memory[slot_1_offset + 12] ^= 0xFF; // Invert CRC byte

        let mut fallback_storage = H5FlashStorage::new(new_storage.backend);
        let mut fallback_table = ControlTable::new();
        fallback_storage.load_config(&mut fallback_table).unwrap();

        assert_eq!(fallback_storage.active_slot(), Some(0));
        assert_eq!(fallback_table.node_id(), 0x42); // Reverted to slot 0 valid content
    }

    #[test]
    fn test_v4_kinematics_crc32_round_trip() {
        assert_eq!(FLASH_SCHEMA_VERSION, 4);
        let mock = MockFlashBackend::<0x20000>::new();
        let mut storage = H5FlashStorage::new(mock);
        let mut table = ControlTable::new();
        table.set_node_id(0x45);

        let mut kin = KinematicsFlashConfig::default();
        kin.coupling_mask = 0x03;
        kin.sensor_map = [2, 3, 0, 1];
        kin.transmission_type = 1; // CoupledDifferential
        kin.gear_ratio = 2.5;
        kin.backlash_delta = 0.012;
        kin.joint_offset_alpha = 0.25;
        kin.joint_offset_beta = -0.5;
        kin.diff_matrix = [0.5, 0.5, 0.5, -0.5];
        kin.linkage_lengths = [100.0, 30.0, 90.0, 40.0];
        kin.lut_mot_min = -1.0;
        kin.lut_mot_max = 1.0;
        kin.lut_points = 4;
        kin.lut_table[0..4].copy_from_slice(&[-0.5, -0.1, 0.1, 0.5]);
        kin.outer_pid_alpha = [18.0, 0.5, 0.02, 40.0, 100.0];
        kin.outer_pid_beta = [16.0, 0.2, 0.01, 35.0, 80.0];
        kin.boundary_enabled = true;
        kin.homing_mode = 1;
        kin.boundary_center = [0.1, -0.1];
        kin.boundary_margin = 0.03;
        kin.boundary_r_max = [0.7; MAX_FLASH_LUT_POINTS];
        kin.m_zero = [0.25, -0.25];
        kin.corner_phi = 0.785;
        kin.corner_stop = [0.5, 0.5];

        storage.save_config_v2(&table, &kin).unwrap();

        let mut reboot_storage = H5FlashStorage::new(storage.backend);
        let mut reboot_table = ControlTable::new();
        let mut reboot_kin = KinematicsFlashConfig::default();
        reboot_storage
            .load_config_v2(&mut reboot_table, &mut reboot_kin)
            .unwrap();

        assert_eq!(reboot_table.node_id(), 0x45);
        assert_eq!(reboot_kin, kin);
        assert_eq!(
            reboot_table.hardware_error_status() & error_flags::FLASH_CORRUPT,
            0
        );
    }

    #[test]
    fn test_v3_kinematics_byte_layout() {
        let mut kin = KinematicsFlashConfig::default();
        kin.coupling_mask = 0x05;
        kin.sensor_map = [3, 2, 1, 0];
        kin.transmission_type = 2;

        let bytes = kin.to_bytes();
        assert_eq!(bytes[0], 0x05, "coupling_mask lives at buf[0]");
        assert_eq!(&bytes[1..5], &[3, 2, 1, 0], "sensor_map lives at buf[1..5]");
        assert_eq!(bytes[5], 0, "buf[5] is reserved");
        assert_eq!(bytes[6], 2, "later offsets are unchanged");
        assert_eq!(KinematicsFlashConfig::from_bytes(&bytes), Some(kin));
    }

    #[test]
    fn test_core_config_conversion_round_trip() {
        let mut config = KinematicsConfig::<MAX_FLASH_LUT_POINTS>::default();
        config.coupling_mask = 0x0A;
        config.sensor_map = [1, 0, 3, 2];
        config.transmission_type = 3;
        config.gear_ratio = 1.75;
        config.diff_matrix = [1.0, 0.0, 0.5, -0.5];
        config.lut_points = 5;
        config.lut_table[4] = 0.42;
        config.boundary_enabled = true;
        config.homing_mode = 1;
        config.boundary_center = [0.3, -0.2];
        config.boundary_r_max = [0.9; MAX_FLASH_LUT_POINTS];
        config.corner_phi = 1.2;
        config.corner_stop = [0.4, 0.6];

        let flash = KinematicsFlashConfig::from_config(config);
        assert_eq!(flash.config, config);
        assert_eq!(flash.to_config(), config);
        assert_eq!(flash.coupling_mask, 0x0A);
        assert_eq!(flash.gear_ratio, 1.75);

        // Byte serialization must be unchanged by the in-memory ownership move.
        let bytes = flash.to_bytes();
        let decoded = KinematicsFlashConfig::from_bytes(&bytes).unwrap();
        assert_eq!(decoded.config, config);
        assert_eq!(decoded.to_bytes(), bytes);
    }

    #[test]
    fn test_sensor_luts_round_trip_and_legacy_erased() {
        let mock = MockFlashBackend::<0x20000>::new();
        let mut storage = H5FlashStorage::new(mock);
        let mut table = ControlTable::new();
        let kin = KinematicsFlashConfig::default();

        // 1. Legacy record saved without SLUT block (erased 0xFF at LUT_BLOCK_OFFSET).
        table.set_node_id(0x31);
        storage.save_config_v2(&table, &kin).unwrap();

        let mut legacy_storage = H5FlashStorage::new(storage.backend);
        let mut boot_table = ControlTable::new();
        let mut boot_kin = KinematicsFlashConfig::default();
        let mut boot_luts = [SensorLut1D::<SENSOR_LUT_KNOTS>::disabled(); SENSOR_LUT_COUNT];
        legacy_storage
            .load_config_v2_with_luts(&mut boot_table, &mut boot_kin, &mut boot_luts)
            .unwrap();
        assert_eq!(boot_table.node_id(), 0x31);
        assert_eq!(
            boot_table.hardware_error_status() & error_flags::FLASH_CORRUPT,
            0
        );
        for lut in &boot_luts {
            assert!(!lut.is_enabled());
            assert_eq!(lut.len, 0);
        }

        // 2. Save with populated LUTs -> ping-pongs to Slot 1 and reads back identically.
        let mut luts = [SensorLut1D::<SENSOR_LUT_KNOTS>::disabled(); SENSOR_LUT_COUNT];
        luts[0] = SensorLut1D::from_knots(&[-1.0, 0.0, 1.0], &[-0.9, 0.05, 1.1], false).unwrap();
        luts[2] = SensorLut1D::from_knots(&[0.0, 1.5, 3.0], &[0.0, 1.6, 2.9], true).unwrap();
        legacy_storage
            .save_config_v2_with_luts(&boot_table, &boot_kin, &luts)
            .unwrap();
        assert_eq!(legacy_storage.active_slot(), Some(1));

        let mut reboot_storage = H5FlashStorage::new(legacy_storage.backend);
        let mut r_table = ControlTable::new();
        let mut r_kin = KinematicsFlashConfig::default();
        let mut r_luts = [SensorLut1D::<SENSOR_LUT_KNOTS>::disabled(); SENSOR_LUT_COUNT];
        reboot_storage
            .load_config_v2_with_luts(&mut r_table, &mut r_kin, &mut r_luts)
            .unwrap();
        assert_eq!(r_table.node_id(), 0x31);
        assert_eq!(r_luts[0], luts[0]);
        assert!(!r_luts[1].is_enabled());
        assert_eq!(r_luts[2], luts[2]);
        assert!(!r_luts[3].is_enabled());

        // 3. Corrupt SLUT block CRC -> falls back to disabled LUTs, table stays valid.
        let slut_off = (SECTOR_15_OFFSET + LUT_BLOCK_OFFSET) as usize;
        reboot_storage.backend.memory[slut_off + 20] ^= 0xFF;
        let mut corrupt_storage = H5FlashStorage::new(reboot_storage.backend);
        let mut c_table = ControlTable::new();
        let mut c_kin = KinematicsFlashConfig::default();
        let mut c_luts = [SensorLut1D::<SENSOR_LUT_KNOTS>::disabled(); SENSOR_LUT_COUNT];
        corrupt_storage
            .load_config_v2_with_luts(&mut c_table, &mut c_kin, &mut c_luts)
            .unwrap();
        assert_eq!(c_table.node_id(), 0x31);
        assert_eq!(
            c_table.hardware_error_status() & error_flags::FLASH_CORRUPT,
            0
        );
        for lut in &c_luts {
            assert!(!lut.is_enabled());
        }
    }
}
