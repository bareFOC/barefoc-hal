//! Reusable STM32H5 MultiBus / I2C2 / I3C2 / UART comms runner macro.
//!
//! Extracted verbatim from `bareFOC/src/runners/comms.rs` so the `.cfg`-driven
//! firmware crate stays a thin wrapper while preserving every `#[inline(never)]`
//! stack-safety boundary, `#[interrupt]` vector, and `BASEPRI=0x10` lock.

#[macro_export]
macro_rules! stm32_define_comms_runner {
    () => {
use core::sync::atomic::Ordering;

use barefoc_core::control_table::{
    CMD_SAVE_CONFIG, CMD_SCAN_SENSORS,
};
use barefoc_drivers::comms::RegisterBridge;
use barefoc_multibus::profile::{
    multi_motor_profile_into, register_save_config_hook, register_sensor_map_hook, MultiMotorState,
};
use barefoc_multibus::table::HookResult;
use barefoc_multibus::transport::RegServer;
use barefoc_multibus::register_coupling_mask_hook;
#[cfg(bus_i3c)]
use barefoc_stm32::bus_target_i3c::{ServiceOutcome, Stm32I3cTarget};
#[cfg(bus_i2c)]
use barefoc_stm32::bus_target_i2c::Stm32I2cTarget;
#[cfg(bus_uart_multibus)]
use barefoc_stm32::bus_target_uart_multibus::{
    MultibusServiceOutcome, Stm32UartMultibusTarget, UartMultibusPins, WireMode,
};
#[cfg(bus_uart_multibus)]
use barefoc_core::traits::uid::HardwareUid;
use embassy_executor::InterruptExecutor;
use embassy_stm32::interrupt;
#[cfg(bus_i3c)]
use embassy_stm32::interrupt::InterruptExt;
#[cfg(bus_i3c)]
use embassy_time::Instant;
use embassy_time::Timer;
#[cfg(bus_i3c)]
use crate::log::rprintln;

use super::board::{
    clamp_coupling_mask, HostBusRawMutex, SharedServoState,
    ACTIVE_NODE_ID, HOST_BUS_LAST_MS, HOST_BUS_SEEN, I3C2_BUS_HEALTHY, I3C_TARGET_ALIVE,
    RW_SYNC_NEEDED, REBOOT_APP_REQUESTED, SAVE_CONFIG_REQUESTED, SCAN_RESULTS_DIRTY,
    SCAN_SENSORS_REQUESTED,
    SENSOR_PROXY_REQUESTED, SENSOR_PROXY_RESULT_DIRTY, SHARED_CONTROL_TABLE, SHARED_DC,
};
use crate::bsp::N_MOTORS;

#[cfg(feature = "i2c-proxy")]
use barefoc_multibus::I2cProxyStaging;
#[cfg(feature = "sensor-lut")]
use barefoc_multibus::SensorLutStaging;

#[cfg(any(not(feature = "sensor-lut"), not(feature = "i2c-proxy")))]
fn noop_ext_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    _bytes: &[u8],
) -> HookResult {
    HookResult::Applied
}

#[cfg(feature = "sensor-lut")]
static SHARED_SENSOR_LUTS: embassy_sync::blocking_mutex::Mutex<
    HostBusRawMutex,
    core::cell::RefCell<SensorLutStaging>,
> = embassy_sync::blocking_mutex::Mutex::new(core::cell::RefCell::new(SensorLutStaging::new()));

#[cfg(not(feature = "sensor-lut"))]
static SHARED_RAW_ANGLES: embassy_sync::blocking_mutex::Mutex<
    HostBusRawMutex,
    core::cell::RefCell<[f32; 4]>,
> = embassy_sync::blocking_mutex::Mutex::new(core::cell::RefCell::new([0.0; 4]));

/// Seed the boot-loaded per-motor `SensorLut1D<16>` array into the MultiBus bridge.
#[cfg(feature = "sensor-lut")]
pub fn set_boot_sensor_luts(luts: [barefoc_core::sensors::lut::SensorLut1D<16>; 4]) {
    SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().set_boot_luts(luts));
}

/// Publish unlinearized raw shaft angles (before `SensorLut1D` & `zero_offset`).
pub fn publish_raw_angles(angles: &[f32]) {
    #[cfg(feature = "sensor-lut")]
    {
        SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().publish_raw_angles(angles));
    }
    #[cfg(not(feature = "sensor-lut"))]
    {
        SHARED_RAW_ANGLES.lock(|r| {
            let mut dst = r.borrow_mut();
            for (d, &a) in dst.iter_mut().zip(angles.iter()) {
                *d = a;
            }
        });
    }
}

/// Apply any pending `REG_SENSOR_LUT_CTRL` command to `luts` from the 1 kHz motor task.
#[cfg(feature = "sensor-lut")]
pub fn apply_pending_sensor_lut_cmd(
    luts: &mut [barefoc_core::sensors::lut::SensorLut1D<16>; 4],
) -> bool {
    SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().apply_pending_cmd(luts))
}

/// Atomically drain any pending `REG_SET_ZERO_CMD` (`(motor_idx, mode)`).
static PENDING_SET_ZERO: core::sync::atomic::AtomicU16 = core::sync::atomic::AtomicU16::new(0);

/// Take and clear the pending `REG_SET_ZERO_CMD` request queued from MultiBus.
pub fn take_pending_set_zero() -> Option<(usize, barefoc_core::kinematics::SetZeroMode)> {
    let packed = PENDING_SET_ZERO.swap(0, Ordering::AcqRel);
    if packed == 0 {
        return None;
    }
    let idx = ((packed >> 8) as usize).checked_sub(1)?;
    let mode = barefoc_core::kinematics::SetZeroMode::from_u8((packed & 0xFF) as u8)?;
    if mode == barefoc_core::kinematics::SetZeroMode::None {
        return None;
    }
    Some((idx, mode))
}

fn set_zero_cmd_hook<const N: usize, B: RegisterBridge>(
    ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&raw) = bytes.first() {
        if let Some(mode) = barefoc_core::kinematics::SetZeroMode::from_u8(raw) {
            if mode != barefoc_core::kinematics::SetZeroMode::None {
                let packed = (((ctx.selected() as u16) + 1) << 8) | (raw as u16);
                PENDING_SET_ZERO.store(packed, Ordering::Release);
                return HookResult::SelfClear;
            }
        } else {
            return HookResult::SelfClear;
        }
    }
    HookResult::Applied
}

#[cfg(feature = "sensor-lut")]
fn sensor_lut_ctrl_hook<const N: usize, B: RegisterBridge>(
    ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&cmd) = bytes.first() {
        let queued = SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().queue_ctrl(ctx.selected(), cmd));
        if queued {
            return HookResult::SelfClear;
        }
    }
    HookResult::Applied
}

#[cfg(feature = "sensor-lut")]
fn sensor_lut_index_hook<const N: usize, B: RegisterBridge>(
    ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&raw_idx) = bytes.first() {
        SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().select_index(ctx.selected(), raw_idx));
    }
    HookResult::Applied
}

#[cfg(feature = "sensor-lut")]
fn sensor_lut_raw_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().stage_raw_bytes(bytes));
    HookResult::Applied
}

#[cfg(feature = "sensor-lut")]
fn sensor_lut_mech_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    SHARED_SENSOR_LUTS.lock(|s| s.borrow_mut().stage_mech_bytes(bytes));
    HookResult::Applied
}

#[inline(always)]
fn record_host_bus_activity() {
    HOST_BUS_LAST_MS.store(
        embassy_time::Instant::now().as_millis() as u32,
        Ordering::Relaxed,
    );
    HOST_BUS_SEEN.store(true, Ordering::Relaxed);
}

pub const REG_SAVE_CONFIG_MULTIBUS: u16 = barefoc_multibus::REG_SAVE_CONFIG;
pub const REG_SENSOR_MAP_MULTIBUS: u16 = barefoc_multibus::REG_SENSOR_MAP;

fn bootloader_write_hook(frame: &[u8]) {
    if frame.len() == 1 && frame[0] == 0xF0 {
        let active_node_id = {
            let id = SHARED_CONTROL_TABLE.lock(|ct| ct.borrow().node_id());
            if barefoc_core::is_valid_node_id(id) {
                id
            } else {
                ACTIVE_NODE_ID.load(Ordering::Relaxed)
            }
        };
        crate::hal::watchdog_clear_boot_guard();
        #[cfg(has_bootloader)]
        {
            // Transport-agnostic helper: records the active bus on the
            // handoff (mailbox written by enter_bareboot itself), then
            // disarms + resets. No pre-written mailbox here — the helper
            // is the single writer, with the protocol bus encoding.
            let mut helper = crate::hal::bareboot_helper();
            #[cfg(bus_uart_multibus)]
            helper.set_active_bus(bareboot_helper::BUS_TYPE_UART_MULTIBUS, active_node_id);
            #[cfg(not(bus_uart_multibus))]
            helper.set_active_bus(bareboot_helper::BUS_TYPE_I2C, active_node_id);
            #[cfg(mcu_stm32g431cb)]
            helper.enter(&mut barefoc_stm32::stm32g4::Stm32G4Bootloader::new());
            #[cfg(not(mcu_stm32g431cb))]
            helper.enter(&mut barefoc_stm32::stm32h5::Stm32H5Bootloader::new());
        }
    } else if (frame.len() >= 2
        && u16::from(frame[0]) == REG_SAVE_CONFIG_MULTIBUS
        && frame[1] == CMD_SAVE_CONFIG)
        || (frame.len() >= 2
            && frame[0] == (barefoc_core::control_table::REG_SAVE_CONFIG_CMD as u8)
            && frame[1] == CMD_SAVE_CONFIG)
    {
        SAVE_CONFIG_REQUESTED.store(true, Ordering::Relaxed);
    }
}

fn multibus_save_config_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if !bytes.is_empty() && bytes[0] == CMD_SAVE_CONFIG {
        SAVE_CONFIG_REQUESTED.store(true, Ordering::Relaxed);
        HookResult::SelfClear
    } else {
        HookResult::Applied
    }
}

fn reboot_app_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if bytes.first().copied() == Some(barefoc_multibus::profile::CMD_REBOOT_APP) {
        REBOOT_APP_REQUESTED.store(true, Ordering::Release);
        HookResult::SelfClear
    } else {
        HookResult::Applied
    }
}

fn cmd_scan_sensors_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if !bytes.is_empty() && bytes[0] == CMD_SCAN_SENSORS {
        SCAN_SENSORS_REQUESTED.store(true, Ordering::Relaxed);
        HookResult::SelfClear
    } else {
        HookResult::Applied
    }
}

#[cfg(feature = "i2c-proxy")]
static I2C_PROXY_STAGING: embassy_sync::blocking_mutex::Mutex<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    core::cell::RefCell<I2cProxyStaging>,
> = embassy_sync::blocking_mutex::Mutex::new(core::cell::RefCell::new(I2cProxyStaging::new()));

#[cfg(feature = "i2c-proxy")]
fn i2c_proxy_addr_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&addr) = bytes.first() {
        let addr7 = I2C_PROXY_STAGING.lock(|p| p.borrow_mut().set_addr(addr));
        SHARED_DC.lock(|dc| {
            let mut s = dc.borrow_mut();
            s.sensor_proxy.bus = barefoc_core::SENSOR_PROXY_BUS_I2C;
            s.sensor_proxy.target = addr7;
        });
    }
    HookResult::Applied
}

#[cfg(feature = "i2c-proxy")]
fn i2c_proxy_len_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&len) = bytes.first() {
        I2C_PROXY_STAGING.lock(|p| p.borrow_mut().set_len(len));
    }
    HookResult::Applied
}

#[cfg(feature = "i2c-proxy")]
fn i2c_proxy_reg_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&reg) = bytes.first() {
        I2C_PROXY_STAGING.lock(|p| p.borrow_mut().set_reg(reg));
    }
    HookResult::Applied
}

#[cfg(feature = "i2c-proxy")]
fn i2c_proxy_data_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    let start = offset
        .saturating_sub(barefoc_multibus::profile::REG_I2C_PROXY_DATA) as usize;
    I2C_PROXY_STAGING.lock(|p| p.borrow_mut().write_data(start, bytes));
    HookResult::Applied
}

#[cfg(feature = "i2c-proxy")]
fn i2c_proxy_cmd_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&cmd) = bytes.first() {
        if let Some(req) = I2C_PROXY_STAGING.lock(|p| p.borrow().build_request(cmd)) {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.sensor_proxy = req;
                s.sensor_proxy_status = barefoc_core::SENSOR_PROXY_STATUS_BUSY;
            });
            SENSOR_PROXY_REQUESTED.store(true, Ordering::Release);
            return HookResult::SelfClear;
        }
    }
    HookResult::Applied
}

fn sensor_proxy_cmd_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let Some(&cmd) = bytes.first() {
        if cmd != barefoc_core::SENSOR_PROXY_CMD_NONE {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.sensor_proxy.cmd = cmd;
                s.sensor_proxy_status = barefoc_core::SENSOR_PROXY_STATUS_BUSY;
            });
            SENSOR_PROXY_REQUESTED.store(true, Ordering::Release);
            return HookResult::SelfClear;
        }
    }
    HookResult::Applied
}

fn name_write_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    SHARED_CONTROL_TABLE.lock(|ct| {
        barefoc_multibus::hooks::apply_name_write(offset, bytes, &mut ct.borrow_mut());
    });
    HookResult::Applied
}

static SENSOR_ANGLE_PLANE_DIRTY_MASK: core::sync::atomic::AtomicU8 =
    core::sync::atomic::AtomicU8::new(0);

/// Atomically drain the bitmask of sensor slots whose TMAG5273 angle plane was updated via MultiBus.
pub fn take_angle_plane_dirty_mask() -> u8 {
    SENSOR_ANGLE_PLANE_DIRTY_MASK.swap(0, Ordering::AcqRel)
}

fn sensor_angle_planes_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    let dirty = SHARED_CONTROL_TABLE.lock(|ct| {
        barefoc_multibus::hooks::apply_angle_planes_write(offset, bytes, &mut ct.borrow_mut())
    });
    if dirty != 0 {
        SENSOR_ANGLE_PLANE_DIRTY_MASK.fetch_or(dirty, Ordering::Release);
    }
    HookResult::Applied
}

static SENSOR_MAG_RANGE_DIRTY_MASK: core::sync::atomic::AtomicU8 =
    core::sync::atomic::AtomicU8::new(0);

/// Atomically drain the bitmask of sensor slots whose TMAG5273 magnetic range was updated via MultiBus.
pub fn take_mag_range_dirty_mask() -> u8 {
    SENSOR_MAG_RANGE_DIRTY_MASK.swap(0, Ordering::AcqRel)
}

fn sensor_mag_ranges_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    let dirty = SHARED_CONTROL_TABLE.lock(|ct| {
        barefoc_multibus::hooks::apply_mag_ranges_write(offset, bytes, &mut ct.borrow_mut())
    });
    if dirty != 0 {
        SENSOR_MAG_RANGE_DIRTY_MASK.fetch_or(dirty, Ordering::Release);
    }
    HookResult::Applied
}

fn disable_modes_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    let dirty = SHARED_CONTROL_TABLE.lock(|ct| {
        barefoc_multibus::hooks::apply_disable_modes_write(offset, bytes, &mut ct.borrow_mut())
    });
    if dirty != 0 {
        let start_slot = offset.saturating_sub(barefoc_multibus::profile::REG_DISABLE_MODES) as usize;
        SHARED_DC.lock(|dc| {
            let mut dc = dc.borrow_mut();
            for i in 0..bytes.len() {
                let slot = start_slot + i;
                if slot < N_MOTORS {
                    let mode = if bytes[i] == 1 { 1 } else { 0 };
                    dc.motors[slot].disable_mode = mode;
                }
            }
        });
    }
    HookResult::Applied
}

fn sensor_slot_config_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    offset: u16,
    bytes: &[u8],
) -> HookResult {
    if let (Some(&val), Some(reg)) = (
        bytes.first(),
        barefoc_multibus::hooks::sensor_slot_control_table_offset(offset),
    ) {
        if let Some(slot) = barefoc_multibus::hooks::sensor_slot_bus_addr_index(offset) {
            let is_i2c = SHARED_CONTROL_TABLE.lock(|ct| {
                let ty = ct.borrow().sensor_type(slot) as u8;
                // TMAG5273 (2) and AS5600 (3) are I2C sensors; guard against
                // reserved addresses like a stray `0x02` overwriting a live slot.
                ty == 2 || ty == 3
            });
            if is_i2c && !barefoc_multibus::hooks::is_valid_i2c_sensor_addr(val) {
                return HookResult::Applied;
            }
        }
        SHARED_CONTROL_TABLE.lock(|ct| ct.borrow_mut().write_u8(reg, val));
    }
    HookResult::Applied
}

fn coupling_mask_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    match barefoc_multibus::hooks::validate_coupling_mask_write(bytes) {
        Some(raw) => {
            let mask = clamp_coupling_mask(raw);
            SHARED_DC.lock(|s| {
                let mut s = s.borrow_mut();
                s.coupling_mask = mask;
                s.kin.coupling_mask = mask;
            });
            HookResult::Applied
        }
        None => HookResult::SelfClear,
    }
}

fn sensor_map_hook<const N: usize, B: RegisterBridge>(
    _ctx: &mut MultiMotorState<N, B>,
    _offset: u16,
    bytes: &[u8],
) -> HookResult {
    match barefoc_multibus::hooks::decode_sensor_map_write(bytes) {
        Some(map4) => {
            SHARED_DC.lock(|s| {
                let mut s = s.borrow_mut();
                for i in 0..N_MOTORS.min(4) {
                    s.sensor_map[i] = map4[i];
                }
                s.kin.sensor_map = map4;
            });
            HookResult::Applied
        }
        None => HookResult::SelfClear,
    }
}

pub static I2C_TARGET_EXECUTOR: InterruptExecutor = InterruptExecutor::new();
#[cfg(bus_i3c)]
static I3C_TARGET_READY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
#[cfg(bus_i3c)]
static I3C2_ISR_ACTIVITY: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
#[cfg(bus_i2c)]
static I2C_TARGET_READY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

#[interrupt]
unsafe fn TIM6() {
    unsafe { I2C_TARGET_EXECUTOR.on_interrupt() }
}

#[cfg(bus_i3c)]
unsafe fn service_i3c2_isr() {
    if !I3C_TARGET_READY.load(Ordering::Acquire) {
        return;
    }
    I3C2_ISR_ACTIVITY.fetch_add(1, Ordering::Relaxed);
    let target = unsafe { &mut *(&raw mut TARGET_STORE).cast::<TargetType>() };
    barefoc_stm32::stm32h5::bus_target_glue::service_i3c2_target_isr(
        target,
        record_host_bus_activity,
        latch_write_phase_to_shared_dc,
    );
}

#[cfg(bus_i3c)]
#[interrupt]
unsafe fn I3C2_EV() {
    unsafe { service_i3c2_isr() };
}

#[cfg(bus_i3c)]
#[interrupt]
unsafe fn I3C2_ER() {
    unsafe { service_i3c2_isr() };
}

#[cfg(bus_i3c)]
pub type TargetType = Stm32I3cTarget<'static, MultiMotorState<N_MOTORS, SharedServoState>, 1024, 228>;
#[cfg(bus_i3c)]
pub static mut TARGET_STORE: core::mem::MaybeUninit<TargetType> = core::mem::MaybeUninit::uninit();

#[cfg(bus_i2c)]
pub type I2cTargetType = Stm32I2cTarget<'static, MultiMotorState<N_MOTORS, SharedServoState>, 1024, 228>;
#[cfg(bus_i2c)]
static mut I2C_TARGET_STORE: core::mem::MaybeUninit<I2cTargetType> = core::mem::MaybeUninit::uninit();

/// Register map shared by both target adapters; telemetry sync only needs this.
type TargetMap =
    barefoc_multibus::table::RegMap<MultiMotorState<N_MOTORS, SharedServoState>, 1024, 228>;

// ---------------------------------------------------------------------------
// UART Multibus / RS-485 target (`bus_uart_multibus`)
// ---------------------------------------------------------------------------

#[cfg(bus_uart_multibus)]
pub type UartMultibusTargetType =
    Stm32UartMultibusTarget<MultiMotorState<N_MOTORS, SharedServoState>, 1024, 228>;

#[cfg(bus_uart_multibus)]
static mut UART_MULTIBUS_TARGET_STORE: core::mem::MaybeUninit<UartMultibusTargetType> =
    core::mem::MaybeUninit::uninit();

#[cfg(bus_uart_multibus)]
fn parse_bsp_pin(meta: &crate::bsp::PinMeta) -> (char, u8) {
    barefoc_multibus::hooks::parse_pin_label(meta.name)
}

/// Map the generated `PIN_COMM_*` BSP constants onto the HAL's pin config.
#[cfg(bus_uart_multibus)]
fn uart_multibus_pins() -> UartMultibusPins {
    let mut pins = UartMultibusPins::default();
    pins.wire_mode = match crate::bsp::COMM_UART_WIRE_MODE {
        1 => WireMode::SingleWireHdsel,
        2 => WireMode::SingleWireTied,
        3 => WireMode::Rs485,
        _ => WireMode::SplitTwoWire,
    };
    if let Some(meta) = crate::bsp::PIN_COMM_DATA.as_ref() {
        let (port, pin) = parse_bsp_pin(meta);
        pins.tx_port = port;
        pins.tx_pin = pin;
    } else if let Some(meta) = crate::bsp::PIN_COMM_TX_SCL.as_ref() {
        let (port, pin) = parse_bsp_pin(meta);
        pins.tx_port = port;
        pins.tx_pin = pin;
    }
    if let Some(meta) = crate::bsp::PIN_COMM_RX_SDA.as_ref() {
        let (port, pin) = parse_bsp_pin(meta);
        pins.rx_port = port;
        pins.rx_pin = pin;
    }
    pins.de = crate::bsp::PIN_COMM_DE.as_ref().map(|meta| {
        let (port, pin) = parse_bsp_pin(meta);
        (port, pin, meta.inverted)
    });
    pins
}

/// Build the multibus register server and initialize the polling UART
/// Multibus target (115200 boot tier; session baud adopted from the mailbox by
/// the caller through `dynamic_node_id`).
#[cfg(bus_uart_multibus)]
#[inline(never)]
pub fn init_uart_multibus_target(
    node_id: u8,
    initial_motors: [barefoc_core::kinematics::SharedServoState; N_MOTORS],
) {
    let mut map_store = core::mem::MaybeUninit::<TargetMap>::uninit();
    let map_ptr = map_store.as_mut_ptr();
    build_multibus_map_into(unsafe { &mut *map_ptr }, &initial_motors);
    let server = RegServer::new(unsafe { core::ptr::read(map_ptr) });

    let uid = barefoc_stm32::Stm32Uid::read().uid_bytes();
    let node_uid = barefoc_core::math::fasthash::fasthash64(
        &uid[..12],
        barefoc_core::math::fasthash::KATAPULT_SEED,
    );
    let mut target = Stm32UartMultibusTarget::new_with_mailbox_pins(
        server,
        node_id,
        crate::bsp::COMM_BITRATE,
        barefoc_stm32::bootloader::read_soft_reset_mailbox().as_ref(),
        node_uid,
        uart_multibus_pins(),
    );
    target.enable_bootloader(barefoc_stm32::bootloader::default_target());
    target.set_write_frame_hook(Some(bootloader_write_hook));

    // SAFETY: written once during cold boot before the task starts.
    unsafe {
        (*core::ptr::addr_of_mut!(UART_MULTIBUS_TARGET_STORE)).write(target);
    }
}

#[cfg(bus_uart_multibus)]
fn with_uart_multibus_target<R>(f: impl FnOnce(&mut UartMultibusTargetType) -> R) -> R {
    // SAFETY: initialized before the task starts; the task is the only owner.
    let target = unsafe { &mut *(&raw mut UART_MULTIBUS_TARGET_STORE).cast::<UartMultibusTargetType>() };
    f(target)
}

#[cfg(bus_uart_multibus)]
fn sync_telemetry_uart_multibus() {
    let (selected, motors) = SHARED_DC.lock(|s| {
        let s = s.borrow();
        (s.selected_motor, s.motors)
    });
    let alert_pending = SHARED_CONTROL_TABLE.lock(|ct| {
        let t = ct.borrow();
        t.hardware_error_status() != 0 || t.imu_events() != 0
    });
    let rw_dirty = RW_SYNC_NEEDED.swap(false, Ordering::AcqRel);
    with_uart_multibus_target(|target| {
        target.set_alert_pending(alert_pending);
        let map = target.server_mut().map_mut();
        let _ = map.handler().set_selected(selected);
        for i in 0..N_MOTORS {
            map.handler().motors[i].0 = motors[i];
        }
        if rw_dirty || map.handler().rw_dirty {
            barefoc_multibus::profile::sync_rw_from_bridge_multi(map);
        }
    });
}

#[cfg(bus_uart_multibus)]
#[interrupt]
unsafe fn USART1() {
    barefoc_stm32::bus_target_uart_multibus::service_usart1_rx_isr();
}

/// Service the UART Multibus target continuously using the IRQ-driven RX ring
/// buffer, ticking the parser and baud watchdog on wall-clock milliseconds.
#[cfg(bus_uart_multibus)]
#[embassy_executor::task]
pub async fn uart_multibus_task() {
    let mut last_ms: u32 = embassy_time::Instant::now().as_millis() as u32;
    let mut sync_ms: u32 = 0;
    loop {
        let outcome = with_uart_multibus_target(|target| target.service_once());
        match outcome {
            MultibusServiceOutcome::Idle | MultibusServiceOutcome::Ignored { .. } => {}
            MultibusServiceOutcome::ControlHandled
            | MultibusServiceOutcome::RegisterWrite { .. }
            | MultibusServiceOutcome::RegisterRead { .. } => record_host_bus_activity(),
        }
        let now_ms = embassy_time::Instant::now().as_millis() as u32;
        let mut dt = now_ms.wrapping_sub(last_ms);
        if dt > 0 {
            if dt > 10 {
                dt = 10;
            }
            last_ms = now_ms;
            for _ in 0..dt {
                with_uart_multibus_target(|target| target.tick_1ms());
            }
            sync_ms = sync_ms.wrapping_add(dt);
            if sync_ms >= 10 {
                sync_ms = 0;
                sync_telemetry_uart_multibus();
            }
        }
        Timer::after_micros(100).await;
    }
}


#[cfg(bus_i3c)]
fn with_i3c2_target<R>(f: impl FnOnce(&mut TargetType) -> R) -> R {
    interrupt::I3C2_EV.disable();
    interrupt::I3C2_ER.disable();
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    let target = unsafe { &mut *(&raw mut TARGET_STORE).cast::<TargetType>() };
    let res = f(target);
    unsafe {
        interrupt::I3C2_EV.enable();
        interrupt::I3C2_ER.enable();
    }
    res
}

fn apply_shared_dc_latch(sel: u8, motors: [SharedServoState; N_MOTORS]) {
    let pending_sync = RW_SYNC_NEEDED.load(Ordering::Acquire);
    SHARED_DC.lock(|s| {
        let mut s = s.borrow_mut();
        s.selected_motor = sel;
        // Do not clobber fresh motor_task RW updates (calib start/complete,
        // discovered limits, disarm) with a stale mirror before sync drains.
        if !pending_sync {
            for i in 0..N_MOTORS {
                s.motors[i].copy_rw_from(&motors[i].0);
            }
        }
    });
}

#[cfg(bus_i3c)]
fn latch_write_phase_to_shared_dc(map: &mut TargetMap) {
    let handler = map.handler();
    let sel = handler.selected();
    let motors = handler.motors;
    apply_shared_dc_latch(sel, motors);
}

/// Incremental telemetry sync that yields `BASEPRI=0x10` between small batches
/// of registers so `TIM7` (`P1`) can service `ADDR`/`STOPF`/`prefill_read`
/// within tens of microseconds instead of being masked for ~3.5 ms.
#[cfg(bus_i2c)]
fn sync_telemetry_into_target_chunked() {
    use barefoc_multibus::hooks::{
        sync_telemetry_all_chunked, HilTelemetrySnapshot, LutMetadataSnapshot, SyncDirtyFlags,
        TargetSyncHost,
    };

    struct Stm32SyncHost {
        dc_motors: [barefoc_core::kinematics::SharedServoState; N_MOTORS],
        dc_coupling: u8,
        dc_smap: [u8; 4],
    }

    impl TargetSyncHost<SharedServoState> for Stm32SyncHost {
        fn take_dirty_flags(&mut self) -> SyncDirtyFlags {
            SyncDirtyFlags {
                rw_dirty: RW_SYNC_NEEDED.swap(false, Ordering::AcqRel),
                scan_dirty: SCAN_RESULTS_DIRTY.swap(false, Ordering::AcqRel),
                proxy_dirty: SENSOR_PROXY_RESULT_DIRTY.swap(false, Ordering::AcqRel),
                write_pending: WRITE_FRAME_PENDING.load(Ordering::Acquire),
            }
        }
        fn remark_rw_dirty(&mut self) {
            RW_SYNC_NEEDED.store(true, Ordering::Release);
        }
        fn coupling_and_sensor_map(&self) -> (u8, [u8; 4]) {
            (self.dc_coupling, self.dc_smap)
        }
        fn hil_telemetry(&self) -> HilTelemetrySnapshot {
            SHARED_CONTROL_TABLE.lock(|ct| {
                let t = ct.borrow();
                HilTelemetrySnapshot {
                    sample_ts_us: t.sample_timestamp_us(),
                    sample_loop_us: t.sample_loop_time_us(),
                    raw_sensor_angle: t.raw_sensor_angle(),
                    phase_current_a: t.phase_current_a(),
                    phase_current_b: t.phase_current_b(),
                    phase_current_c: t.phase_current_c(),
                }
            })
        }
        fn copy_motor_into(&self, idx: usize, dst: &mut SharedServoState, copy_rw: bool) {
            if copy_rw {
                dst.0 = self.dc_motors[idx];
            } else {
                dst.0.copy_ro_from(&self.dc_motors[idx]);
            }
        }
        fn calib_cmd_for_motor(&self, idx: usize) -> u8 {
            self.dc_motors[idx].calib_cmd
        }
        fn mag_slots(&self) -> [[f32; 4]; 4] {
            let mut mags = [[0.0f32; 4]; 4];
            for (m, &slot) in self.dc_motors.iter().zip(self.dc_smap.iter()) {
                if (slot as usize) < 4 && m.mag_norm.to_bits() != 0 {
                    mags[slot as usize] = [m.mag_x, m.mag_y, m.mag_z, m.mag_norm];
                }
            }
            mags
        }
        fn read_scan_results(&self) -> (u8, [[u8; 4]; barefoc_core::control_table::SCAN_SENSOR_SLOTS]) {
            SHARED_CONTROL_TABLE
                .lock(|ct| barefoc_multibus::hooks::extract_scan_records(&ct.borrow()))
        }
        fn read_proxy_results(&self) -> ([u8; barefoc_core::SENSOR_PROXY_MAX_LEN], u8) {
            SHARED_DC.lock(|s| {
                let s = s.borrow();
                (s.sensor_proxy.data, s.sensor_proxy_status)
            })
        }
        fn take_lut_metadata(&mut self, sel: usize) -> LutMetadataSnapshot {
            #[cfg(feature = "sensor-lut")]
            {
                SHARED_SENSOR_LUTS.lock(|s| {
                    let mut st = s.borrow_mut();
                    let dirty = st.staged_dirty;
                    st.staged_dirty = false;
                    let lut = &st.luts[sel.min(3)];
                    LutMetadataSnapshot {
                        flags: lut.flags_byte(),
                        len: lut.len,
                        staged_index: st.staged_index,
                        staged_raw: st.staged_raw,
                        staged_mech: st.staged_mech,
                        staged_dirty: dirty,
                        raw_angle: st.raw_angles[sel.min(3)],
                    }
                })
            }
            #[cfg(not(feature = "sensor-lut"))]
            {
                let raw_angle = SHARED_RAW_ANGLES.lock(|r| r.borrow()[sel.min(3)]);
                LutMetadataSnapshot {
                    raw_angle,
                    ..LutMetadataSnapshot::default()
                }
            }
        }
        fn read_ro_register(
            &self,
            id: barefoc_drivers::comms::registers::RegisterId,
            sel: usize,
        ) -> Option<([u8; 16], usize)> {
            barefoc_multibus::hooks::read_ro_register_bytes(
                id,
                &SharedServoState(self.dc_motors[sel]),
                &SharedServoState(self.dc_motors[0]),
            )
        }
        fn sensor_fault_causes(&self) -> [u8; 4] {
            let mut out = [0u8; 4];
            for (dst, m) in out.iter_mut().zip(self.dc_motors.iter()) {
                *dst = m.sensor_fault_cause;
            }
            out
        }
        fn i2c1_diag(&self) -> [u8; 4] {
            barefoc_stm32::stm32h5::platform::read_i2c1_diag()
        }
    }

    let (dc_motors, dc_coupling, dc_smap) = SHARED_DC.lock(|s| {
        let s = s.borrow();
        let mut smap4 = [0u8; 4];
        for i in 0..N_MOTORS.min(4) {
            smap4[i] = s.sensor_map[i];
        }
        (s.motors, s.coupling_mask, smap4)
    });
    let mut host = Stm32SyncHost {
        dc_motors,
        dc_coupling,
        dc_smap,
    };
    sync_telemetry_all_chunked(&mut host, |_is_ro, f| {
        with_i2c2_map(|target| {
            if !target.match_pending::<embassy_stm32::peripherals::I2C2>() {
                f(target.server_mut().map_mut());
            }
        });
    });
}

/// Fill `multibus_map` in place (typically a static placement). The
/// by-value-returning form overflows small SRAM stacks: the multi-KiB
/// `RegMap` return copy in this call chain dipped below the Embassy task
/// pool and corrupted its claim state during cold boot.
#[inline(never)]
pub fn build_multibus_map_into(
    multibus_map: &mut barefoc_multibus::table::RegMap<MultiMotorState<N_MOTORS, SharedServoState>, 1024, 228>,
    initial_motors: &[barefoc_core::kinematics::SharedServoState; N_MOTORS],
) {
    let bridge_motors: [SharedServoState; N_MOTORS] =
        core::array::from_fn(|i| SharedServoState(initial_motors[i]));
    multi_motor_profile_into(multibus_map, bridge_motors);

    let _ = register_save_config_hook(multibus_map, multibus_save_config_hook);
    let _ = register_coupling_mask_hook(multibus_map, coupling_mask_hook);

    let (boot_coupling, boot_smap) = SHARED_DC.lock(|dc| {
        let s = dc.borrow();
        let mut smap4 = [0u8; 4];
        for i in 0..N_MOTORS.min(4) {
            smap4[i] = s.sensor_map[i];
        }
        (s.coupling_mask, smap4)
    });
    let fallback_masks = SHARED_CONTROL_TABLE
        .lock(|ct| barefoc_multibus::hooks::seed_slot_supported_masks_from_table(&ct.borrow()));
    let mut slot_specs = [(0u16, false); 4];
    let slot_count = crate::bsp::SENSOR_SLOTS.len().min(4);
    for (slot_idx, meta) in crate::bsp::SENSOR_SLOTS.iter().take(slot_count).enumerate() {
        slot_specs[slot_idx] = (meta.supported_mask, meta.runtime_configurable);
    }
    let slot_masks = barefoc_multibus::hooks::compute_slot_supported_masks(
        &slot_specs[..slot_count],
        fallback_masks,
    );
    barefoc_multibus::seed_kinematics_boot_state(
        multibus_map,
        boot_coupling,
        &boot_smap,
        &slot_masks,
    );
    let _ = register_sensor_map_hook(multibus_map, sensor_map_hook);

    let ext_hooks = barefoc_multibus::hooks::ExtendedProfileHooks {
        cmd_scan_sensors: cmd_scan_sensors_hook,
        sensor_proxy_cmd: sensor_proxy_cmd_hook,
        #[cfg(feature = "sensor-lut")]
        sensor_lut_ctrl: sensor_lut_ctrl_hook,
        #[cfg(not(feature = "sensor-lut"))]
        sensor_lut_ctrl: noop_ext_hook,
        #[cfg(feature = "sensor-lut")]
        sensor_lut_index: sensor_lut_index_hook,
        #[cfg(not(feature = "sensor-lut"))]
        sensor_lut_index: noop_ext_hook,
        #[cfg(feature = "sensor-lut")]
        sensor_lut_raw: sensor_lut_raw_hook,
        #[cfg(not(feature = "sensor-lut"))]
        sensor_lut_raw: noop_ext_hook,
        #[cfg(feature = "sensor-lut")]
        sensor_lut_mech: sensor_lut_mech_hook,
        #[cfg(not(feature = "sensor-lut"))]
        sensor_lut_mech: noop_ext_hook,
        reboot_app: reboot_app_hook,
        #[cfg(feature = "i2c-proxy")]
        i2c_proxy_cmd: i2c_proxy_cmd_hook,
        #[cfg(not(feature = "i2c-proxy"))]
        i2c_proxy_cmd: noop_ext_hook,
        #[cfg(feature = "i2c-proxy")]
        i2c_proxy_addr: i2c_proxy_addr_hook,
        #[cfg(not(feature = "i2c-proxy"))]
        i2c_proxy_addr: noop_ext_hook,
        #[cfg(feature = "i2c-proxy")]
        i2c_proxy_len: i2c_proxy_len_hook,
        #[cfg(not(feature = "i2c-proxy"))]
        i2c_proxy_len: noop_ext_hook,
        #[cfg(feature = "i2c-proxy")]
        i2c_proxy_reg: i2c_proxy_reg_hook,
        #[cfg(not(feature = "i2c-proxy"))]
        i2c_proxy_reg: noop_ext_hook,
        #[cfg(feature = "i2c-proxy")]
        i2c_proxy_data: i2c_proxy_data_hook,
        #[cfg(not(feature = "i2c-proxy"))]
        i2c_proxy_data: noop_ext_hook,
        sensor_slot_config: sensor_slot_config_hook,
        sensor_angle_planes: sensor_angle_planes_hook,
        sensor_mag_ranges: sensor_mag_ranges_hook,
        disable_modes: disable_modes_hook,
        name_write: name_write_hook,
        set_zero_cmd: set_zero_cmd_hook,
    };
    barefoc_multibus::hooks::register_extended_profile_hooks(multibus_map, &ext_hooks);
    #[cfg(feature = "sensor-lut")]
    SHARED_SENSOR_LUTS.lock(|s| {
        SHARED_CONTROL_TABLE.lock(|ct| {
            barefoc_multibus::hooks::seed_extended_profile_registers(
                multibus_map,
                &s.borrow(),
                &ct.borrow(),
            );
        });
    });
    #[cfg(not(feature = "sensor-lut"))]
    SHARED_CONTROL_TABLE.lock(|ct| {
        let empty = barefoc_multibus::SensorLutStaging::new();
        barefoc_multibus::hooks::seed_extended_profile_registers(
            multibus_map,
            &empty,
            &ct.borrow(),
        );
    });
}

/// By-value wrapper kept for the I3C target path (`init_i3c_target`).
#[inline(never)]
#[cfg(bus_i3c)]
pub fn build_multibus_map(
    initial_motors: &[barefoc_core::kinematics::SharedServoState; N_MOTORS],
) -> barefoc_multibus::table::RegMap<MultiMotorState<N_MOTORS, SharedServoState>, 1024, 228> {
    let bridge_motors: [SharedServoState; N_MOTORS] =
        core::array::from_fn(|i| SharedServoState(initial_motors[i]));
    let mut map = barefoc_multibus::table::RegMap::new(MultiMotorState::new(bridge_motors));
    build_multibus_map_into(&mut map, initial_motors);
    map
}

#[cfg(bus_i3c)]
#[inline(never)]
pub fn init_i3c_target(
    target_node_id: u8,
    initial_motors: [barefoc_core::kinematics::SharedServoState; N_MOTORS],
) {
    let server = RegServer::new(build_multibus_map(&initial_motors));
    let mut target =
        Stm32I3cTarget::new(target_node_id, server).expect("I3C2 Target binding failed");
    target.enable_bootloader(barefoc_stm32::bootloader::default_target());
    target.set_write_frame_hook(Some(bootloader_write_hook));

    unsafe {
        (*core::ptr::addr_of_mut!(TARGET_STORE)).write(target);
    }
    I3C_TARGET_READY.store(true, Ordering::Release);
}

#[cfg(bus_i3c)]
#[embassy_executor::task]
pub async fn i3c_target_task() {
    rprintln!("I3C2 Multi-Motor Multibus target server ready.");
    I3C_TARGET_ALIVE.store(true, Ordering::Relaxed);
    with_i3c2_target(|target| {
        sync_telemetry_into_target(target.server_mut().map_mut());
        target.refresh_read_buffer();
        target.unmask_irqs();
    });
    let mut wd = barefoc_stm32::stm32h5::bus_target_glue::I3c2WatchdogState::new(
        I3C2_ISR_ACTIVITY.load(Ordering::Relaxed),
        Instant::now().as_millis() as u32,
    );

    loop {
        if I3C2_BUS_HEALTHY.load(Ordering::Relaxed) {
            crate::hal::watchdog_feed();
        }
        let now_ms = Instant::now().as_millis() as u32;
        if wd.should_check_sda(now_ms) {
            let (recovered, still_wedged, _sda_low, health_override) =
                with_i3c2_target(|target| wd.poll_stuck_sda(target));
            if let Some(healthy) = health_override {
                I3C2_BUS_HEALTHY.store(healthy, Ordering::Relaxed);
            }
            if recovered {
                if still_wedged {
                    rprintln!("ERROR: I3C2 SDA stuck low after RCC_APB3RSTR; withholding IWDG feed.");
                } else {
                    rprintln!("WARN: I3C2 stuck-SDA (>50 ms) recovered via RCC_APB3RSTR.");
                }
            }
        }
        if wd.should_sync_telemetry(now_ms) {
            let synced = with_i3c2_target(|target| {
                if target.is_frame_idle() {
                    sync_telemetry_into_target(target.server_mut().map_mut());
                    true
                } else {
                    false
                }
            });
            if synced {
                wd.mark_telemetry_synced(now_ms);
            }
        }
        if wd.check_idle_soft_recover(I3C2_ISR_ACTIVITY.load(Ordering::Relaxed), now_ms) {
            with_i3c2_target(|target| {
                target.soft_recover_preserve_addr();
            });
        }
        Timer::after_millis(1).await;
    }
}

// ---------------------------------------------------------------------------
// Native I2C target (`bus_i2c`) — static-address cold boot
// ---------------------------------------------------------------------------

#[cfg(bus_i2c)]
#[inline(always)]
fn arm_i2c2_irqs() {
    barefoc_stm32::stm32h5::platform::arm_i2c2_irqs();
}

/// PAC-only I2C2 recovery (delegated to `barefoc_stm32::stm32h5::platform`).
#[cfg(bus_i2c)]
#[inline(never)]
fn reset_i2c2(full_rcc_reset: bool) {
    barefoc_stm32::stm32h5::platform::reset_i2c2(full_rcc_reset);
}

#[cfg(bus_i2c)]
#[inline(never)]
pub fn init_i2c_target(
    target_node_id: u8,
    i2c: embassy_stm32::i2c::I2c<'static, embassy_stm32::mode::Blocking, embassy_stm32::i2c::Master>,
    initial_motors: [barefoc_core::kinematics::SharedServoState; N_MOTORS],
) {
    // Build map + target in place in statics. The by-value RegMap chain
    // (build_multibus_map -> RegServer::new -> Stm32I2cTarget::new)
    // materialized multi-KiB stack temporaries whose copy loop dipped
    // below SP into .bss, corrupting the Embassy task pool (observed
    // spawn-claim panic during cold boot).
    // Build the map in a stack placement (single map-sized slot in this
    // shallow frame), then move it into the target below. A static
    // scratch copy would raise .bss by the map size and push the task
    // pool/statics into the init stack-dip zone.
    let mut map_store = core::mem::MaybeUninit::<TargetMap>::uninit();
    let map_ptr = map_store.as_mut_ptr();
    build_multibus_map_into(unsafe { &mut *map_ptr }, &initial_motors);

    finish_i2c_target_in_store(i2c, target_node_id, map_ptr);
    sync_telemetry_into_target_chunked();
    I2C_TARGET_READY.store(true, Ordering::Release);
    arm_i2c2_irqs();
}

/// Move the built map into an `I2cTargetType` and store it in
/// `I2C_TARGET_STORE`. Separate `#[inline(never)]` frame so its
/// map-sized temporary does not nest inside `init_i2c_target`'s frame
/// (nested multi-KiB temporaries dipped below SP into `.bss`).
#[cfg(bus_i2c)]
#[inline(never)]
fn finish_i2c_target_in_store(
    i2c: embassy_stm32::i2c::I2c<'static, embassy_stm32::mode::Blocking, embassy_stm32::i2c::Master>,
    target_node_id: u8,
    map_ptr: *mut TargetMap,
) {
    // SAFETY: map_ptr is initialized by the caller and not used afterwards.
    let server = RegServer::new(unsafe { core::ptr::read(map_ptr) });
    // Never fail silently: a dropped target leaves a dead bus with IRQs armed
    // (production lockout). Panic routes to failsafe recovery -> BareBoot.
    let mut target = Stm32I2cTarget::new::<embassy_stm32::peripherals::I2C2>(
        i2c,
        target_node_id,
        server,
    )
    .unwrap();
    target.enable_bootloader(barefoc_stm32::bootloader::default_target());
    target.set_write_frame_hook(Some(bootloader_write_hook));

    // SAFETY: the store is written exactly once during cold boot, before the
    // I2C2_EV/ER and TIM6 interrupt handlers are enabled.
    unsafe {
        (*core::ptr::addr_of_mut!(I2C_TARGET_STORE)).write(target);
    }
}

#[cfg(bus_i2c)]
static WRITE_FRAME_PENDING: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// Set while P1 (`TIM7`) or P3 (`i2c_target_task`) holds mutable access to
/// `I2C_TARGET_STORE`'s `RegMap`. While set, P0 (`I2C2_EV`/`I2C2_ER`) still
/// runs `pump_isr` immediately (zero-latency `RXDR`/`TXDR` movement) and defers
/// protocol/map events to `TIM7` without ever masking P0.
#[cfg(bus_i2c)]
static I2C2_MAP_BUSY: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);
/// Set by P0 when a protocol/error flag arrived while [`I2C2_MAP_BUSY`] was set.
#[cfg(bus_i2c)]
static I2C2_SERVICE_DEFERRED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// Service I2C2 event/error activity from hardware ISR context (`I2C2_EV`/`I2C2_ER`).
#[cfg(bus_i2c)]
#[inline(never)]
unsafe fn service_i2c2_isr() {
    if !I2C_TARGET_READY.load(Ordering::Acquire) {
        return;
    }
    // SAFETY: initialized in `init_i2c_target` before interrupts are enabled.
    let target = unsafe { &mut *(&raw mut I2C_TARGET_STORE).cast::<I2cTargetType>() };
    if I2C2_MAP_BUSY.load(Ordering::Acquire) {
        // `pump_isr` only touches the RX/TX rings and I2C2 data registers (never
        // `RegMap` or write/read staging buffers), so keep pumping bytes at P0
        // with sub-microsecond latency even while P1/P3 updates the map.
        target.pump_isr::<embassy_stm32::peripherals::I2C2>();
        if barefoc_stm32::stm32h5::platform::i2c2_protocol_event_pending() {
            barefoc_stm32::stm32h5::platform::mask_i2c2_protocol_irqs();
            I2C2_SERVICE_DEFERRED.store(true, Ordering::Release);
            cortex_m::peripheral::NVIC::pend(embassy_stm32::pac::Interrupt::TIM7);
        }
        return;
    }
    barefoc_stm32::stm32h5::bus_target_glue::service_i2c2_target_isr::<
        embassy_stm32::peripherals::I2C2,
        _,
        _,
        _,
    >(target, record_host_bus_activity, || {
        WRITE_FRAME_PENDING.store(true, Ordering::Release);
        cortex_m::peripheral::NVIC::pend(embassy_stm32::pac::Interrupt::TIM7);
    });
}

#[cfg(bus_i2c)]
#[interrupt]
unsafe fn TIM7() {
    if !I2C_TARGET_READY.load(Ordering::Acquire) {
        return;
    }
    let write_pending = WRITE_FRAME_PENDING.swap(false, Ordering::AcqRel);
    let service_deferred = I2C2_SERVICE_DEFERRED.swap(false, Ordering::AcqRel);
    if write_pending || service_deferred {
        let (sel, motors) = with_i2c2_map(|target| {
            barefoc_stm32::stm32h5::bus_target_glue::service_i2c2_deferred_write::<
                embassy_stm32::peripherals::I2C2,
                _,
                _,
                _,
            >(target, record_host_bus_activity);
            let handler = target.server_mut().map_mut().handler();
            (handler.selected(), handler.motors)
        });
        apply_shared_dc_latch(sel, motors);
    }
}

#[cfg(bus_i2c)]
#[interrupt]
unsafe fn I2C2_EV() {
    unsafe { service_i2c2_isr() };
}

#[cfg(bus_i2c)]
#[interrupt]
unsafe fn I2C2_ER() {
    unsafe { service_i2c2_isr() };
}

#[cfg(bus_i2c)]
fn with_i2c2_map<R>(f: impl FnOnce(&mut I2cTargetType) -> R) -> R {
    // Mask P1+ (`TIM7`/`TIM6`) via `BASEPRI=0x10` while leaving P0
    // (`I2C2_EV`/`I2C2_ER`) completely unmasked so `NOSTRETCH` TXDR/RXDR
    // pumping never stalls during `sync_rw_block` or deferred write hooks.
    barefoc_stm32::stm32h5::platform::with_basepri_floor(0x10, || {
        I2C2_MAP_BUSY.store(true, Ordering::Release);
        core::sync::atomic::compiler_fence(Ordering::SeqCst);
        // SAFETY: `BASEPRI=0x10` excludes `TIM7`/`TIM6`, and `I2C2_MAP_BUSY`
        // restricts P0 `I2C2_EV`/`I2C2_ER` strictly to `pump_isr` (disjoint
        // ring/TXDR/RXDR fields; `prefill_read`/`clear_tx_staging` still guard
        // ring-pointer swaps with `interrupt::free`).
        let target = unsafe { &mut *(&raw mut I2C_TARGET_STORE).cast::<I2cTargetType>() };
        let out = f(target);
        core::sync::atomic::compiler_fence(Ordering::SeqCst);
        I2C2_MAP_BUSY.store(false, Ordering::Release);
        out
    })
}

#[cfg(bus_i2c)]
fn with_i2c2_target<R>(f: impl FnOnce(&mut I2cTargetType) -> R) -> R {
    cortex_m::interrupt::free(|_| {
        // SAFETY: interrupts are masked; no other context touches I2C_TARGET_STORE.
        let target = unsafe { &mut *(&raw mut I2C_TARGET_STORE).cast::<I2cTargetType>() };
        f(target)
    })
}

#[cfg(bus_i2c)]
#[embassy_executor::task]
pub async fn i2c_target_task() {
    // Reuse the generic host-bus liveness/health flags (shared state module).
    I3C_TARGET_ALIVE.store(true, Ordering::Relaxed);
    let mut wd = barefoc_stm32::stm32h5::bus_target_glue::I2c2WatchdogState::new();
    loop {
        if I3C2_BUS_HEALTHY.load(Ordering::Relaxed) {
            crate::hal::watchdog_feed();
        }
        let (health_override, do_sync) = wd.step(10, || {
            I3C2_BUS_HEALTHY.store(false, Ordering::Relaxed);
            with_i2c2_target(|target| {
                reset_i2c2(true);
                target.rearm_pump::<embassy_stm32::peripherals::I2C2>();
            });
        });
        if let Some(healthy) = health_override {
            I3C2_BUS_HEALTHY.store(healthy, Ordering::Relaxed);
        }
        // Telemetry sync runs under `BASEPRI=0x10` (throttled to 10 ms), leaving
        // P0 `I2C2_EV`/`I2C2_ER` unmasked for `NOSTRETCH` byte pumping.
        if do_sync {
            sync_telemetry_into_target_chunked();
        }
        Timer::after_millis(1).await;
    }
}

#[cfg(bus_uart)]
static mut UART_TARGET_STORE: core::mem::MaybeUninit<barefoc_stm32::bus_target_uart::Stm32UartTarget> =
    core::mem::MaybeUninit::uninit();

#[cfg(bus_uart)]
pub fn init_uart_target(bitrate: u32) {
    let target = barefoc_stm32::bus_target_uart::Stm32UartTarget::new(bitrate);
    unsafe {
        (&raw mut UART_TARGET_STORE).write(core::mem::MaybeUninit::new(target));
    }
}

#[cfg(bus_uart)]
#[embassy_executor::task]
pub async fn uart_watchdog_task() {
    let mut tick_us: u32 = 0;
    let mut elapsed_ms: u32 = 0;
    let mut guard_cleared = false;
    loop {
        poll_uart_target();
        Timer::after_micros(150).await;
        tick_us = tick_us.saturating_add(150);
        if tick_us >= 50_000 {
            tick_us = 0;
            crate::hal::watchdog_feed();
            elapsed_ms = elapsed_ms.saturating_add(50);
            if !guard_cleared && elapsed_ms >= 200 {
                crate::hal::watchdog_clear_boot_guard();
                guard_cleared = true;
            }
        }
    }
}

#[cfg(bus_uart)]
pub fn poll_uart_target() {
    use barefoc_stm32::bus_target_uart::UartServiceOutcome;
    let target = unsafe { &mut *(&raw mut UART_TARGET_STORE).cast::<barefoc_stm32::bus_target_uart::Stm32UartTarget>() };
    match target.poll() {
        UartServiceOutcome::None => {}
        UartServiceOutcome::EnterBootloader => {
            record_host_bus_activity();
            crate::hal::watchdog_clear_boot_guard();
            #[cfg(has_bootloader)]
            {
                let mut helper = crate::hal::bareboot_helper();
                helper.set_active_bus(bareboot_helper::BUS_TYPE_UART, 0);
                helper.enter(&mut barefoc_stm32::stm32h5::Stm32H5Bootloader::new());
            }
        }
        UartServiceOutcome::Line(len) => {
            record_host_bus_activity();
            let mut cmd_buf = [0u8; 64];
            cmd_buf[..len].copy_from_slice(&target.line_buf()[..len]);
            let cmd = core::str::from_utf8(&cmd_buf[..len]).unwrap_or("").trim();
            if cmd.eq_ignore_ascii_case("ping") {
                target.write_bytes(b"pong\r\n");
            } else if cmd.eq_ignore_ascii_case("bootloader") || cmd.eq_ignore_ascii_case("boot") {
                target.write_bytes(b"ok\r\n");
                crate::hal::watchdog_clear_boot_guard();
                #[cfg(has_bootloader)]
                {
                    let mut helper = crate::hal::bareboot_helper();
                    helper.set_active_bus(bareboot_helper::BUS_TYPE_UART, 0);
                    helper.enter(&mut barefoc_stm32::stm32h5::Stm32H5Bootloader::new());
                }
            } else if cmd.eq_ignore_ascii_case("status") {
                target.write_bytes(b"barefoc-ok\r\n");
            }
        }
    }
}
    };
}
