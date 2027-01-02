//! Reusable STM32H5 DC-only supervisor runner macro.
//!
//! Extracted verbatim from `bareFOC/src/runners/foc.rs` (`mod dc_only`) so the
//! `.cfg`-driven firmware crate stays a thin orchestration wrapper while
//! preserving exact 1 kHz control-loop, calibration, safety, and telemetry logic.

#[macro_export]
macro_rules! stm32_define_dc_only_runner {
    () => {
    #[cfg(any(bus_i3c, bus_i2c))]
    use crate::runners::comms;

    use core::cell::RefCell;
    use core::sync::atomic::Ordering;

    #[cfg(feature = "commander")]
    use barefoc_commander::kinematics::CommanderNAxis;
    use barefoc_core::common::filter::LowPassFilter;
    use barefoc_core::common::time::Clock;
    #[cfg(kinematics_2dof)]
    use barefoc_core::control_table::{
        error_flags, ControlTable, ThermalReadings, CMD_REBOOT_BOOTLOADER, CMD_SAVE_CONFIG,
        REG_GOAL_POSITION, REG_MAX_POSITION_LIMIT, REG_MIN_POSITION_LIMIT,
        REG_PRESENT_BUS_VOLTAGE, REG_PRESENT_CURRENT, REG_PRESENT_POSITION,
        REG_PRESENT_TEMPERATURE, REG_PRESENT_VELOCITY, REG_REBOOT_CMD, REG_SAVE_CONFIG_CMD,
    };
    use barefoc_core::current_sense::current_mirror::CurrentMirrorSense;
    #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
    use barefoc_core::kinematics::calibration::{Autonomous2DCalibrator, Calib2DConfig};
    #[cfg(kinematics_2dof)]
    use barefoc_core::kinematics::calibration::Unwrap2D;
    use barefoc_core::kinematics::calibration::{AutonomousCalibrator, CalibrationConfig};
    use barefoc_core::kinematics::{
        ActuatorAssembly, DynamicTransmission, KinematicsConfig, MotorControl,
    };
    #[cfg(kinematics_2dof)]
    use barefoc_core::kinematics::{BoundaryLut2D, CoupledDifferential, Transmission};
    #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
    use barefoc_core::motor::dc::commissioning::{
        apply_calib2d_result, DcCalib2DEnv, DcCalib2DHost, DcCalib2DRuntime,
    };
    use barefoc_core::motor::dc::commissioning::{
        restore_calibration_probe, step_supervisor, DcCalibSavedMode, DcSupervisorState,
    };
    use barefoc_core::motor::dc::{DCMotor, DummyCurrentSense, DummySensor};
    use barefoc_core::motor::enums::{MotionControlType, TorqueControlType};
    use barefoc_core::safety::{SafetyConfig, SafetyInput, SafetySupervisor};
    use barefoc_core::sensors::lut::SensorLut1D;
    use barefoc_core::traits::adc::AdcPin;
    use barefoc_core::traits::current_sense::CurrentSense;
    use barefoc_core::traits::driver::{DCDriver, DisableMode};
    use barefoc_core::traits::sensor::{
        Direction, Sensor, SensorBusControl, SensorConfig, SensorRuntimeConfig, SensorStatus,
    };
    use barefoc_core::traits::uid::HardwareUid;
    use barefoc_stm32::stm32h5::flash_storage::{KinematicsFlashConfig, MAX_FLASH_LUT_POINTS};
    use barefoc_stm32::stm32h5::H5FlashStorage;
    use barefoc_stm32::{Stm32I2cBusControl, Stm32Uid};
    use embassy_executor::Spawner;
    use embassy_stm32::adc::{Adc, SampleTime};
    use embassy_stm32::i2c::{Config as I2cConfig, I2c, Master};
    use embassy_stm32::mode::Blocking;
    use embassy_stm32::time::Hertz;
    use embassy_stm32::usart::Uart;
    use embassy_time::{Duration, Instant, Ticker, Timer};

    use crate::log::{rprintln, DownChannel};

    use crate::bsp::{N_MOTORS, N_SENSORS};
    use crate::runners::board::{
        build_dynamic_transmission, clamp_coupling_mask, derive_uid_node_id,
        read_internal_temperature, read_soft_reset_mailbox, DCMotorType,
        DcCurrentSense, DcSensor, EmbassyClock, MotorSensorType, Stm32AdcPin,
        ACTIVE_NODE_ID, BOOT_GUARD_CLEARED, CLOCK, GLOBAL_ADC, GLOBAL_STORAGE, HOST_BUS_LAST_MS,
        HOST_BUS_SEEN, I3C2_BUS_HEALTHY, I3C_TARGET_ALIVE, RW_SYNC_NEEDED, SAVE_CONFIG_REQUESTED,
        SHARED_CONTROL_TABLE, SHARED_DC, TMAG_DETECTED,
    };
    #[cfg(feature = "commander")]
    use crate::runners::commands::handle_unified_command;

    #[cfg(not(has_sensor_dma))]
    static mut SENSOR_I2C_BUS: core::mem::MaybeUninit<RefCell<I2c<'static, Blocking, Master>>> =
        core::mem::MaybeUninit::uninit();
    #[cfg(has_sensor_dma)]
    static mut SENSOR_I2C_BUS: core::mem::MaybeUninit<
        RefCell<I2c<'static, embassy_stm32::mode::Async, Master>>,
    > = core::mem::MaybeUninit::uninit();
    static mut MOTORS_STORE: core::mem::MaybeUninit<[DCMotorType; N_MOTORS]> =
        core::mem::MaybeUninit::uninit();
    // Sensors are built directly into this static (never a stack array):
    // the init call chain otherwise overflows the 32 KiB SRAM stack into
    // .bss, corrupting SENSOR_I2C_BUS (observed HardFault in embassy
    // master_write with info==NULL during first TMAG probe).
    static mut SENSOR_STORE: core::mem::MaybeUninit<[Option<MotorSensorType>; N_SENSORS]> =
        core::mem::MaybeUninit::uninit();
    static mut ASSEMBLY_STORE: core::mem::MaybeUninit<ActuatorAssembly<N_MOTORS, N_SENSORS>> =
        core::mem::MaybeUninit::uninit();
    #[cfg(feature = "commander")]
    static mut COMMANDER_STORE: core::mem::MaybeUninit<CommanderNAxis<N_MOTORS, EmbassyClock>> =
        core::mem::MaybeUninit::uninit();

    #[cfg(kinematics_2dof)]
    fn resolve_2dof_pair(
        coupling_mask: u8,
        preferred_motor: Option<usize>,
    ) -> Option<(usize, usize)> {
        barefoc_core::resolve_2dof_pair(coupling_mask, N_MOTORS, preferred_motor)
    }

    /// Restore a calibration-probe motor via the core helper and publish the
    /// disarm + restored controller mode into `SHARED_DC`, so the axis stays
    /// disabled until the host re-enables it (pre-unification DC runner
    /// `restore_calib_motor` behavior). Returns the restored mode.
    fn restore_probe_and_publish(
        mot: &mut DCMotorType,
        saved: DcCalibSavedMode,
        normal_current_limit: f32,
        idx: usize,
    ) -> u8 {
        let mode = restore_calibration_probe(mot, saved, normal_current_limit);
        SHARED_DC.lock(|dc| {
            let mut s = dc.borrow_mut();
            s.motors[idx].enabled = false;
            s.motors[idx].controller_mode = mode;
        });
        mode
    }

    #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
    struct FocCalib2DHost<'a> {
        has_cs: [bool; N_MOTORS],
        boundary_lut: &'a mut BoundaryLut2D<MAX_FLASH_LUT_POINTS>,
        assembly: &'a mut ActuatorAssembly<N_MOTORS, N_SENSORS>,
    }

    #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
    impl DcCalib2DHost<MAX_FLASH_LUT_POINTS> for FocCalib2DHost<'_> {
        fn has_current_sense(&self, idx: usize) -> bool {
            self.has_cs[idx]
        }
        fn on_sweep_started(&mut self, ia: usize, ib: usize) {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.calib_2d_progress = 0;
                s.kin.boundary_r_max = [0.0; MAX_FLASH_LUT_POINTS];
                s.motors[ia].enabled = true;
                s.motors[ib].enabled = true;
                s.motors[ia].controller_mode = MotionControlType::torque as u8;
                s.motors[ib].controller_mode = MotionControlType::torque as u8;
                s.motors[ia].target = 0.0;
                s.motors[ib].target = 0.0;
            });
        }
        #[cfg(feature = "freedrive")]
        fn on_freedrive_started(&mut self, ia: usize, ib: usize, center: [f32; 2]) {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.calib_2d_progress = 0;
                s.kin.boundary_center = center;
                s.kin.boundary_r_max = [0.0; MAX_FLASH_LUT_POINTS];
                s.motors[ia].enabled = false;
                s.motors[ib].enabled = false;
            });
        }
        fn on_rays_progress(
            &mut self,
            progress: u8,
            rays: Option<([f32; 2], &[f32; MAX_FLASH_LUT_POINTS])>,
        ) {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.calib_2d_progress = progress;
                if let Some((center, r_max)) = rays {
                    s.kin.boundary_center = center;
                    s.kin.boundary_r_max = *r_max;
                }
            });
        }
        fn on_pair_aborted(&mut self, ia: usize, ib: usize) {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.calib_2d_progress = 0;
                s.motors[ia].enabled = false;
                s.motors[ib].enabled = false;
                s.motors[ia].calib_cmd = 0;
                s.motors[ib].calib_cmd = 0;
            });
        }
        fn on_pair_zero_targets(&mut self, ia: usize, ib: usize) {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.motors[ia].target = 0.0;
                s.motors[ib].target = 0.0;
            });
        }
        fn on_apply_result(
            &mut self,
            result: &barefoc_core::kinematics::Calib2DResult<MAX_FLASH_LUT_POINTS>,
        ) -> bool {
            let applied = SHARED_DC.lock(|dc| {
                apply_calib2d_result(&mut *dc.borrow_mut(), self.boundary_lut, result)
            });
            for (idx, target) in applied.joint_targets.iter().enumerate() {
                self.assembly.set_joint_target(idx, *target);
            }
            applied.request_flash_save
        }
        fn on_restore_motor(&mut self, idx: usize, controller_mode: u8) {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                s.motors[idx].enabled = false;
                s.motors[idx].controller_mode = controller_mode;
            });
        }
        fn clear_all_calib_cmds(&mut self) {
            SHARED_DC.lock(|dc| {
                let mut s = dc.borrow_mut();
                for m in s.motors.iter_mut() {
                    m.calib_cmd = 0;
                }
            });
            RW_SYNC_NEEDED.store(true, Ordering::Release);
        }
        fn request_rw_sync(&mut self) {
            RW_SYNC_NEEDED.store(true, Ordering::Release);
        }
        fn request_flash_save(&mut self) {
            SAVE_CONFIG_REQUESTED.store(true, Ordering::Relaxed);
        }
        #[allow(unused_variables)]
        fn log(&mut self, args: core::fmt::Arguments<'_>) {
            rprintln!("{}", args);
        }
    }

    #[inline(never)]
    fn load_boot_config(
        flash_peri: embassy_stm32::Peri<'static, embassy_stm32::peripherals::FLASH>,
        dynamic_node_id: u8,
        mailbox_valid: bool,
    ) -> (
        u8,
        [barefoc_core::kinematics::SharedServoState; N_MOTORS],
        [SensorLut1D<16>; 4],
    ) {
        let flash = embassy_stm32::flash::Flash::new_blocking(
            flash_peri,
            embassy_stm32::flash::Config::default(),
        );
        let mut storage = H5FlashStorage::new(flash);
        let mut boot_table = ControlTable::new();
        let mut boot_kin = KinematicsFlashConfig::default();
        let mut boot_luts = [SensorLut1D::<16>::disabled(); 4];
        #[cfg(feature = "sensor-lut")]
        let load_res = storage.load_config_v2_with_luts(&mut boot_table, &mut boot_kin, &mut boot_luts);
        #[cfg(not(feature = "sensor-lut"))]
        let load_res = storage.load_config_v2(&mut boot_table, &mut boot_kin);
        if load_res.is_err() {
            boot_table.set_error_flag(error_flags::FLASH_CORRUPT);
        }

        let stm32_uid = Stm32Uid::read();
        let mut uid = [0u8; 12];
        uid.copy_from_slice(&stm32_uid.uid_bytes()[..12]);

        let sector15_first_word = barefoc_stm32::stm32h5::platform::read_flash_u32_uncached(
            barefoc_stm32::stm32h5::flash_storage::SECTOR_15_OFFSET,
        );
        boot_table.set_hardware_uid(&uid);

        let flash_corrupt =
            (boot_table.hardware_error_status() & error_flags::FLASH_CORRUPT) != 0;
        let decision = barefoc_core::motor::dc::commissioning::evaluate_boot_config(
            sector15_first_word,
            flash_corrupt,
            mailbox_valid,
            dynamic_node_id,
            boot_table.node_id(),
            derive_uid_node_id(&stm32_uid),
            boot_kin.coupling_mask,
            clamp_coupling_mask,
        );
        if decision.blank_nvm {
            let mut names = [""; 4];
            for (idx, joint) in crate::bsp::KINEMATICS_JOINTS.iter().take(4).enumerate() {
                names[idx] = joint.name;
            }
            let mut kin_mask = boot_kin.coupling_mask;
            let mut kin_smap = boot_kin.sensor_map;
            let _mask = barefoc_core::motor::dc::commissioning::apply_blank_nvm_defaults(
                &mut boot_table,
                &mut kin_mask,
                &mut kin_smap,
                barefoc_core::motor::dc::commissioning::BootSeedDefaults {
                    raw_coupling_mask: crate::bsp::KINEMATICS_COUPLING_MASK,
                    sensor_map: crate::bsp::KINEMATICS_SENSOR_MAP,
                    joint_names: &names,
                },
                clamp_coupling_mask,
            );
            boot_kin.coupling_mask = kin_mask;
            boot_kin.sensor_map = kin_smap;
            rprintln!(
                "Seeded NVM mask=0x{:02X} j={}",
                _mask,
                crate::bsp::KINEMATICS_JOINT_COUNT
            );
        }

        let active_node_id = decision.active_node_id;
        boot_table.set_node_id(active_node_id);
        ACTIVE_NODE_ID.store(active_node_id, Ordering::Relaxed);

        if decision.should_persist
            && storage.save_config_v2(&boot_table, &boot_kin).is_ok()
            && decision.blank_corrupt_nvm
        {
            boot_table.clear_error_flag(error_flags::FLASH_CORRUPT);
        }

        let mut initial_motors = [barefoc_core::kinematics::SharedServoState::new_with_defaults(
            crate::runners::board::shared_servo_defaults(),
        ); N_MOTORS];
        barefoc_core::kinematics::SharedServoState::hydrate_all_from_control_table(
            &mut initial_motors,
            &boot_table,
        );

        for (slot_idx, meta) in crate::bsp::SENSOR_SLOTS.iter().take(4).enumerate() {
            let default_ty =
                barefoc_core::control_table::SensorType::from_str_name(meta.sensor_type)
                    .unwrap_or(barefoc_core::control_table::SensorType::None);
            boot_table.configure_sensor_slot(
                slot_idx,
                default_ty,
                meta.supported_mask,
                meta.runtime_configurable,
            );
        }

        // Driver presets → capable-motor masks / locks / HB budget (the
        // Motor{i}Type bytes in the table carry the seeded defaults).
        crate::runners::board::seed_driver_slots(&mut boot_table);

        SHARED_CONTROL_TABLE.lock(|ct| *ct.borrow_mut() = boot_table);
        GLOBAL_STORAGE.lock(|gs| *gs.borrow_mut() = Some(storage));
        SHARED_DC.lock(|dc| {
            let mut dc = dc.borrow_mut();
            dc.motors = initial_motors;
            dc.kin = boot_kin.to_config();
            dc.coupling_mask = decision.effective_coupling_mask;
            for i in 0..N_MOTORS.min(4) {
                dc.sensor_map[i] = boot_kin.sensor_map[i];
            }
            if decision.blank_nvm {
                for (idx, joint) in crate::bsp::KINEMATICS_JOINTS
                    .iter()
                    .take(N_MOTORS)
                    .enumerate()
                {
                    dc.joint_names[idx] = joint.name;
                }
            }
        });

        (active_node_id, initial_motors, boot_luts)
    }

    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    async fn init_board_and_motors(
        gd: crate::bsp::embassy_bsp::DcMotorDriverPeripherals,
        vbus_adc: crate::bsp::embassy_bsp::VbusAdcPeripherals,
        sbus: crate::bsp::embassy_bsp::SensorBusPeripherals,
        initial_motors: &[barefoc_core::kinematics::SharedServoState; N_MOTORS],
        sensor_luts: &[SensorLut1D<16>; 4],
        boot_start: Instant,
    ) -> (
        &'static mut [DCMotorType; N_MOTORS],
        Stm32I2cBusControl,
        bool,
        Stm32AdcPin,
    ) {
        let (mut drivers, adc_pins) = crate::bsp::embassy_bsp::build_dc_drivers!(
            gd,
            crate::bsp::DRIVER_SLOT_METAS[0].pwm_frequency_hz
        );
        for drv in drivers.iter_mut() {
            drv.set_pwm(0.0);
        }
        CLOCK.delay_ms(10);

        let adc1 = Adc::new_blocking(vbus_adc.adc, embassy_stm32::adc::Config::default());
        GLOBAL_ADC.lock(|cell| {
            // Non-panicking assign: if the RefCell is somehow already
            // borrowed at first init (observed on hardware), proceed without
            // ADC (reads degrade to 0) instead of panic-resetting.
            if let Ok(mut cell) = cell.try_borrow_mut() {
                *cell = Some(adc1);
            }
        });

        let vsens_pin = Stm32AdcPin::new(
            crate::bsp::embassy_bsp::BspAdcPin::Vsens(vbus_adc.pin),
            SampleTime::Cycles65,
        );

        let ripropi_ohms = crate::bsp::DRIVER_SLOT_METAS[0]
            .ripropi_ohms
            .unwrap_or(1000.0);
        let mut adc_pin_opts = adc_pins.map(|opt| opt);
        let mut current_senses: [Option<DcCurrentSense<Stm32AdcPin, EmbassyClock>>; N_MOTORS] =
            core::array::from_fn(|i| {
                let cs = if let Some(pin) = adc_pin_opts[i].take() {
                    let mut mirror = CurrentMirrorSense::new(
                        Stm32AdcPin::new(pin, SampleTime::Cycles65),
                        200.0,
                        ripropi_ohms,
                        3.3,
                        12,
                    );
                    crate::hal::watchdog_feed();
                    mirror.calibrate_offsets_rounds(&CLOCK, 200);
                    DcCurrentSense::Mirror(mirror)
                } else {
                    DcCurrentSense::Dummy(DummyCurrentSense::new())
                };
                Some(cs)
            });

        // Deterministic Sensor Bus Initialization (no boot-time auto-assignment)
        let desired_hz = initial_motors[0].sensor_bus_freq_hz;
        let bus_hz = if desired_hz > 0 { desired_hz } else { 400_000 };
        let mut i2c_cfg = I2cConfig::default();
        i2c_cfg.frequency = Hertz(bus_hz);
        // Fail fast on a wedged sensor bus: the default 1000 ms blocking
        // timeout lets one stuck TMAG5273 transaction stall the 1 kHz
        // motor loop (frozen telemetry). 10 ms >> a 6-byte burst at
        // 400 kHz (~0.2 ms) while bounding wedge stalls.
        i2c_cfg.timeout = Duration::from_millis(10);
        // Release any sensor holding SDA low after a soft reset before I2C init.
        #[cfg(feature = "stm32h5")]
        Stm32I2cBusControl::clear_stuck_sda(
            crate::bsp::embassy_bsp::SENSOR_BUS_SCL_PORT,
            crate::bsp::embassy_bsp::SENSOR_BUS_SCL_PIN,
            crate::bsp::embassy_bsp::SENSOR_BUS_SDA_PORT,
            crate::bsp::embassy_bsp::SENSOR_BUS_SDA_PIN,
        );
        #[cfg(not(has_sensor_dma))]
        let i2c1 = I2c::new_blocking(sbus.bus, sbus.scl, sbus.sda, i2c_cfg);
        #[cfg(has_sensor_dma)]
        let i2c1 = I2c::new(
            sbus.bus,
            sbus.scl,
            sbus.sda,
            sbus.tx_dma,
            sbus.rx_dma,
            crate::bsp::embassy_bsp::SensorBus0Irqs,
            i2c_cfg,
        );
        let mut i2c1_bus = Stm32I2cBusControl::new(
            crate::bsp::embassy_bsp::SENSOR_BUS_PAC,
            crate::bsp::SYSTEM_CLOCK_HZ,
            bus_hz,
        );
        #[cfg(feature = "stm32h5")]
        let mut i2c1_bus = i2c1_bus.with_pins(
            crate::bsp::embassy_bsp::SENSOR_BUS_SCL_PORT,
            crate::bsp::embassy_bsp::SENSOR_BUS_SCL_PIN,
            crate::bsp::embassy_bsp::SENSOR_BUS_SDA_PORT,
            crate::bsp::embassy_bsp::SENSOR_BUS_SDA_PIN,
        );
        let _ = i2c1_bus.recover_bus();
        embassy_time::block_for(Duration::from_millis(5));
        SHARED_DC.lock(|dc| {
            dc.borrow_mut().motors[0].sensor_bus_freq_hz = bus_hz;
        });

        // SAFETY: `SENSOR_I2C_BUS` is initialized once here before any `SharedI2cDevice` is created.
        #[cfg(not(has_sensor_dma))]
        let shared_i2c: &'static RefCell<I2c<'static, Blocking, Master>> = unsafe {
            let ptr = (*core::ptr::addr_of_mut!(SENSOR_I2C_BUS)).as_mut_ptr();
            ptr.write(RefCell::new(i2c1));
            &*ptr
        };
        // SAFETY: `SENSOR_I2C_BUS` is initialized once here before any `SharedI2cDevice` is created.
        #[cfg(has_sensor_dma)]
        let shared_i2c: &'static RefCell<I2c<'static, embassy_stm32::mode::Async, Master>> = unsafe {
            let ptr = (*core::ptr::addr_of_mut!(SENSOR_I2C_BUS)).as_mut_ptr();
            ptr.write(RefCell::new(i2c1));
            &*ptr
        };

        // Build sensors directly into SENSOR_STORE (static) — a stack array
        // here overflows into .bss (see SENSOR_STORE declaration).
        // SAFETY: SENSOR_STORE is written exactly once below, before any read.
        let slot_sensors_ptr =
            unsafe { (*core::ptr::addr_of_mut!(SENSOR_STORE)).as_mut_ptr() };
        #[cfg(not(has_sensor_dma))]
        SHARED_CONTROL_TABLE.lock(|ct| {
            let table = ct.borrow();
            for slot_idx in 0..N_SENSORS {
                let mut opt = None;
                let max_attempts = if table.sensor_bus_addr(slot_idx) != 0 {
                    3
                } else {
                    1
                };
                for attempt in 0..max_attempts {
                    if attempt > 0 {
                        let _ = i2c1_bus.recover_bus();
                        embassy_time::block_for(Duration::from_millis(20));
                    }
                    let sensor = DcSensor::build_from_control_table(
                        slot_idx,
                        &table,
                        Some(crate::hal::SharedI2cDevice::new(shared_i2c)),
                        None,
                    );
                    if !matches!(sensor, DcSensor::Fallback(_)) {
                        opt = Some(sensor);
                        break;
                    }
                }
                // SAFETY: slot_sensors_ptr points at SENSOR_STORE element
                // slot_idx, written exactly once here before any read.
                unsafe {
                    core::ptr::write(
                        slot_sensors_ptr.cast::<Option<MotorSensorType>>().add(slot_idx),
                        opt,
                    );
                }
            }
        });
        #[cfg(has_sensor_dma)]
        {
            // The async factory awaits device configuration, so it cannot run
            // inside the mutex closure. ControlTable is Copy: snapshot it.
            let table = SHARED_CONTROL_TABLE.lock(|ct| *ct.borrow());
            for slot_idx in 0..N_SENSORS {
                let sensor = DcSensor::build_from_control_table_async(
                    slot_idx,
                    &table,
                    Some(crate::hal::SharedI2cDevice::new(shared_i2c)),
                    None,
                )
                .await;
                let opt = if matches!(sensor, DcSensor::Fallback(_)) {
                    None
                } else {
                    Some(sensor)
                };
                // SAFETY: slot_sensors_ptr points at SENSOR_STORE element
                // slot_idx, written exactly once here before any read.
                unsafe {
                    core::ptr::write(
                        slot_sensors_ptr.cast::<Option<MotorSensorType>>().add(slot_idx),
                        opt,
                    );
                }
            }
        }
        let slot_sensors: &mut [Option<MotorSensorType>; N_SENSORS] = unsafe {
            // SAFETY: all elements initialized by the loop above.
            &mut *slot_sensors_ptr
        };
        let detected_count = slot_sensors.iter().filter(|s| s.is_some()).count();
        TMAG_DETECTED.store(detected_count > 0, Ordering::Relaxed);

        let sensor_map = SHARED_DC.lock(|dc| dc.borrow().sensor_map);
        let mut has_sensor = false;
        let mut drivers_opt = drivers.map(Some);

        // Build motors directly into MOTORS_STORE (static) — a stack array
        // plus the final copy would overflow the 32 KiB SRAM stack.
        // SAFETY: MOTORS_STORE is written exactly once per element below.
        let motors_ptr = unsafe { (*core::ptr::addr_of_mut!(MOTORS_STORE)).as_mut_ptr() };
        for i in 0..N_MOTORS {
            let slot = sensor_map.get(i).copied().unwrap_or(i as u8) as usize;
            let (sensor, mot_has_sensor) = if slot < N_SENSORS {
                if let Some(s) = slot_sensors[slot].take() {
                    (s, true)
                } else {
                    (DcSensor::Fallback(DummySensor::new()), false)
                }
            } else {
                (DcSensor::Fallback(DummySensor::new()), false)
            };
            has_sensor |= mot_has_sensor;

            let drv = drivers_opt[i].take().unwrap();
            let cs = current_senses[i].take().unwrap();

            let mut mot = DCMotor::new(&CLOCK);
            mot.link_driver(drv);
            mot.link_sensor(sensor);
            mot.link_current_sense(cs);
            mot.sensor_direction = if initial_motors[i].sensor_direction >= 0 {
                Direction::CW
            } else {
                Direction::CCW
            };
            mot.current_limit = initial_motors[i].current_limit;
            mot.controller = if mot_has_sensor {
                MotionControlType::angle
            } else {
                MotionControlType::velocity_openloop
            };
            mot.torque_controller = TorqueControlType::voltage;
            mot.LPF_current_q.set_tf(0.005);
            mot.PID_current_q.set_p(2.0);
            mot.PID_current_q.set_i(50.0);
            mot.PID_current_q.set_d(0.0);
            mot.PID_current_q.set_limit(initial_motors[i].voltage_limit);
            mot.P_angle.set_p(initial_motors[i].p_angle);
            mot.PID_velocity.set_p(initial_motors[i].pid_vel_p);
            mot.PID_velocity.set_i(initial_motors[i].pid_vel_i);
            mot.PID_velocity.set_d(initial_motors[i].pid_vel_d);
            mot.voltage_limit = initial_motors[i].voltage_limit;
            mot.velocity_limit = initial_motors[i].velocity_limit;
            let _ = mot.init();
            let ang = mot.shaft_angle();
            mot.target = ang;
            let boot_disable_mode = DisableMode::from_u8(initial_motors[i].disable_mode);
            mot.disable_with_mode(boot_disable_mode);
            // SAFETY: motors_ptr element i is written exactly once here.
            unsafe {
                core::ptr::write(motors_ptr.cast::<DCMotorType>().add(i), mot);
            }
        }
        let motors_arr: &'static mut [DCMotorType; N_MOTORS] =
            // SAFETY: all elements initialized by the loop above.
            unsafe { &mut *motors_ptr };

        SHARED_DC.lock(|dc| {
            let mut dc = dc.borrow_mut();
            for i in 0..N_MOTORS {
                let raw_ang = motors_arr[i].shaft_angle();
                let user_ang = sensor_luts[i.min(3)].apply(raw_ang) - dc.motors[i].zero_offset;
                dc.motors[i].enabled = false;
                dc.motors[i].controller_mode = motors_arr[i].controller as u8;
                dc.motors[i].target = user_ang;
                dc.motors[i].current_angle = user_ang;
                dc.joint_targets[i] = raw_ang;
                dc.joint_angles[i] = raw_ang;
            }
        });
        RW_SYNC_NEEDED.store(true, Ordering::Release);

        let ang0 = sensor_luts[0].apply(motors_arr[0].shaft_angle()) - initial_motors[0].zero_offset;
        SHARED_CONTROL_TABLE.lock(|ct| {
            let mut table = ct.borrow_mut();
            table.write_f32(REG_GOAL_POSITION, ang0);
            table.write_f32(REG_PRESENT_POSITION, ang0);
        });

        let _elapsed_ms = boot_start.elapsed().as_millis() as u32;
        rprintln!("Boot: {}m {}ms", N_MOTORS, elapsed_ms);

        // motors_arr already points into MOTORS_STORE (built in place above).
        let motors_ref = motors_arr;
        (motors_ref, i2c1_bus, has_sensor, vsens_pin)
    }

    #[allow(clippy::too_many_arguments)]
    async fn motor_task(
        motors: &'static mut [DCMotorType; N_MOTORS],
        mut i2c1_bus: Stm32I2cBusControl,
        leds: crate::bsp::embassy_bsp::StatusLedPeripherals,
        mut has_sensor: bool,
        mut down: DownChannel,
        mut uart: Option<Uart<'static, Blocking>>,
        mut vsens_pin: Stm32AdcPin,
        mut sensor_luts: [SensorLut1D<16>; 4],
    ) {
        // Lockout-recovery test hooks (never enabled in production builds):
        // panic here exercises panic -> failsafe -> BareBoot; hang here
        // exercises IWDG -> boot-loop guard -> BareBoot listening.
        #[cfg(feature = "test-crash")]
        panic!("test-crash: deliberate panic for lockout recovery verification");
        #[cfg(feature = "test-hang")]
        {
            cortex_m::interrupt::disable();
            loop {
                core::hint::spin_loop();
            }
        }
        let mut indicators = crate::bsp::embassy_bsp::take_status_indicators!(leds);
        indicators.init_power_on();
        TMAG_DETECTED.store(has_sensor, Ordering::Relaxed);
        let mut ticker = Ticker::every(Duration::from_millis(1));
        #[cfg(has_sensor_dma)]
        let mut sensor_errors = [0u8; N_MOTORS];
        let mut loop_count: u32 = 0;
        let mut active_pwm_freq_hz: u32 = crate::bsp::DRIVER_SLOT_METAS[0].pwm_frequency_hz;

        let mut supervisors: [SafetySupervisor; N_MOTORS] = SHARED_CONTROL_TABLE.lock(|ct| {
            let mut cfg = SafetyConfig::from_control_table(&ct.borrow());
            cfg.max_angle_jump_rad = 1.5;
            cfg.max_enable_step_rad = 0.5;
            cfg.runaway_timeout_ms = 150;
            cfg.hard_overcurrent_a = 0.6;
            core::array::from_fn(|_| SafetySupervisor::new(cfg))
        });
        let mut calibrators: [AutonomousCalibrator; N_MOTORS] =
            core::array::from_fn(|_| AutonomousCalibrator::new(CalibrationConfig::default()));
        let mut calib1d_saved_mode: [Option<DcCalibSavedMode>; N_MOTORS] = [None; N_MOTORS];
        #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
        let mut calib2d =
            Autonomous2DCalibrator::<MAX_FLASH_LUT_POINTS>::new(Calib2DConfig::default());
        #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
        let mut calib2d_rt = DcCalib2DRuntime::new();
        let mut last_bus_voltage: f32 = crate::bsp::DEFAULT_VOLTAGE_LIMIT;
        let mut last_mcu_temp: f32 = 25.0;
        let mut last_currents_a: [f32; N_MOTORS] = [0.0; N_MOTORS];
        let mut mag_xyz: [[f32; 4]; N_MOTORS] = [[0.0; 4]; N_MOTORS];
        let mut two_dof_tracker =
            barefoc_core::common::sensor_recovery::TwoDofVelocityTracker::new();
        #[cfg(kinematics_2dof)]
        let mut unwrap_2dof = Unwrap2D::new();

        let assembly = unsafe {
            let ptr = (*core::ptr::addr_of_mut!(ASSEMBLY_STORE)).as_mut_ptr();
            ptr.write(ActuatorAssembly::<N_MOTORS, N_SENSORS>::new().with_downsample(10));
            let asm_ref = &mut *ptr;
            let boot_mask = SHARED_DC.lock(|s| s.borrow().coupling_mask);
            asm_ref.set_coupling_mask(boot_mask);
            for (idx, name) in SHARED_DC
                .lock(|s| s.borrow().joint_names)
                .iter()
                .enumerate()
            {
                if !name.is_empty() {
                    asm_ref.set_joint_name(idx, name);
                }
            }
            asm_ref
        };

        for i in 0..N_MOTORS {
            let ang = motors[i].shaft_angle();
            motors[i].target = ang;
            assembly.set_joint_target(i, ang);
            if i < N_SENSORS {
                assembly.set_sensor_state(i, ang, 0.0);
            }
        }

        let mut lpf_currents: [LowPassFilter<EmbassyClock>; N_MOTORS] =
            core::array::from_fn(|_| LowPassFilter::new(0.015, 0.001, &CLOCK));

        #[cfg(feature = "commander")]
        let commander = unsafe {
            let ptr = (*core::ptr::addr_of_mut!(COMMANDER_STORE)).as_mut_ptr();
            ptr.write(CommanderNAxis::<N_MOTORS, EmbassyClock>::new_with_clock(
                &CLOCK,
            ));
            &mut *ptr
        };

        #[cfg(feature = "commander")]
        let mut rtt_buf = [0u8; 64];
        #[cfg(feature = "commander")]
        let mut rtt_line: barefoc_core::LineBuffer<64> = barefoc_core::LineBuffer::new();
        let mut last_sensor_bus_freq_hz: u32 = i2c1_bus.bus_frequency_hz();
        let mut last_sensor_cfg: SensorConfig = SHARED_DC.lock(|s| {
            let m0 = s.borrow().motors[0];
            SensorConfig {
                range: m0.sensor_range,
                averaging: m0.sensor_averaging,
                power_mode: 0,
                crc_enabled: m0.sensor_crc_enable != 0,
                glitch_filter: true,
                tempco: m0.sensor_tempco,
                read_mode: m0.sensor_read_mode,
                gain_channel: m0.sensor_gain_channel,
                gain: m0.sensor_gain,
                offset_1: m0.sensor_offset_1,
                offset_2: m0.sensor_offset_2,
            }
        });
        let mut fault_disarmed: [bool; N_MOTORS] = [false; N_MOTORS];
        let mut applied_disable_mode: [Option<DisableMode>; N_MOTORS] = SHARED_DC.lock(|s| {
            let s = s.borrow();
            core::array::from_fn(|i| Some(DisableMode::from_u8(s.motors[i].disable_mode)))
        });

        let mut last_kin: KinematicsConfig<MAX_FLASH_LUT_POINTS> =
            SHARED_DC.lock(|s| s.borrow().kin);
        let mut _dyn_tx: DynamicTransmission<MAX_FLASH_LUT_POINTS> =
            build_dynamic_transmission(&last_kin);
        #[cfg(kinematics_2dof)]
        let mut boundary_lut: BoundaryLut2D<MAX_FLASH_LUT_POINTS> = if last_kin.boundary_enabled {
            BoundaryLut2D::new(
                last_kin.boundary_center,
                last_kin.boundary_r_max,
                last_kin.boundary_margin,
            )
        } else {
            BoundaryLut2D::disabled()
        };
        let mut last_table_coupling = SHARED_CONTROL_TABLE.lock(|ct| ct.borrow().coupling_mask());
        let mut last_sensor_snap = {
            let (types, addrs) = SHARED_CONTROL_TABLE.lock(|ct| {
                let t = ct.borrow();
                let mut types = [0u8; 4];
                let mut addrs = [0u8; 4];
                for slot in 0..4 {
                    types[slot] = t.sensor_type(slot) as u8;
                    addrs[slot] = t.sensor_bus_addr(slot);
                }
                (types, addrs)
            });
            let map: [u8; 4] = SHARED_DC.lock(|dc| {
                let s = dc.borrow();
                let mut sm = [0u8; 4];
                for i in 0..N_MOTORS.min(4) {
                    sm[i] = s.sensor_map[i];
                }
                sm
            });
            barefoc_core::sensors::discovery::SensorBindingSnapshot { types, addrs, map }
        };

        rprintln!("{} 1kHz", crate::bsp::BOARD_NAME);

        struct FocLimitCalibHost;
        impl barefoc_core::motor::dc::commissioning::DcLimitCalibHost for FocLimitCalibHost {
            fn on_started(&mut self, idx: usize) {
                SHARED_DC.lock(|dc| {
                    let mut dc = dc.borrow_mut();
                    dc.motors[idx].calib_cmd = 0;
                    dc.motors[idx].enabled = true;
                    dc.motors[idx].controller_mode = if cfg!(has_dc) {
                        MotionControlType::torque as u8
                    } else {
                        MotionControlType::velocity as u8
                    };
                    dc.calib_2d_progress = 10;
                });
            }
            fn on_aborted(&mut self, idx: usize, controller_mode: u8) {
                SHARED_DC.lock(|dc| {
                    let mut dc = dc.borrow_mut();
                    dc.motors[idx].calib_cmd = 0;
                    dc.motors[idx].enabled = false;
                    dc.motors[idx].controller_mode = controller_mode;
                });
            }
            fn on_completed(
                &mut self,
                idx: usize,
                min_p: f32,
                max_p: f32,
                controller_mode: Option<u8>,
            ) {
                SHARED_DC.lock(|dc| {
                    let mut dc = dc.borrow_mut();
                    dc.motors[idx].enabled = false;
                    if let Some(m) = controller_mode {
                        dc.motors[idx].controller_mode = m;
                    }
                    dc.motors[idx].min_position_limit = min_p;
                    dc.motors[idx].max_position_limit = max_p;
                    dc.calib_2d_progress = 100;
                });
                SHARED_CONTROL_TABLE.lock(|ct| {
                    let mut table = ct.borrow_mut();
                    table.write_f32(REG_MIN_POSITION_LIMIT, min_p);
                    table.write_f32(REG_MAX_POSITION_LIMIT, max_p);
                });
            }
            fn on_error(&mut self, idx: usize, controller_mode: Option<u8>) {
                SHARED_DC.lock(|dc| {
                    let mut dc = dc.borrow_mut();
                    dc.motors[idx].enabled = false;
                    if let Some(m) = controller_mode {
                        dc.motors[idx].controller_mode = m;
                    }
                    dc.calib_2d_progress = 255;
                });
            }
            fn request_rw_sync(&mut self) {
                RW_SYNC_NEEDED.store(true, Ordering::Release);
            }
            fn request_flash_save(&mut self) {
                SAVE_CONFIG_REQUESTED.store(true, Ordering::Relaxed);
            }
        }

        loop {
            ticker.next().await;
            // HIL raw-telemetry epoch: tick start for LoopTimeUs (the
            // publish point below stamps SampleTimestampUs/LoopTimeUs).
            let loop_start_us = CLOCK.now_us();
            if I3C2_BUS_HEALTHY.load(Ordering::Relaxed) {
                crate::hal::watchdog_feed();
            }
            loop_count = loop_count.wrapping_add(1);

            if crate::runners::board::REBOOT_APP_REQUESTED.swap(false, Ordering::AcqRel) {
                for m in motors.iter_mut() {
                    m.disable();
                }
                // Let the host I2C ACK/status phase finish cleanly before resetting.
                Timer::after_millis(5).await;
                cortex_m::interrupt::disable();
                crate::hal::watchdog_clear_boot_guard();
                #[cfg(bus_i3c)]
                let bus_type = bareboot_helper::BUS_TYPE_I3C;
                #[cfg(bus_i2c)]
                let bus_type = bareboot_helper::BUS_TYPE_I2C;
                #[cfg(not(any(bus_i2c, bus_i3c)))]
                let bus_type = 0;
                let mb = crate::runners::board::SoftResetMailbox::new(
                    crate::runners::board::REQUEST_APP,
                    ACTIVE_NODE_ID.load(Ordering::Relaxed),
                    bus_type,
                );
                crate::runners::board::write_soft_reset_mailbox(&mb);
                cortex_m::peripheral::SCB::sys_reset();
            }

            // Async DMA acquisition: one bounded await per sensor; the
            // blocking boards never compile this branch.
            #[cfg(has_sensor_dma)]
            {
                for i in 0..N_MOTORS {
                    if let Some(sensor) = motors[i].sensor_mut() {
                        let sample = crate::runners::sensor::read_sensor_async(
                            sensor,
                            &mut i2c1_bus,
                            &CLOCK,
                            crate::runners::sensor::SENSOR_READ_TIMEOUT_US,
                            &mut sensor_errors[i],
                        )
                        .await;
                        if let Some(err) = sample.error {
                            let kind = match err {
                                barefoc_core::traits::sensor::SensorError::Timeout => 1,
                                barefoc_core::traits::sensor::SensorError::Bus => 2,
                                barefoc_core::traits::sensor::SensorError::Invalid => 3,
                            };
                            barefoc_stm32::stm32h5::platform::record_i2c1_error(i as u8, kind);
                        }
                        if sample.recovered {
                            barefoc_stm32::stm32h5::platform::record_i2c1_recover();
                        }
                    }
                }
            }

            if !BOOT_GUARD_CLEARED.load(Ordering::Relaxed)
                && (I3C_TARGET_ALIVE.load(Ordering::Relaxed) || !cfg!(bus_i3c))
                && I3C2_BUS_HEALTHY.load(Ordering::Relaxed)
            {
                crate::hal::watchdog_clear_boot_guard();
                BOOT_GUARD_CLEARED.store(true, Ordering::Relaxed);
            }

            #[cfg(all(any(bus_i3c, bus_i2c), feature = "sensor-lut"))]
            let _ = comms::apply_pending_sensor_lut_cmd(&mut sensor_luts);

            #[cfg(any(bus_i3c, bus_i2c))]
            if let Some((idx, mode)) = comms::take_pending_set_zero() {
                if idx < N_MOTORS {
                    let lin_ang = sensor_luts[idx.min(3)].apply(motors[idx].shaft_angle());
                    let updated = SHARED_DC.lock(|dc| {
                        let mut s = dc.borrow_mut();
                        let m = &mut s.motors[idx];
                        let out = match mode {
                            barefoc_core::kinematics::SetZeroMode::Manual => {
                                barefoc_core::kinematics::apply_manual_zero(
                                    m.zero_offset,
                                    lin_ang,
                                    m.min_position_limit,
                                    m.max_position_limit,
                                )
                            }
                            barefoc_core::kinematics::SetZeroMode::Midpoint => {
                                barefoc_core::kinematics::apply_midpoint_zero(
                                    m.zero_offset,
                                    m.min_position_limit,
                                    m.max_position_limit,
                                )
                            }
                            barefoc_core::kinematics::SetZeroMode::None => return false,
                        };
                        if let Ok(z) = out {
                            let delta = m.zero_offset - z.zero_offset;
                            m.zero_offset = z.zero_offset;
                            m.min_position_limit = z.min_position_limit;
                            m.max_position_limit = z.max_position_limit;
                            m.target += delta;
                            true
                        } else {
                            false
                        }
                    });
                    if updated {
                        RW_SYNC_NEEDED.store(true, Ordering::Release);
                    }
                }
            }

            let table_coupling = SHARED_CONTROL_TABLE.lock(|ct| ct.borrow().coupling_mask());
            if table_coupling != last_table_coupling {
                let accepted = clamp_coupling_mask(table_coupling);
                SHARED_DC.lock(|dc| {
                    let mut s = dc.borrow_mut();
                    s.coupling_mask = accepted;
                    s.kin.coupling_mask = accepted;
                });
            }
            last_table_coupling = table_coupling;

            let (coupling_mask, sensor_map, kin, joint_targets, motor_states) =
                SHARED_DC.lock(|s| {
                    let s = s.borrow();
                    (
                        s.coupling_mask,
                        s.sensor_map,
                        s.kin,
                        s.joint_targets,
                        s.motors,
                    )
                });

            let coupling_changed = assembly.coupling_mask() != coupling_mask;
            if coupling_changed {
                assembly.set_coupling_mask(coupling_mask);
                rprintln!("Coupling: 0x{:02X}", coupling_mask);
            }
            if kin != last_kin || coupling_changed {
                last_kin = kin;
                _dyn_tx = build_dynamic_transmission(&kin);
                #[cfg(kinematics_2dof)]
                {
                    boundary_lut = if kin.boundary_enabled {
                        BoundaryLut2D::new(
                            kin.boundary_center,
                            kin.boundary_r_max,
                            kin.boundary_margin,
                        )
                    } else {
                        BoundaryLut2D::disabled()
                    };
                }
                #[cfg(kinematics_2dof)]
                let (ja_idx, jb_idx) = resolve_2dof_pair(coupling_mask, None).unwrap_or((0, 1));
                #[cfg(not(kinematics_2dof))]
                let (ja_idx, jb_idx) = (0usize, 1usize);
                assembly.apply_kinematics_config(&kin, ja_idx, jb_idx);
            }

            let target_freq_hz = motor_states[0].sensor_bus_freq_hz;
            if target_freq_hz != last_sensor_bus_freq_hz && target_freq_hz > 0 {
                if let Ok(applied) = i2c1_bus.set_bus_frequency_hz(target_freq_hz) {
                    last_sensor_bus_freq_hz = applied;
                }
            }
            let target_sensor_cfg = SensorConfig {
                range: motor_states[0].sensor_range,
                averaging: motor_states[0].sensor_averaging,
                power_mode: 0,
                crc_enabled: motor_states[0].sensor_crc_enable != 0,
                glitch_filter: true,
                tempco: motor_states[0].sensor_tempco,
                read_mode: motor_states[0].sensor_read_mode,
                gain_channel: motor_states[0].sensor_gain_channel,
                gain: motor_states[0].sensor_gain,
                offset_1: motor_states[0].sensor_offset_1,
                offset_2: motor_states[0].sensor_offset_2,
            };
            if target_sensor_cfg != last_sensor_cfg {
                if let Some(sensor) = motors[0].sensor_mut() {
                    if sensor.apply_sensor_config(target_sensor_cfg).is_ok() {
                        last_sensor_cfg = target_sensor_cfg;
                    }
                } else {
                    last_sensor_cfg = target_sensor_cfg;
                }
            }
            let plane_dirty = crate::runners::comms::take_angle_plane_dirty_mask();
            if plane_dirty != 0 {
                for m_idx in 0..N_MOTORS {
                    let s_slot = sensor_map.get(m_idx).copied().unwrap_or(m_idx as u8) as usize;
                    if s_slot < 4 && (plane_dirty & (1u8 << s_slot)) != 0 {
                        let plane = SHARED_CONTROL_TABLE
                            .lock(|ct| ct.borrow().sensor_angle_plane(s_slot));
                        if let Some(sensor) = motors[m_idx].sensor_mut() {
                            #[cfg(has_sensor_dma)]
                            let _ = sensor.set_angle_plane_async(plane).await;
                            #[cfg(not(has_sensor_dma))]
                            let _ = sensor.set_angle_plane(plane);
                        }
                    }
                }
            }
            let mag_range_dirty = crate::runners::comms::take_mag_range_dirty_mask();
            if mag_range_dirty != 0 {
                for m_idx in 0..N_MOTORS {
                    let s_slot = sensor_map.get(m_idx).copied().unwrap_or(m_idx as u8) as usize;
                    if s_slot < 4 && (mag_range_dirty & (1u8 << s_slot)) != 0 {
                        let mag_range = SHARED_CONTROL_TABLE
                            .lock(|ct| ct.borrow().sensor_mag_range(s_slot));
                        if let Some(sensor) = motors[m_idx].sensor_mut() {
                            #[cfg(has_sensor_dma)]
                            let _ = sensor.set_mag_range_async(mag_range).await;
                            #[cfg(not(has_sensor_dma))]
                            let _ = sensor.set_mag_range(mag_range);
                        }
                    }
                }
            }

            // Runtime sensor hot-rebind: when all motors are disarmed and any
            // slot type, bus address, or motor->sensor mapping changes, rebuild
            // the affected sensor slot(s) live without a power cycle.
            let cur_sensor_snap = {
                let (types, addrs) = SHARED_CONTROL_TABLE.lock(|ct| {
                    let t = ct.borrow();
                    let mut types = [0u8; 4];
                    let mut addrs = [0u8; 4];
                    for slot in 0..4 {
                        types[slot] = t.sensor_type(slot) as u8;
                        addrs[slot] = t.sensor_bus_addr(slot);
                    }
                    (types, addrs)
                });
                let mut map = [0u8; 4];
                for i in 0..N_MOTORS.min(4) {
                    map[i] = sensor_map[i];
                }
                barefoc_core::sensors::discovery::SensorBindingSnapshot { types, addrs, map }
            };
            if cur_sensor_snap.changed(&last_sensor_snap)
                && !motors.iter().any(|m| m.enabled != 0)
            {
                let _ = i2c1_bus.recover_bus();
                barefoc_stm32::stm32h5::platform::record_i2c1_recover();
                let table = SHARED_CONTROL_TABLE.lock(|ct| *ct.borrow());
                for i in 0..N_MOTORS {
                    if !cur_sensor_snap.motor_needs_rebind(&last_sensor_snap, i) {
                        continue;
                    }
                    let new_sensor = if let Some(new_slot) =
                        cur_sensor_snap.valid_slot(i, N_SENSORS)
                    {
                        #[cfg(not(has_sensor_dma))]
                        {
                            let shared_i2c: &'static RefCell<I2c<'static, Blocking, Master>> =
                                unsafe { &*(*core::ptr::addr_of!(SENSOR_I2C_BUS)).as_ptr() };
                            DcSensor::build_from_control_table(
                                new_slot,
                                &table,
                                Some(crate::hal::SharedI2cDevice::new(shared_i2c)),
                                None,
                            )
                        }
                        #[cfg(has_sensor_dma)]
                        {
                            let shared_i2c: &'static RefCell<
                                I2c<'static, embassy_stm32::mode::Async, Master>,
                            > = unsafe { &*(*core::ptr::addr_of!(SENSOR_I2C_BUS)).as_ptr() };
                            DcSensor::build_from_control_table_async(
                                new_slot,
                                &table,
                                Some(crate::hal::SharedI2cDevice::new(shared_i2c)),
                                None,
                            )
                            .await
                        }
                    } else {
                        DcSensor::Fallback(DummySensor::new())
                    };
                    motors[i].link_sensor(new_sensor);
                    mag_xyz[i] = [0.0; 4];
                    #[cfg(has_sensor_dma)]
                    {
                        sensor_errors[i] = 0;
                    }
                    let ang = motors[i].shaft_angle();
                    motors[i].target = ang;
                }
                last_sensor_snap = cur_sensor_snap;
                has_sensor = motors.iter().any(|m| {
                    m.sensor()
                        .map(|s| !matches!(s, DcSensor::Fallback(_)))
                        .unwrap_or(false)
                });
                TMAG_DETECTED.store(has_sensor, Ordering::Relaxed);
                RW_SYNC_NEEDED.store(true, Ordering::Release);
                rprintln!(
                    "Sensor rebind: map={:?} det={}",
                    last_sensor_snap.map,
                    has_sensor
                );
            }

            let mut motor_states = motor_states;
            #[cfg(kinematics_2dof)]
            let diff_tx = CoupledDifferential::from_matrix([
                [kin.diff_matrix[0], kin.diff_matrix[1]],
                [kin.diff_matrix[2], kin.diff_matrix[3]],
            ]);
            #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
            let has_cs_arr: [bool; N_MOTORS] = core::array::from_fn(|idx| {
                motors[idx]
                    .current_sense()
                    .map(|cs| cs.has_current_sense())
                    .unwrap_or(false)
            });
            #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
            {
                let mut host = FocCalib2DHost {
                    has_cs: has_cs_arr,
                    boundary_lut: &mut boundary_lut,
                    assembly,
                };
                calib2d_rt.handle_commands(
                    &mut calib2d,
                    &mut unwrap_2dof,
                    &diff_tx,
                    motors,
                    &mut motor_states,
                    &sensor_map,
                    DcCalib2DEnv {
                        is_dc: cfg!(has_dc),
                        calib_max_current_a: crate::bsp::CALIB_MAX_CURRENT_A,
                        calib_max_voltage_v: crate::bsp::CALIB_MAX_VOLTAGE_V,
                        coupling_mask,
                    },
                    &CLOCK,
                    &mut host,
                );
            }

            let mut clamped_targets = [0.0f32; N_MOTORS];
            let mut safety_faults = [0u16; N_MOTORS];
            for i in 0..N_MOTORS {
                let s = motor_states[i];

                // Unipolar DRV8411A IPROPI current mirrors cannot regulate
                // negative currents; mirror the 2-DOF DC rule and probe in
                // symmetric voltage mode with angle-delta stall detection.
                let has_cs = !cfg!(has_dc)
                    && motors[i]
                        .current_sense()
                        .map(|cs| cs.has_current_sense())
                        .unwrap_or(false);
                let mut limit_host = FocLimitCalibHost;
                barefoc_core::motor::dc::commissioning::handle_1dof_calib_commands(
                    i,
                    &mut calibrators[i],
                    &mut calib1d_saved_mode[i],
                    &mut motors[i],
                    &mut motor_states[i],
                    has_cs,
                    crate::bsp::CALIB_MAX_CURRENT_A,
                    crate::bsp::CALIB_MAX_VOLTAGE_V,
                    &CLOCK,
                    &mut limit_host,
                );

                #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
                {
                    let mut host = FocCalib2DHost {
                        has_cs: has_cs_arr,
                        boundary_lut: &mut boundary_lut,
                        assembly,
                    };
                    calib2d_rt.abort_on_disable_if_needed(
                        &mut calib2d,
                        motors,
                        &mut motor_states,
                        i,
                        s.enabled,
                        &mut host,
                    );
                }

                let s = motor_states[i];
                let mot = &mut motors[i];
                let desired_disable_mode = DisableMode::from_u8(s.disable_mode);
                if s.enabled && mot.enabled == 0 {
                    supervisors[i].clear_faults();
                    fault_disarmed[i] = false;
                    applied_disable_mode[i] = None;
                    mot.enable();
                } else if !s.enabled && mot.enabled != 0 {
                    mot.disable_with_mode(desired_disable_mode);
                    applied_disable_mode[i] = Some(desired_disable_mode);
                } else if !s.enabled
                    && mot.enabled == 0
                    && !fault_disarmed[i]
                    && applied_disable_mode[i] != Some(desired_disable_mode)
                {
                    mot.disable_with_mode(desired_disable_mode);
                    applied_disable_mode[i] = Some(desired_disable_mode);
                }

                mot.velocity_limit = s.velocity_limit;
                mot.P_angle.set_p(s.p_angle);
                mot.PID_velocity.set_p(s.pid_vel_p);
                mot.PID_velocity.set_i(s.pid_vel_i);
                mot.PID_velocity.set_d(s.pid_vel_d);

                let desired_dir = if s.sensor_direction >= 0 {
                    Direction::CW
                } else {
                    Direction::CCW
                };
                if mot.sensor_direction != desired_dir {
                    mot.sensor_direction = desired_dir;
                    mot.PID_velocity.reset();
                    mot.P_angle.reset();
                    supervisors[i].reset_angle_tracking();
                }

                if let Ok(mode) = MotionControlType::try_from(s.controller_mode) {
                    mot.controller = mode;
                }

                {
                    let cfg = supervisors[i].config_mut();
                    #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
                    let is_2d_calib = (calib2d.is_star_scan_active()
                        || calib2d.is_perimeter_sweep_active())
                        && calib2d_rt
                            .pair
                            .map(|(ia, ib)| i == ia || i == ib)
                            .unwrap_or(false);
                    #[cfg(not(all(kinematics_2dof, feature = "calib-2d")))]
                    let is_2d_calib = false;
                    #[cfg(kinematics_2dof)]
                    let is_coupled_pair = coupling_mask != 0
                        && resolve_2dof_pair(coupling_mask, None)
                            .map(|(ia, ib)| i == ia || i == ib)
                            .unwrap_or(false);
                    #[cfg(not(kinematics_2dof))]
                    let is_coupled_pair = false;
                    barefoc_core::motor::dc::commissioning::apply_dc_safety_overrides(
                        cfg,
                        &s,
                        calibrators[i].is_discovering_limits(),
                        is_2d_calib,
                        is_coupled_pair,
                    );
                }

                if has_sensor {
                    if let Some(sensor) = mot.sensor() {
                        // Rate-limited fast recovery (every 32 ticks / ~32 ms on a 1 kHz
                        // loop, staggered by slot index) once consecutive read errors
                        // reach SENSOR_FAST_RECOVER_THRESHOLD (5), so a wedged shared I2C1
                        // bus clears before hitting SENSOR_ERR_DEBOUNCE = 50 ms.
                        // Keep `has_live_mag = false` so healthy sensors never get torn
                        // down on a cached/transient 0.0 mag sample.
                        let has_live_mag = false;
                        if barefoc_core::common::sensor_recovery::should_recover_sensor_slot(
                            sensor.consecutive_errors(),
                            mag_xyz[i][3],
                            has_live_mag,
                            loop_count,
                            i,
                        ) {
                            let _ = i2c1_bus.recover_bus();
                            barefoc_stm32::stm32h5::platform::record_i2c1_recover();
                            embassy_time::Timer::after(Duration::from_millis(2)).await;
                            // Rewrite cached TMAG configuration: a brownout
                            // POR resets device registers while the driver
                            // cache desyncs (reads then succeed with zero
                            // conversions until reconfigured).
                            #[cfg(has_sensor_dma)]
                            {
                                let slot = sensor_map.get(i).copied().unwrap_or(i as u8) as usize;
                                let (angle_plane, mag_range) = if slot < 4 {
                                    SHARED_CONTROL_TABLE.lock(|ct| {
                                        let t = ct.borrow();
                                        (t.sensor_angle_plane(slot), t.sensor_mag_range(slot))
                                    })
                                } else {
                                    (0, 0x03)
                                };
                                if let Some(sensor) = mot.sensor_mut() {
                                    let _ = embassy_time::with_timeout(
                                        embassy_time::Duration::from_millis(20),
                                        sensor.recover_async(
                                            last_sensor_cfg,
                                            angle_plane,
                                            mag_range,
                                        ),
                                    )
                                    .await;
                                }
                            }
                            #[cfg(not(has_sensor_dma))]
                            {
                                let slot = sensor_map.get(i).copied().unwrap_or(i as u8) as usize;
                                let mag_range = if slot < 4 {
                                    SHARED_CONTROL_TABLE
                                        .lock(|ct| ct.borrow().sensor_mag_range(slot))
                                } else {
                                    0x03
                                };
                                if let Some(sensor) = mot.sensor_mut() {
                                    let _ = sensor.recover();
                                    let _ = sensor.apply_sensor_config(last_sensor_cfg);
                                    let _ = sensor.set_mag_range(mag_range);
                                }
                            }
                        }
                    }
                }
                #[cfg(kinematics_2dof)]
                let coupled_pair = coupling_mask != 0
                    && resolve_2dof_pair(coupling_mask, None)
                        .map(|(ia, ib)| i == ia || i == ib)
                        .unwrap_or(false);
                #[cfg(not(kinematics_2dof))]
                let coupled_pair = false;
                // In coupled mode joint feedback comes from the assembly
                // mag-angle path; the per-motor CORDIC angle register
                // status (and motor 2's dummy sensor) must not disarm.
                let sensor_status = if coupled_pair {
                    SensorStatus::Ok
                } else {
                    mot.sensor()
                        .map(|sens| sens.status())
                        .unwrap_or(SensorStatus::Ok)
                };
                let active_probe_lim = if calibrators[i].is_discovering_limits() {
                    Some(calibrators[i].config.probe_limit)
                } else {
                    None
                };
                #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
                let active_probe_lim = if active_probe_lim.is_none()
                    && (calib2d.is_star_scan_active() || calib2d.is_perimeter_sweep_active())
                    && calib2d_rt
                        .pair
                        .map(|(ia, ib)| i == ia || i == ib)
                        .unwrap_or(false)
                {
                    Some(calib2d.config.probe_limit)
                } else {
                    active_probe_lim
                };
                let safety_out = step_supervisor(
                    &mut supervisors[i],
                    &SafetyInput {
                        dt_us: 1000,
                        enabled: mot.enabled != 0,
                        control_mode: mot.controller,
                        target: s.target,
                        angle: sensor_luts[i.min(3)].apply(mot.shaft_angle()) - s.zero_offset,
                        velocity: mot.shaft_velocity(),
                        applied_voltage: mot.voltage.q,
                        current_a: last_currents_a[i],
                        bus_voltage: last_bus_voltage,
                        temps: ThermalReadings {
                            mcu: last_mcu_temp,
                            ..ThermalReadings::unequipped()
                        },
                        sensor_status,
                        driver_fault: false,
                        comm_age_ms: 0,
                        stepper_error_rad: None,
                    },
                    DcSupervisorState {
                        current_limit: s.current_limit,
                        probe_limit: active_probe_lim,
                        has_current_sense: mot.torque_controller == TorqueControlType::dc_current,
                        calib_max_voltage_v: crate::bsp::CALIB_MAX_VOLTAGE_V,
                        calib_max_current_a: crate::bsp::CALIB_MAX_CURRENT_A,
                    },
                );
                mot.voltage_limit = safety_out.effective_voltage_limit;
                if let Some(drv) = mot.driver_mut() {
                    drv.params_mut().voltage_limit = safety_out.effective_voltage_limit;
                }
                mot.current_limit = safety_out.effective_current_limit;
                if let Some(pid_limit) = safety_out.current_pid_limit {
                    mot.PID_current_q.set_limit(pid_limit);
                }
                clamped_targets[i] = safety_out.clamped_target;
                safety_faults[i] = safety_out.fault_flags;

                if safety_out.disarm && mot.enabled != 0 {
                    mot.disable();
                    fault_disarmed[i] = true;
                    applied_disable_mode[i] = Some(DisableMode::Coast);
                    SHARED_DC.lock(|dc| {
                        dc.borrow_mut().motors[i].enabled = false;
                        dc.borrow_mut().motors[i].hardware_error_status = safety_out.fault_flags;
                    });
                }

                assembly.set_joint_target(i, joint_targets[i]);
                assembly.set_sensor_mapping(i, (sensor_map[i] as usize).min(N_SENSORS - 1));
            }

            let mut st_bits = 0u8;
            for i in 0..N_MOTORS {
                let (angle, vel) = if let Some(s) = motors[i].sensor_mut() {
                    let av = (s.get_angle(), s.get_velocity());
                    if i < 3 {
                        barefoc_stm32::stm32h5::platform::I2C1_DIAG_BYTES[i]
                            .store(s.consecutive_errors(), Ordering::Relaxed);
                        let code = match s.status() {
                            SensorStatus::Ok => 0u8,
                            SensorStatus::Disconnected => 1u8,
                            SensorStatus::CrcError => 2u8,
                            _ => 3u8,
                        };
                        st_bits |= (code & 0x03) << (i * 2);
                    }
                    av
                } else {
                    (0.0, 0.0)
                };
                if i == 2 || i + 1 == N_MOTORS {
                    barefoc_stm32::stm32h5::platform::I2C1_DIAG_BYTES[3]
                        .store(st_bits, Ordering::Relaxed);
                }
                if i < N_SENSORS {
                    assembly.set_sensor_state(i, angle, vel);
                }
                if coupling_mask != 0 || (loop_count % 10 == 0) {
                    if let Some(s) = motors[i].sensor() {
                        if let Some(xyz) = s.read_magnetic_xyz() {
                            mag_xyz[i] = xyz;
                            #[cfg(kinematics_2dof)]
                            let is_2dof_sensor = resolve_2dof_pair(coupling_mask, None)
                                .map(|(ia, ib)| {
                                    sensor_map[i] == sensor_map[ia]
                                        || sensor_map[i] == sensor_map[ib]
                                })
                                .unwrap_or(false);
                            #[cfg(not(kinematics_2dof))]
                            let is_2dof_sensor = i == 0;
                            if coupling_mask != 0
                                && is_2dof_sensor
                                && barefoc_core::common::sensor_recovery::should_accept_2dof_mag_sample(
                                    xyz[3],
                                    mag_xyz[i],
                                    xyz,
                                )
                            {
                                let mag = tmag_rs::MagneticField3D::new(xyz[0], xyz[1], xyz[2]);
                                if let Some(angles) = mag.plane_angles_guarded(
                                    tmag_rs::MagneticField3D::DEFAULT_MIN_MAGNITUDE_MT,
                                ) {
                                    #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
                                    let calib2d_busy = calib2d.is_perimeter_sweep_active()
                                        || calib2d.is_star_scan_active();
                                    #[cfg(not(all(kinematics_2dof, feature = "calib-2d")))]
                                    let calib2d_busy = false;
                                    #[cfg(kinematics_2dof)]
                                    let unwrapped = if !calib2d_busy && boundary_lut.fits_within_pi()
                                    {
                                        unwrap_2dof.update_anchored(angles, boundary_lut.center)
                                    } else {
                                        unwrap_2dof.update(angles)
                                    };
                                    #[cfg(not(kinematics_2dof))]
                                    let unwrapped = angles;
                                    let now_us = CLOCK.now_us();
                                    two_dof_tracker.update(unwrapped, now_us);
                                }
                            }
                        }
                    }
                }
            }

            #[cfg(kinematics_2dof)]
            if coupling_mask != 0 {
                if let Some((ia, ib)) = resolve_2dof_pair(coupling_mask, None) {
                    #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
                    let calib2d_active = calib2d.is_star_scan_active()
                        || calib2d.is_perimeter_sweep_active()
                        || calib2d.is_freedrive_active();
                    #[cfg(not(all(kinematics_2dof, feature = "calib-2d")))]
                    let calib2d_active = false;
                    if !calib2d_active {
                        let raw_target = [
                            joint_targets[0],
                            joint_targets.get(1).copied().unwrap_or(0.0),
                        ];
                        let clamped = if boundary_lut.enabled {
                            boundary_lut.clamp(raw_target)
                        } else {
                            raw_target
                        };
                        #[cfg(has_dc)]
                        if motor_states[ia].controller_mode == MotionControlType::torque as u8 {
                            assembly.joint_deadband = 0.04;
                            assembly.stiction_ff = 3.2;
                        } else {
                            assembly.joint_deadband = 0.0;
                            assembly.stiction_ff = 0.0;
                        }
                        assembly.set_joint_target(ia, clamped[0]);
                        assembly.set_joint_target(ib, clamped[1]);
                    }
                    assembly.set_2dof_joint_angles(
                        ia,
                        ib,
                        two_dof_tracker.angles,
                        two_dof_tracker.velocities,
                    );
                }
            }

            #[cfg(all(kinematics_2dof, feature = "calib-2d"))]
            let calib2d_handled = {
                let mut host = FocCalib2DHost {
                    has_cs: has_cs_arr,
                    boundary_lut: &mut boundary_lut,
                    assembly,
                };
                calib2d_rt.step_active(
                    &mut calib2d,
                    &mut unwrap_2dof,
                    &mut two_dof_tracker.angles,
                    &diff_tx,
                    motors,
                    &motor_states,
                    &sensor_luts,
                    &clamped_targets,
                    &last_currents_a,
                    cfg!(has_dc),
                    &CLOCK,
                    &mut host,
                )
            };
            #[cfg(not(all(kinematics_2dof, feature = "calib-2d")))]
            let calib2d_handled = false;
            if !calib2d_handled {
                let mut wrapped: [&mut DCMotorType; N_MOTORS] = motors.each_mut();
                let mut any_1dof_calib = false;
                for i in 0..N_MOTORS {
                    let mut limit_host = FocLimitCalibHost;
                    if barefoc_core::motor::dc::commissioning::step_1dof_limit_discovery(
                        i,
                        &mut calibrators[i],
                        &mut calib1d_saved_mode[i],
                        &mut wrapped[i],
                        motor_states[i].current_limit,
                        &CLOCK,
                        &mut limit_host,
                    ) {
                        if calibrators[i].is_discovering_limits() {
                            let p = calibrators[i].progress;
                            SHARED_DC.lock(|dc| {
                                dc.borrow_mut().calib_2d_progress = p;
                            });
                        }
                        any_1dof_calib = true;
                    }
                }
                if assembly.coupling_mask() == 0 || any_1dof_calib {
                    for i in 0..N_MOTORS {
                        if !calibrators[i].is_discovering_limits() {
                            let motor_target = if wrapped[i].controller == MotionControlType::angle
                            {
                                sensor_luts[i.min(3)]
                                    .inverse(clamped_targets[i] + motor_states[i].zero_offset)
                            } else {
                                clamped_targets[i]
                            };
                            MotorControl::move_motor(&mut *wrapped[i], motor_target, &CLOCK);
                        }
                    }
                } else {
                    let mut channels = crate::runners::motor_channel::dc_channel_views(wrapped);
                    assembly.step_motors(&mut channels, &CLOCK);
                }
            }

            #[cfg(not(kinematics_2dof))]
            {
                let mut wrapped: [&mut DCMotorType; N_MOTORS] = motors.each_mut();
                if assembly.coupling_mask() == 0 {
                    for i in 0..N_MOTORS {
                        let motor_target = if wrapped[i].controller == MotionControlType::angle {
                            sensor_luts[i.min(3)]
                                .inverse(clamped_targets[i] + motor_states[i].zero_offset)
                        } else {
                            clamped_targets[i]
                        };
                        MotorControl::move_motor(&mut *wrapped[i], motor_target, &CLOCK);
                    }
                } else {
                    let mut channels = crate::runners::motor_channel::dc_channel_views(wrapped);
                    assembly.step_motors(&mut channels, &CLOCK);
                }
            }

            let mut measured_currents = [0.0f32; N_MOTORS];
            let mut raw_angles = [0.0f32; N_MOTORS];
            let mut shaft_angles = [0.0f32; N_MOTORS];
            let mut shaft_vels = [0.0f32; N_MOTORS];
            let mut statuses = [0u8; N_MOTORS];

            for i in 0..N_MOTORS {
                let raw_ang = motors[i].shaft_angle();
                let shaft_ang = sensor_luts[i.min(3)].apply(raw_ang) - motor_states[i].zero_offset;
                let shaft_vel = motors[i].shaft_velocity();
                let raw_ma = motors[i]
                    .current_sense_mut()
                    .map(|cs| cs.get_current_magnitude() * 1000.0)
                    .unwrap_or(0.0);
                let cur_ma = lpf_currents[i].update(raw_ma, &CLOCK);
                let stat = motors[i].motor_status as u8;

                measured_currents[i] = cur_ma;
                raw_angles[i] = raw_ang;
                shaft_angles[i] = shaft_ang;
                shaft_vels[i] = shaft_vel;
                statuses[i] = stat;
            }
            #[cfg(any(bus_i3c, bus_i2c))]
            comms::publish_raw_angles(&raw_angles);

            let raw_vsens = vsens_pin.read() as f32;
            let bus_voltage = (raw_vsens * 3.3 / 4095.0) * crate::bsp::VBUS_DIVIDER_SCALE;
            let mcu_temp = read_internal_temperature();
            last_bus_voltage = bus_voltage;
            if bus_voltage >= 3.0 {
                for m in motors.iter_mut() {
                    if let Some(drv) = m.driver_mut() {
                        drv.params_mut().voltage_power_supply = bus_voltage;
                    }
                }
            }
            last_mcu_temp = mcu_temp;
            for i in 0..N_MOTORS {
                last_currents_a[i] = measured_currents[i] / 1000.0;
            }
            let max_current_a = measured_currents.iter().cloned().fold(0.0f32, f32::max) / 1000.0;

            // Raw HIL telemetry for this tick (automated-hil-test-harness):
            // timestamp/loop-time from the Embassy clock, raw angle from
            // the sensor read path latch (pre-offset/pre-direction, 0.0
            // with no sensor), phase currents from motor 0's current
            // sense. FishyServo's DRV8411A IPROPI mirror is single-phase:
            // `CurrentMirrorSense::get_phase_currents` reports the sensed
            // phase in `a` (signed) and 0.0 in `b`/`c` — best-available,
            // documented degraded. No current-sense backend -> NaN triple.
            let hil = barefoc_core::common::diagnostics::RawHilTelemetry::pack(
                loop_start_us,
                CLOCK.now_us(),
                motors[0].sensor().map(|s| s.raw_sensor_angle()).unwrap_or(0.0),
                match motors[0].current_sense_mut() {
                    Some(cs) if cs.has_current_sense() => {
                        let p = cs.get_phase_currents();
                        Some((p.a, p.b, p.c))
                    }
                    _ => None,
                },
            );

            SHARED_CONTROL_TABLE.lock(|ct| {
                let mut table = ct.borrow_mut();

                let (dc_motors, dc_coupling, dc_selected) = SHARED_DC.lock(|dc| {
                    let s = dc.borrow();
                    (s.motors, s.coupling_mask, s.selected_motor as usize)
                });

                let sel = if dc_selected < N_MOTORS {
                    dc_selected
                } else {
                    0
                };
                table.set_coupling_mask(clamp_coupling_mask(dc_coupling));
                last_table_coupling = table.coupling_mask();
                barefoc_core::kinematics::SharedServoState::sync_to_control_table(
                    &dc_motors,
                    sel,
                    &mut table,
                );

                match barefoc_core::motor::dc::commissioning::evaluate_pwm_freq_change(
                    table.pwm_frequency_hz(),
                    active_pwm_freq_hz,
                    motors.iter().any(|m| m.enabled != 0),
                ) {
                    barefoc_core::motor::dc::commissioning::PwmFreqDecision::Unchanged => {}
                    barefoc_core::motor::dc::commissioning::PwmFreqDecision::RejectArmed(cur) => {
                        table.write_u32(barefoc_core::control_table::REG_PWM_FREQUENCY_HZ, cur);
                    }
                    barefoc_core::motor::dc::commissioning::PwmFreqDecision::Apply(freq) => {
                        active_pwm_freq_hz = freq;
                        crate::bsp::embassy_bsp::set_dc_pwm_frequency_hz!(active_pwm_freq_hz);
                        for m in motors.iter_mut() {
                            if let Some(drv) = m.driver_mut() {
                                drv.params_mut().pwm_frequency = active_pwm_freq_hz;
                            }
                        }
                    }
                }

                table.evaluate_errors(max_current_a, bus_voltage, mcu_temp);
                table.enforce_limits();

                table.write_f32(REG_PRESENT_BUS_VOLTAGE, bus_voltage);
                // `REG_PRESENT_TEMPERATURE` (`0x142`) is a `u16` register; writing an
                // `f32` spills 2 bytes into `REG_PRESENT_POSITION` (`0x144`).
                table.write_u16(
                    REG_PRESENT_TEMPERATURE,
                    mcu_temp.clamp(0.0, u16::MAX as f32) as u16,
                );
                table.write_f32(REG_PRESENT_CURRENT, max_current_a);
                table.write_f32(REG_PRESENT_POSITION, shaft_angles[0]);
                table.write_f32(REG_PRESENT_VELOCITY, shaft_vels[0]);
                // HIL raw telemetry (read-only diagnostics; does not
                // alter PresentPosition or any config register).
                table.set_raw_telemetry(
                    hil.sample_ts_us,
                    hil.sample_loop_us,
                    hil.raw_sensor_angle,
                    hil.phase_current_a,
                    hil.phase_current_b,
                    hil.phase_current_c,
                );

        #[cfg(not(has_sensor_dma))]
                {
                    let scan_req = crate::runners::board::SCAN_SENSORS_REQUESTED
                        .swap(false, Ordering::Relaxed)
                        || table.check_and_clear_scan_sensors_request();
                    let shared_i2c: &'static RefCell<I2c<'static, Blocking, Master>> =
                        unsafe { &*(*core::ptr::addr_of!(SENSOR_I2C_BUS)).as_ptr() };
                    let mut shared_dev = crate::hal::SharedI2cDevice::new(shared_i2c);
                    if let Some((found, count)) =
                        barefoc_core::sensors::discovery::dispatch_on_demand_scan(
                            &mut shared_dev,
                            motors.iter().any(|m| m.enabled != 0),
                            scan_req,
                            table.sensor_bus_freq_hz(),
                            |freq| {
                                let _ = i2c1_bus.set_bus_frequency_hz(freq);
                            },
                            |i2c, addr| {
                                crate::runners::sensor::probe_i2c_sensor_with_health(i2c, addr)
                            },
                        )
                    {
                        table.set_scan_results(&found[..count]);
                        crate::runners::board::SCAN_RESULTS_DIRTY.store(true, Ordering::Release);
                        rprintln!("Scan: {}", count);
                    }
                }

        #[cfg(all(not(has_sensor_dma), feature = "i2c-proxy"))]
                if crate::runners::board::SENSOR_PROXY_REQUESTED.swap(false, Ordering::AcqRel) {
                    let any_armed = motors.iter().any(|m| m.enabled != 0);
                    let req = SHARED_DC.lock(|dc| dc.borrow().sensor_proxy);
                    let shared_i2c: &'static RefCell<I2c<'static, Blocking, Master>> =
                        unsafe { &*(*core::ptr::addr_of!(SENSOR_I2C_BUS)).as_ptr() };
                    let mut shared_dev = crate::hal::SharedI2cDevice::new(shared_i2c);
                    let (status, rx_data) =
                        barefoc_core::execute_sensor_proxy(&mut shared_dev, &req, any_armed);
                    SHARED_DC.lock(|dc| {
                        let mut s = dc.borrow_mut();
                        s.sensor_proxy.cmd = barefoc_core::SENSOR_PROXY_CMD_NONE;
                        s.sensor_proxy.data = rx_data;
                        s.sensor_proxy_status = status;
                    });
                    crate::runners::board::SENSOR_PROXY_RESULT_DIRTY.store(true, Ordering::Release);
                }

        #[cfg(all(has_sensor_dma, feature = "i2c-proxy"))]
                if crate::runners::board::SENSOR_PROXY_REQUESTED.swap(false, Ordering::AcqRel) {
                    let status = barefoc_core::sensors::discovery::resolve_sensor_proxy_dma_status(
                        motors.iter().any(|m| m.enabled != 0),
                    );
                    SHARED_DC.lock(|dc| {
                        let mut s = dc.borrow_mut();
                        s.sensor_proxy.cmd = barefoc_core::SENSOR_PROXY_CMD_NONE;
                        s.sensor_proxy_status = status;
                    });
                    crate::runners::board::SENSOR_PROXY_RESULT_DIRTY.store(true, Ordering::Release);
                }

                // Transactional apply at this safe tick boundary: if the
                // host staged a profile (burst writes) and requested
                // CMD_APPLY_CONFIG, validate the whole table and bump
                // REG_CONFIG_GENERATION exactly once on commit. Runs
                // before the save-config handling below so a save in the
                // same tick persists the validated generation.
                let _ = table.poll_apply_config();

                let save_req = SAVE_CONFIG_REQUESTED.swap(false, Ordering::Relaxed);
                if save_req || table.read_u8(REG_SAVE_CONFIG_CMD) == CMD_SAVE_CONFIG {
                    table.write_u8(REG_SAVE_CONFIG_CMD, 0);
                    let mut kin_snap = SHARED_DC.lock(|dc| {
                        let s = dc.borrow();
                        let mut k = s.kin;
                        for i in 0..N_MOTORS.min(4) {
                            k.sensor_map[i] = s.sensor_map[i];
                        }
                        k
                    });
                    kin_snap.coupling_mask = assembly.coupling_mask();
                    table.set_node_id(ACTIVE_NODE_ID.load(Ordering::Relaxed));
                    GLOBAL_STORAGE.lock(|gs| {
                        if let Some(ref mut st) = *gs.borrow_mut() {
                            #[cfg(feature = "sensor-lut")]
                            let _ = st.save_config_v2_with_luts(
                                &table,
                                &KinematicsFlashConfig::from_config(kin_snap),
                                &sensor_luts,
                            );
                            #[cfg(not(feature = "sensor-lut"))]
                            let _ = st.save_config_v2(
                                &table,
                                &KinematicsFlashConfig::from_config(kin_snap),
                            );
                        }
                    });
                    rprintln!("Saved v2");
                }

                if table.read_u8(REG_REBOOT_CMD) == CMD_REBOOT_BOOTLOADER {
                    table.write_u8(REG_REBOOT_CMD, 0);
                    for m in motors.iter_mut() {
                        m.disable();
                    }
                    let active_node_id = table.node_id();
                    crate::hal::watchdog_clear_boot_guard();
                    // Transport-agnostic helper entry (mailbox written by
                    // the handoff with the protocol bus encoding).
                    let mut helper = crate::hal::bareboot_helper();
                    #[cfg(bus_i3c)]
                    let bus_type = bareboot_helper::BUS_TYPE_I3C;
                    #[cfg(bus_i2c)]
                    let bus_type = bareboot_helper::BUS_TYPE_I2C;
                    #[cfg(not(any(bus_i2c, bus_i3c)))]
                    let bus_type = 0;
                    helper.set_active_bus(bus_type, active_node_id);
                    helper.enter(&mut barefoc_stm32::stm32h5::Stm32H5Bootloader::new());
                }
            });

            // Publish the hot sample lock-free: interrupt-context readers never
            // take SHARED_DC's critical section for this data.
            for i in 0..N_MOTORS {
                crate::runners::board::HOT_STATE.publish(
                    i,
                    crate::runners::board::HotSnapshot {
                        goal_position: motor_states[i].target,
                        present_position: shaft_angles[i],
                        present_velocity: shaft_vels[i],
                        present_current: measured_currents[i],
                        torque_enable: motors[i].enabled != 0,
                    },
                );
            }

            let existing_err =
                SHARED_CONTROL_TABLE.lock(|ct| ct.borrow().hardware_error_status());
            let agg = barefoc_core::safety::aggregate_hardware_faults(existing_err, &safety_faults);
            let board_global_err = agg.board_global;
            let ct_err = agg.control_table;
            SHARED_CONTROL_TABLE.lock(|ct| {
                ct.borrow_mut().set_hardware_error_status(ct_err);
            });
            SHARED_DC.lock(|dc| {
                let mut dc = dc.borrow_mut();
                for i in 0..N_MOTORS {
                    dc.motors[i].current_angle = shaft_angles[i];
                    dc.motors[i].current_velocity = shaft_vels[i];
                    dc.motors[i].current_ma = measured_currents[i];
                    dc.motors[i].status = statuses[i];
                    dc.motors[i].sensor_fault_status = statuses[i];
                    dc.motors[i].sensor_fault_cause = supervisors[i].last_sensor_fault_cause();
                    dc.motors[i].bus_voltage = bus_voltage;
                    dc.motors[i].temperature_c = mcu_temp;
                    dc.motors[i].hardware_error_status = board_global_err | safety_faults[i];
                    dc.motors[i].mag_x = mag_xyz[i][0];
                    dc.motors[i].mag_y = mag_xyz[i][1];
                    dc.motors[i].mag_z = mag_xyz[i][2];
                    dc.motors[i].mag_norm = mag_xyz[i][3];
                    if coupling_mask != 0 && i < 2 {
                        dc.joint_angles[i] = two_dof_tracker.angles[i];
                        dc.joint_velocities[i] = two_dof_tracker.velocities[i];
                    } else {
                        dc.joint_angles[i] = assembly.joint_angle(i);
                        dc.joint_velocities[i] = assembly.joint_velocity(i);
                    }
                }
            });

            #[cfg(feature = "commander")]
            if loop_count % 10 == 0 {
                let count = down.read(&mut rtt_buf);
                for &b in &rtt_buf[..count] {
                    rtt_line.feed_byte(b, |cmd_str| {
                        handle_unified_command(cmd_str, commander, assembly);
                    });
                }

                if let Some(ref mut _u) = uart {
                    while let Some(b) = barefoc_stm32::stm32h5::platform::usart1_try_read_byte() {
                        rtt_line.feed_byte(b, |cmd_str| {
                            handle_unified_command(cmd_str, commander, assembly);
                        });
                    }
                }
            }

            let now_ms = Instant::now().as_millis() as u32;
            let any_enabled = motors.iter().any(|m| m.enabled != 0);
            let led_status = barefoc_core::common::diagnostics::evaluate_comm_led_status(
                HOST_BUS_SEEN.load(Ordering::Relaxed),
                HOST_BUS_LAST_MS.load(Ordering::Relaxed),
                now_ms,
                1500,
                TMAG_DETECTED.load(Ordering::Relaxed),
                ct_err,
                any_enabled,
            );
            indicators.update_comm_heartbeat(now_ms, led_status.connected);
            indicators.update_warning(now_ms, led_status.has_warning);
            let has_warning = led_status.has_warning;
            let log_interval = led_status.log_interval;
            if loop_count % log_interval == 0 {
                if let Some(ref mut uled) = indicators.universal {
                    if has_warning {
                        uled.toggle();
                    } else {
                        uled.set_off();
                    }
                }

                let _sel = SHARED_DC
                    .lock(|s| s.borrow().selected_motor as usize)
                    .min(N_MOTORS - 1);
                rprintln!(
                    "M{} en={} ang={}mrad I={}mA",
                    sel,
                    motors[sel].enabled,
                    (shaft_angles[sel] * 1000.0) as i32,
                    measured_currents[sel] as i32,
                );
            }
        }
    }

    /// Async EXTI fault watcher: on the active fault edge it publishes the
    /// driver-fault flag and clears every motor's enable request, so the
    /// control loop disarms PWM on its next pass instead of polling the pin.
    #[cfg(all(has_fault_pin, any(mcu_stm32h503cb, mcu_stm32g431cb)))]
    #[embassy_executor::task]
    async fn fault_exti_task(
        mut input: embassy_stm32::exti::ExtiInput<'static, embassy_stm32::mode::Async>,
    ) {
        use core::sync::atomic::Ordering;

        loop {
            if crate::bsp::embassy_bsp::FAULT_PIN_ACTIVE_LOW {
                input.wait_for_falling_edge().await;
            } else {
                input.wait_for_rising_edge().await;
            }
            crate::runners::board::FAULT_LATCHED.store(true, Ordering::Release);
            SHARED_CONTROL_TABLE.lock(|ct| {
                let mut t = ct.borrow_mut();
                let cur = t.hardware_error_status();
                t.set_hardware_error_status(cur | error_flags::DRIVER_FAULT);
            });
            SHARED_DC.lock(|dc| {
                let mut d = dc.borrow_mut();
                for m in d.motors.iter_mut() {
                    m.enabled = false;
                }
            });
        }
    }

    /// Compile-only probe: joins acquisitions on two independent DMA buses.
    ///
    /// Exercised by the two-bus test fixture (`has_two_sensor_buses`); the
    /// production single-bus boards never compile it. Kept as a real function
    /// over the concrete async sensor/bus types so `cargo check` type-checks
    /// the `embassy_futures::join` path.
    #[cfg(all(has_two_sensor_buses, has_sensor_dma))]
    #[allow(dead_code)]
    async fn joined_two_bus_probe(
        a: &mut MotorSensorType,
        bus_a: &mut Stm32I2cBusControl,
        b: &mut MotorSensorType,
        bus_b: &mut Stm32I2cBusControl,
    ) {
        let mut err_a = 0u8;
        let mut err_b = 0u8;
        let _ = embassy_futures::join::join(
            crate::runners::sensor::read_sensor_async(
                a,
                bus_a,
                &CLOCK,
                crate::runners::sensor::SENSOR_READ_TIMEOUT_US,
                &mut err_a,
            ),
            crate::runners::sensor::read_sensor_async(
                b,
                bus_b,
                &CLOCK,
                crate::runners::sensor::SENSOR_READ_TIMEOUT_US,
                &mut err_b,
            ),
        )
        .await;
    }

    pub async fn run_dc_only(_spawner: Spawner) {
        unsafe { cortex_m::interrupt::enable() };
        // RTT terminal init is compiled out unless barefoc.cfg declares
        // `protocol: rtt` (comm_rtt); see crate::log.
        let rtt_down = crate::log::init_dc();

        rprintln!("{} DC {}m", crate::bsp::BOARD_NAME, N_MOTORS);

        let mut config = embassy_stm32::Config::default();
        config.rcc.hsi = Some(embassy_stm32::rcc::HSIPrescaler::Div1);
        config.rcc.sys = embassy_stm32::rcc::Sysclk::Hsi;
        config.rcc.voltage_scale = embassy_stm32::rcc::VoltageScale::Scale3;
        let mut p = embassy_stm32::init(config);
        crate::bsp::embassy_bsp::apply_initial_pins!(p);
        let boot_start = Instant::now();

        barefoc_stm32::stm32h5::platform::enable_dbgmcu_debug_freeze();

        let uart: Option<Uart<'static, Blocking>> = None;

        let mailbox = read_soft_reset_mailbox();
        let (dynamic_node_id, mailbox_valid) = match mailbox {
            Some(mb) => (mb.dynamic_node_id, true),
            None => (0, false),
        };

        let (active_node_id, initial_motors, boot_luts) =
            load_boot_config(p.FLASH, dynamic_node_id, mailbox_valid);
        #[cfg(all(any(bus_i3c, bus_i2c), feature = "sensor-lut"))]
        comms::set_boot_sensor_luts(boot_luts);

        #[cfg(bus_i3c)]
        {
            use embassy_stm32::interrupt::{self, InterruptExt, Priority};
            let _comm = crate::bsp::embassy_bsp::take_comm_peripherals!(p);
            let target_node_id = if mailbox_valid && barefoc_core::is_valid_node_id(active_node_id) {
                active_node_id
            } else {
                // Cold/brownout boot without a mailbox dynamic address: start with DAVAL=0
                // so ENTDAA assigns our address cleanly without colliding on the shared bus.
                0
            };
            crate::hal::bootloader_set_active_bus(1, target_node_id);
            comms::init_i3c_target(target_node_id, initial_motors);
            unsafe {
                (&*(&raw const comms::TARGET_STORE).cast::<comms::TargetType>()).unmask_irqs();
                interrupt::I3C2_EV.set_priority(Priority::P1);
                interrupt::I3C2_EV.enable();
                interrupt::I3C2_ER.set_priority(Priority::P1);
                interrupt::I3C2_ER.enable();
            }
            interrupt::TIM6.set_priority(Priority::P2);
            let i2c_spawner = comms::I2C_TARGET_EXECUTOR.start(interrupt::TIM6);
            i2c_spawner
                .spawn(comms::i3c_target_task().expect("Failed to create i3c target task token"));
        }
        #[cfg(bus_i2c)]
        {
            use embassy_stm32::interrupt::{self, InterruptExt, Priority};

            let comm = crate::bsp::embassy_bsp::take_comm_peripherals!(p);
            let mut host_cfg = I2cConfig::default();
            host_cfg.frequency = Hertz(crate::bsp::COMM_BITRATE.max(100_000));
            let host_i2c = I2c::new_blocking(comm.bus, comm.tx_scl, comm.rx_sda, host_cfg);

            // Static I2C mode: bind directly to the active node id. On a cold boot
            // or brownout there is no mailbox, but `active_node_id` was already
            // resolved from NVM FlashStorage (Tier 2) / UID fallback (Tier 3), so
            // the target ACKs at its provisioned address without ENTDAA/DAVAL=0.
            // bareboot_protocol::SoftResetMailbox::BUS_TYPE_I2C == 0.
            crate::hal::bootloader_set_active_bus(0, active_node_id);
            comms::init_i2c_target(active_node_id, host_i2c, initial_motors);
            unsafe {
                // Demote all other IRQs from reset default 0x00 to P2 (0x20)
                // so I2C2_EV/I2C2_ER at P0 (0x00) and TIM7 at P1 (0x10)
                // preempt every peripheral/motor ISR promptly.
                barefoc_stm32::stm32h5::platform::demote_default_irq_priorities(0x20);
                // Highest priority: I2C byte capture / 0xF0 strobe must preempt
                // the motor task and its critical sections' surroundings so RX
                // bytes are captured promptly (no-stretch slave cannot hold SCL
                // while waiting for a starved task).
                interrupt::I2C2_EV.set_priority(Priority::P0);
                interrupt::I2C2_EV.enable();
                interrupt::I2C2_ER.set_priority(Priority::P0);
                interrupt::I2C2_ER.enable();
                interrupt::TIM7.set_priority(Priority::P1);
                interrupt::TIM7.enable();
            }

            // Interrupt-executor context keeps the 0xF0 strobe deterministic even
            // when the 1 kHz motor task is busy (handsfree-app-updates section 6).
            interrupt::TIM6.set_priority(Priority::P3);
            let target_executor = comms::I2C_TARGET_EXECUTOR.start(interrupt::TIM6);
            target_executor
                .spawn(comms::i2c_target_task().unwrap());
        }
        #[cfg(bus_uart_multibus)]
        {
            crate::hal::bootloader_set_active_bus(
                bareboot_helper::BUS_TYPE_UART_MULTIBUS,
                active_node_id,
            );
            crate::runners::comms::init_uart_multibus_target(active_node_id, initial_motors);
            _spawner.spawn(
                crate::runners::comms::uart_multibus_task()
                    .expect("Failed to create uart-multibus target task token"),
            );
        }
        #[cfg(not(any(bus_i3c, bus_i2c)))]
        let _ = active_node_id;

        Timer::after_millis(1).await;

        let leds = crate::bsp::embassy_bsp::take_status_led_peripherals!(p);
        let gd = crate::bsp::embassy_bsp::take_dc_motor_driver_peripherals!(p);
        let vbus_adc = crate::bsp::embassy_bsp::take_vbus_adc_peripherals!(p);
        let sbus = crate::bsp::embassy_bsp::take_sensor_bus_peripherals!(p);

        #[cfg(all(has_fault_pin, any(mcu_stm32h503cb, mcu_stm32g431cb)))]
        {
            let fp = crate::bsp::embassy_bsp::take_fault_pin_peripherals!(p);
            let pull = if crate::bsp::embassy_bsp::FAULT_PIN_ACTIVE_LOW {
                embassy_stm32::gpio::Pull::Up
            } else {
                embassy_stm32::gpio::Pull::Down
            };
            let input = embassy_stm32::exti::ExtiInput::new(
                fp.pin,
                fp.exti,
                pull,
                crate::bsp::embassy_bsp::FaultIrqs,
            );
            _spawner
                .spawn(fault_exti_task(input).expect("Failed to create fault EXTI task token"));
        }

        let (motors_ref, i2c1_bus, has_sensor, vsens_pin) =
            init_board_and_motors(gd, vbus_adc, sbus, &initial_motors, &boot_luts, boot_start)
                .await;
        rprintln!("System running.");
        motor_task(
            motors_ref, i2c1_bus, leds, has_sensor, rtt_down, uart, vsens_pin, boot_luts,
        )
        .await;
    }
    };
}
