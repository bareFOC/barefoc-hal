//! Unified `TIM1`-synchronized `ADC1` acquisition for Option A (`BemfTerminal`)
//! and Option B1/B2 (`LowSideFoc` `V0`-valley current + `V7`-peak `Vbus` sampling).
//!
//! The `LowSideFoc` profile splits `ADC1` across both `TIM1` trigger outputs so the
//! current loop and the terminal-voltage path never contend for the same trigger instant:
//!
//! * `TIM1_TRGO` (update event, `V0` valley) -> injected group `JSQR`
//!   (`CS_A`, `CS_B`, `CS_C` + rotating `PH_x`).
//! * `TIM1_TRGO2` (`OC4REF`, `V7`/`CC4` peak) -> regular group `SQR1`
//!   (`COMMON`, `PH_A`, `PH_B`, `PH_C`).
//!
//! On STM32H5 the regular group would normally be streamed by `GPDMA`. The
//! `stm32-metapac` revision in this workspace does not expose the H5 `DMAMUX`
//! request router, and hard-coded peripheral addresses are forbidden in HAL code,
//! so the regular frame is captured with a software-sequenced single-slot rotation:
//! one conversion per `TRGO2` edge, reassembling `[COMMON, PH_A, PH_B, PH_C]` over
//! four PWM periods. DMA streaming is therefore a commissioning-time optimisation
//! and is not required for correct live `V_bus` reconstruction.
//!
//! Runs zero-allocation `f32` Clarke reconstruction and modulation-index clamping
//! for `STM32G4` (Microspora) and `STM32H5` (Miniata).

use core::cell::Cell;

use barefoc_core::motor::FloatingPhase;
use barefoc_core::traits::adc::{LowSideFocSampleData, LowSideFocSampler};
use embassy_stm32::pac;

/// Number of slots in the `TIM1_TRGO2` regular-group frame.
pub const REGULAR_SLOTS: usize = 4;

/// `ADC1` injected external trigger `JEXTSEL` value for `TIM1_TRGO` (RM0490).
const JEXTSEL_TIM1_TRGO: u8 = 0;

/// `ADC1` regular external trigger `EXTSEL` value for `TIM1_TRGO2` (RM0490).
const EXTSEL_TIM1_TRGO2: u8 = 10;

/// 12-bit ADC full-scale count.
const ADC_FULL_SCALE: f32 = 4095.0;

/// Trigger/acquisition profile for the unified `TIM1` -> `ADC1` pipeline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleProfile {
    /// Option A: `COMMON` + floating `PH_x` sampled inside the PWM on-time window.
    BemfTerminal,
    /// Option B1/B2: `CS_A/B/C` + `Vbus` (or `PH_x`) sampled strictly at the `TIM1` `V0` valley.
    LowSideFoc,
}

/// Configuration for [`Stm32LowSideFocAdc`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LowSideFocConfig {
    /// `ADC1` channel indices for `[CS_A, CS_B, CS_C]`.
    pub csa_channels: [u8; 3],
    /// `ADC1` channel index for the virtual-neutral `COMMON` node (Microspora uses `PB11` `Vbus`).
    pub vbus_or_phx_channel: u8,
    /// `ADC1` channel indices for the `PH_A`, `PH_B`, `PH_C` terminal-voltage dividers.
    pub ph_channels: [u8; 3],
    /// Current-sense amplifier sensitivity in V/A (e.g., `0.15` or `0.25`).
    pub csa_gain_v_per_a: f32,
    /// ADC reference voltage in Volts (typically `3.3`).
    pub vref_v: f32,
    /// Voltage divider scale for `COMMON`, `Vbus`, or `PH_x`.
    pub vbus_scale: f32,
    /// Maximum modulation index (`0.85..=0.92`) during HFI to preserve the `V0` CSA window.
    pub max_modulation_index: f32,
    /// Zero-current raw ADC offsets `[off_a, off_b, off_c]`.
    pub zero_offsets: [f32; 3],
    /// Low-side FET `R_DS(on),LS` at the reference junction temperature in Ohms.
    pub r_ds_on_ls_ohm: f32,
    /// `R_DS(on)` temperature coefficient in `1/C` (silicon typical `0.0039`).
    pub r_ds_on_tempco_per_c: f32,
    /// Junction temperature in Celsius used for live `R_DS(on)` scaling.
    pub junction_temp_c: f32,
    /// Trigger the regular (`COMMON`/`PH_A/B/C`) group on `TIM1_TRGO2 = CompareOc4`
    /// (strict V7) instead of `Update`. Default `false` preserves the legacy path.
    pub regular_trigger_v7: bool,
    /// Trigger the regular group on `TIM1_TRGO2 = CompareOc5` with `CCR5 = ARR/2`
    /// (mid-ramp-up instant, inside the active vector). This is the sampling
    /// instant at which a tri-stated phase actually floats at its BEMF; the
    /// `Update` (valley) and V7 (peak) instants short all phases to a rail and
    /// carry no BEMF information. Takes precedence over `regular_trigger_v7`.
    pub regular_trigger_oc5_mid: bool,
    /// Coherent BEMF pair mode: the regular group alternates single
    /// conversions `[COMMON, PH_aimed]` on TRGO2 (OC5 mid-ramp, PWM_ON
    /// center) triggers, aimed per sector by `set_injected_phx`.
    /// `poll_sample` then reports `common_v` = pair COMMON and
    /// `ph_v[aim]` = pair PH (other ph slots zero), so
    /// `ph_v[aim] - common_v` is a near-same-instant differential
    /// (one PWM period apart) with no V0 clipping.
    /// Bench-verified need 2026-12-09: injected @TRGO clips negative
    /// half-waves at ADC 0 (TRGO lands in the V0 valley); a 2-conversion
    /// sequence loses SQ1 to DR overwrite, hence alternating singles.
    pub regular_bemf_pair: bool,
}

impl Default for LowSideFocConfig {
    fn default() -> Self {
        Self {
            csa_channels: [4, 5, 6],
            vbus_or_phx_channel: 0,
            ph_channels: [1, 14, 15],
            csa_gain_v_per_a: 0.25,
            vref_v: 3.3,
            vbus_scale: 11.0,
            max_modulation_index: 0.90,
            zero_offsets: [2048.0, 2048.0, 2048.0],
            r_ds_on_ls_ohm: 0.021,
            r_ds_on_tempco_per_c: 0.0039,
            junction_temp_c: 25.0,
            regular_trigger_v7: false,
            regular_trigger_oc5_mid: false,
            regular_bemf_pair: false,
        }
    }
}

/// Reconstructed `V0`-valley current and bus-voltage sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LowSideFocSample {
    /// Phase currents `(i_a, i_b, i_c)` in Amps.
    pub i_abc: (f32, f32, f32),
    /// Stationary-frame Clarke currents `(i_alpha, i_beta)` in Amps.
    pub i_ab: (f32, f32),
    /// Measured or inferred bus voltage $V_{bus}$ in Volts.
    pub v_bus: f32,
    /// Current in the rotating floating phase (Amps), for CSA-gated demag arming.
    pub i_float_a: f32,
    /// Scaled virtual-neutral `COMMON` voltage $V_{cm}$ in Volts (BEMF reference).
    pub common_v: f32,
    /// Scaled phase terminal voltages $[V_a, V_b, V_c]$ in Volts (BEMF source).
    pub ph_v: [f32; 3],
    /// Scaled floating-phase terminal voltage in Volts (the phase just de-energized).
    pub ph_float_v: f32,
}

/// Non-blocking `TIM1` dual-trigger `ADC1` sampler for Option A and Option B1/B2.
pub struct Stm32LowSideFocAdc {
    config: LowSideFocConfig,
    profile: SampleProfile,
    /// Rotating floating-phase index (`0..3`) appended to the injected `JSQR` sequence.
    injected_phx: Cell<u8>,
    /// Rotating regular-group slot (`0..REGULAR_SLOTS`) driven by `TIM1_TRGO2`.
    regular_slot: Cell<u8>,
    /// Latest `TIM1_TRGO2` raw frame `[COMMON, PH_A, PH_B, PH_C]`.
    regular_raw: Cell<[u16; 4]>,
    /// `true` once all [`REGULAR_SLOTS`] slots were captured since the last reset.
    regular_valid: Cell<bool>,
    /// Pair-mode aimed phase index for the odd regular slot (set via
    /// `set_injected_phx`; independent of the auto-advancing injected aim).
    pair_ph_idx: Cell<u8>,
    /// Last aim actually programmed into SQR1 (255 = none programmed yet).
    pair_prog_idx: Cell<u8>,
    /// Pair capture stage: 0 = awaiting SQ1 (COMMON) EOC, 1 = awaiting
    /// SQ2 (PH) EOS. Long sampling times (47.5 cyc) widen the window.
    pair_stage: Cell<u8>,
}

impl Stm32LowSideFocAdc {
    /// Creates a new [`Stm32LowSideFocAdc`] instance.
    pub const fn new(config: LowSideFocConfig, profile: SampleProfile) -> Self {
        Self {
            config,
            profile,
            injected_phx: Cell::new(0),
            regular_slot: Cell::new(0),
            regular_raw: Cell::new([0; 4]),
            regular_valid: Cell::new(false),
            pair_ph_idx: Cell::new(0),
            pair_prog_idx: Cell::new(255),
            pair_stage: Cell::new(0),
        }
    }

    /// Returns the active [`SampleProfile`].
    #[inline]
    pub const fn profile(&self) -> SampleProfile {
        self.profile
    }

    /// Aim the injected-group PHX slot (JSQ3) at a specific phase for the
    /// next frame (takes effect on the following `poll_sample` read, which
    /// returns that phase's terminal voltage in `ph_float_v`). Used by BEMF
    /// commutation loops to sample the truly-floating phase coherently at
    /// the TRGO instant instead of the free-rotating slot.
    #[inline]
    pub fn set_injected_phx(&self, idx: u8) {
        self.injected_phx.set(idx % 3);
        if self.config.regular_bemf_pair {
            self.pair_ph_idx.set(idx % 3);
            self.program_regular_pair();
        }
    }

    /// Programs the regular group for coherent pair sampling:
    /// SQ1 = COMMON, SQ2 = aimed floating phase (see `regular_bemf_pair`).
    /// No-ops when the aim is unchanged: rewriting SQR1 every poll
    /// iteration aborts in-flight sequences (bench 2026-12-09: SQ2 read
    /// ~0 counts because the sequence never completed).
    fn program_regular_pair(&self) {
        let aim = self.pair_ph_idx.get() % 3;
        if self.pair_prog_idx.get() == aim {
            return;
        }
        self.pair_prog_idx.set(aim);
        pac::ADC1.sqr1().write(|w| {
            w.set_l(1);
            w.set_sq(0, self.config.vbus_or_phx_channel);
            w.set_sq(1, self.config.ph_channels[aim as usize]);
        });
    }

    /// Returns the phase whose terminal voltage is sampled by the injected group.
    #[inline]
    pub fn floating_phase(&self) -> FloatingPhase {
        match self.injected_phx.get() % 3 {
            0 => FloatingPhase::PhaseA,
            1 => FloatingPhase::PhaseB,
            _ => FloatingPhase::PhaseC,
        }
    }

    /// Returns the live low-side `R_DS(on),LS` at [`LowSideFocConfig::junction_temp_c`] (Ohms).
    ///
    /// Linear silicon model `R(T) = R25 * (1 + tempco * (T - 25 C))`, clamped to a
    /// physically plausible range so a disconnected temperature sensor cannot make
    /// the current-loop feedforward diverge.
    #[inline]
    pub fn live_r_ds_on_ls_ohm(&self) -> f32 {
        let r25 = self.config.r_ds_on_ls_ohm.max(0.0);
        let dtemp = self.config.junction_temp_c - 25.0;
        (r25 * (1.0 + self.config.r_ds_on_tempco_per_c * dtemp)).clamp(0.0, 2.0)
    }

    /// Updates the junction temperature used for live `R_DS(on),LS` scaling.
    #[inline]
    pub fn set_junction_temp_c(&mut self, temp_c: f32) {
        self.config.junction_temp_c = temp_c;
    }

    /// Clamps a normalized PWM duty cycle `[0.0, 1.0]` to preserve the `V0`
    /// low-side CSA settling window when HFI is active.
    #[inline]
    pub fn clamp_hfi_duty(&self, duty: f32) -> f32 {
        let max_m = self.config.max_modulation_index.clamp(0.5, 0.98);
        let min_d = 1.0 - max_m;
        duty.clamp(min_d, max_m)
    }

    /// Infers $V_{bus}$ on boards without a dedicated `Vbus` ADC pin (such as Miniata)
    /// from the active high-side phase terminal voltage `v_phx` and its duty cycle `duty`.
    #[inline]
    pub fn infer_vbus_from_phx(v_phx: f32, duty: f32, fallback_vbus: f32) -> f32 {
        if duty > 0.25 && v_phx > 1.0 {
            (v_phx / duty).clamp(3.0, 48.0)
        } else {
            fallback_vbus
        }
    }

    /// Converts a raw 12-bit conversion into a divider-scaled voltage in Volts.
    #[inline]
    fn raw_to_volts(&self, raw: u16) -> f32 {
        (raw as f32 / ADC_FULL_SCALE) * self.config.vref_v * self.config.vbus_scale
    }

    /// Returns the injected-group channel of the rotating floating phase.
    #[inline]
    fn injected_phx_channel(&self) -> u8 {
        self.config.ph_channels[(self.injected_phx.get() % 3) as usize]
    }

    /// Returns the regular-group channel for slot `idx` of the `TRGO2` frame.
    #[inline]
    fn regular_channel(&self, idx: usize) -> u8 {
        match idx % REGULAR_SLOTS {
            0 => self.config.vbus_or_phx_channel,
            1 => self.config.ph_channels[0],
            2 => self.config.ph_channels[1],
            _ => self.config.ph_channels[2],
        }
    }

    /// Number of rotation slots in the current regular mode.
    fn regular_slot_count(&self) -> usize {
        REGULAR_SLOTS
    }

    /// Programs the single regular-group slot that the next `TIM1_TRGO2` edge converts.
    #[inline]
    fn program_regular_slot(&self, idx: usize) {
        let channel = self.regular_channel(idx);
        pac::ADC1.sqr1().write(|w| {
            w.set_l(0);
            w.set_sq(0, channel);
        });
    }

    /// Services the `TIM1_TRGO2` regular group without blocking.
    ///
    /// Each call reads at most one completed conversion and re-arms the next slot, so
    /// the caller may poll at any rate without disturbing the `V0`-synchronized current frame.
    fn service_regular(&self) {
        if self.profile != SampleProfile::LowSideFoc {
            return;
        }
        let adc = pac::ADC1;
        if self.config.regular_bemf_pair {
            // Two-stage capture: DR is overwritten by SQ2, so SQ1 (COMMON)
            // must be read on its EOC before SQ2 completes; SQ2 (PH) is
            // read on EOS. Long sampling times (47.5 cyc, set in init)
            // widen the EOC->EOS window to ~1 us for the poll loop.
            // If EOS arrives without the SQ1 stage, drop the cycle.
            let isr = adc.isr().read();
            if self.pair_stage.get() == 0 {
                if isr.eoc() && !isr.eos() {
                    let raw_common = adc.dr().read().rdata();
                    adc.isr().write(|w| w.set_eoc(true));
                    let mut frame = self.regular_raw.get();
                    frame[0] = raw_common;
                    self.regular_raw.set(frame);
                    self.pair_stage.set(1);
                } else if isr.eos() {
                    adc.isr().write(|w| {
                        w.set_eos(true);
                        w.set_eoc(true);
                    });
                }
            } else if isr.eos() {
                let raw_ph = adc.dr().read().rdata();
                adc.isr().write(|w| {
                    w.set_eos(true);
                    w.set_eoc(true);
                });
                let mut frame = self.regular_raw.get();
                frame[1] = raw_ph;
                self.regular_raw.set(frame);
                self.regular_valid.set(true);
                self.pair_stage.set(0);
            }
            return;
        }
        if !adc.isr().read().eoc() {
            return;
        }
        adc.isr().write(|w| {
            w.set_eoc(true);
            w.set_eos(true);
        });

        let slots = self.regular_slot_count();
        let idx = (self.regular_slot.get() as usize) % slots;
        let raw = adc.dr().read().rdata();
        let mut frame = self.regular_raw.get();
        frame[idx] = raw;
        self.regular_raw.set(frame);

        let next = (idx + 1) % slots;
        self.regular_slot.set(next as u8);
        self.regular_valid.set(next == 0);
        self.program_regular_slot(next);
        adc.cr().modify(|w| w.set_adstart(true));
    }

    /// Configures `ADC1` clock/analog/enable, arms the `TIM1` trigger outputs, and
    /// starts the injected (`V0`) and regular (`V7`) sequence groups.
    pub fn init(&self) {
        // Ensure GPIOA & ADC1 clocks are enabled before touching ADC1 registers.
        pac::RCC.ahb2enr().modify(|w| {
            w.set_gpioaen(true);
            #[cfg(feature = "_stm32h5")]
            w.set_adc1en(true);
            #[cfg(feature = "_stm32g4")]
            w.set_adc12en(true);
        });
        // Configure PA0..PA6 as analog inputs (Miniata COMMON, PH_A/B/C, CS_A/B/C).
        pac::GPIOA.moder().modify(|w| {
            for pin in 0..7usize {
                w.set_moder(pin, pac::gpio::vals::Moder::Analog);
            }
        });

        let adc = pac::ADC1;
        if !adc.cr().read().aden() {
            adc.cr().modify(|w| w.set_deeppwd(false));
            adc.cr().modify(|w| w.set_advregen(true));
            for _ in 0..2_000 {
                core::hint::spin_loop();
            }
            adc.cr().modify(|w| {
                w.set_adcaldif(false);
                w.set_adcal(true);
            });
            while adc.cr().read().adcal() {
                core::hint::spin_loop();
            }
            adc.isr().write(|w| w.set_adrdy(true));
            adc.cr().modify(|w| w.set_aden(true));
            while !adc.isr().read().adrdy() {
                core::hint::spin_loop();
            }
        }

        let arr = pac::TIM1.arr().read().arr();
        let (ocm, ccr4) = match self.profile {
            SampleProfile::BemfTerminal => (
                pac::timer::vals::Ocm::PwmMode1,
                if arr > 4 { 2 } else { 1 },
            ),
            SampleProfile::LowSideFoc => (
                pac::timer::vals::Ocm::PwmMode2,
                arr.saturating_sub(2).max(1),
            ),
        };
        pac::TIM1.ccmr_output(1).modify(|w| {
            w.set_ocm(1, ocm); // CH4 is index 1 in ccmr_output(1)
            w.set_ocpe(1, false);
        });
        pac::TIM1.ccr(3).write(|w| w.set_ccr(ccr4)); // CH4 is index 3
        pac::TIM1.ccer().modify(|w| w.set_cce(3, true));
        match self.profile {
            SampleProfile::BemfTerminal => {
                pac::TIM1.cr2().modify(|w| {
                    w.set_mms(pac::timer::vals::Mms::CompareOc4); // TRGO at V7/CC4
                    w.set_mms2(pac::timer::vals::Mms2::Update); // TRGO2 at V0 valley
                });
            }
            SampleProfile::LowSideFoc => {
                let mms2 = if self.config.regular_trigger_oc5_mid {
                    // Mid-ramp-up compare (CCR5 = ARR/2): inside the active
                    // vector, where a tri-stated phase floats at its BEMF.
                    // CC5E must be set for OC5REF to reach the TRGO2 mux
                    // (bench-verified 2026-12-08: without it the regular
                    // group never triggers and Vbus/PH telemetry reads 0).
                    pac::TIM1.ccr5().write(|w| w.set_ccr((arr / 2).max(1)));
                    pac::TIM1.ccer().modify(|w| w.set_cce(4, true));
                    // OC5M=Toggle (n=0 -> CH5 in CCMR3): OC5REF pulses on
                    // compare match. Default Frozen would never toggle.
                    pac::TIM1.ccmr3().modify(|w| {
                        w.set_ocm(0, pac::timer::vals::Ocm::Toggle);
                        w.set_ocpe(0, false);
                    });
                    pac::timer::vals::Mms2::CompareOc5
                } else if self.config.regular_trigger_v7 {
                    pac::timer::vals::Mms2::CompareOc4 // strict V7 regular frame
                } else {
                    pac::timer::vals::Mms2::Update
                };
                pac::TIM1.cr2().modify(|w| {
                    w.set_mms(pac::timer::vals::Mms::CompareOc4); // TRGO strictly at V0 (CNT == ARR-2)
                    w.set_mms2(mms2); // TRGO2 for regular Vbus/PH_x
                });
            }
        }

        match self.profile {
            SampleProfile::BemfTerminal => {
                adc.jsqr().write(|w| {
                    w.set_jl(3); // 4 injected conversions
                    w.set_jextsel(JEXTSEL_TIM1_TRGO);
                    w.set_jexten(pac::adc::vals::Exten::RisingEdge);
                    w.set_jsq(0, self.config.csa_channels[0]);
                    w.set_jsq(1, self.config.csa_channels[1]);
                    w.set_jsq(2, self.config.csa_channels[2]);
                    w.set_jsq(3, self.config.vbus_or_phx_channel);
                });
            }
            SampleProfile::LowSideFoc => {
                // Injected group: V0-valley phase currents + rotating floating-phase voltage.
                adc.jsqr().write(|w| {
                    w.set_jl(3);
                    w.set_jextsel(JEXTSEL_TIM1_TRGO);
                    w.set_jexten(pac::adc::vals::Exten::RisingEdge);
                    w.set_jsq(0, self.config.csa_channels[0]);
                    w.set_jsq(1, self.config.csa_channels[1]);
                    w.set_jsq(2, self.config.csa_channels[2]);
                    w.set_jsq(3, self.injected_phx_channel());
                });

                // Regular group: V7-peak terminal voltages for live Vbus / BEMF reconstruction.
                adc.cfgr().modify(|w| {
                    w.set_exten(pac::adc::vals::Exten::RisingEdge);
                    w.set_extsel(EXTSEL_TIM1_TRGO2);
                    w.set_cont(false);
                    w.set_ovrmod(true);
                    w.set_dmaen(false);
                });
                if self.config.regular_bemf_pair {
                    self.pair_prog_idx.set(255);
                    self.pair_stage.set(0);
                    // Long sampling on COMMON/PH divider channels: settles
                    // high-impedance dividers and widens the pair capture
                    // window (see service_regular pair branch).
                    use pac::adc::vals::SampleTime;
                    let smpr = |reg: usize, ch: u8| {
                        if ch < 10 {
                            pac::ADC1.smpr(reg).modify(|w| w.set_smp(ch as usize, SampleTime::Cycles475));
                        }
                    };
                    smpr(0, self.config.vbus_or_phx_channel);
                    for &ch in &self.config.ph_channels {
                        if ch < 10 {
                            pac::ADC1.smpr(0).modify(|w| w.set_smp(ch as usize, SampleTime::Cycles475));
                        } else {
                            pac::ADC1.smpr(1).modify(|w| w.set_smp((ch - 10) as usize, SampleTime::Cycles475));
                        }
                    }
                    self.program_regular_pair();
                } else {
                    self.program_regular_slot(0);
                }
                adc.cr().modify(|w| w.set_adstart(true));
            }
        }

        adc.cr().modify(|w| w.set_jadstart(true));
    }

    /// Samples `samples` zero-current `TIM1`-triggered `ADC1` frames at idle and
    /// updates `zero_offsets` (`[CS_A, CS_B, CS_C]`) to eliminate CSA DC bias.
    pub fn calibrate_zero_offsets(&mut self, samples: u32) {
        let adc = pac::ADC1;
        let count = samples.max(1);
        let mut sum = [0.0f32; 3];
        let mut got = 0u32;
        let mut spins = 0u32;
        while got < count && spins < 500_000 {
            spins += 1;
            if adc.isr().read().jeos() {
                adc.isr().write(|w| {
                    w.set_jeos(true);
                    w.set_jeoc(true);
                });
                sum[0] += adc.jdr(0).read().jdata() as f32;
                sum[1] += adc.jdr(1).read().jdata() as f32;
                sum[2] += adc.jdr(2).read().jdata() as f32;
                got += 1;
            }
        }
        if got > 0 {
            let inv = 1.0 / (got as f32);
            self.config.zero_offsets = [sum[0] * inv, sum[1] * inv, sum[2] * inv];
        }
    }

    /// Polls the injected `JEOS` flag without blocking and reconstructs
    /// `(i_a, i_b, i_c)`, Clarke `(i_alpha, i_beta)`, live `v_bus`, and `i_float`.
    #[inline]
    pub fn poll_sample(&self) -> Option<LowSideFocSample> {
        self.service_regular();

        let adc = pac::ADC1;
        if !adc.isr().read().jeos() {
            return None;
        }
        adc.isr().write(|w| {
            w.set_jeos(true);
            w.set_jeoc(true);
        });

        let raw_a = adc.jdr(0).read().jdata() as f32;
        let raw_b = adc.jdr(1).read().jdata() as f32;
        let raw_c = adc.jdr(2).read().jdata() as f32;
        let raw_phx = adc.jdr(3).read().jdata() as f32;

        let count_to_amps =
            self.config.vref_v / (ADC_FULL_SCALE * self.config.csa_gain_v_per_a.max(0.01));
        let ia = (raw_a - self.config.zero_offsets[0]) * count_to_amps;
        let ib = (raw_b - self.config.zero_offsets[1]) * count_to_amps;
        let ic = (raw_c - self.config.zero_offsets[2]) * count_to_amps;

        // Balanced 3-phase Clarke transform:
        // i_alpha = ia, i_beta = (ia + 2*ib) / sqrt(3)
        let i_alpha = ia;
        let i_beta = (ia + 2.0 * ib) * 0.577_350_26;

        let (v_bus, i_float, common_v, ph_v, ph_float_v) = match self.profile {
            SampleProfile::LowSideFoc if self.config.regular_bemf_pair => {
                // Coherent pair: frame[0] = COMMON, frame[1] = aimed PH,
                // converted back-to-back on the same TRGO2 edge.
                let frame = self.regular_raw.get();
                let common_v = self.raw_to_volts(frame[0]);
                let aim = (self.pair_ph_idx.get() % 3) as usize;
                let mut ph_v = [0.0f32; 3];
                ph_v[aim] = self.raw_to_volts(frame[1]);
                let i_float = [ia, ib, ic][(self.injected_phx.get() % 3) as usize];
                let ph_float_v = ph_v[aim];
                (common_v, i_float, common_v, ph_v, ph_float_v)
            }
            SampleProfile::LowSideFoc => {
                let frame = self.regular_raw.get();
                let common_v = self.raw_to_volts(frame[0]);
                let ph_v = [
                    self.raw_to_volts(frame[1]),
                    self.raw_to_volts(frame[2]),
                    self.raw_to_volts(frame[3]),
                ];
                let ph_max = frame[1..REGULAR_SLOTS]
                    .iter()
                    .copied()
                    .max()
                    .unwrap_or(0);
                let ph_max_v = self.raw_to_volts(ph_max);
                // A complete TRGO2 frame at V7 samples the active high side at bus
                // potential, so PH_max is the live bus voltage. Until the rotation has
                // captured all four slots, fall back to the V0 COMMON reading.
                let v_bus = if self.regular_valid.get() || ph_max_v > common_v {
                    ph_max_v.max(common_v)
                } else {
                    common_v
                };
                let idx = (self.injected_phx.get() % 3) as usize;
                let i_float = [ia, ib, ic][idx];
                // Injected JDR4 samples the rotating floating phase terminal directly.
                let ph_float_v = self.raw_to_volts(raw_phx as u16);
                (v_bus, i_float, common_v, ph_v, ph_float_v)
            }
            SampleProfile::BemfTerminal => {
                let ph_float_v = self.raw_to_volts(raw_phx as u16);
                (ph_float_v, 0.0, 0.0, [0.0; 3], ph_float_v)
            }
        };

        // Advance the rotating floating phase for the next injected frame.
        self.injected_phx.set((self.injected_phx.get() + 1) % 3);
        let next_phx = self.injected_phx_channel();
        adc.jsqr().modify(|w| w.set_jsq(3, next_phx));

        Some(LowSideFocSample {
            i_abc: (ia, ib, ic),
            i_ab: (i_alpha, i_beta),
            v_bus,
            i_float_a: i_float,
            common_v,
            ph_v,
            ph_float_v,
        })
    }

    /// Coherent three-phase terminal sample: software-triggers PH_A/B/C
    /// back-to-back *now* (microseconds apart, one PWM instant), unlike the
    /// TRGO2-rotated regular frame whose slots are sampled at different
    /// instants/sectors and poison any cross-phase difference (BEMF ZC).
    /// Restores TRGO2 frame mode (exten/extsel + current slot + ADSTART)
    /// before returning so callers may interleave it with `poll_sample`
    /// frames. (Previously left the group in software mode, which silently
    /// killed the regular frame and stalled conversions — bench-verified
    /// 2026-12-09: BEMF loop faulted at tick 7 with ph3 frozen.)
    /// Bounded spin per conversion.
    pub fn sample_ph3_now(&self) -> [f32; 3] {
        let adc = pac::ADC1;
        adc.cfgr().modify(|w| {
            w.set_exten(pac::adc::vals::Exten::Disabled);
            w.set_cont(false);
        });
        let mut out = [0.0f32; 3];
        for (i, &ch) in self.config.ph_channels.iter().enumerate() {
            adc.sqr1().write(|w| {
                w.set_l(0);
                w.set_sq(0, ch);
            });
            adc.cr().modify(|w| w.set_adstart(true));
            let mut spins = 0u32;
            while !adc.isr().read().eoc() && spins < 100_000 {
                spins += 1;
                core::hint::spin_loop();
            }
            adc.isr().write(|w| w.set_eoc(true));
            out[i] = self.raw_to_volts(adc.dr().read().rdata());
        }
        // Restore TRGO2-triggered regular frame mode for poll_sample().
        adc.cfgr().modify(|w| {
            w.set_exten(pac::adc::vals::Exten::RisingEdge);
            w.set_extsel(EXTSEL_TIM1_TRGO2);
            w.set_cont(false);
        });
        self.program_regular_slot(self.regular_slot.get() as usize);
        adc.cr().modify(|w| w.set_adstart(true));
        out
    }

    /// Diagnostic: count regular-group EOC/EOS edges over a timed window of
    /// TIM1 update periods with NO software ADSTART kicks and no
    /// `service_regular` calls — i.e. hardware-trigger (TRGO2) activity
    /// only. Returns `(eos_edges, eoc_edges, periods, mms, mms2, oc5m,
    /// cc5e, ccr5, arr, exten, extsel)`. Caller must have run `init()`
    /// (which issues one initial ADSTART) and left TIM1 running.
    /// Bench use 2026-12-09: pair-mode frame stayed stale from init,
    /// suspecting the OC5 hardware trigger path (legacy rotation mode
    /// self-clocked via software ADSTART, masking a dead HW trigger).
    pub fn diag_regular_trigger(&self, periods: u32) -> (u32, u32, u32, u8, u8, u8, u32, u32, u8, u8, u32) {
        let adc = pac::ADC1;
        adc.isr().write(|w| {
            w.set_eoc(true);
            w.set_eos(true);
        });
        pac::TIM1.sr().modify(|w| w.set_uif(false));
        let mut eos_edges = 0u32;
        let mut eoc_edges = 0u32;
        let mut prev_eos = false;
        let mut prev_eoc = false;
        let mut ovf = 0u32;
        while ovf < periods {
            let isr = adc.isr().read();
            let eos = isr.eos();
            let eoc = isr.eoc();
            if eos && !prev_eos {
                eos_edges += 1;
                // Clear-on-edge: ISR flags are sticky; without clearing,
                // the edge detector saturates at 1.
                adc.isr().write(|w| w.set_eos(true));
            }
            if eoc && !prev_eoc {
                eoc_edges += 1;
                adc.isr().write(|w| w.set_eoc(true));
            }
            prev_eos = eos && !eos;
            prev_eoc = eoc && !eoc;
            if pac::TIM1.sr().read().uif() {
                pac::TIM1.sr().modify(|w| w.set_uif(false));
                ovf += 1;
            }
        }
        (
            eos_edges,
            eoc_edges,
            ovf,
            pac::TIM1.cr2().read().mms() as u8,
            pac::TIM1.cr2().read().mms2() as u8,
            pac::TIM1.ccmr3().read().ocm(0) as u8,
            pac::TIM1.ccr5().read().ccr() as u32,
            pac::TIM1.arr().read().arr() as u32,
            adc.cfgr().read().exten() as u8,
            adc.cfgr().read().extsel() as u8,
            pac::TIM1.ccer().read().cce(4) as u8 as u32,
        )
    }

    /// Blocks (bounded spin) until the next `TIM1_TRGO` injected frame completes and
    /// returns it, so the caller can pace a `JEOS`-driven control loop.
    ///
    /// `max_spins` bounds the wait; `None` means no new frame arrived in time.
    #[inline]
    pub fn wait_sample(&self, max_spins: u32) -> Option<LowSideFocSample> {
        let mut spins = 0u32;
        loop {
            if let Some(sample) = self.poll_sample() {
                return Some(sample);
            }
            spins += 1;
            if spins >= max_spins {
                return None;
            }
            core::hint::spin_loop();
        }
    }
}

impl LowSideFocSampler for Stm32LowSideFocAdc {
    #[inline]
    fn poll_foc_sample(&self) -> Option<LowSideFocSampleData> {
        self.poll_sample().map(|s| LowSideFocSampleData {
            i_ab: s.i_ab,
            v_bus: s.v_bus,
            common_v: s.common_v,
            ph_v: s.ph_v,
            ph_float_v: s.ph_float_v,
        })
    }

    #[inline]
    fn clamp_hfi_duty(&self, duty: f32) -> f32 {
        Stm32LowSideFocAdc::clamp_hfi_duty(self, duty)
    }
}
