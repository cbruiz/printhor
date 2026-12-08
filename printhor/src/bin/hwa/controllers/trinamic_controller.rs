//! TODO: This feature is still very experimental/preliminar
use crate::hwa;
use embassy_time::Instant;
#[allow(unused)]
use hwa::Contract;
use hwa::CoordSel;
use hwa::HwiContract;
use hwa::uart::SerialError;

/// Represents errors that can occur in the Trinamic UART controller.
#[derive(Debug, Clone, Copy)]
pub enum TrinamicError {
    /// Indicates there is something bad in the commanded settings
    BadSettings,
    /// Indicates a timeout error, which occurs when an operation exceeds the allotted time.
    Timeout,
    /// Indicates a write error, which occurs when there is an issue writing data to the UART.
    WriteError,
    /// Indicates a read error, which occurs when there is a problem reading data from the UART.
    ReadError,
    /// The drivers of these axes could not be configured (no answer, or the configuration read
    /// back does not match) after the retries
    Unconfigured(hwa::CoordSel),
}

/// The health of the drivers, as reported by [TrinamicController::check]. Each field holds the
/// axes in that condition.
#[derive(Debug, Clone, Copy)]
pub struct TrinamicHealth {
    /// Reset since configured (e.g. a supply dip), or charge pump undervoltage: the
    /// configuration is lost (they have to be configured again)
    pub reset: hwa::CoordSel,
    /// Shut down by a fault (over-temperature, short circuit)
    pub fault: hwa::CoordSel,
    /// No (valid) answer
    pub unanswered: hwa::CoordSel,
}

impl TrinamicHealth {
    /// Whether every driver is configured and healthy
    pub fn is_ok(&self) -> bool {
        self.reset.is_empty() && self.fault.is_empty() && self.unanswered.is_empty()
    }
}

/// The axes having a Trinamic driver
const TMC_AXES: &[CoordSel] = &[
    #[cfg(feature = "with-x-axis")]
    CoordSel::X,
    #[cfg(feature = "with-y-axis")]
    CoordSel::Y,
    #[cfg(feature = "with-z-axis")]
    CoordSel::Z,
    #[cfg(feature = "with-e-axis")]
    CoordSel::E,
];

/// GSTAT flags (reset, drv_err, uv_cp): written as 1 to clear them
const GSTAT_CLEAR_ALL: u32 = 0b111;

/// Attempts to configure each driver: a single UART failure (noise, a driver still powering up)
/// is recovered by writing the configuration again
const INIT_ATTEMPTS: u8 = 3;

/// Whether the configuration of each driver is read back to verify it (a write is not
/// acknowledged). Overridable at build time, for a board whose single-wire UART can not read
#[const_env::env_item("TMC_INIT_VERIFY")]
const TMC_INIT_VERIFY: bool = true;

/// Delay per step of the current reduction to the standstill current (`IHOLDDELAY`, in 2^18
/// clocks, ~22 ms each), as Marlin. Only for the drivers with a run current
/// ([Contract::TRINAMIC_RUN_CURRENT_MA])
const TMC_IHOLD_DELAY: u8 = 10;

/// Delay from the standstill detection to the current reduction (`TPOWERDOWN`, in 2^18 clocks:
/// ~2.8 s), as Marlin. Only for the drivers with a run current
const TMC_TPOWERDOWN: u8 = 128;

/// Whether the drivers interpolate the micro-steps (see [interpolates]): on, every axis (the
/// extruder included); off, none. On by default; overridable at build time
/// (`TMC_INTERPOLATE_ALL_AXES=false`), to compare both on a machine or to avoid the lag
#[const_env::env_item("TMC_INTERPOLATE_ALL_AXES")]
const TMC_INTERPOLATE_ALL_AXES: bool = true;

/// Whether the driver of `axis` interpolates each micro-step to 256 (`CHOPCONF.intpol`, the
/// MicroPlyer): the same for every axis, [TMC_INTERPOLATE_ALL_AXES]. Without it, every micro-step
/// is a step of the coil currents: the motor sounds at its step rate, a tone that changes with
/// every speed change, the loudest at low step rates (the extruder runs at a few hundred steps/s
/// while printing, 0.85 mm/s of filament is 340 steps/s at 400 steps/mm, and pressure advance
/// changes its speed at every acceleration). The cost is a lag of the motor of up to ~1
/// micro-step (the driver spreads each one over the period of the previous one)
fn interpolates(_axis: CoordSel) -> bool {
    TMC_INTERPOLATE_ALL_AXES
}

/// The current of a driver set through the UART: run and standstill current scales (`CS`, 0 to
/// 31) for the sense voltage range `vsense`
#[derive(Debug, Clone, Copy, PartialEq)]
struct CurrentScale {
    vsense: bool,
    irun: u8,
    ihold: u8,
}

impl CurrentScale {
    /// The current scale of a RMS run current (mA), as Marlin (TMCStepper `rms_current`): the
    /// high sensitivity range (`vsense`) when the scale would be below 16 in the low one, the
    /// standstill current the run scale times `hold_multiplier` (truncated)
    fn from_rms_ma(rms_ma: u16, rsense_ohms: f32, hold_multiplier: f32) -> Self {
        let (vsense, cs) = tmc2209::rms_current_to_vsense_cs(rsense_ohms, rms_ma as f32);
        let irun = cs.min(31);
        let ihold = ((irun as f32 * hold_multiplier) as u8).min(31);
        Self { vsense, irun, ihold }
    }

    /// The current scale of a driver with the run current `rms_ma` (`M907`, the defaults of the
    /// board): `None` without one (the driver keeps the current of its `VREF` pin)
    fn of_ma(rms_ma: Option<u16>) -> Option<Self> {
        rms_ma
            .filter(|ma| *ma > 0)
            .map(|ma| Self::from_rms_ma(ma, Contract::TRINAMIC_RSENSE_OHMS, Contract::TRINAMIC_HOLD_MULTIPLIER))
    }
}

/// The chopper configuration: micro-steps (`mres`), interpolation and, with a run current set
/// through the UART, its sense voltage range (`vsense`)
fn chop_conf(micro_steps_pow_of_2: u32, intpol: bool, vsense: Option<bool>) -> tmc2209::reg::CHOPCONF {
    let mut chop_conf = tmc2209::reg::CHOPCONF::default();
    // Micro-step interpolation (see [interpolates])
    chop_conf.set_intpol(intpol);
    #[cfg(not(feature = "pulsed"))]
    chop_conf.set_dedge(true);
    chop_conf.set_mres(micro_steps_pow_of_2.into());
    if let Some(vsense) = vsense {
        chop_conf.set_vsense(vsense);
    }
    chop_conf
}

/// A register of a write sequence (see [RegWrites])
#[derive(Clone, Copy)]
enum Reg {
    /// CHOPCONF: [RegWrites::chop]
    Chop,
    /// IHOLD_IRUN: [RegWrites::scales]
    Scales,
    /// TPOWERDOWN: the standstill delay [TMC_TPOWERDOWN]
    PowerDown,
    /// GCONF: [RegWrites::global]
    Global,
    /// GSTAT: the latched status flags cleared ([GSTAT_CLEAR_ALL])
    ClearStatus,
}

/// The orders of the register writes (see [RegWrites])
#[derive(Clone, Copy)]
enum Sequence {
    /// The configuration of a driver: the range and the current registers before GCONF (it
    /// switches to the internal current reference, where the power-on IRUN, 31 or full scale,
    /// would drive ~1.8 A RMS with 0.11 Ω until IHOLD_IRUN was written), then the latched status
    /// flags (reset, drv_err) cleared: from now on, a reset reported by GSTAT means the
    /// configuration is lost (see [TrinamicController::check])
    Configure,
    /// [Sequence::Configure] of a driver whose current is set by its VREF pin: no current registers
    ConfigureVref,
    /// A run current on a driver whose current is unknown (or set by its VREF pin until now): the
    /// whole current configuration, with the internal current reference
    Current,
    /// A run current in the same range: the scales alone
    Scales,
    /// A run current in the higher range (lower currents): the range first, then the scales
    RangeUp,
    /// A run current in the lower range: the scales first, then the range
    RangeDown,
}

impl Sequence {
    /// The registers written, in order
    fn registers(self) -> &'static [Reg] {
        match self {
            Sequence::Configure => &[Reg::Chop, Reg::Scales, Reg::PowerDown, Reg::Global, Reg::ClearStatus],
            Sequence::ConfigureVref => &[Reg::Chop, Reg::Global, Reg::ClearStatus],
            Sequence::Current => &[Reg::Chop, Reg::Scales, Reg::PowerDown, Reg::Global],
            Sequence::Scales => &[Reg::Scales],
            Sequence::RangeUp => &[Reg::Chop, Reg::Scales],
            Sequence::RangeDown => &[Reg::Scales, Reg::Chop],
        }
    }
}

/// The register writes of a configuration: the values of the registers written and their order.
/// The registers are written and read by address (see [TrinamicController::write_registers],
/// [TrinamicController::read_raw]): the async code is not instantiated once per register type.
/// Kept along the writes (in the future of the task: RAM), so it holds the few values that
/// change (12 bytes), not a datagram (nor an address and value) per write
struct RegWrites {
    /// CHOPCONF
    chop: u32,
    /// IHOLD_IRUN
    scales: u32,
    /// The current reference of GCONF: internal (else the VREF pin)
    internal_reference: bool,
    sequence: Sequence,
}

impl RegWrites {
    /// The `k`-th write: the address of the register and its value. `None` past the last one
    fn get(&self, k: usize) -> Option<(tmc2209::reg::Address, u32)> {
        use tmc2209::reg::Address;
        Some(match self.sequence.registers().get(k)? {
            Reg::Chop => (Address::CHOPCONF, self.chop),
            Reg::Scales => (Address::IHOLD_IRUN, self.scales),
            Reg::PowerDown => {
                let mut power_down = tmc2209::reg::TPOWERDOWN::default();
                power_down.set(TMC_TPOWERDOWN);
                (Address::TPOWERDOWN, power_down.into())
            }
            Reg::Global => (Address::GCONF, g_conf(self.internal_reference).into()),
            Reg::ClearStatus => (Address::GSTAT, GSTAT_CLEAR_ALL),
        })
    }
}

/// The run and standstill current scales (IHOLD_IRUN) of a run current
fn ihold_irun(c: CurrentScale) -> tmc2209::reg::IHOLD_IRUN {
    let mut ihold_irun = tmc2209::reg::IHOLD_IRUN::default();
    ihold_irun.set_irun(c.irun);
    ihold_irun.set_ihold(c.ihold);
    ihold_irun.set_ihold_delay(TMC_IHOLD_DELAY);
    ihold_irun
}

/// The global configuration: the current reference is internal with a run current set through the
/// UART, otherwise the voltage of the `VREF` pin (analog scaling, the power-on setting)
fn g_conf(uart_current: bool) -> tmc2209::reg::GCONF {
    let mut g_conf = tmc2209::reg::GCONF::default();
    g_conf.set_i_scale_analog(!uart_current);
    // Invert direction
    g_conf.set_shaft(false);
    // Enable UART Comm
    g_conf.set_pdn_disable(true);
    // Enable Spread Cycle: Higher Torque, more noise
    g_conf.set_en_spread_cycle(true);
    // Enable multistepping
    g_conf.set_mstep_reg_select(true);
    // Enable multi-stepping filtering
    g_conf.set_multistep_filt(false);
    g_conf
}

/// Represents a controller for Trinamic UART-based devices.
///
/// The `TrinamicController` is responsible for handling communication
/// and control of Trinamic UART-based stepper motor drivers. It provides
/// methods to initialize the steppers, write to and read from the registers,
/// and manage different motion configurations of the steppers.
pub struct TrinamicController {
    /// UART interface for communicating with the Trinamic device.
    ///
    /// This interface facilitates the transfer of data between the controller
    /// and the Trinamic device, allowing for sending commands and receiving responses.
    uart: hwa::types::TrinamicUart,
    /// Motion configuration reference used by the controller.
    ///
    /// The motion configuration holds various settings related to the movement
    /// of the stepper motors, such as microstep configurations and possibly other
    /// parameters needed to correctly drive the motors.
    motion_config: hwa::controllers::MotionConfig,
    /// The run current last written to the driver of each axis (index of [TMC_AXES]): `None` when
    /// unknown or taken from its `VREF` pin. [TrinamicController::apply_currents] writes only what
    /// changes
    applied: [Option<CurrentScale>; 4],
}
impl TrinamicController {
    pub const fn new(
        uart: hwa::types::TrinamicUart,
        motion_config: hwa::controllers::MotionConfig,
    ) -> Self {
        Self {
            uart,
            motion_config,
            applied: [None; 4],
        }
    }

    pub async fn init(&mut self) -> Result<(), TrinamicError> {
        hwa::debug!("[TrinamicController] Init");

        use hwa::traits::TrinamicUartTrait;
        let mut failed = hwa::CoordSel::empty();

        // 1. Get the micro_steps setting from shared config
        let micro_steps_setting = self.motion_config.get_micro_steps();
        // The run currents (`M907`, the defaults of the board)
        let currents = self.motion_config.get_motor_current_ma();
        // Unknown until each driver is configured
        self.applied = [None; 4];

        // One driver after the other, in the order of [TMC_AXES] (X, Y, Z, E): a single await
        // (one state of the future) for all of them. By index: smaller than an iterator, kept
        // along the await (RAM)
        let mut next = 0;
        while let Some(&axis) = TMC_AXES.get(next) {
            next += 1;
            let address = self
                .uart
                .get_tmc_address(axis)
                .map_err(|_| TrinamicError::BadSettings)?;
            let micro_steps = micro_steps_setting
                .get_coord(axis)
                .ok_or(TrinamicError::BadSettings)?;
            if Self::init_channel(&mut self.uart, axis, address, micro_steps, currents.get_coord(axis))
                .await
                .is_err()
            {
                failed.set(axis, true);
            }
        }

        // The E drivers of the other extruders (`NUM_EXTRUDERS` > 1): as the first one
        #[cfg(all(feature = "with-e-axis", multi_extruder))]
        {
            let address = self.uart.get_tmc_address(CoordSel::E).map_err(|_| TrinamicError::BadSettings)?;
            let micro_steps = micro_steps_setting.get_coord(CoordSel::E).ok_or(TrinamicError::BadSettings)?;
            for index in 1..hwa::NUM_EXTRUDERS as u8 {
                let configured = self.uart.select_extruder_driver(index).is_ok()
                    && Self::init_channel(&mut self.uart, CoordSel::E, address, micro_steps, currents.get_coord(CoordSel::E))
                        .await
                        .is_ok();
                if !configured {
                    hwa::debug!("[TrinamicController] The E driver of the extruder {} not configured", index);
                    failed.set(CoordSel::E, true);
                }
            }
            let _ = self.uart.select_extruder_driver(0);
        }

        for (k, axis) in TMC_AXES.iter().enumerate().take(self.applied.len()) {
            if !failed.contains(*axis) {
                self.applied[k] = CurrentScale::of_ma(currents.get_coord(*axis));
            }
        }
        if !failed.is_empty() {
            hwa::debug!("[TrinamicController] Drivers not configured: {:?}", failed);
            Err(TrinamicError::Unconfigured(failed))
        } else {
            #[cfg(feature = "trace-commands")]
            hwa::debug!("[TrinamicController] returning OK");
            Ok(())
        }
    }

    /// Whether the drivers can be read ([TrinamicController::check] is possible). Not when the
    /// read back is disabled (`TMC_INIT_VERIFY`: a single-wire UART that can not read).
    pub const fn can_read() -> bool {
        TMC_INIT_VERIFY
    }

    /// The axes having a driver
    pub const fn axes() -> &'static [CoordSel] {
        TMC_AXES
    }

    /// Applies the run current of the configuration (`M907`) to the drivers of `axes`, without
    /// configuring them again (nor stopping the motion: the steps keep going meanwhile). Only what
    /// changes is written (each write is a datagram, ~20 ms at the 4096 baud of the SKR Mini E3),
    /// ordered so that the current never exceeds the former nor the new one while it changes:
    /// * the same current: nothing;
    /// * the same sense voltage range (`vsense`): the scales (IHOLD_IRUN) only;
    /// * to the lower range: the range first, then the scales; to the higher one, the other way round;
    /// * a driver whose current is unknown or set by its `VREF` pin: as its configuration (range,
    ///   scales, standstill delay and the internal current reference).
    ///
    /// An axis without a current (`M907` never set it, nor the board) is left as it is.
    pub async fn apply_currents(&mut self, axes: CoordSel) -> Result<(), TrinamicError> {
        use hwa::traits::TrinamicUartTrait;
        let micro_steps = self.motion_config.get_micro_steps();
        let currents = self.motion_config.get_motor_current_ma();
        let mut failed = CoordSel::empty();
        for (k, axis) in TMC_AXES.iter().copied().enumerate().take(self.applied.len()) {
            if !axes.contains(axis) {
                continue;
            }
            let Some(current) = CurrentScale::of_ma(currents.get_coord(axis)) else {
                continue;
            };
            let former = self.applied[k];
            if former == Some(current) {
                continue;
            }
            let Some(mres) = micro_steps.get_coord(axis).and_then(|m| to_tmc_micro_steps(m).ok()) else {
                failed.set(axis, true);
                continue;
            };
            let address = self.uart.get_tmc_address(axis).map_err(|_| TrinamicError::BadSettings)?;
            if self.uart.select_stepper_of_axis(axis).is_err() {
                failed.set(axis, true);
                continue;
            }
            // The writes, in order. The range (CHOPCONF) is the one of the new current in every
            // case
            let writes = RegWrites {
                chop: chop_conf(mres, interpolates(axis), Some(current.vsense)).into(),
                scales: ihold_irun(current).into(),
                internal_reference: true,
                sequence: match former {
                    Some(f) if f.vsense == current.vsense => Sequence::Scales,
                    Some(_) if current.vsense => Sequence::RangeUp,
                    Some(_) => Sequence::RangeDown,
                    None => Sequence::Current,
                },
            };
            #[allow(unused_mut)]
            let mut result = Self::write_registers(&mut self.uart, address, &writes).await;
            // The E drivers of the other extruders: the same current (`NUM_EXTRUDERS` > 1)
            #[cfg(all(feature = "with-e-axis", multi_extruder))]
            if axis == CoordSel::E && result.is_ok() {
                for index in 1..hwa::NUM_EXTRUDERS as u8 {
                    let selected = self.uart.select_extruder_driver(index).is_ok()
                        && self.uart.select_stepper_of_axis(axis).is_ok();
                    if !selected || Self::write_registers(&mut self.uart, address, &writes).await.is_err() {
                        result = Err(TrinamicError::Timeout);
                    }
                }
                let _ = self.uart.select_extruder_driver(0);
            }
            hwa::debug!(
                "[TrinamicController] {:?}: run current {:?} mA RMS (IRUN {}, IHOLD {}, vsense {}): {}",
                axis,
                currents.get_coord(axis),
                current.irun,
                current.ihold,
                current.vsense,
                result.is_ok()
            );
            // Unknown after a failed write (the next one writes everything)
            self.applied[k] = result.is_ok().then_some(current);
            if result.is_err() {
                failed.set(axis, true);
            }
            let _ = self.uart.select_stepper_of_axis(CoordSel::empty());
        }
        match failed.is_empty() {
            true => Ok(()),
            false => Err(TrinamicError::Unconfigured(failed)),
        }
    }

    /// Checks the health of the drivers of `axes` (as Klipper does periodically): the global
    /// status (GSTAT) tells whether the driver has been reset since it was configured (the
    /// configuration is lost) or shut down by a fault. Only meaningful when
    /// [TrinamicController::can_read].
    ///
    /// The cost is a register read per driver (two on a fault): on a bit-banged UART at a low
    /// baud rate (e.g. the MKS Robin Nano, 1200 baud) about 100 ms each, so the caller should
    /// check one driver at a time. Each read is bounded (see `read_register`), but the caller
    /// should bound the whole check as well: a UART read may never complete.
    pub async fn check(&mut self, axes: CoordSel) -> TrinamicHealth {
        use hwa::traits::TrinamicUartTrait;
        let mut health = TrinamicHealth {
            reset: CoordSel::empty(),
            fault: CoordSel::empty(),
            unanswered: CoordSel::empty(),
        };
        for axis in TMC_AXES.iter().copied().filter(|axis| axes.contains(*axis)) {
            let address = match self.uart.get_tmc_address(axis) {
                Ok(address) => address,
                Err(_) => {
                    health.unanswered.set(axis, true);
                    continue;
                }
            };
            if self.uart.select_stepper_of_axis(axis).is_err() {
                health.unanswered.set(axis, true);
                continue;
            }
            let gstat = Self::read_raw(&mut self.uart, address, tmc2209::reg::Address::GSTAT).await;
            match gstat.map(tmc2209::reg::GSTAT::from) {
                Ok(gstat) => {
                    if gstat.reset() || gstat.uv_cp() {
                        hwa::warn!(
                            "[TrinamicController] {:?} driver reset (reset: {}, uv_cp: {})",
                            axis,
                            gstat.reset(),
                            gstat.uv_cp()
                        );
                        health.reset.set(axis, true);
                    }
                    if gstat.drv_err() {
                        health.fault.set(axis, true);
                        let drv = Self::read_raw(&mut self.uart, address, tmc2209::reg::Address::DRV_STATUS).await;
                        match drv.map(tmc2209::reg::DRV_STATUS::from) {
                            Ok(_drv) => hwa::error!(
                                "[TrinamicController] {:?} driver fault: ot: {} s2ga: {} s2gb: {} s2vsa: {} s2vsb: {}",
                                axis,
                                _drv.ot(),
                                _drv.s2ga(),
                                _drv.s2gb(),
                                _drv.s2vsa(),
                                _drv.s2vsb()
                            ),
                            Err(_) => hwa::error!("[TrinamicController] {:?} driver fault", axis),
                        }
                    }
                }
                Err(_) => {
                    hwa::warn!("[TrinamicController] {:?} driver not answering", axis);
                    health.unanswered.set(axis, true);
                }
            }
            let _ = self.uart.select_stepper_of_axis(CoordSel::empty());
        }
        health
    }

    /// Reads the micro-step counter (MSCNT, 0..1023) of the driver of `axis` (`M122`): where its
    /// coil currents are in their sine table, 1024 entries over 4 full steps, which each step
    /// advances by 256 / micro-steps. Read at rest, before and after a motion back to the same
    /// place, it is the same when every step reached the driver (an error of a multiple of 4 full
    /// steps excepted): a check of the step pulses without probing the pins. Only meaningful when
    /// [TrinamicController::can_read]
    pub async fn read_mscnt(&mut self, axis: CoordSel) -> Result<u16, TrinamicError> {
        use hwa::traits::TrinamicUartTrait;
        let address = self.uart.get_tmc_address(axis).map_err(|_| TrinamicError::BadSettings)?;
        self.uart.select_stepper_of_axis(axis).map_err(|_| TrinamicError::BadSettings)?;
        let mscnt = Self::read_raw(&mut self.uart, address, tmc2209::reg::Address::MSCNT).await;
        let _ = self.uart.select_stepper_of_axis(CoordSel::empty());
        mscnt.map(|raw| tmc2209::reg::MSCNT::from(raw).get())
    }

    async fn init_channel(
        uart: &mut hwa::types::TrinamicUart,
        channel: hwa::CoordSel,
        address: u8,
        configured_micro_steps: u16,
        current_ma: Option<u16>,
    ) -> Result<(), ()> {
        use hwa::traits::TrinamicUartTrait;
        uart.select_stepper_of_axis(channel)?;
        if let Ok(micro_steps_tmc_power_of_two) = to_tmc_micro_steps(configured_micro_steps) {
            let current = CurrentScale::of_ma(current_ma);
            if let Some(_c) = current {
                hwa::debug!(
                    "[TrinamicController] {:?}: run current {} mA RMS (IRUN {}, IHOLD {}, vsense {})",
                    channel,
                    current_ma.unwrap_or(0),
                    _c.irun,
                    _c.ihold,
                    _c.vsense
                );
            }
            let intpol = interpolates(channel);
            let mut result = Err(TrinamicError::Timeout);
            for _attempt in 1..=INIT_ATTEMPTS {
                result = Self::init_stepper(uart, address, micro_steps_tmc_power_of_two, intpol, current).await;
                if result.is_ok() {
                    break;
                }
                hwa::debug!(
                    "[TrinamicController] {:?} not configured (attempt {} of {})",
                    channel,
                    _attempt,
                    INIT_ATTEMPTS
                );
                embassy_time::Timer::after_millis(50).await;
            }
            match result {
                Ok(_) => {
                    #[cfg(feature = "trace-commands")]
                    hwa::info!(
                        "[trace-commands] [TrinamicController] {:?} initialized",
                        channel
                    );
                    let _ = uart.select_stepper_of_axis(CoordSel::empty());
                    Ok(())
                }
                Err(_err) => {
                    hwa::debug!(
                        "[TrinamicController] Unable to initialize stepper: {:?}",
                        channel,
                    );
                    let _ = uart.select_stepper_of_axis(CoordSel::empty());
                    Err(())
                }
            }
        } else {
            hwa::error!(
                "[TrinamicController]: Error initializing {:?} invalid micro-stepping setting ({})",
                channel,
                configured_micro_steps
            );
            let _ = uart.select_stepper_of_axis(CoordSel::empty());
            Err(())
        }
    }

    async fn init_stepper(
        uart: &mut hwa::types::TrinamicUart,
        addr: u8,
        micro_steps_pow_of_2: u32,
        intpol: bool,
        current: Option<CurrentScale>,
    ) -> Result<(), TrinamicError> {
        #[cfg(feature = "trace-commands")]
        hwa::info!("[TrinamicController] configuring the driver on addr {}", addr);
        // In a block of its own: the writes do not take room in the future (RAM) beyond them
        // (e.g. along the read below)
        {
            let writes = RegWrites {
                chop: chop_conf(micro_steps_pow_of_2, intpol, current.map(|c| c.vsense)).into(),
                scales: current.map_or(0, |c| ihold_irun(c).into()),
                internal_reference: current.is_some(),
                sequence: match current {
                    Some(_) => Sequence::Configure,
                    None => Sequence::ConfigureVref,
                },
            };
            Self::write_registers(uart, addr, &writes).await?;
        }

        // The configuration is only trusted once read back: a write is not acknowledged (a driver
        // without VM, or a noisy line, silently drops it)
        if !TMC_INIT_VERIFY {
            return Ok(());
        }
        let chop_conf = tmc2209::reg::CHOPCONF::from(
            Self::read_raw(uart, addr, tmc2209::reg::Address::CHOPCONF).await?,
        );
        #[allow(unused_mut)]
        let mut matches = chop_conf.intpol() == intpol
            && u32::from(chop_conf.mres()) == micro_steps_pow_of_2
            && current.is_none_or(|c| chop_conf.vsense() == c.vsense);
        #[cfg(not(feature = "pulsed"))]
        {
            matches &= chop_conf.dedge();
        }
        if matches {
            #[cfg(feature = "trace-commands")]
            hwa::info!("[TrinamicController] Trinamic check for stepper {} is OK", addr);
            Ok(())
        } else {
            hwa::warn!("[TrinamicController] Trinamic check for stepper {} is BAD", addr);
            Err(TrinamicError::BadSettings)
        }
    }

    /// Writes the registers `writes`, in order, to the driver `slave_addr`: a datagram each. Stops
    /// at the first failure.
    ///
    /// An `async move` block rather than an `async fn`: the arguments are kept once in the future
    /// (an `async fn` keeps them twice), which is kept along the writes (RAM, in the task)
    fn write_registers<'a>(
        uart: &'a mut hwa::types::TrinamicUart,
        slave_addr: u8,
        writes: &'a RegWrites,
    ) -> impl core::future::Future<Output = Result<(), TrinamicError>> + 'a {
        async move {
            let mut next = 0;
            while let Some((register, data)) = writes.get(next) {
                next += 1;
                let request = tmc2209::WriteRequest::from_raw_data(slave_addr, register, data);
                Self::raw_write(uart, request.bytes()).await?;
            }
            Ok(())
        }
    }

    /// Reads the register `register` of the driver `slave_addr`: its value (to convert to the
    /// register type with `From<u32>`). Not generic, so its code is not repeated per register
    async fn read_raw(
        uart: &mut hwa::types::TrinamicUart,
        slave_addr: u8,
        register: tmc2209::reg::Address,
    ) -> Result<u32, TrinamicError> {
        #[cfg(feature = "trace-commands")]
        hwa::debug!("[TrinamicController] Send read request");
        Self::raw_write(uart, tmc2209::ReadRequest::from_addr(slave_addr, register).bytes()).await?;

        #[cfg(feature = "trace-commands")]
        hwa::debug!("[TrinamicController] Now reading response...");
        let mut buff = [0u8; 32];
        let mut reader = tmc2209::Reader::default();
        let reception_deadline = Instant::now() + embassy_time::Duration::from_secs(1);
        loop {
            if Instant::now() > reception_deadline {
                hwa::debug!("[TrinamicController] Reception deadline expired!");
                return Err(TrinamicError::Timeout);
            }
            use hwa::traits::TrinamicUartTrait;
            match uart.read_until_idle(&mut buff).await {
                Ok(num_bytes_read) => {
                    if num_bytes_read > 0 {
                        #[cfg(feature = "trace-commands")]
                        hwa::debug!("[TrinamicController] UART read {} bytes", num_bytes_read);
                        match reader.read_response(&buff[0..num_bytes_read]) {
                            (_n, Some(response)) => {
                                // The answer of the register asked (as `ReadResponse::register`)
                                return match response.reg_addr() {
                                    Ok(answered) if answered == register => {
                                        #[cfg(feature = "native")]
                                        hwa::debug!("response[0]. l={} : {:?} = {:#010x}", _n, register, response.data_u32());
                                        Ok(response.data_u32())
                                    }
                                    _ => Err(TrinamicError::ReadError),
                                };
                            }
                            (_n, None) => {
                                // Only formatted when it is logged: the formatting of `awaiting`
                                // is code (flash) for nothing otherwise
                                #[cfg(any(feature = "with-log", feature = "with-defmt"))]
                                {
                                    use core::fmt::Write;
                                    let mut x = crate::processing::LineBuf::<48>::new();
                                    let _ = write!(x, "{:?}", reader.awaiting());
                                    hwa::warn!(
                                        "[TrinamicController] Uncompleted. (readed {}: {:?}) awaiting {}",
                                        _n,
                                        &buff[0..num_bytes_read],
                                        x.as_str()
                                    );
                                }
                            }
                        }
                    }
                }
                Err(SerialError::Timeout) => {
                    //hwa::trace!("Frame lost");
                    // Lost one frame.
                    // Continue until [reception_timeout]
                }
                Err(_err) => {
                    hwa::error!(
                        "[TrinamicController] Read error reading trinamic: {:?}",
                        _err
                    );
                    return Err(TrinamicError::ReadError);
                }
            }
        }
    }

    /// Writes the datagram `bytes`. An `async move` block (see [Self::write_registers])
    pub fn raw_write<'a>(
        uart: &'a mut hwa::types::TrinamicUart,
        bytes: &'a [u8],
    ) -> impl core::future::Future<Output = Result<(), TrinamicError>> + 'a {
        async move {
            #[cfg(feature = "trace-commands")]
            hwa::debug!("[TrinamicController] sending {:?}", bytes);
            use hwa::traits::TrinamicUartTrait;
            uart.write(bytes)
                .await
                .map_err(|_| TrinamicError::WriteError)?;
            let _ = uart.flush().await.map_err(|_| TrinamicError::WriteError)?;
            Ok(())
        }
    }
}

/// Convert the number of microsteps (1, 2, 4,...) to the proper TMC setting
fn to_tmc_micro_steps(num_microsteps: u16) -> Result<u32, ()> {
    match num_microsteps {
        1 => Ok(8),
        2 => Ok(7),
        4 => Ok(6),
        8 => Ok(5),
        16 => Ok(4),
        32 => Ok(3),
        64 => Ok(2),
        128 => Ok(1),
        256 => Ok(0), // Weird, but that's what TMC datasheet says
        _ => Err(()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Datagrams written to the driver of X so far (its interface counter, IFCNT)
    #[cfg(all(feature = "native", feature = "with-x-axis"))]
    async fn x_writes(tmc: &mut TrinamicController) -> u8 {
        use hwa::traits::TrinamicUartTrait;
        let address = tmc.uart.get_tmc_address(CoordSel::X).unwrap();
        tmc.uart.select_stepper_of_axis(CoordSel::X).unwrap();
        let ifcnt = tmc2209::reg::IFCNT::from(
            TrinamicController::read_raw(&mut tmc.uart, address, tmc2209::reg::Address::IFCNT).await.unwrap(),
        );
        let _ = tmc.uart.select_stepper_of_axis(CoordSel::empty());
        ifcnt.get()
    }

    /// `M907` writes only what changes (each datagram takes ~20 ms on the SKR Mini E3): nothing for
    /// the same current, the scales alone within a sense voltage range, two registers across ranges,
    /// and the whole sequence for a driver on its VREF current (the simulator board sets none)
    #[cfg(all(feature = "native", feature = "with-x-axis"))]
    #[futures_test::test]
    async fn the_current_registers_are_written_only_when_they_change() {
        let cfg = hwa::controllers::MotionConfig::new(hwa::make_static_sync_controller!(
            "MotionConfig",
            hwa::SyncStandardStrategy<hwa::SyncCsMutexType, hwa::controllers::MotionConfigContent>,
            hwa::controllers::MotionConfigContent::new()
        ));
        cfg.apply_defaults();
        let mut tmc = TrinamicController::new(hwa::types::TrinamicUart::new(), cfg.clone());
        tmc.init().await.expect("the simulated drivers are configured");
        let mut expected = [(580u16, 4u8), (580, 0), (600, 1), (1200, 2), (580, 2), (430, 1)].into_iter();
        while let Some((ma, writes)) = expected.next() {
            cfg.update_motor_current_ma(&hwa::math::TVector::new().with_coord(CoordSel::X, Some(ma)));
            let before = x_writes(&mut tmc).await;
            tmc.apply_currents(CoordSel::X).await.expect("applied");
            assert_eq!(x_writes(&mut tmc).await.wrapping_sub(before), writes, "M907 X{}", ma);
        }
    }

    /// A micro-stepping the drivers do not have (not a power of two up to 256) leaves every driver
    /// unconfigured, and its run current unwritten, without a word on the UART: the simulated
    /// drivers, shared with the integration scenarios running meanwhile, are not touched
    #[cfg(all(feature = "native", feature = "with-x-axis"))]
    #[futures_test::test]
    async fn an_invalid_micro_stepping_leaves_the_drivers_unconfigured() {
        let cfg = hwa::controllers::MotionConfig::new(hwa::make_static_sync_controller!(
            "MotionConfig",
            hwa::SyncStandardStrategy<hwa::SyncCsMutexType, hwa::controllers::MotionConfigContent>,
            hwa::controllers::MotionConfigContent::new()
        ));
        cfg.apply_defaults();
        let mut axes = CoordSel::empty();
        for axis in TMC_AXES.iter().copied() {
            axes.set(axis, true);
        }
        cfg.set_micro_steps_per_axis(cfg.get_micro_steps().with_coord(axes, Some(3)));
        let mut tmc = TrinamicController::new(hwa::types::TrinamicUart::new(), cfg.clone());
        assert!(
            matches!(tmc.init().await, Err(TrinamicError::Unconfigured(failed)) if failed == axes),
            "every driver is reported unconfigured"
        );
        assert_eq!(tmc.applied, [None; 4], "no run current is known to be applied");
        cfg.update_motor_current_ma(&hwa::math::TVector::new().with_coord(axes, Some(580)));
        assert!(
            matches!(tmc.apply_currents(axes).await, Err(TrinamicError::Unconfigured(failed)) if failed == axes),
            "the run currents can not be written"
        );
    }

    #[test]
    fn the_micro_steppings_of_the_drivers() {
        // MRES: 256 micro-steps is 0, a full step 8
        let table = [(256u16, 0u32), (128, 1), (64, 2), (32, 3), (16, 4), (8, 5), (4, 6), (2, 7), (1, 8)];
        for (micro_steps, mres) in table {
            assert_eq!(to_tmc_micro_steps(micro_steps), Ok(mres), "{} micro-steps", micro_steps);
        }
        for invalid in [0u16, 3, 12, 100, 512] {
            assert!(to_tmc_micro_steps(invalid).is_err(), "{} micro-steps", invalid);
        }
    }

    #[test]
    fn a_driver_is_healthy_when_nothing_is_reported() {
        let healthy = TrinamicHealth { reset: CoordSel::empty(), fault: CoordSel::empty(), unanswered: CoordSel::empty() };
        assert!(healthy.is_ok());
        for (reset, fault, unanswered) in [(true, false, false), (false, true, false), (false, false, true)] {
            let pick = |set: bool| if set { CoordSel::X } else { CoordSel::empty() };
            let health = TrinamicHealth { reset: pick(reset), fault: pick(fault), unanswered: pick(unanswered) };
            assert!(!health.is_ok(), "reset {} fault {} unanswered {}", reset, fault, unanswered);
        }
    }

    #[test]
    fn current_scale_as_marlin() {
        // Marlin (TMCStepper `rms_current`) with R_sense 0.11 Ω and HOLD_MULTIPLIER 0.5: the low
        // currents in the high sensitivity range (CS < 16 in the low one)
        let scale = |ma| CurrentScale::from_rms_ma(ma, 0.11, 0.5);
        assert_eq!(scale(580), CurrentScale { vsense: true, irun: 17, ihold: 8 });
        assert_eq!(scale(800), CurrentScale { vsense: true, irun: 25, ihold: 12 });
        assert_eq!(scale(1200), CurrentScale { vsense: false, irun: 20, ihold: 10 });
        // Prusa's MK3 profiles (`M907 E430` while printing, `M907 E538` at the end)
        assert_eq!(scale(430), CurrentScale { vsense: true, irun: 13, ihold: 6 });
        assert_eq!(scale(538), CurrentScale { vsense: true, irun: 16, ihold: 8 });
        // Capped to the full scale
        assert_eq!(scale(3000).irun, 31);
    }

    #[test]
    fn the_drivers_interpolate_the_micro_steps() {
        // Every axis, the extruder included, as TMC_INTERPOLATE_ALL_AXES says
        #[cfg(feature = "with-e-axis")]
        assert_eq!(interpolates(CoordSel::E), TMC_INTERPOLATE_ALL_AXES);
        #[cfg(feature = "with-x-axis")]
        assert_eq!(interpolates(CoordSel::X), TMC_INTERPOLATE_ALL_AXES);
        #[cfg(feature = "with-z-axis")]
        assert_eq!(interpolates(CoordSel::Z), TMC_INTERPOLATE_ALL_AXES);
    }
}
