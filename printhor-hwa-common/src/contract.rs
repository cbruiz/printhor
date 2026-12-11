//! This module contains the interface contract of HWI boards
use crate as hwa;
use core::future;
#[allow(unused)]
use hwa::traits;

/// Whether the X end-stop is at the maximum of the travel, the right end: the nozzle is at the
/// rightmost X when it triggers (see [HwiContract::HOMING_TO_MAX])
#[cfg(feature = "with-x-axis")]
#[const_env::env_item("X_HOME_TO_MAX")]
const X_HOME_TO_MAX: bool = false;

/// Whether the Y end-stop is at the maximum of the travel: the nozzle is over the back edge of the
/// bed when it triggers (on a moving bed printer, the bed is then at the front). An end-stop that
/// triggers with the nozzle over the front edge of the bed (a moving bed at the back) is at the
/// minimum (see [HwiContract::HOMING_TO_MAX])
#[cfg(feature = "with-y-axis")]
#[const_env::env_item("Y_HOME_TO_MAX")]
const Y_HOME_TO_MAX: bool = false;

/// `value`, or `first` when it is negative: a parameter of an extra hot-end not set takes that of
/// the first one
#[allow(dead_code)]
const fn or_first(value: f32, first: f32) -> f32 {
    if value < 0.0 { first } else { value }
}

/// The thermistor (beta, nominal resistance at 25 ºC, pull-up) and the PID (Kp, Ki, Kd) of the
/// hot-end of the extruder T1: negative (not set), those of the first hot-end (see
/// [HwiContract::HOT_END_1_THERM_BETA])
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_1_THERM_BETA")]
const HOT_END_1_THERM_BETA: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_1_THERM_NOMINAL_RESISTANCE")]
const HOT_END_1_THERM_NOMINAL_RESISTANCE: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_1_THERM_PULL_UP_RESISTANCE")]
const HOT_END_1_THERM_PULL_UP_RESISTANCE: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_1_PID_KP")]
const HOT_END_1_PID_KP: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_1_PID_KI")]
const HOT_END_1_PID_KI: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_1_PID_KD")]
const HOT_END_1_PID_KD: f32 = -1.0;
/// The thermistor (beta, nominal resistance at 25 ºC, pull-up) and the PID (Kp, Ki, Kd) of the
/// hot-end of the extruder T2: negative (not set), those of the first hot-end (see
/// [HwiContract::HOT_END_2_THERM_BETA])
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_2_THERM_BETA")]
const HOT_END_2_THERM_BETA: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_2_THERM_NOMINAL_RESISTANCE")]
const HOT_END_2_THERM_NOMINAL_RESISTANCE: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_2_THERM_PULL_UP_RESISTANCE")]
const HOT_END_2_THERM_PULL_UP_RESISTANCE: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_2_PID_KP")]
const HOT_END_2_PID_KP: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_2_PID_KI")]
const HOT_END_2_PID_KI: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_2_PID_KD")]
const HOT_END_2_PID_KD: f32 = -1.0;
/// The thermistor (beta, nominal resistance at 25 ºC, pull-up) and the PID (Kp, Ki, Kd) of the
/// hot-end of the extruder T3: negative (not set), those of the first hot-end (see
/// [HwiContract::HOT_END_3_THERM_BETA])
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_3_THERM_BETA")]
const HOT_END_3_THERM_BETA: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_3_THERM_NOMINAL_RESISTANCE")]
const HOT_END_3_THERM_NOMINAL_RESISTANCE: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_3_THERM_PULL_UP_RESISTANCE")]
const HOT_END_3_THERM_PULL_UP_RESISTANCE: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_3_PID_KP")]
const HOT_END_3_PID_KP: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_3_PID_KI")]
const HOT_END_3_PID_KI: f32 = -1.0;
#[cfg(feature = "with-hot-end")]
#[const_env::env_item("HOT_END_3_PID_KD")]
const HOT_END_3_PID_KD: f32 = -1.0;

/// The default of [HwiContract::HOMING_TO_MAX], from `X_HOME_TO_MAX` and `Y_HOME_TO_MAX`
#[allow(dead_code)]
const HOMING_TO_MAX_FROM_ENV: hwa::CoordSel = const {
    #[allow(unused_mut)]
    let mut axes = hwa::CoordSel::empty();
    #[cfg(feature = "with-x-axis")]
    if X_HOME_TO_MAX {
        axes = axes.union(hwa::CoordSel::X);
    }
    #[cfg(feature = "with-y-axis")]
    if Y_HOME_TO_MAX {
        axes = axes.union(hwa::CoordSel::Y);
    }
    axes
};

/// Whether the DIR signal of the X motor is inverted (see [HwiContract::STEPPER_DIR_INVERTED]):
/// right when `G1 X+` moves the head to the right
#[cfg(feature = "with-x-axis")]
#[const_env::env_item("INVERT_X_DIR")]
const INVERT_X_DIR: bool = false;
/// Whether the DIR signal of the Y motor is inverted (see [HwiContract::STEPPER_DIR_INVERTED]):
/// right when `G1 Y+` moves the nozzle towards the back of the bed (a moving bed comes towards
/// the front)
#[cfg(feature = "with-y-axis")]
#[const_env::env_item("INVERT_Y_DIR")]
const INVERT_Y_DIR: bool = false;
/// Whether the DIR signal of the Z motor is inverted (see [HwiContract::STEPPER_DIR_INVERTED]):
/// right when `G1 Z+` moves the nozzle away from the bed
#[cfg(feature = "with-z-axis")]
#[const_env::env_item("INVERT_Z_DIR")]
const INVERT_Z_DIR: bool = false;
/// Whether the DIR signal of the extruder motor is inverted (see
/// [HwiContract::STEPPER_DIR_INVERTED]): right when `G1 E+` pushes the filament into the hot-end
#[cfg(feature = "with-e-axis")]
#[const_env::env_item("INVERT_E_DIR")]
const INVERT_E_DIR: bool = false;

/// The default of [HwiContract::STEPPER_DIR_INVERTED], from `INVERT_X_DIR`, `INVERT_Y_DIR`,
/// `INVERT_Z_DIR` and `INVERT_E_DIR`
#[allow(dead_code)]
const STEPPER_DIR_INVERTED_FROM_ENV: hwa::CoordSel = const {
    #[allow(unused_mut)]
    let mut motors = hwa::CoordSel::empty();
    #[cfg(feature = "with-x-axis")]
    if INVERT_X_DIR {
        motors = motors.union(hwa::CoordSel::X);
    }
    #[cfg(feature = "with-y-axis")]
    if INVERT_Y_DIR {
        motors = motors.union(hwa::CoordSel::Y);
    }
    #[cfg(feature = "with-z-axis")]
    if INVERT_Z_DIR {
        motors = motors.union(hwa::CoordSel::Z);
    }
    #[cfg(feature = "with-e-axis")]
    if INVERT_E_DIR {
        motors = motors.union(hwa::CoordSel::E);
    }
    motors
};

/// Whether the signal of each end-stop is inverted (see [HwiContract::ENDSTOP_INVERTED])
#[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
#[const_env::env_item("X_ENDSTOP_INVERTED")]
const X_ENDSTOP_INVERTED: bool = false;
#[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
#[const_env::env_item("Y_ENDSTOP_INVERTED")]
const Y_ENDSTOP_INVERTED: bool = false;
#[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
#[const_env::env_item("Z_ENDSTOP_INVERTED")]
const Z_ENDSTOP_INVERTED: bool = false;

/// The default of [HwiContract::ENDSTOP_INVERTED], from `X_ENDSTOP_INVERTED`, `Y_ENDSTOP_INVERTED`
/// and `Z_ENDSTOP_INVERTED`
#[allow(dead_code)]
const ENDSTOP_INVERTED_FROM_ENV: hwa::CoordSel = const {
    #[allow(unused_mut)]
    let mut axes = hwa::CoordSel::empty();
    #[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
    if X_ENDSTOP_INVERTED {
        axes = axes.union(hwa::CoordSel::X);
    }
    #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
    if Y_ENDSTOP_INVERTED {
        axes = axes.union(hwa::CoordSel::Y);
    }
    #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
    if Z_ENDSTOP_INVERTED {
        axes = axes.union(hwa::CoordSel::Z);
    }
    axes
};

/// All boards must export a struct Called `Contract` at crate level implementing this trait
pub trait HwiContract: Sized {
    //#region "Global common constants"

    const FIRMWARE_NAME: &'static str = "PrinThor";
    const FIRMWARE_VERSION: &'static str = env!("CARGO_PKG_VERSION");
    const FIRMWARE_URL: &'static str = "https://github.com/cbruiz/printhor";
    const MACHINE_UUID: &'static str = "00000000-0000-0000-0000-000000000000";

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-e-axis")] {
            /// [hwa::NUM_EXTRUDERS], as `M115` reports it (`EXTRUDER_COUNT:`)
            const EXTRUDER_COUNT: &'static str = match hwa::NUM_EXTRUDERS {
                1 => "1",
                2 => "2",
                3 => "3",
                4 => "4",
                5 => "5",
                6 => "6",
                7 => "7",
                _ => "8",
            };
        }
        else {
            const EXTRUDER_COUNT: &'static str = "0";
        }
    }

    //#endregion

    //#region "Board specific constants"

    /// The machine descriptive type
    const MACHINE_TYPE: &'static str;
    /// The machine bord name/model
    const MACHINE_BOARD: &'static str;
    /// The machine processor model
    const MACHINE_PROCESSOR: &'static str;
    /// The frequency at which MCU runs. Needed for computing motion_control ISR
    ///
    /// In native (std), embassy-executor is hard-coded to 1GHz
    const PROCESSOR_SYS_CK_MHZ: u32;

    /// The target [hwa::CommChannel] for M117 (display)
    const DISPLAY_CHANNEL: hwa::CommChannel = hwa::CommChannel::Internal;

    /// The target [hwa::CommChannel] for M118 (host)
    const HOST_CHANNEL: hwa::CommChannel = hwa::CommChannel::Internal;

    //#endregion

    //#region "WatchDog settings"

    /// Defines a timeout value for the watchdog timer in micro-seconds.
    /// This value is crucial for ensuring the system can recover from
    /// unexpected states by triggering a system reset or another defined
    /// recovery action if the system becomes unresponsive. The timeout value
    /// should be carefully chosen based on:
    ///
    /// 1. **System Responsiveness Needs**: A shorter timeout is useful for
    ///    highly responsive systems, ensuring quick recovery.
    /// 2. **Processing Time**: Consider the maximum time a valid operation
    ///    might need to complete. Timeout should be long enough to avoid
    ///    unnecessary resets during normal operation.
    /// 3. **Resource Constraints**: A longer timeout might be needed for
    ///    systems with limited processing power or more complex tasks.
    ///
    /// Modify this value as per the requirements of your specific application.
    const WATCHDOG_TIMEOUT_US: u32;

    //#endregion

    //#region "Memory management/tracking settings"

    /// The size of the heap in bytes.
    /// By convention, 0 means no heap
    const MAX_HEAP_SIZE_BYTES: usize;

    /// The maximum expected allocation by hwa and hwi statics
    const MAX_EXPECTED_STATIC_ALLOC_BYTES: usize;

    fn heap_current_size() -> usize {
        0
    }

    fn stack_reservation_current_size() -> usize {
        printhor_hwa_utils::stack_allocation_get()
    }

    //#endregion

    //#region "Feature [with-motion] settings"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {

            /// The world unit magnitude. by default: mm
            #[const_env::env_item("WORLD_UNIT_MAGNITUDE")]
            const WORLD_UNIT_MAGNITUDE: &'static str = "mm";

            /// The (work)space unit magnitude. by default: mm
            #[const_env::env_item("SPACE_UNIT_MAGNITUDE")]
            const SPACE_UNIT_MAGNITUDE: &'static str = "mm";

            /// The physical unit magnitude. by default: mm
            #[const_env::env_item("PHYSICAL_UNIT_MAGNITUDE")]
            const PHYSICAL_UNIT_MAGNITUDE: &'static str = "mm";

            // Units convention of the geometry parameters (the postfix of their names):
            //
            // - `_WU` (World Units): a magnitude of the machine itself, not tied to any reference
            //   point: the world size, the physical distance from the homing point to the world
            //   origin.
            // - `_FU` (Frame Units): a coordinate (or a displacement) relative to the logical origin
            //   `(0, 0, 0, ...)` (what `G0 X0 Y0 Z0` addresses), which the home offset places from the
            //   world origin. Same magnitude ([hwa::HwiContract::WORLD_UNIT_MAGNITUDE]).
            //
            // See `doc/COORDINATE_SYSTEM.md`.

            /// World size in Frame Units ([hwa::HwiContract::WORLD_UNIT_MAGNITUDE]): the travel of
            /// each axis, from its minimum to its maximum, which is the printable (machinable,
            /// engravable) area. The soft end-stops bound the frame coordinates to
            /// `[DEFAULT_WORLD_ORIGIN_WU, DEFAULT_WORLD_ORIGIN_WU + DEFAULT_WORLD_SIZE_FU]`
            /// (shifted by the home offset, [hwa::HwiContract::DEFAULT_HOME_OFFSET_FU]).
            const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real>;

            /// World center in Frame Units ([hwa::HwiContract::WORLD_UNIT_MAGNITUDE]): the reference
            /// point of the kinematics, as a coordinate of the frame.
            ///
            /// - Robot kinematics (anthropomorphic, the legs of a quadruped): the frame coordinates
            ///   are relative to it, the kinematics receives `frame + center` (`G0 X0 Y0 Z0` is the
            ///   tool at the center, the rest pose).
            /// - Cartesian and Core-XY: the kinematics computes no position from it. It places the bed
            ///   for the bed mesh (`G29`, `with-mesh-leveling`): the world size box around it, within
            ///   which the probed area is. By convention it is the center of the world size box, from
            ///   the logical origin: `DEFAULT_WORLD_SIZE_FU / 2 - DEFAULT_HOME_OFFSET_FU`.
            const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real>;

            /// Offset to origin in World Units ([hwa::HwiContract::WORLD_UNIT_MAGNITUDE]): the
            /// physical distance from the point of minimum travel of each axis, the homing point, to
            /// the world origin `(0, 0, 0, ...)`: the world (native) coordinate of the homing point.
            /// An end-stop at
            /// the minimum is there; for an axis homed towards its maximum (see
            /// [hwa::HwiContract::HOMING_TO_MAX]) it is still the minimum of its travel, and its
            /// end-stop is at this point plus the world size ([hwa::HwiContract::DEFAULT_WORLD_SIZE_FU]).
            ///
            /// By default, 0 on every motion axis (all but E), overridable at build time with
            /// `DEFAULT_WORLD_ORIGIN_WU_<AXIS>` on every board.
            const DEFAULT_WORLD_ORIGIN_WU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_WORLD_ORIGIN_WU", all=0.0)
            };

            /// Default home offset (`M206`) in Frame Units: where the logical origin of the machine
            /// (X0 Y0 Z0, the origin of every Frame Units value) is, from the world origin. Applied as
            /// Marlin's `M206`: logical coordinate = world (native) coordinate + offset. Applied at boot
            /// and by `M502`; `M500` persists a changed one. By default, 0 on every motion axis (all
            /// but E), overridable at build time with `DEFAULT_HOME_OFFSET_FU_<AXIS>` on every board.
            const DEFAULT_HOME_OFFSET_FU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_HOME_OFFSET_FU", all=0.0)
            };

            /// The world axes whose end-stop is at the maximum of their travel, homed towards it
            /// (Marlin's `X_HOME_DIR 1`, `Y_HOME_DIR 1`). Only X and Y: Z is always homed
            /// downwards (its end-stop, or the probe). By default, from the build time
            /// environment variables `X_HOME_TO_MAX` and `Y_HOME_TO_MAX` (`false` by default).
            ///
            /// The end-stops are always world (tool) axes, also on Core-XY: the X end-stop is
            /// triggered by the X of the head, whatever motors move it. Their side is where the
            /// tool is over the work when they trigger, not which way a part of the machine moves
            /// to reach them: on a moving bed printer, the usual Y end-stop triggers with the bed
            /// at the back, the nozzle over the front edge of the bed, which is the minimum of Y.
            ///
            /// The homing moves the tool towards that side through the motors, so it depends on
            /// their direction too: a homing that runs away from the end-stop is a motor turning
            /// the wrong way ([hwa::HwiContract::STEPPER_DIR_INVERTED]), not an end-stop on the
            /// other side. Moving the end-stop to the other side instead would mirror the axis
            /// (every coordinate measured from the wrong end).
            const HOMING_TO_MAX: hwa::CoordSel = HOMING_TO_MAX_FROM_ENV;

            /// The motors whose DIR signal is inverted (as Marlin's `INVERT_X_DIR`...), on top of
            /// what the board does: forward is the DIR level the board applies unless inverted
            /// here. It depends on how each motor is wired. By default, from the build time
            /// environment variables `INVERT_X_DIR`, `INVERT_Y_DIR`, `INVERT_Z_DIR` and
            /// `INVERT_E_DIR` (`false` by default). A board that inverts the signals by itself
            /// (from the same variables) overrides it with none.
            ///
            /// Forward is the positive direction of the tool relative to the work (see
            /// `doc/COORDINATE_SYSTEM.md`): `X+` the head to the right, `Y+` the nozzle towards the
            /// back of the bed (so a moving bed comes towards the front), `Z+` the nozzle away from
            /// the bed, `E+` extrusion. Check it before the first homing, with a short relative
            /// move (`G91`, `G1 Y10`): a homing with a motor inverted runs away from its end-stop.
            ///
            /// These are motors, not world axes: on Core-XY, X is the motor A (`X + Y`) and Y the
            /// motor B (`X - Y`). See `hwa::kinematics::core_xy` for how to check the wiring.
            const STEPPER_DIR_INVERTED: hwa::CoordSel = STEPPER_DIR_INVERTED_FROM_ENV;

            /// The extruders the board drives: an E driver each (and a hot-end heater and
            /// thermistor each, with `with-hot-end`). [hwa::NUM_EXTRUDERS] cannot exceed it. One
            /// by default: a board with more drives the steps of the extra E motors (see
            /// `hwa::traits::StepActuatorTrait::select_extruder`) and maps their heaters
            #[cfg(feature = "with-e-axis")]
            const MAX_EXTRUDERS: usize = 1;

            /// The end-stops whose signal is inverted, as Marlin's `X_MIN_ENDSTOP_INVERTING`...: the
            /// board reads a triggered end-stop as a high level (a normally open switch to the
            /// signal, an optical or Hall sensor that pulls up), and an inverted one as a low level
            /// (a normally closed switch, the safer wiring: a broken wire stops the axis). It
            /// depends on the switch and its wiring. By default, from the build time environment
            /// variables `X_ENDSTOP_INVERTED`, `Y_ENDSTOP_INVERTED` and `Z_ENDSTOP_INVERTED`
            /// (`false` by default). `M119` reports the result: an end-stop TRIGGERED while nothing
            /// presses it is inverted.
            const ENDSTOP_INVERTED: hwa::CoordSel = ENDSTOP_INVERTED_FROM_ENV;

            /// Default tool to probe offset (`M851`) in Frame Units: the probe position relative to
            /// the nozzle tip, as Marlin's `NOZZLE_TO_PROBE_OFFSET` (a negative Z is a probe that
            /// triggers below the nozzle tip); on a machine without a nozzle, relative to its tool
            /// tip (the laser or the spindle). Applied at boot and by `M502`; `M500` persists a
            /// changed one. By default, 0 on every motion axis (all but E), overridable at build
            /// time with `DEFAULT_PROBE_OFFSET_FU_<AXIS>` on every board.
            const DEFAULT_PROBE_OFFSET_FU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_PROBE_OFFSET_FU", all=0.0)
            };

            /// Default laser/spindle tool offset (`M218`) in Frame Units, on an FDM machine with a
            /// laser or a spindle: the tip of that tool (the focus of the laser, the end of the
            /// bit) relative to the probe, where it triggers (`with-probe`: from the nozzle tip, the
            /// probe offset [Self::DEFAULT_PROBE_OFFSET_FU] plus this one), or relative to the
            /// nozzle tip without a probe, as Marlin's `HOTEND_OFFSET` of a second tool (a negative
            /// Z is a tip below the probe, or the nozzle tip). Both the laser or the spindle and the
            /// probe are fixed to the carriage, the nozzle tip is not: a new nozzle, its probe Z
            /// offset measured again, leaves this offset right. The laser/spindle is the tool after
            /// the extruders (`T<NUM_EXTRUDERS>`, `T1` with one): once selected, the G-code
            /// positions are those of its tip (`G0 X0 Y0 Z0` puts it at the origin); `T0` selects
            /// the nozzle again. Applied at boot and by `M502`; `M500` persists a changed one. By
            /// default, 0 on every motion axis, overridable at build time with
            /// `DEFAULT_LASER_SPINDLE_OFFSET_FU_<AXIS>` on every board.
            #[cfg(all(feature = "with-e-axis", feature = "with-laser-or-spindle"))]
            const DEFAULT_LASER_SPINDLE_OFFSET_FU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_LASER_SPINDLE_OFFSET_FU", all=0.0)
            };

            /// The Z probe point in Frame Units: the X, Y where the probe touches the bed to home Z, as
            /// Marlin's `Z_SAFE_HOMING_X_POINT` / `Z_SAFE_HOMING_Y_POINT`: the head goes to this point
            /// minus the probe offset ([hwa::HwiContract::DEFAULT_PROBE_OFFSET_FU]), within the travel
            /// (`G28` then parks it at the start of the X/Y travel). An axis without a
            /// value: the center of its travel (none by default). Overridable at build time with
            /// `DEFAULT_Z_PROBE_POINT_FU_X` / `_Y` on every board.
            #[cfg(feature = "with-probe")]
            const DEFAULT_Z_PROBE_POINT_FU: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "DEFAULT_Z_PROBE_POINT_FU")
            };

            /// Homing feed rate of each axis (World Units / second), as Marlin's
            /// `HOMING_FEEDRATE_MM_M` (divided by 60): the fast approach to the end-stop and the
            /// other homing moves of the axis. The slow (fine) approach is this rate divided by
            /// the bump divisor (2 for X and Y, 4 for Z, as Marlin's `HOMING_BUMP_DIVISOR`).
            ///
            /// A move with an axis without a rate (none by default) homes at fixed step rates
            /// instead (whatever the steps per unit): 2000 steps/s, and 1000 steps/s the slow
            /// approach of X and Y; 1000 steps/s the descent of Z and 250 steps/s its slow one.
            ///
            /// The homing moves have no acceleration ramp: the motors start (and stop) at once
            /// at this rate, so it must be within their start-stop range. Settable at build time
            /// per axis with `HOMING_FEED_RATE_PS_<AXIS>` on every board.
            const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS")
            };

            /// Speed-up of the step clock of the homing moves (1: the step frequencies of the homing
            /// sequence as they are).
            ///
            /// Only meant for simulators, where the time of the homing moves is wall time spent by
            /// tests: the very same steps and end-stop checks are run, faster. Real boards must keep
            /// the default (the multiplication by a constant 1 is optimized away).
            const HOMING_STEP_FREQUENCY_SCALE: u64 = 1;

            /// Transforms a World position to (Work)space position. By default, identity transform applied
            ///
            /// Parameters:
            ///
            /// - `world_pos`: The world position.
            fn project_to_space(&self, _world_pos: &hwa::math::TVector<hwa::math::Real>) -> Result<hwa::math::TVector<hwa::math::Real>, ()> {
                cfg_if::cfg_if! {
                    if #[cfg(feature = "with-motion-core-xy-kinematics")] {
                        hwa::trace!("Using core-xy transformer to project world {:?} to space", _world_pos);
                        use hwa::kinematics::WorldToSpaceTransformer;
                        const TRANSFORMER: hwa::kinematics::core_xy::DefaultTransformer = hwa::kinematics::core_xy::DefaultTransformer;
                        TRANSFORMER.project_to_space(_world_pos)
                    }
                    else {
                        hwa::trace!("Using cartessian transformer to project world {:?} to space", _world_pos);
                        // Assuming #[cfg(feature = "with-motion-cartessian-kinematics")]
                        use hwa::kinematics::WorldToSpaceTransformer;
                        const TRANSFORMER: hwa::kinematics::cartessian::DefaultTransformer = hwa::kinematics::cartessian::DefaultTransformer;
                        TRANSFORMER.project_to_space(_world_pos)
                    }
                }

            }

            /// Transforms a (Work)space position to World position. By default, identity transform applied
            ///
            /// Parameters:
            ///
            /// - `space_pos`: The world position.
            fn project_to_world(&self, _space_pos: &hwa::math::TVector<hwa::math::Real>) -> Result<hwa::math::TVector<hwa::math::Real>, ()> {
                cfg_if::cfg_if! {
                    if #[cfg(feature = "with-motion-core-xy-kinematics")] {
                        use hwa::kinematics::WorldToSpaceTransformer;
                        hwa::trace!("Using core-xy transformer to project space {:?} to world", _space_pos);
                        const TRANSFORMER: hwa::kinematics::core_xy::DefaultTransformer = hwa::kinematics::core_xy::DefaultTransformer;
                        TRANSFORMER.project_to_world(_space_pos)
                    }
                    else {
                        // Assuming #[cfg(feature = "with-motion-cartessian-kinematics")]
                        use hwa::kinematics::WorldToSpaceTransformer;
                        hwa::trace!("Using cartessian transformer to project space {:?} to world", _space_pos);
                        const TRANSFORMER: hwa::kinematics::cartessian::DefaultTransformer = hwa::kinematics::cartessian::DefaultTransformer;
                        TRANSFORMER.project_to_world(_space_pos)
                    }
                }
            }

            /// Returns the reachable world position closest to `world_pos`.
            /// Identity by default (unbounded / box-bounded kinematics).
            fn clamp_to_workspace(&self, world_pos: &hwa::math::TVector<hwa::math::Real>) -> hwa::math::TVector<hwa::math::Real> {
                *world_pos
            }

            /// Apply calculated min speed boundaries
            const CLAMP_MIN_SPEED: bool = true;
            /// Apply calculated max feed rate boundaries (overridable at build time)
            #[const_env::env_item("CLAMP_MAX_FEED_RATE")]
            const CLAMP_MAX_FEED_RATE: bool = true;

            /// The most steps per second the board's stepping keeps up with, all the motors (and
            /// the extruders) together (overridable at build time). The planner caps the speed of
            /// every move so that the steps of its motors add up to this rate at most: a diagonal
            /// gets half of it on each axis, as two motors whose steps fall apart cost the stepping
            /// as much as one motor at twice the rate. Faster, the step engine falls behind its
            /// train: the train stops and starts again (the motors stutter) and its interrupt, at
            /// the highest priority, leaves the rest of the firmware without CPU (the host goes
            /// unanswered) until the move ends. `0`: no cap, the per axis limits (`M203`) alone,
            /// which the tick of the step ticker bounds (a step per tick)
            #[const_env::env_item("MAX_STEP_RATE")]
            const MAX_STEP_RATE: u32 = 0;

            /// Max distance between a curve (G2/G3/G5) and the linear segments approximating it, in
            /// steps of the finest XY axis (overridable at build time). The step lattice itself adds
            /// up to ~0.71 steps (half a step per axis), so 0.2 keeps the path within one step of the
            /// curve. The number of segments of the arcs below `1 / (8 · tolerance)` of radius (50 mm
            /// at 0.2 step of 12.5 µm; above it, the 1 mm segments already fit) goes as
            /// `1 / √tolerance`: the boards without FPU, whose planner cannot keep up with arc-fitted
            /// G-code, take 1 step (~2.2 times fewer moves; 12.5 µm at 80 steps/mm, as PrusaSlicer's
            /// `gcode_resolution`, still finer than Marlin's and Klipper's fixed 1 mm segments). The
            /// path stays within `tolerance + 0.8` steps of the curve (integration test T29)
            #[cfg(any(feature = "with-arcs", feature = "with-beziers"))]
            #[const_env::env_item("ARC_CHORD_TOLERANCE_STEPS")]
            const ARC_CHORD_TOLERANCE_STEPS: f32 = 0.2;

            /// The speed of the head (mm/s) at which the layer fan in dynamic mode (`M106 D1`)
            /// reaches full power (overridable at build time). Its `M106` power is the minimum, and
            /// along the moves that extrude it rises linearly with the speed of the head, up to full
            /// power at this speed and above. 200 mm/s: the top print speed of PrusaSlicer's
            /// profiles for the MK3 (its infill)
            #[cfg(feature = "with-fan-layer")]
            #[const_env::env_item("FAN_LAYER_FULL_POWER_SPEED_PS")]
            const FAN_LAYER_FULL_POWER_SPEED_PS: f32 = 200.0;

            /// Default max speed in Physical Units / second
            const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real>;
            /// Default max speed in physical units by second
            const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real>;
            /// Default max speed in physical units by second
            const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real>;
            /// Default max speed in physical units by second
            const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real;

            /// Largest instantaneous change of the velocity vector at the junction of two moves
            /// (Physical Units / second, as Marlin's `M205 X`/Klipper's square corner velocity):
            /// a corner of angle θ is crossed at no more than `Δv / (2·sin(θ/2))`. The direction
            /// changes at once at a junction, so the motors take that jump without any ramp: a
            /// jolt that excites the frame. Collinear junctions are not limited. `0`: only the
            /// projection limit (`v·cos θ`). Settable with `M205 X`.
            const DEFAULT_CORNER_SPEED_CHANGE_PS: hwa::math::Real = hwa::make_real!(env = "DEFAULT_CORNER_SPEED_CHANGE_PS", 5.0);

            /// Servo outputs (`with-motion-broadcast`): the direction of each axis, `1` or `-1` for
            /// a servo mounted mirrored (e.g. the femur and tibia servos of two of the legs of a
            /// quadruped with rotational symmetry). The servo is driven to
            /// `SERVO_DIRECTION · angle + SERVO_OFFSET`.
            const SERVO_DIRECTION: hwa::math::TVector<hwa::math::Real> = hwa::math::TVector::new_with_coord(
                hwa::math::CoordSel::all_axis(),
                hwa::make_optional_real!(1.0),
            );

            /// Servo outputs (`with-motion-broadcast`): the angle (degrees) to add to each axis, so
            /// that the joint angle 0 (the home pose) is the centre position of a servo whose horn
            /// is not mounted exactly there (its calibration). See [Self::SERVO_DIRECTION].
            const SERVO_OFFSET: hwa::math::TVector<hwa::math::Real> = hwa::math::TVector::new_with_coord(
                hwa::math::CoordSel::all_axis(),
                hwa::make_optional_real!(0.0),
            );

            /// Default units per workspace unit
            const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real>;

            /// Default micro-steps per axis
            const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16>;

            /// The frequency at which a segment is sampled for the motion_control planner.
            /// For instance:
            ///
            /// Let's suppose segment `A` traveling from (0,0,0) to (1,0,0) at average velocity of 1mm/s
            ///
            /// It will take approximately 1 second
            ///
            /// With this parameter set to 100 (100Hz), the motion_control planner algorithm will compute finer
            /// micro-segments taking samples. In previous example, 100 micro segments will be planned
            /// for the whole trajectory of `A`
            const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32;

            /// The frequency in Hz at which step planner will sample a micro-segment
            const STEP_PLANNER_CLOCK_FREQUENCY: u32;

            /// The queue size of Motion Planner RingBuffer
            /// Should be not very high, so capped to u8
            const SEGMENT_QUEUE_SIZE: u8;

            /// The queue size of the step executor: micro-segment windows (step plans) computed
            /// ahead of the step ticker. It must cover the longest time the stepper task can be
            /// kept from computing the next window (planner runs, other tasks): `size / sampling
            /// frequency` (4 windows: 40 ms at 100 Hz, 16 ms at 250 Hz). Capped to u8
            const U_SEGMENT_QUEUE_SIZE: u8 = 4;
        }
    }

    //#endregion

    //#region "with-hot-end feature"

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-end")] {

            /// The nominal reference of the ADC of the **HotEnd** thermistor, in millivolts: the voltage
            /// that gives a sample of [HwiContract::HOT_END_ADC_V_REF_DEFAULT_SAMPLE] (3300 for 4095:
            /// a 3.3 V full scale). Only used when the board cannot measure its reference through
            /// the internal one of its MCU, and only for the voltages reported (`M802`): the
            /// resistance of the thermistor is ratiometric
            const HOT_END_ADC_V_REF_DEFAULT_MV: u16;

            /// The sample that [HwiContract::HOT_END_ADC_V_REF_DEFAULT_MV] gives (4095: the full scale
            /// of 12 bits)
            const HOT_END_ADC_V_REF_DEFAULT_SAMPLE: u16;

            /// The `Beta` value of the thermistor for **HotEnd** (see thermistor specs).
            ///
            /// Typically, 3950.0 for the classic `NTC **3950** 100K`
            const HOT_END_THERM_BETA: f32;

            /// The nominal thermistor value for **HotEnd**. (see thermistor specs).
            ///
            /// Represents the resistance value in Ohms at 25ºC
            ///
            /// Typically, 100000.0 for the classic `NTC 3950 **100K**`
            const HOT_END_THERM_NOMINAL_RESISTANCE: f32;

            /// The circuit impedance of the sensor electronics for **HotEnd**, depending on the board.
            /// Normally, thermistor is not connected directly to `AGND` and `ADC Pin`,
            /// so considering this variation is very important for accuracy.
            /// This value can be calculated based in the board schematics or physically measured.
            #[doc = include_str!("../doc/thermal_sensors.md")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32;

            /// Max temperature (ºC) of the **HotEnd** (overridable at build time). Reaching it shuts
            /// down every heater and raises `SYS_ALARM` (MAXTEMP). Targets above
            /// `HOT_END_MAX_TEMP - 15` are rejected.
            #[const_env::env_item("HOT_END_MAX_TEMP")]
            const HOT_END_MAX_TEMP: f32 = 310.0;

            /// Min temperature (ºC) of the **HotEnd**. A lower reading while heating is considered a
            /// sensor failure (MINTEMP), as it is what an open/disconnected thermistor reads.
            const HOT_END_MIN_TEMP: f32 = 5.0;

            /// Thermal runaway protection: once the target is reached, the temperature may not fall
            /// more than this hysteresis (ºC) below the target for longer than the period.
            const HOT_END_THERMAL_PROTECTION_HYSTERESIS: f32 = 4.0;

            /// Thermal runaway protection period in seconds.
            const HOT_END_THERMAL_PROTECTION_PERIOD_S: u32 = 40;

            /// Heating watch: while heating, the temperature must increase at least this amount (ºC)...
            const HOT_END_WATCH_TEMP_INCREASE: f32 = 2.0;

            /// ...every period (seconds). Otherwise, heating is considered failed.
            const HOT_END_WATCH_TEMP_PERIOD_S: u32 = 20;

            /// The temperature is considered reached (M109) when within this window (ºC)
            const HOT_END_TEMP_WINDOW: f32 = 3.0;

            /// Default PID proportional constant (Marlin units: output in [0, 255] per ºC),
            /// overridable at build time. `M301` changes it and `M500` stores it.
            ///
            /// Defaults: usual values for a 24 V hot-end. Tune them with `M303`.
            #[const_env::env_item("HOT_END_PID_KP")]
            const HOT_END_PID_KP: f32 = 21.73;

            /// Default PID integral constant (Marlin units: per second), overridable at build time
            #[const_env::env_item("HOT_END_PID_KI")]
            const HOT_END_PID_KI: f32 = 1.54;

            /// Default PID derivative constant (Marlin units: seconds), overridable at build time
            #[const_env::env_item("HOT_END_PID_KD")]
            const HOT_END_PID_KD: f32 = 76.55;

            /// The thermistor and the PID of the hot-end of the extruder T1 (`NUM_EXTRUDERS` > 1):
            /// from the build-time variables of the same names, those of the first hot-end
            /// ([HwiContract::HOT_END_THERM_BETA]...) when not set. The PID changes with `M301 E1`.
            /// The hot-ends past T3 take those of the first
            const HOT_END_1_THERM_BETA: f32 = or_first(HOT_END_1_THERM_BETA, Self::HOT_END_THERM_BETA);
            const HOT_END_1_THERM_NOMINAL_RESISTANCE: f32 =
                or_first(HOT_END_1_THERM_NOMINAL_RESISTANCE, Self::HOT_END_THERM_NOMINAL_RESISTANCE);
            const HOT_END_1_THERM_PULL_UP_RESISTANCE: f32 =
                or_first(HOT_END_1_THERM_PULL_UP_RESISTANCE, Self::HOT_END_THERM_PULL_UP_RESISTANCE);
            const HOT_END_1_PID_KP: f32 = or_first(HOT_END_1_PID_KP, Self::HOT_END_PID_KP);
            const HOT_END_1_PID_KI: f32 = or_first(HOT_END_1_PID_KI, Self::HOT_END_PID_KI);
            const HOT_END_1_PID_KD: f32 = or_first(HOT_END_1_PID_KD, Self::HOT_END_PID_KD);

            /// The thermistor and the PID of the hot-end of the extruder T2. See
            /// [HwiContract::HOT_END_1_THERM_BETA]
            const HOT_END_2_THERM_BETA: f32 = or_first(HOT_END_2_THERM_BETA, Self::HOT_END_THERM_BETA);
            const HOT_END_2_THERM_NOMINAL_RESISTANCE: f32 =
                or_first(HOT_END_2_THERM_NOMINAL_RESISTANCE, Self::HOT_END_THERM_NOMINAL_RESISTANCE);
            const HOT_END_2_THERM_PULL_UP_RESISTANCE: f32 =
                or_first(HOT_END_2_THERM_PULL_UP_RESISTANCE, Self::HOT_END_THERM_PULL_UP_RESISTANCE);
            const HOT_END_2_PID_KP: f32 = or_first(HOT_END_2_PID_KP, Self::HOT_END_PID_KP);
            const HOT_END_2_PID_KI: f32 = or_first(HOT_END_2_PID_KI, Self::HOT_END_PID_KI);
            const HOT_END_2_PID_KD: f32 = or_first(HOT_END_2_PID_KD, Self::HOT_END_PID_KD);

            /// The thermistor and the PID of the hot-end of the extruder T3. See
            /// [HwiContract::HOT_END_1_THERM_BETA]
            const HOT_END_3_THERM_BETA: f32 = or_first(HOT_END_3_THERM_BETA, Self::HOT_END_THERM_BETA);
            const HOT_END_3_THERM_NOMINAL_RESISTANCE: f32 =
                or_first(HOT_END_3_THERM_NOMINAL_RESISTANCE, Self::HOT_END_THERM_NOMINAL_RESISTANCE);
            const HOT_END_3_THERM_PULL_UP_RESISTANCE: f32 =
                or_first(HOT_END_3_THERM_PULL_UP_RESISTANCE, Self::HOT_END_THERM_PULL_UP_RESISTANCE);
            const HOT_END_3_PID_KP: f32 = or_first(HOT_END_3_PID_KP, Self::HOT_END_PID_KP);
            const HOT_END_3_PID_KI: f32 = or_first(HOT_END_3_PID_KI, Self::HOT_END_PID_KI);
            const HOT_END_3_PID_KD: f32 = or_first(HOT_END_3_PID_KD, Self::HOT_END_PID_KD);

            /// Extrusion is prevented below this hot-end temperature (ºC). See M302.
            const EXTRUDE_MIN_TEMP: f32 = 170.0;
        }
    }

    //#endregion

    //#region "with-hot-bed feature"

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-bed")] {

            /// The nominal reference of the ADC of the **HotBed** thermistor, in millivolts: the voltage
            /// that gives a sample of [HwiContract::HOT_BED_ADC_V_REF_DEFAULT_SAMPLE] (3300 for 4095:
            /// a 3.3 V full scale). Only used when the board cannot measure its reference through
            /// the internal one of its MCU, and only for the voltages reported (`M802`): the
            /// resistance of the thermistor is ratiometric
            const HOT_BED_ADC_V_REF_DEFAULT_MV: u16;

            /// The sample that [HwiContract::HOT_BED_ADC_V_REF_DEFAULT_MV] gives (4095: the full scale
            /// of 12 bits)
            const HOT_BED_ADC_V_REF_DEFAULT_SAMPLE: u16;

            /// The `Beta` value of the thermistor for **HotBed** (see thermistor specs).
            ///
            /// Typically, 3950.0 for the classic `NTC **3950** 100K`
            const HOT_BED_THERM_BETA: f32;

            /// The nominal thermistor value for **HotBed**. (see thermistor specs).
            ///
            /// Represents the resistance value in Ohms at 25ºC
            ///
            /// Typically, 100_000.0 for the classic `NTC 3950 **100K**`
            const HOT_BED_THERM_NOMINAL_RESISTANCE: f32;

            /// The circuit impedance of the sensor electronics for **HotBed**. Depending on the board.
            /// Normally, thermistor is not connected directly to `AGND` and `ADC Pin`,
            /// so considering this variation is very important for accuracy.
            /// This value can be calculated based in the board schematics or physically measured.
            #[doc = include_str!("../doc/thermal_sensors.md")]
            const HOT_BED_THERM_PULL_UP_RESISTANCE: f32;

            /// Max temperature (ºC) of the **HotBed** (MAXTEMP, overridable at build time). See
            /// [HwiContract::HOT_END_MAX_TEMP]
            #[const_env::env_item("HOT_BED_MAX_TEMP")]
            const HOT_BED_MAX_TEMP: f32 = 150.0;

            /// Min temperature (ºC) of the **HotBed** (MINTEMP). See [HwiContract::HOT_END_MIN_TEMP]
            const HOT_BED_MIN_TEMP: f32 = 5.0;

            /// See [HwiContract::HOT_END_THERMAL_PROTECTION_HYSTERESIS]
            const HOT_BED_THERMAL_PROTECTION_HYSTERESIS: f32 = 2.0;

            /// See [HwiContract::HOT_END_THERMAL_PROTECTION_PERIOD_S]
            const HOT_BED_THERMAL_PROTECTION_PERIOD_S: u32 = 20;

            /// See [HwiContract::HOT_END_WATCH_TEMP_INCREASE]
            const HOT_BED_WATCH_TEMP_INCREASE: f32 = 2.0;

            /// See [HwiContract::HOT_END_WATCH_TEMP_PERIOD_S]
            const HOT_BED_WATCH_TEMP_PERIOD_S: u32 = 60;

            /// See [HwiContract::HOT_END_TEMP_WINDOW]
            const HOT_BED_TEMP_WINDOW: f32 = 2.0;

            /// See [HwiContract::HOT_END_PID_KP] (`M304`, overridable at build time)
            #[const_env::env_item("HOT_BED_PID_KP")]
            const HOT_BED_PID_KP: f32 = 462.1;

            /// See [HwiContract::HOT_END_PID_KI]
            #[const_env::env_item("HOT_BED_PID_KI")]
            const HOT_BED_PID_KI: f32 = 85.47;

            /// See [HwiContract::HOT_END_PID_KD]
            #[const_env::env_item("HOT_BED_PID_KD")]
            const HOT_BED_PID_KD: f32 = 624.59;
        }
    }
    //#endregion

    //#region "with-chamber feature"

    cfg_if::cfg_if! {
        if #[cfg(feature="with-chamber")] {

            /// The nominal reference of the ADC of the **Chamber** thermistor, in millivolts: the voltage
            /// that gives a sample of [HwiContract::CHAMBER_ADC_V_REF_DEFAULT_SAMPLE] (3300 for 4095:
            /// a 3.3 V full scale). Only used when the board cannot measure its reference through
            /// the internal one of its MCU, and only for the voltages reported (`M802`): the
            /// resistance of the thermistor is ratiometric
            const CHAMBER_ADC_V_REF_DEFAULT_MV: u16;

            /// The sample that [HwiContract::CHAMBER_ADC_V_REF_DEFAULT_MV] gives (4095: the full scale
            /// of 12 bits)
            const CHAMBER_ADC_V_REF_DEFAULT_SAMPLE: u16;

            /// The `Beta` value of the thermistor of the **Chamber** (see thermistor specs).
            const CHAMBER_THERM_BETA: f32;

            /// The nominal resistance (Ω at 25ºC) of the thermistor of the **Chamber**
            const CHAMBER_THERM_NOMINAL_RESISTANCE: f32;

            /// The pull-up of the thermistor of the **Chamber**. See
            /// [HwiContract::HOT_BED_THERM_PULL_UP_RESISTANCE]
            const CHAMBER_THERM_PULL_UP_RESISTANCE: f32;

            /// Max temperature (ºC) of the **Chamber** (MAXTEMP, overridable at build time): its air,
            /// not a heater block. See [HwiContract::HOT_END_MAX_TEMP]
            #[const_env::env_item("CHAMBER_MAX_TEMP")]
            const CHAMBER_MAX_TEMP: f32 = 80.0;

            /// Min temperature (ºC) of the **Chamber** (MINTEMP). See [HwiContract::HOT_END_MIN_TEMP]
            const CHAMBER_MIN_TEMP: f32 = 5.0;

            /// See [HwiContract::HOT_END_THERMAL_PROTECTION_HYSTERESIS]
            const CHAMBER_THERMAL_PROTECTION_HYSTERESIS: f32 = 2.0;

            /// See [HwiContract::HOT_END_THERMAL_PROTECTION_PERIOD_S]
            const CHAMBER_THERMAL_PROTECTION_PERIOD_S: u32 = 20;

            /// See [HwiContract::HOT_END_WATCH_TEMP_INCREASE]. A chamber heats slowly: 2ºC per
            /// minute (Marlin's `WATCH_CHAMBER_TEMP_*`)
            const CHAMBER_WATCH_TEMP_INCREASE: f32 = 2.0;

            /// See [HwiContract::HOT_END_WATCH_TEMP_PERIOD_S]
            const CHAMBER_WATCH_TEMP_PERIOD_S: u32 = 60;

            /// See [HwiContract::HOT_END_TEMP_WINDOW]
            const CHAMBER_TEMP_WINDOW: f32 = 2.0;

            /// See [HwiContract::HOT_END_PID_KP] (`M309`, overridable at build time). Marlin's
            /// `DEFAULT_chamberKp`
            #[const_env::env_item("CHAMBER_PID_KP")]
            const CHAMBER_PID_KP: f32 = 37.04;

            /// See [HwiContract::HOT_END_PID_KI]. Marlin's `DEFAULT_chamberKi`
            #[const_env::env_item("CHAMBER_PID_KI")]
            const CHAMBER_PID_KI: f32 = 1.40;

            /// See [HwiContract::HOT_END_PID_KD]. Marlin's `DEFAULT_chamberKd`
            #[const_env::env_item("CHAMBER_PID_KD")]
            const CHAMBER_PID_KD: f32 = 655.17;
        }
    }
    //#endregion

    //#region "Custom MutexTypes"

    type EventBusPubSubMutexType: hwa::AsyncRawMutex;

    cfg_if::cfg_if! {
        if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
            type DeferChannelMutexType: hwa::AsyncRawMutex;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))] {
            type MotionBroadcastChannelMutexType: hwa::AsyncRawMutex;

            type MotionSenderMutexStrategy: hwa::AsyncMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexType: hwa::SyncRawMutex;
            type MotionRingBufferMutexType: hwa::AsyncRawMutex;
            type MotionSignalMutexType: hwa::AsyncRawMutex;
            type MotionConfigMutexType: hwa::SyncRawMutex;
            type MotionStatusMutexType: hwa::SyncRawMutex;
            type MotionDriverMutexType: hwa::AsyncRawMutex;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-print-job")] {
            type PrinterControllerSignalMutexType: hwa::AsyncRawMutex;
        }
    }

    //#endregion

    //#region "Locking strategies"

    type WatchDogMutexStrategy: hwa::AsyncMutexStrategy;

    type EventBusMutexStrategy: hwa::AsyncMutexStrategy;

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-usb")] {

            const SERIAL_USB_PACKET_SIZE: usize = 64;

            type SerialUsbTx: hwa::AsyncMutexStrategy;
            type SerialUsbRx: traits::GCodeByteStream;
        }
    }
    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-1")] {

            const SERIAL_PORT1_BAUD_RATE: u32;
            const SERIAL_PORT1_RX_BUFFER_SIZE: usize;

            type SerialPort1Tx: hwa::AsyncMutexStrategy;
            type SerialPort1Rx: traits::GCodeByteStream;
        }
    }
    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-2")] {
            const SERIAL_PORT2_BAUD_RATE: u32;
            const SERIAL_PORT2_RX_BUFFER_SIZE: usize;

            type SerialPort2Tx: hwa::AsyncMutexStrategy;
            type SerialPort2Rx: traits::GCodeByteStream;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-spi")] {
            const SPI_FREQUENCY: u32;
            type SpiController: hwa::AsyncMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-i2c")] {
            const I2C_FREQUENCY: u32;
            type I2cMotionMutexStrategy: hwa::AsyncMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexStrategy: hwa::SyncMutexStrategy;
            type StepActuator: traits::StepActuatorTrait;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-ps-on")] {
            type PSOnMutexStrategy: hwa::SyncMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-probe")] {
            type ProbePwm: hwa::SyncMutexStrategy;
            type ProbePwmChannel: hwa::RawHwiResource + Copy;
        }
    }

    cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-end")] {
            type HotEndAdc: hwa::AsyncMutexStrategy;
            type HotEndAdcPin: hwa::RawHwiResource;
            type HotEndPwm: hwa::SyncMutexStrategy;
            type HotEndPwmChannel: hwa::RawHwiResource + Copy;
        }
    }

    cfg_if::cfg_if! {
    if #[cfg(feature = "with-hot-bed")] {
            type HotBedAdc: hwa::AsyncMutexStrategy;
            type HotBedAdcPin: hwa::RawHwiResource;
            type HotBedPwm: hwa::SyncMutexStrategy;
            type HotBedPwmChannel: hwa::RawHwiResource + Copy;
        }
    }

    cfg_if::cfg_if! {
    if #[cfg(all(feature = "with-hot-end", multi_extruder))] {
            /// The hot-ends of the extruders past the first (`NUM_EXTRUDERS` > 1): one ADC and one
            /// PWM for all of them (a pin and a channel each). Their limits are those of the first;
            /// their thermistor model and PID, [HwiContract::HOT_END_1_THERM_BETA]... (those of the
            /// first by default)
            type ExtraHotEndAdc: hwa::AsyncMutexStrategy;
            type ExtraHotEndAdcPin: hwa::RawHwiResource;
            type ExtraHotEndPwm: hwa::SyncMutexStrategy;
            type ExtraHotEndPwmChannel: hwa::RawHwiResource + Copy;
        }
    }

    cfg_if::cfg_if! {
    if #[cfg(feature = "with-chamber")] {
            type ChamberAdc: hwa::AsyncMutexStrategy;
            type ChamberAdcPin: hwa::RawHwiResource;
            type ChamberPwm: hwa::SyncMutexStrategy;
            type ChamberPwmChannel: hwa::RawHwiResource + Copy;
        }
    }

    cfg_if::cfg_if! {
    if #[cfg(feature = "with-fan-layer")] {
            type FanLayerPwm: hwa::SyncMutexStrategy;
            type FanLayerPwmChannel: hwa::RawHwiResource + Copy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-sd-card")] {
            const SD_CARD_MAX_DIRS: usize;
            const SD_CARD_MAX_FILES: usize;
            type SDCardBlockDevice: hwa::traits::SDBlockDevice;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-laser-or-spindle")] {
            type LaserPwm: hwa::SyncMutexStrategy;
            type LaserPwmChannel: hwa::RawHwiResource + Copy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-extra-1")] {
            type FanExtra1Pwm: hwa::SyncMutexStrategy;
            type FanExtra1PwmChannel: hwa::RawHwiResource;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-coolant")] {
            /// The coolant output (M7/M8 on, M9 off). Switched by the step executor (ISR): a
            /// critical section mutex
            type CoolantPwm: hwa::SyncMutexStrategy;
            type CoolantPwmChannel: hwa::RawHwiResource;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-eeprom")] {
            /// Offset (bytes) of the settings image in the EEPROM. Allows reserving the
            /// beginning of the memory for other purposes (e.g. a bootloader)
            const EEPROM_SETTINGS_OFFSET: usize = 0;
            /// The non-volatile memory where the settings are persisted (M500/M501)
            type EepromMutexStrategy: hwa::AsyncMutexStrategy<Resource: traits::AsyncEeprom>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-trinamic")] {
            const TRINAMIC_UART_BAUD_RATE: u32;
            type TrinamicUartDevice: traits::TrinamicUartTrait;

            /// Sense resistor of the drivers (ohms), as Marlin's `X_RSENSE`... Only used to
            /// compute the current scale of [Self::TRINAMIC_RUN_CURRENT_MA]: a wrong value
            /// drives a wrong current (check the schematic of the board).
            const TRINAMIC_RSENSE_OHMS: f32 = 0.11;

            /// RMS run current (mA) of the driver of each axis, as Marlin's `X_CURRENT`, ...,
            /// `E0_CURRENT`: set through the UART (`IRUN` and `vsense`, as Marlin), with the
            /// internal current reference. A driver without a value (none by default) keeps the
            /// current it powers up with, scaled by the voltage of its `VREF` pin.
            const TRINAMIC_RUN_CURRENT_MA: hwa::math::TVector<u16> = hwa::math::TVector::new();

            /// Standstill (hold) current as a fraction of the run current, as Marlin's
            /// `HOLD_MULTIPLIER`. Only for the drivers with a [Self::TRINAMIC_RUN_CURRENT_MA].
            const TRINAMIC_HOLD_MULTIPLIER: f32 = 0.5;
        }
    }

    //#endregion

    /// Initialize the logger (optional)
    fn init_logger() {}

    /// Initialize the heap allocator (if needed)
    fn init_heap() {}

    // The HWI initialization
    fn init(spawner: embassy_executor::Spawner) -> impl future::Future<Output = HwiContext<Self>>;

    /// Resets the MCU/CPU
    fn sys_reset();

    /// Stop the MCU/CPU
    fn sys_stop();

    /// Execute closure f in an interrupt-free context.
    fn interrupt_free<F, R>(f: F) -> R
    where
        F: FnOnce() -> R;

    #[cfg(feature = "with-motion")]
    fn setup_ticker();

    #[cfg(feature = "with-motion")]
    fn pause_ticker();

    #[cfg(feature = "with-motion")]
    fn resume_ticker();

    /// The step engine of the board (`step-engine-train`, see [crate::step_engine]): a timer fed by
    /// a circular DMA plays the step pulses the firmware renders ahead of time. A handle (a ZST on
    /// the boards) to the hardware the board set up at its init: its interrupt (the compare of
    /// [crate::step_engine::Ccr::Event], at the highest priority) calls the firmware's
    /// `step_engine_irq(event)` (`event`: the compare fired, not a pend). The step ticker ([Self::setup_ticker]) still runs the plans the engine
    /// does not: the watched ones (homing, probing), whose end-stops are read at every tick
    #[cfg(feature = "step-engine-train")]
    type StepEngine: crate::step_engine::StepEngineHw;

    /// The step streams of the board (`step-engine-streams`, see [crate::step_streams]): a stream
    /// of step times per motor on timers that run free (DMA, or a compare interrupt per step). A
    /// handle (a ZST on the boards) to the hardware the board set up at its init: its event
    /// interrupt ([crate::step_streams::StreamHw::set_event]) calls the firmware's
    /// `step_streams_irq()`. The step ticker ([Self::setup_ticker]) still runs the watched plans
    /// (homing, probing), whose end-stops are read at every tick
    #[cfg(feature = "step-engine-streams")]
    type StepStreams: crate::step_streams::StreamHw;

    /// Whether the step executor stops the step ticker when it has nothing to step (its queue ran
    /// dry), from the tick itself, and starts it again when a plan is queued: no tick, no CPU,
    /// while the machine waits. Then [Self::pause_ticker] and [Self::resume_ticker] are also called
    /// from the step interrupt and from critical sections: they must not log nor block. `false` by
    /// default: the ticker runs from [Self::resume_ticker] to [Self::pause_ticker]
    #[cfg(feature = "with-motion")]
    const TICKER_STOPS_WHEN_IDLE: bool = false;

    /// Whether the step ticker toggles the step pins with [Self::step_toggle_direct] instead of the
    /// step actuator ([hwa::traits::StepActuatorTrait::step_toggle]). `false` by default
    #[cfg(feature = "with-motion")]
    const STEP_TOGGLE_DIRECT: bool = false;

    /// Toggles the step pins of the motors of `channels` at once, from the step ticker (its
    /// interrupt, in a critical section), without the step actuator and its mutex: one write to
    /// the port where every step pin is (its set/reset register, so that the other pins of the
    /// port are not touched), instead of a toggle per pin. Only called when
    /// [Self::STEP_TOGGLE_DIRECT]; the step pins still belong to the step actuator (claimed, set
    /// up as outputs), which no longer writes them
    #[cfg(feature = "with-motion")]
    #[inline(always)]
    fn step_toggle_direct(_channels: hwa::CoordSel) {}

    /// The processor cycles elapsed in the current period of the step ticker: from 0 (the tick
    /// fired) to its period minus one. A cycle-exact clock for the instrumentation of the step
    /// interrupt (`motion-metrics`, `mcu-bench`), at two register reads. Every Cortex-M board ticks
    /// with SysTick at the core clock: its reload value minus its current value (see
    /// `cortex_m_systick`). Zero where the ticker is not such a counter (native)
    #[cfg(feature = "with-motion")]
    #[inline(always)]
    fn ticker_elapsed_cycles() -> u32 {
        cortex_m_systick::elapsed_cycles()
    }

    /// The period of the step ticker in processor cycles (SysTick: its reload value plus one).
    /// Zero where the ticker is not such a counter (native)
    #[cfg(feature = "with-motion")]
    #[inline(always)]
    fn ticker_period_cycles() -> u32 {
        cortex_m_systick::period_cycles()
    }

    /// Sets the period of the step ticker in processor cycles, from now on: the step rate
    /// benchmark of `M801` sweeps it, and sets back the one read with
    /// [Self::ticker_period_cycles] before. No effect where the ticker is not such a counter
    #[cfg(feature = "with-motion")]
    #[inline(always)]
    fn set_ticker_period_cycles(cycles: u32) {
        cortex_m_systick::set_period_cycles(cycles)
    }

    #[cfg(feature = "with-motion-broadcast")]
    type HighPriorityCore;

    #[cfg(feature = "with-motion-broadcast")]
    fn launch_high_priotity<S: 'static + Sized + Send>(
        _core: Self::HighPriorityCore,
        token: embassy_executor::SpawnToken<S>,
    ) -> Result<(), ()>;

    /// The core dedicated to the motion (`with-motion-core`), see [Self::launch_motion_core]
    #[cfg(feature = "with-motion-core")]
    type MotionCore;

    /// Starts the motion core with its own executor and calls `init` there, with the spawner of
    /// that executor: the motion planning and the stepping tasks are spawned on it, while the rest
    /// (I/O, G-code parsing, heaters, drivers...) keep running on the main core. The step ticker
    /// interrupt must be delivered to the motion core, whatever core starts or stops it.
    ///
    /// Everything `init` captures crosses to the other core: the controllers shared by both cores
    /// must be built on multicore-safe (critical section) mutexes, which `Send` enforces.
    #[cfg(feature = "with-motion-core")]
    fn launch_motion_core<F>(core: Self::MotionCore, init: F)
    where
        F: FnOnce(embassy_executor::Spawner) + Send + 'static;
}

/// The SysTick timer of the Cortex-M cores: every board with one ticks the step ticker with it, at
/// the core clock (see [HwiContract::setup_ticker]). It is the default cycle clock of the ticker
/// ([HwiContract::ticker_elapsed_cycles]). Its registers are architectural (the System Control
/// Space of ARMv6-M and ARMv7-M): the same address on every such MCU, and each core of a dual core
/// MCU (RP2040) reads its own. Elsewhere (native) the clock reads zero and can not be set
#[cfg(feature = "with-motion")]
pub mod cortex_m_systick {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    mod regs {
        /// SYST_RVR: the reload value, the period minus one (24 bits)
        pub const RVR: *mut u32 = 0xE000_E014 as *mut u32;
        /// SYST_CVR: the current value, counting down to zero (24 bits). Any write clears it
        pub const CVR: *mut u32 = 0xE000_E018 as *mut u32;
    }

    /// The cycles elapsed since the counter last reloaded: from 0 to the period minus one
    #[inline(always)]
    pub fn elapsed_cycles() -> u32 {
        #[cfg(all(target_arch = "arm", target_os = "none"))]
        // SAFETY: reads of SysTick registers, always mapped (System Control Space)
        unsafe {
            core::ptr::read_volatile(regs::RVR).wrapping_sub(core::ptr::read_volatile(regs::CVR))
        }
        #[cfg(not(all(target_arch = "arm", target_os = "none")))]
        0
    }

    /// The period in cycles: the reload value plus one
    #[inline(always)]
    pub fn period_cycles() -> u32 {
        #[cfg(all(target_arch = "arm", target_os = "none"))]
        // SAFETY: a read of a SysTick register, always mapped (System Control Space)
        unsafe {
            core::ptr::read_volatile(regs::RVR) + 1
        }
        #[cfg(not(all(target_arch = "arm", target_os = "none")))]
        0
    }

    /// Sets the period (cycles, 2 to 2²⁴) and restarts the count: the next tick comes a whole
    /// new period later
    #[inline(always)]
    pub fn set_period_cycles(_cycles: u32) {
        #[cfg(all(target_arch = "arm", target_os = "none"))]
        // SAFETY: writes of SysTick registers, always mapped (System Control Space). The board
        // owns the timer for the step ticker: only its period changes
        unsafe {
            core::ptr::write_volatile(regs::RVR, _cycles.clamp(2, 1 << 24) - 1);
            core::ptr::write_volatile(regs::CVR, 0);
        }
    }
}

pub struct HwiContext<C>
where
    C: HwiContract + Sized,
{
    pub sys_watch_dog: hwa::StaticAsyncController<C::WatchDogMutexStrategy>,

    #[cfg(feature = "with-serial-usb")]
    pub serial_usb_tx: hwa::StaticAsyncController<C::SerialUsbTx>,
    #[cfg(feature = "with-serial-usb")]
    pub serial_usb_rx_stream: C::SerialUsbRx,

    #[cfg(feature = "with-serial-port-1")]
    pub serial_port_1_tx: hwa::StaticAsyncController<C::SerialPort1Tx>,
    #[cfg(feature = "with-serial-port-1")]
    pub serial_port_1_rx_stream: C::SerialPort1Rx,

    #[cfg(feature = "with-serial-port-2")]
    pub serial_port_2_tx: hwa::StaticAsyncController<C::SerialPort2Tx>,
    #[cfg(feature = "with-serial-port-2")]
    pub serial_port_2_rx_stream: C::SerialPort2Rx,

    #[cfg(feature = "with-spi")]
    pub spi: hwa::StaticAsyncController<C::SpiController>,

    #[cfg(feature = "with-i2c")]
    pub i2c: hwa::StaticAsyncController<C::I2cMotionMutexStrategy>,

    #[cfg(feature = "with-ps-on")]
    pub ps_on: hwa::StaticSyncController<C::PSOnMutexStrategy>,

    /// As of now, this mut be holdable
    #[cfg(feature = "with-motion")]
    pub motion_pins: C::StepActuator,

    #[cfg(feature = "with-trinamic")]
    pub trinamic_uart: C::TrinamicUartDevice,

    #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))]
    pub motion_sender: hwa::StaticAsyncController<C::MotionSenderMutexStrategy>,

    #[cfg(feature = "with-probe")]
    pub probe_pwm: hwa::StaticSyncController<C::ProbePwm>,

    #[cfg(feature = "with-probe")]
    pub probe_pwm_channel: C::ProbePwmChannel,

    #[cfg(feature = "with-hot-end")]
    pub hot_end_adc: hwa::StaticAsyncController<C::HotEndAdc>,

    #[cfg(feature = "with-hot-end")]
    pub hot_end_adc_pin: C::HotEndAdcPin,

    #[cfg(feature = "with-hot-end")]
    pub hot_end_pwm: hwa::StaticSyncController<C::HotEndPwm>,

    #[cfg(feature = "with-hot-end")]
    pub hot_end_pwm_channel: C::HotEndPwmChannel,

    #[cfg(feature = "with-hot-bed")]
    pub hot_bed_adc: hwa::StaticAsyncController<C::HotBedAdc>,

    #[cfg(feature = "with-hot-bed")]
    pub hot_bed_adc_pin: C::HotBedAdcPin,

    #[cfg(feature = "with-hot-bed")]
    pub hot_bed_pwm: hwa::StaticSyncController<C::HotBedPwm>,

    #[cfg(feature = "with-hot-bed")]
    pub hot_bed_pwm_channel: C::HotBedPwmChannel,

    /// The ADC of the thermistors of the extra hot-ends
    #[cfg(all(feature = "with-hot-end", multi_extruder))]
    pub extra_hot_end_adc: hwa::StaticAsyncController<C::ExtraHotEndAdc>,

    /// The PWM of the heaters of the extra hot-ends
    #[cfg(all(feature = "with-hot-end", multi_extruder))]
    pub extra_hot_end_pwm: hwa::StaticSyncController<C::ExtraHotEndPwm>,

    /// The thermistor (ADC pin) and the heater (PWM channel) of the hot-end of each extra
    /// extruder (1 to `NUM_EXTRUDERS` - 1)
    #[cfg(all(feature = "with-hot-end", multi_extruder))]
    pub extra_hot_end_pins: [(C::ExtraHotEndAdcPin, C::ExtraHotEndPwmChannel); hwa::NUM_EXTRUDERS - 1],

    #[cfg(feature = "with-chamber")]
    pub chamber_adc: hwa::StaticAsyncController<C::ChamberAdc>,

    #[cfg(feature = "with-chamber")]
    pub chamber_adc_pin: C::ChamberAdcPin,

    #[cfg(feature = "with-chamber")]
    pub chamber_pwm: hwa::StaticSyncController<C::ChamberPwm>,

    #[cfg(feature = "with-chamber")]
    pub chamber_pwm_channel: C::ChamberPwmChannel,

    #[cfg(feature = "with-fan-layer")]
    pub fan_layer_pwm: hwa::StaticSyncController<C::FanLayerPwm>,

    #[cfg(feature = "with-fan-layer")]
    pub fan_layer_pwm_channel: C::FanLayerPwmChannel,

    #[cfg(feature = "with-sd-card")]
    pub sd_card_block_device: C::SDCardBlockDevice,

    #[cfg(feature = "with-laser-or-spindle")]
    pub laser_pwm: hwa::StaticSyncController<C::LaserPwm>,

    #[cfg(feature = "with-laser-or-spindle")]
    pub laser_pwm_channel: C::LaserPwmChannel,

    #[cfg(feature = "with-fan-extra-1")]
    pub fan_extra1_pwm: hwa::StaticSyncController<C::FanExtra1Pwm>,

    #[cfg(feature = "with-fan-extra-1")]
    pub fan_extra1_pwm_channel: C::FanExtra1PwmChannel,

    #[cfg(feature = "with-coolant")]
    pub coolant_pwm: hwa::StaticSyncController<C::CoolantPwm>,

    #[cfg(feature = "with-coolant")]
    pub coolant_pwm_channel: C::CoolantPwmChannel,

    #[cfg(feature = "with-eeprom")]
    pub eeprom: hwa::StaticAsyncController<C::EepromMutexStrategy>,

    #[cfg(feature = "with-motion-broadcast")]
    pub high_priority_core: C::HighPriorityCore,

    #[cfg(feature = "with-motion-core")]
    pub motion_core: C::MotionCore,
}
