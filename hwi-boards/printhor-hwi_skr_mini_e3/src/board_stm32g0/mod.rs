//! Hardware Interface implementation for SKR Mini E3 V3 (STM32G0B1RE)
//!
//! <https://github.com/embassy-rs/stm32-data-generated/blob/main/data/chips/STM32G0B1RE.json>

use printhor_hwa_common as hwa;
use hwa::HwiContract;

mod device;
mod types;

pub(crate) mod io;
#[cfg(feature = "step-engine-dma")]
mod step_engine;

// The motion on its own core needs a second core: the STM32G0B1 has one
#[cfg(feature = "with-motion-core")]
compile_error!("SKR Mini E3 V3: `with-motion-core` needs a dual-core MCU and the STM32G0B1 has a single core (only the SKR Pico implements it)");
#[cfg(feature = "with-i2c")]
compile_error!("SKR Mini E3 V3: I2C is not implemented on this board yet (needed by `with-i2c`, `with-motion-broadcast` and the robot purposes)");

#[global_allocator]
static HEAP: embedded_alloc::LlffHeap = embedded_alloc::LlffHeap::empty();

/// The channel of the M117 messages (the display): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `DISPLAY_CHANNEL` environment variable
#[cfg(feature = "with-serial-port-2")]
#[const_env::env_item("DISPLAY_CHANNEL")]
const DISPLAY_CHANNEL: &str = "serial-port-2";
/// The channel of the M117 messages (the display): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `DISPLAY_CHANNEL` environment variable
#[cfg(not(feature = "with-serial-port-2"))]
#[const_env::env_item("DISPLAY_CHANNEL")]
const DISPLAY_CHANNEL: &str = "internal";

/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
#[cfg(feature = "with-serial-usb")]
#[const_env::env_item("HOST_CHANNEL")]
const HOST_CHANNEL: &str = "serial-usb";
/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
#[cfg(all(not(feature = "with-serial-usb"), feature = "with-serial-port-1"))]
#[const_env::env_item("HOST_CHANNEL")]
const HOST_CHANNEL: &str = "serial-port-1";
/// The channel of the M118 messages (the host): `serial-usb`, `serial-port-1`, `serial-port-2` or
/// `internal` (no port). Overridable at build time with the `HOST_CHANNEL` environment variable
#[cfg(not(any(feature = "with-serial-usb", feature = "with-serial-port-1")))]
#[const_env::env_item("HOST_CHANNEL")]
const HOST_CHANNEL: &str = "internal";

/// Interrupt priorities. The NVIC of the G0B1 (Cortex-M0+) implements 2 priority bits: 4 levels.
/// embassy-stm32 0.6 builds its `Priority` for 4 bits on every chip, and the NVIC keeps only the
/// top 2 bits of its value: `P0`..`P3` are all level 0, `P4`..`P7` level 1, `P8`..`P11` level 2 and
/// `P12`..`P15` level 3. Only those 4 values are used here.
///
/// The step ticker (SysTick) is alone at level 0: no interrupt can delay a step, and it preempts
/// every other one (only the critical sections hold it off). Measured with `M800`'s tick entry
/// delay (`isr_plan.md`, Phase 0)
mod irq_priority {
    use embassy_stm32::interrupt::Priority;
    /// The step ticker (SysTick), level 0. A raw byte: the `cortex-m` SCB API
    #[cfg(feature = "with-motion")]
    pub const STEP_TICKER: u8 = 0x00;
    /// Z's step stream (`step-engine-dma`: its compare interrupt, TIM1_CC), level 0 with the step
    /// ticker, which only runs while the step streams are stopped
    #[cfg(feature = "step-engine-dma")]
    pub const STEP_ENGINE: Priority = Priority::P0;
    /// The engine of the step streams (`step-engine-dma`: TIM2's compare 4), level 1: Z's stream
    /// preempts it. Level 0 with the executor of the motion at level 1 (`with-motion-broadcast`)
    #[cfg(all(feature = "step-engine-dma", not(feature = "with-motion-broadcast")))]
    pub const STEP_STREAMS: Priority = Priority::P4;
    #[cfg(all(feature = "step-engine-dma", feature = "with-motion-broadcast"))]
    pub const STEP_STREAMS: Priority = Priority::P0;
    /// The executor of the motion (`with-motion-broadcast`): level 1
    #[cfg(feature = "with-motion-broadcast")]
    pub const MOTION_EXECUTOR: Priority = Priority::P4;
    /// The time driver of embassy-time (TIM3_TIM4): level 2
    pub const TIME_DRIVER: Priority = Priority::P8;
    /// The communication and storage peripherals (USB, UARTs, SPI, I2C) and every DMA channel:
    /// level 3
    pub const PERIPHERAL: Priority = Priority::P12;
}

/// The step pins, all on GPIOB: X PB13, Y PB10, Z PB0 and E PB3, as set up for the step actuator
/// (`motion_pins` in [Contract::init]). The step ticker toggles them with one write (see
/// [Contract::step_toggle_direct])
#[cfg(feature = "with-motion")]
mod step_pins {
    use printhor_hwa_common as hwa;

    /// The GPIOB pins of a set of motors: indexed by the four bits of E, X, Y and Z in
    /// [hwa::CoordSel] (bits 2 to 5)
    const TABLE: [u16; 16] = {
        let mut table = [0u16; 16];
        let mut i = 0;
        while i < 16 {
            #[allow(unused)]
            let axes = hwa::CoordSel::from_bits_retain((i << 2) as _);
            #[allow(unused_mut)]
            let mut pins = 0u16;
            #[cfg(feature = "with-x-axis")]
            if axes.contains(hwa::CoordSel::X) {
                pins |= 1 << 13;
            }
            #[cfg(feature = "with-y-axis")]
            if axes.contains(hwa::CoordSel::Y) {
                pins |= 1 << 10;
            }
            #[cfg(feature = "with-z-axis")]
            if axes.contains(hwa::CoordSel::Z) {
                pins |= 1;
            }
            #[cfg(feature = "with-e-axis")]
            if axes.contains(hwa::CoordSel::E) {
                pins |= 1 << 3;
            }
            table[i] = pins;
            i += 1;
        }
        table
    };

    // The motors of the table are those four bits
    #[cfg(feature = "with-x-axis")]
    const _: () = assert!(hwa::CoordSel::X.bits() >> 2 < 16);
    #[cfg(feature = "with-y-axis")]
    const _: () = assert!(hwa::CoordSel::Y.bits() >> 2 < 16);
    #[cfg(feature = "with-z-axis")]
    const _: () = assert!(hwa::CoordSel::Z.bits() >> 2 < 16);
    #[cfg(feature = "with-e-axis")]
    const _: () = assert!(hwa::CoordSel::E.bits() >> 2 < 16 && hwa::CoordSel::E.bits() >= 1 << 2);

    /// The GPIOB pins of the step pins of `channels`
    #[inline(always)]
    pub fn of(channels: hwa::CoordSel) -> u32 {
        TABLE[(channels.bits() as usize >> 2) & 0xF] as u32
    }
}

pub struct Contract;
impl HwiContract for Contract {
    /// The target [hwa::CommChannel] for M117 (display): the `DISPLAY_CHANNEL` build parameter
    const DISPLAY_CHANNEL: hwa::CommChannel = hwa::CommChannel::from_name(DISPLAY_CHANNEL);
    /// The target [hwa::CommChannel] for M118 (host): the `HOST_CHANNEL` build parameter
    const HOST_CHANNEL: hwa::CommChannel = hwa::CommChannel::from_name(HOST_CHANNEL);

    //#region "Board specific constants"

    /// Machine name reported to hosts and displays (M115 `MACHINE_TYPE`). Overridable at build
    /// time with the `MACHINE_TYPE` environment variable (see `.cargo/config.toml`)
    #[const_env::env_item("MACHINE_TYPE")]
    const MACHINE_TYPE: &'static str = "SKR";
    const MACHINE_BOARD: &'static str = "SKR_MINI_E3_V3";
    /// ARM Cortex M0+ @64MHZ, 144kB SRAM, 512kB Program
    const MACHINE_PROCESSOR: &'static str = "STM32G0B1RET6";

    const PROCESSOR_SYS_CK_MHZ: u32 = 64_000_000;

    //#endregion

    //#region "Watchdog settings"

    #[const_env::env_item("WATCHDOG_TIMEOUT_US")]
    const WATCHDOG_TIMEOUT_US: u32 = 8_000_000;

    //#endregion

    //#region "Memory management/tracking settings"

    #[const_env::env_item("MAX_HEAP_SIZE_BYTES")]
    const MAX_HEAP_SIZE_BYTES: usize = 1024;

    #[const_env::env_item("MAX_EXPECTED_STATIC_ALLOC_BYTES")]
    const MAX_EXPECTED_STATIC_ALLOC_BYTES: usize = 16384;

    fn heap_current_size() -> usize {
        HEAP.used()
    }

    //#endregion

    //#region "Feature [with-motion] settings"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            cfg_if::cfg_if! {
                if #[cfg(feature = "with-motion-core-xy-kinematics")] {
                    const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0)
                    };

                    /// The center of the world size box (home offset + world size / 2): only
                    /// reported, Core-XY computes no position from it
                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=110.0, y=110.0, z=110.0)
                    };

                    /// Tool to probe offset of the BLTouch: the probe position relative to the
                    /// tool, as Marlin's `NOZZLE_TO_PROBE_OFFSET`
                    #[cfg(feature="with-probe")]
                    const DEFAULT_PROBE_OFFSET_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_PROBE_OFFSET_FU", x=33.0, y=-4.0, z=-4.8)
                    };

                    /// The Z probe point in Frame Units: the X, Y where the probe touches the bed to home Z, as
                    /// Marlin's `Z_SAFE_HOMING_X_POINT` / `Z_SAFE_HOMING_Y_POINT`: the head goes to this point
                    /// minus the probe offset ([hwa::HwiContract::DEFAULT_PROBE_OFFSET_FU]), within the travel
                    /// (`G28` then parks it at the start of the X/Y travel). An axis without a
                    /// value: the center of its travel (none by default). Overridable at build time with
                    /// `DEFAULT_Z_PROBE_POINT_FU_X` / `_Y` on every board.
                    #[cfg(feature="with-probe")]
                    const DEFAULT_Z_PROBE_POINT_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_Z_PROBE_POINT_FU", x=110.0, y=110.0)
                    };

                    /// The homing feed rates of the fixed step rates the homing takes without them
                    /// (2000 steps/s on X/Y and 1000 steps/s on Z, the slow approaches a quarter):
                    /// 80 steps/mm on X/Y and 400 steps/mm on Z
                    const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS", x=25.0, y=25.0, z=2.5)
                    };

                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=100.0, e=300.0)
                    };

                    /// X/Y sized to reach 600 mm/s: from rest it takes ~0.13 s and ~40 mm (smooth
                    /// S-curve planned with ⅔·j_max), so it is reachable in moves longer than ~80 mm
                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=10000.0, y=10000.0, z=4800.0, e=9800.0)
                    };

                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=200000.0, y=200000.0, z=9600.0, e=19600.0)
                    };

                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 600.0)
                    };

                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=10.0, y=10.0, z=50.0, e=50.0)
                    };

                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=2)
                    };

                    /// 125 Hz (8 ms windows, benchmark 2026-11-27, see SKR_perf.md). The step rate ramps
                    /// linearly inside each window, so the motor acceleration is a staircase that jumps
                    /// at the window rate by ~j·T/2: at 50 Hz those steps fall in the frame resonances
                    /// of an Ender-3 (25-100 Hz) and doubled their excitation on pen-test (s_plot). At
                    /// 100 Hz the linear rate could not follow the start of an S-curve (v ∝ t²): with
                    /// 1250 mm/s² and 40000 mm/s³ the first steps were off by up to 21% of a step
                    /// period; at 125 Hz, by 0.75% at most. Faster sampling costs too much CPU here: a
                    /// window takes ~0.6 ms (more with pressure advance and input shaping), and at
                    /// 250 Hz the ticker stalled on curves of short segments. The rest (minimum) speed
                    /// is 2·f / steps per mm: 3.1 mm/s at 80 steps/mm
                    #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
                    const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 125;

                    /// The arcs and Bézier curves within 1 step (12.5 µm at 80 steps/mm, PrusaSlicer's
                    /// `gcode_resolution`) instead of 0.2: the planner (soft-float, ~5.5 ms per move)
                    /// cannot keep up with the arc-fitted gyroid infill at 0.2 (2.2 times more moves on
                    /// its small radii); its path stays within 1.8 steps of the curve (T29)
                    #[cfg(any(feature = "with-arcs", feature = "with-beziers"))]
                    #[const_env::env_item("ARC_CHORD_TOLERANCE_STEPS")]
                    const ARC_CHORD_TOLERANCE_STEPS: f32 = 1.0;

                    /// One step (pin toggle, `dedge`) per tick at most: the max feed rate per motor is
                    /// this frequency / 80 steps/mm = 625 mm/s. A 600 mm/s diagonal move drives one
                    /// Core-XY motor at ~850 mm/s (~68 kHz): raise it to 100 kHz for that, at the cost of
                    /// doubling the step ticker load (~47% of the CPU at 100 kHz on the 64 MHz M0+)
                    #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
                    const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 50_000;

                    #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
                    const SEGMENT_QUEUE_SIZE: u8 = 40;

                    /// Step plans (windows) queued ahead of the ticker: 16 windows are 128 ms at 125 Hz.
                    /// The look-ahead chaining of a curve of short segments holds the CPU for up to
                    /// ~115 ms on this MCU (`M800`), and the ticker stalls once the queue runs out
                    #[const_env::env_item("U_SEGMENT_QUEUE_SIZE")]
                    const U_SEGMENT_QUEUE_SIZE: u8 = 16;

                }
                else if #[cfg(feature = "with-motion-delta-kinematics")] {
                    compile_error!("Not yet implemented");
                }
                else if #[cfg(feature = "with-motion-anthropomorphic-kinematics")] {
                    compile_error!("You didn't specify any supported kinematics");
                }
                else {
                    // Assuming #[cfg(feature = "with-motion-cartessian-kinematics")]
                    /// The travel of the axes from the end-stops (the printable area): X -17.3..202.7
                    /// and Y -21..199 (`X/Y_MIN_POS`..`X/Y_MAX_POS`, see
                    /// [Self::DEFAULT_WORLD_ORIGIN_WU]). Z: 0..220
                     const DEFAULT_WORLD_SIZE_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_SIZE_FU", x=220.0, y=220.0, z=220.0)
                    };

                    /// The center of the bed (world size / 2, from the bed origin, not from the
                    /// end-stops): only reported, Cartesian computes no position from it
                    const DEFAULT_WORLD_CENTER_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_CENTER_FU", x=110.0, y=110.0, z=110.0)
                    };

                    /// The offset to origin: the frame coordinate of the travel minimum, where the
                    /// end-stops are (the position after homing), as Marlin's `X_MIN_POS`, `Y_MIN_POS` and
                    /// `Z_MIN_POS`: the bed origin is 17.3 mm (X) and 21 mm (Y) from the end-stops,
                    /// and the Z of the bed plane is 0 (the probe triggers at Z -probe Z offset: a flat
                    /// bed probes at Z 0 with `G30`)
                    const DEFAULT_WORLD_ORIGIN_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_WORLD_ORIGIN_WU", x=-17.3, y=-21.0, z=0.0)
                    };

                    /// Tool to probe offset of the BLTouch: the probe position relative to the
                    /// tool, as Marlin's `NOZZLE_TO_PROBE_OFFSET`
                    #[cfg(feature="with-probe")]
                    const DEFAULT_PROBE_OFFSET_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_PROBE_OFFSET_FU", x=33.0, y=-4.0, z=-4.8)
                    };

                    /// The Z probe point in Frame Units: the X, Y where the probe touches the bed to home Z, as
                    /// Marlin's `Z_SAFE_HOMING_X_POINT` / `Z_SAFE_HOMING_Y_POINT`: the head goes to this point
                    /// minus the probe offset ([hwa::HwiContract::DEFAULT_PROBE_OFFSET_FU]), within the travel
                    /// (`G28` then parks it at the start of the X/Y travel). An axis without a
                    /// value: the center of its travel (none by default). Overridable at build time with
                    /// `DEFAULT_Z_PROBE_POINT_FU_X` / `_Y` on every board.
                    #[cfg(feature="with-probe")]
                    const DEFAULT_Z_PROBE_POINT_FU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_Z_PROBE_POINT_FU", x=110.0, y=110.0)
                    };

                    /// As Marlin's `HOMING_FEEDRATE_MM_M` (51, 51 and 5 mm/s; the X/Y back-off and
                    /// slow approach at 12.75 mm/s, the slow Z approach at 1.25 mm/s): 4080 steps/s
                    /// on X/Y and 2000 steps/s on Z, with no acceleration ramp (the motors start at
                    /// once at that rate)
                    const HOMING_FEED_RATE_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "HOMING_FEED_RATE_PS", x=51.0, y=51.0, z=5.0)
                    };

                    /// X/Y: 500 mm/s is 40 kHz (80 steps/mm), the 40 kHz step clock. Z: lead screw
                    /// (400 steps/mm), 100 mm/s is 40 kHz. E: 300 mm/s is 30 kHz (100 steps/mm)
                    const DEFAULT_MAX_SPEED_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_SPEED_PS", x=500.0, y=500.0, z=100.0, e=300.0)
                    };

                    /// X/Y tuned with s_plot on pen-test for smooth motion (frame vibrations) at a
                    /// small cost in time: against 10000 mm/s² / 200000 mm/s³ (with 50 Hz windows and
                    /// no corner limit), -63% of acceleration in the 25-100 Hz band, -51% of peak
                    /// acceleration, +7.5% of time. The jerk dominates: short moves never reach
                    /// a_max. 600 mm/s takes ~0.31 s and ~95 mm from rest (moves longer than ~190 mm).
                    /// Step rate at 600 mm/s: 48 kHz, below the 50 kHz step clock (625 mm/s).
                    /// Raising the X/Y jerk to 60000 saves ~5% of time on an FDM-like job (s_plot),
                    /// at +17% of acceleration in the 25-100 Hz band: kept.
                    ///
                    /// Z: a 0.2-0.4 mm layer change or z-hop is jerk-limited (peak ~340-430 mm/s²,
                    /// 70-90 ms, ideal S-curve); the acceleration bounds the longer moves. E: a 0.8 mm
                    /// retraction takes ~50 ms, peak ~32 mm/s (it took ~0.17 s with 2400 mm/s² and
                    /// 4800 mm/s³); the acceleration is 3000 mm/s²
                    const DEFAULT_MAX_ACCEL_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_ACCEL_PS", x=3000.0, y=3000.0, z=500.0, e=3000.0)
                    };

                    const DEFAULT_MAX_JERK_PS: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_MAX_JERK_PS", x=40000.0, y=40000.0, z=20000.0, e=200000.0)
                    };

                    /// The feed rate of the moves before the first `F` (then it is modal)
                    const DEFAULT_TRAVEL_SPEED_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_TRAVEL_SPEED_PS", 300.0)
                    };

                    /// A 90° corner at ~5 mm/s (as Klipper's default `square_corner_velocity`), and
                    /// the vertices of the curves (polylines) faster: ~50 mm/s with 8° per vertex (a
                    /// 10 mm radius at slicer resolution) instead of ~35 mm/s. On an FDM-like job
                    /// (s_plot): -8% of time, +18% of acceleration in the 25-100 Hz band. Settable
                    /// with `M205 X`
                    const DEFAULT_CORNER_SPEED_CHANGE_PS: hwa::math::Real = const {
                        hwa::make_real!(env = "DEFAULT_CORNER_SPEED_CHANGE_PS", 7.0)
                    };

                    /// Full steps per mm (independent of the micro-stepping): X/Y 10 and Z 50.
                    /// Not the usual 1.8° motors (5, 25 and ~5.8): 0.9° motors (or other
                    /// pulleys and lead screw). E 50: 800 steps/mm at 16 micro-steps, 100 steps/mm
                    /// at the 2 micro-steps here
                    const DEFAULT_UNITS_PER_WU: hwa::math::TVector<hwa::math::Real> = const {
                        hwa::make_vector_real!(env = "DEFAULT_UNITS_PER_WU", x=10.0, y=10.0, z=50.0, e=50.0)
                    };

                    const DEFAULT_MICRO_STEPS_PER_AXIS: hwa::math::TVector<u16> = const {
                        hwa::make_vector!(env = "DEFAULT_MICRO_STEPS_PER_AXIS", x=8, y=8, z=8, e=2)
                    };

                    /// 125 Hz (8 ms windows, benchmark 2026-11-27, see SKR_perf.md). The step rate ramps
                    /// linearly inside each window, so the motor acceleration is a staircase that jumps
                    /// at the window rate by ~j·T/2: at 50 Hz those steps fall in the frame resonances
                    /// of an Ender-3 (25-100 Hz) and doubled their excitation on pen-test (s_plot). At
                    /// 100 Hz the linear rate could not follow the start of an S-curve (v ∝ t²): with
                    /// 1250 mm/s² and 40000 mm/s³ the first steps were off by up to 21% of a step
                    /// period; at 125 Hz, by 0.75% at most. Faster sampling costs too much CPU here: a
                    /// window takes ~0.6 ms (more with pressure advance and input shaping), and at
                    /// 250 Hz the ticker stalled on curves of short segments. The rest (minimum) speed
                    /// is 2·f / steps per mm: 3.1 mm/s at 80 steps/mm
                    #[const_env::env_item("MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY")]
                    const MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY: u32 = 125;

                    /// The arcs and Bézier curves within 1 step (12.5 µm at 80 steps/mm, PrusaSlicer's
                    /// `gcode_resolution`) instead of 0.2: the planner (soft-float, ~5.5 ms per move)
                    /// cannot keep up with the arc-fitted gyroid infill at 0.2 (2.2 times more moves on
                    /// its small radii); its path stays within 1.8 steps of the curve (T29)
                    #[cfg(any(feature = "with-arcs", feature = "with-beziers"))]
                    #[const_env::env_item("ARC_CHORD_TOLERANCE_STEPS")]
                    const ARC_CHORD_TOLERANCE_STEPS: f32 = 1.0;

                    /// One step (pin toggle, `dedge`) per tick at most: 40 kHz / 80 steps/mm = 500 mm/s
                    /// per motor (benchmark 2026-11-27, see SKR_perf.md). The CPU is the limit on this
                    /// 64 MHz M0+: the ticker costs ~5.4 µs per tick (~9 µs with `motion-metrics`), so
                    /// 40 kHz takes 22% of the CPU (35% with the metrics) against 27% (44%) at 50 kHz,
                    /// and the time it frees goes to the planner and the step windows
                    #[const_env::env_item("STEP_PLANNER_CLOCK_FREQUENCY")]
                    const STEP_PLANNER_CLOCK_FREQUENCY: u32 = 40_000;

                    #[const_env::env_item("SEGMENT_QUEUE_SIZE")]
                    const SEGMENT_QUEUE_SIZE: u8 = 40;

                    /// Step plans (windows) queued ahead of the ticker: 16 windows are 128 ms at 125 Hz.
                    /// The look-ahead chaining of a curve of short segments holds the CPU for up to
                    /// ~115 ms on this MCU (`M800`), and the ticker stalls once the queue runs out
                    #[const_env::env_item("U_SEGMENT_QUEUE_SIZE")]
                    const U_SEGMENT_QUEUE_SIZE: u8 = 16;
                }
            }
        }
    }

    //#endregion

    //#region Constant settings for with-hot-end feature [...]

    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-end")] {

            // TH0 (PA0): 4.7K pull-up to 3.3V (VDDA), NTC to GND. The conversion is ratiometric,
            // so the reference is the full scale of the 12 bits ADC.
            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_MV")]
            const HOT_END_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_END_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_END_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            /// Hot-end thermistor: NTC 100K B3950
            #[const_env::env_item("HOT_END_THERM_BETA")]
            const HOT_END_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_END_THERM_NOMINAL_RESISTANCE")]
            const HOT_END_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            /// The pull-up of TH0 on the board: R17, 4.7 kΩ to 3.3V (schematic of the BTT SKR Mini E3
            /// V3.0, as the V2.0; R14 and R15, 2.37 kΩ, in series to PA0, C16, 0.1 µF, to ground and a
            /// BAV99 clamp). Not the internal pull-up of the MCU: an analog input has none
            #[const_env::env_item("HOT_END_THERM_PULL_UP_RESISTANCE")]
            const HOT_END_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;
        }
    }
    cfg_if::cfg_if! {
        if #[cfg(feature="with-hot-bed")] {

            // THB (PC4): 4.7K pull-up to 3.3V (VDDA), NTC to GND
            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_MV")]
            const HOT_BED_ADC_V_REF_DEFAULT_MV: u16 = 3300;

            #[const_env::env_item("HOT_BED_ADC_V_REF_DEFAULT_SAMPLE")]
            const HOT_BED_ADC_V_REF_DEFAULT_SAMPLE: u16 = 4095;

            /// Bed thermistor: NTC 100K B3950
            #[const_env::env_item("HOT_BED_THERM_BETA")]
            const HOT_BED_THERM_BETA: f32 = 3950.0;

            #[const_env::env_item("HOT_BED_THERM_NOMINAL_RESISTANCE")]
            const HOT_BED_THERM_NOMINAL_RESISTANCE: f32 = 100000.0;

            /// The pull-up of THB on the board: R18, 4.7 kΩ to 3.3V (schematic of the BTT SKR Mini E3
            /// V3.0, as the V2.0; R16 and R77, 2.37 kΩ, in series to PC4, C61, 0.1 µF, to ground)
            #[const_env::env_item("HOT_BED_THERM_PULL_UP_RESISTANCE")]
            const HOT_BED_THERM_PULL_UP_RESISTANCE: f32 = 4700.0;
        }
    }

    //#endregion

    //#region Customization of Mutex types [...]

    type EventBusPubSubMutexType = types::EventBusPubSubMutexType;
    type WatchDogMutexStrategy = types::WatchDogMutexStrategy;

    cfg_if::cfg_if! {
        if #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed"))] {
            type DeferChannelMutexType = types::DeferChannelMutexType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexType = types::StepActuatorMutexType;
            type MotionSignalMutexType = types::MotionSignalMutexType;
            type MotionRingBufferMutexType = types::MotionRingBufferMutexType;
            type MotionConfigMutexType = types::MotionConfigMutexType;
            type MotionStatusMutexType = types::MotionStatusMutexType;
            type MotionDriverMutexType = types::MotionDriverMutexType;
        }
    }

    //#endregion

    //#region Locking strategies for shared devices/controllers/adaptors [...]
    type EventBusMutexStrategy = types::EventBusMutexStrategy;

    //#endregion

    //#region "devices declarations and constant parameters"

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-usb")] {
            #[const_env::env_item("SERIAL_USB_PACKET_SIZE")]
            const SERIAL_USB_PACKET_SIZE: usize = 64;

            type SerialUsbTx = types::SerialUsbTxMutexStrategy;
            type SerialUsbRx = io::serial_usb::SerialUsbRxInputStream;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-1")] {

            #[const_env::env_item("SERIAL_PORT1_BAUD_RATE")]
            const SERIAL_PORT1_BAUD_RATE: u32 = 115200;
            #[const_env::env_item("SERIAL_PORT1_RX_BUFFER_SIZE")]
            const SERIAL_PORT1_RX_BUFFER_SIZE: usize = 128;

            type SerialPort1Tx = types::SerialPort1TxMutexStrategy;
            type SerialPort1Rx = device::SerialPort1Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-serial-port-2")] {
            #[const_env::env_item("SERIAL_PORT2_BAUD_RATE")]
            const SERIAL_PORT2_BAUD_RATE: u32 = 250000;
            #[const_env::env_item("SERIAL_PORT2_RX_BUFFER_SIZE")]
            const SERIAL_PORT2_RX_BUFFER_SIZE: usize = 128;

            type SerialPort2Tx = types::SerialPort2TxMutexStrategy;
            type SerialPort2Rx = device::SerialPort2Rx;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-spi")] {
            #[const_env::env_item("SPI_FREQUENCY")]
            const SPI_FREQUENCY: u32 = 20_000_000;
            type SpiController = types::Spi1MutexStrategyType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-i2c")] {
            #[const_env::env_item("I2C_FREQUENCY")]
            const I2C_FREQUENCY: u32 = 100_000;
            type I2cMotionMutexStrategy = types::I2cMutexStrategyType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {
            type StepActuatorMutexStrategy = types::StepActuatorMuxtexStrategy;
            type StepActuator = device::StepActuator;
        }
    }

    /// TIM1 and TIM2 running free, a stream of step times per motor (see [step_engine])
    #[cfg(feature = "step-engine-dma")]
    type StepStreams = step_engine::SkrStreams;

    /// What the step engine keeps up with, all the motors together (see
    /// [step_engine::MAX_STEP_RATE]): X alone at 350 mm/s at 80 steps/mm in edge mode
    #[cfg(all(feature = "with-motion", feature = "step-engine-dma"))]
    const MAX_STEP_RATE: u32 = step_engine::MAX_STEP_RATE;

    cfg_if::cfg_if! {
        if #[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))] {
            type MotionBroadcastChannelMutexType = types::MotionBroadcastChannelMutexType;

            type MotionSenderMutexStrategy = types::MotionSenderMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-ps-on")] {
            type PSOnMutexStrategy = types::PSOnMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-eeprom")] {
            type EepromMutexStrategy = types::EepromMutexStrategy;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-probe")] {
            type ProbePwm = types::ProbePwmMutexStrategy;
            type ProbePwmChannel = hwa::HwiResource<device::PwmProbeChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-hot-end")] {
            type HotEndAdc = types::HotEndAdcMutexStrategy;
            type HotEndAdcPin = hwa::HwiResource<device::HotEndAdcPin>;
            type HotEndPwm = types::HotEndPwmMutexStrategy;
            type HotEndPwmChannel = hwa::HwiResource<device::HotEndPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-hot-bed")] {
            type HotBedAdc = types::HotBedAdcMutexStrategy;
            type HotBedAdcPin = hwa::HwiResource<device::HotBedAdcPin>;
            type HotBedPwm = types::HotBedPwmMutexStrategy;
            type HotBedPwmChannel = hwa::HwiResource<device::HotBedPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-layer")] {
            type FanLayerPwm = types::FanLayerPwmMutexStrategy;
            type FanLayerPwmChannel = hwa::HwiResource<device::FanLayerPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-laser-or-spindle")] {
            type LaserPwm = types::LaserPwmMutexStrategy;
            type LaserPwmChannel = hwa::HwiResource<device::LaserPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-fan-extra-1")] {
            type FanExtra1Pwm = types::FanExtra1PwmMutexStrategy;
            type FanExtra1PwmChannel = hwa::HwiResource<device::FanExtra1PwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-coolant")] {
            type CoolantPwm = types::CoolantPwmMutexStrategy;
            type CoolantPwmChannel = hwa::HwiResource<device::CoolantPwmChannel>;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-sd-card")] {
            #[const_env::env_item("SD_CARD_MAX_FILES")]
            const SD_CARD_MAX_FILES: usize = 4;
            #[const_env::env_item("SD_CARD_MAX_DIRS")]
            const SD_CARD_MAX_DIRS: usize = 4;
            type SDCardBlockDevice = types::SDCardBlockDevice;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-print-job")] {
            type PrinterControllerSignalMutexType = types::PrinterControllerSignalMutexType;
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-trinamic")] {
            #[const_env::env_item("TRINAMIC_UART_BAUD_RATE")]
            const TRINAMIC_UART_BAUD_RATE: u32 = 4096;
            type TrinamicUartDevice = types::TrinamicUartDevice;

            /// The on-board TMC2209 (0R11), as Marlin's `X_RSENSE`...
            #[const_env::env_item("TRINAMIC_RSENSE_OHMS")]
            const TRINAMIC_RSENSE_OHMS: f32 = 0.11;

            /// As the Marlin profile of the machine (`X_CURRENT`... `E0_CURRENT`, mA RMS):
            /// IRUN 17 (~551 mA) and 25 (~789 mA), with the high sensitivity range (vsense)
            const TRINAMIC_RUN_CURRENT_MA: hwa::math::TVector<u16> = const {
                hwa::make_vector!(env = "TRINAMIC_RUN_CURRENT_MA", x=580, y=580, z=580, e=800)
            };

            /// As Marlin's `HOLD_MULTIPLIER`
            #[const_env::env_item("TRINAMIC_HOLD_MULTIPLIER")]
            const TRINAMIC_HOLD_MULTIPLIER: f32 = 0.5;

        }
    }

    //#endregion

    fn init_heap() {
        hwa::info!("Initializing heap ({}) bytes", Contract::MAX_HEAP_SIZE_BYTES);
        use core::mem::MaybeUninit;
        #[unsafe(link_section = ".bss")]
        static mut HEAP_MEM: [MaybeUninit<u8>; Contract::MAX_HEAP_SIZE_BYTES] =
            [MaybeUninit::uninit(); Contract::MAX_HEAP_SIZE_BYTES];
        unsafe {
            #[allow(static_mut_refs)]
            HEAP.init(HEAP_MEM.as_ptr() as usize, Contract::MAX_HEAP_SIZE_BYTES)
        }
    }

    async fn init(_spawner: embassy_executor::Spawner) -> hwa::HwiContext<Self> {

        //#region "Bootloader reset"

        cfg_if::cfg_if! {
            if #[cfg(not(feature = "without-bootloader"))] {

                // Reset bootloader state

                // SYSCFG: Dead battery pull-down resistors functionality should be enabled by default on startup
                embassy_stm32::pac::SYSCFG.cfgr1().modify(|w| {
                    w.set_ucpd1_strobe(true);
                    w.set_ucpd2_strobe(true);
                });

                // RCC: Enable HSI and wait for it to be ready
                embassy_stm32::pac::RCC.cr().modify(|w| {
                    w.set_hsion(true)
                });
                while !embassy_stm32::pac::RCC.cr().read().hsirdy() {}

                // CFGR: Write its default
                embassy_stm32::pac::RCC.cfgr().write(|_w| {
                });

                // RCC: Enable HSI only. Wait for PLL to be unready
                embassy_stm32::pac::RCC.cr().write(|w| {
                    w.set_hsion(true)
                });
                while embassy_stm32::pac::RCC.cr().read().pllrdy() {}

                // Reset values from datasheet
                embassy_stm32::pac::RCC.pllcfgr().write_value(embassy_stm32::pac::rcc::regs::Pllcfgr(0x00001000));
                embassy_stm32::pac::RCC.gpioenr().write_value(embassy_stm32::pac::rcc::regs::Gpioenr(0x00001000));
                embassy_stm32::pac::RCC.ahbenr().write_value(embassy_stm32::pac::rcc::regs::Ahbenr(0x000000100));
                embassy_stm32::pac::RCC.apbenr1().write_value(embassy_stm32::pac::rcc::regs::Apbenr1(0x000000000));
                embassy_stm32::pac::RCC.apbenr2().write_value(embassy_stm32::pac::rcc::regs::Apbenr2(0x000000000));

                unsafe {
                    hwa::trace!("Setting VTOR...");
                    #[allow(unused_mut)]
                    let mut p = cortex_m::Peripherals::steal();
                    hwa::trace!("VTOR WAS AT: {} ", p.SCB.vtor.read());
                    p.SCB.vtor.write(0x2000);
                    hwa::trace!("VTOR SET TO: {} ", p.SCB.vtor.read());
                }
            }
            else {
                compile_error!("You should not compile without bootloader")
            }
        }
        //#endregion

        //#region "RCC setup"

        let mut config = embassy_stm32::Config::default();

        config.rcc.hsi = None;
        config.rcc.hse = Some(
            embassy_stm32::rcc::Hse {
                freq: embassy_stm32::time::Hertz(8_000_000),
                mode: embassy_stm32::rcc::HseMode::Oscillator
            }
        );
        config.rcc.pll = Some(
            embassy_stm32::rcc::Pll {
                // HSE = 8MHz
                source: embassy_stm32::rcc::PllSource::HSE,
                prediv: embassy_stm32::rcc::PllPreDiv::DIV1,
                mul: embassy_stm32::rcc::PllMul::MUL24,
                // SysClk = 8 / 1 * 24 / 3 = 64MHz
                divr: Some(embassy_stm32::rcc::PllRDiv::DIV3),
                // PLLQ = 8 / 1 * 24 / 4 = 48MHz
                divq: Some(embassy_stm32::rcc::PllQDiv::DIV4),
                // PLLP = 8 / 1 * 24 / 3 = 64MHz
                divp: Some(embassy_stm32::rcc::PllPDiv::DIV3),
            }
        );
        config.rcc.sys = embassy_stm32::rcc::Sysclk::PLL1_R;
        // PllQ does not work for Usb in this board (so far)
        config.rcc.hsi48 = Some(embassy_stm32::rcc::Hsi48Config { sync_from_usb: true });
        config.rcc.mux.usbsel = embassy_stm32::rcc::mux::Usbsel::HSI48;
        // HCLK = {Power, AHB bus, core, memory, DMA, System timer, FCLK} = 64MHz
        config.rcc.ahb_pre = embassy_stm32::rcc::AHBPrescaler::DIV1;
        // PCLK = APB peripheral clocks = 64MHz
        // TPCLK = APOB timer clocks = 64MHz
        config.rcc.ahb_pre = embassy_stm32::rcc::AHBPrescaler::DIV1;
        config.rcc.low_power_run = false;
        // The laser PWM's LPTIM2 on PCLK (its reset value, set for the record): 64 MHz, a period
        // of 12 800 clocks at 5 kHz
        #[cfg(feature = "with-laser-or-spindle")]
        {
            config.rcc.mux.lptim2sel = embassy_stm32::rcc::mux::Lptim2sel::PCLK1;
        }
        // Every DMA channel interrupt (`dma::init` enables them all; the default, P0, is the step
        // ticker's level)
        config.bdma_interrupt_priority = irq_priority::PERIPHERAL;
        let p = embassy_stm32::init(config);

        // Flash prefetch. embassy-stm32 0.6 leaves it off (reset value): with 2 wait states at
        // 64 MHz every sequential fetch stalls, which slows down all the code (the soft-float
        // library above all). The G0B1RE runs in dual-bank mode, where a prefetch can fail on a
        // branch across the banks (errata ES0548 2.2.10, no fix): it is only turned on when the
        // whole code sits in bank 1. With release-opt and every feature the code ends close to
        // 0x0804_0000: CI checks it (`.github/workflows/rust.yml`, SKR Mini E3 V3 flash layout)
        {
            unsafe extern "C" {
                static __etext: u8;
            }
            const FLASH_BANK2_BASE: usize = 0x0804_0000;
            let etext = core::ptr::addr_of!(__etext) as usize;
            if etext <= FLASH_BANK2_BASE {
                embassy_stm32::pac::FLASH.acr().modify(|w| w.set_prften(true));
                hwa::info!("Flash prefetch on (code ends at {:#x})", etext);
            } else {
                hwa::warn!("Flash prefetch off: the code reaches flash bank 2 ({:#x})", etext);
            }
        }

        // embassy-stm32 >= 0.5 requires binding the DMA channel interrupts too. On the G0B1 most
        // DMA channels share a single interrupt line, and an interrupt can only be bound once, so
        // all the bindings live in this single (feature-gated) declaration.
        embassy_stm32::bind_interrupts!(struct BoardIrqs {
            #[cfg(feature = "with-serial-port-1")]
            USART1 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::USART1>;
            #[cfg(feature = "with-serial-port-2")]
            USART2_LPUART2 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::USART2>;
            #[cfg(feature = "with-trinamic")]
            USART3_4_5_6_LPUART1 => embassy_stm32::usart::InterruptHandler<embassy_stm32::peripherals::USART4>;
            #[cfg(feature = "with-spi")]
            DMA1_CHANNEL2_3 =>
                embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH2>,
                embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH3>;
            #[cfg(feature = "with-eeprom")]
            I2C1 => embassy_stm32::i2c::EventInterruptHandler<embassy_stm32::peripherals::I2C1>,
                embassy_stm32::i2c::ErrorInterruptHandler<embassy_stm32::peripherals::I2C1>;
            #[cfg(any(feature = "with-serial-port-1", feature = "with-serial-port-2", feature = "with-trinamic", feature = "with-eeprom"))]
            DMA1_CH4_7_DMA2_CH1_5_DMAMUX1_OVR =>
                #[cfg(feature = "with-eeprom")]
                embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH4>,
                #[cfg(feature = "with-eeprom")]
                embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH5>,
                #[cfg(feature = "with-trinamic")]
                embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH6>,
                #[cfg(feature = "with-trinamic")]
                embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH7>,
                #[cfg(feature = "with-serial-port-1")]
                embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH2>,
                #[cfg(feature = "with-serial-port-1")]
                embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH3>,
                #[cfg(feature = "with-serial-port-2")]
                embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH4>,
                #[cfg(feature = "with-serial-port-2")]
                embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA2_CH5>;
        });

        //#endregion

        embassy_stm32::pac::SYSCFG.cfgr1().write(|w| {
            // https://www.st.com/resource/en/reference_manual/rm0454-stm32g0x0-advanced-armbased-32bit-mcus-stmicroelectronics.pdf
            //  set_pa11_rmp and set_pa12_rmp (bits 3 and 4)
            let val = true;
            let off = 3usize;
            w.0 = (w.0 & !(0x01 << off)) | (((val as u32) & 0x01) << off);
            let off = 4usize;
            w.0 = (w.0 & !(0x01 << off)) | (((val as u32) & 0x01) << off);
        });

        {
            use embassy_stm32::interrupt::InterruptExt;
            embassy_stm32::interrupt::TIM3_TIM4.set_priority(irq_priority::TIME_DRIVER);
        }

        //#region "with-serial-usb"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-usb")] {

                embassy_stm32::bind_interrupts!(struct UsbIrqs {
                    USB_UCPD1_2 => embassy_stm32::usb::InterruptHandler<embassy_stm32::peripherals::USB>;
                });

                {
                    use embassy_stm32::interrupt::InterruptExt;
                    embassy_stm32::interrupt::USB_UCPD1_2.set_priority(irq_priority::PERIPHERAL);
                }

                hwa::info!("Creating USB Driver");
                let mut usb_serial_device = io::serial_usb::SerialUsbDevice::new(
                    embassy_stm32::usb::Driver::new(p.USB, UsbIrqs, p.PA12, p.PA11)
                );
                hwa::info!("Spawning USB Driver Task");
                usb_serial_device.spawn(_spawner);

                let (usb_serial_rx_device, sender) = usb_serial_device.split();
                let serial_usb_tx = hwa::make_static_async_controller!(
                    "UsbSerialTxController",
                    types::SerialUsbTxMutexStrategy,
                    sender
                );

                let serial_usb_rx_stream = device::SerialUsbRxInputStream::new(usb_serial_rx_device);
            }
        }

        //#endregion

        //#region "with-serial-port-1"

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-serial-port-1"))] {

                {
                    use embassy_stm32::interrupt::InterruptExt;
                    embassy_stm32::interrupt::USART1.set_priority(irq_priority::PERIPHERAL);
                    embassy_stm32::interrupt::DMA1_CHANNEL2_3.set_priority(irq_priority::PERIPHERAL);
                }

                let mut cfg = embassy_stm32::usart::Config::default();
                cfg.baudrate = Self::SERIAL_PORT1_BAUD_RATE;
                cfg.data_bits = embassy_stm32::usart::DataBits::DataBits8;
                cfg.stop_bits = embassy_stm32::usart::StopBits::STOP1;
                cfg.parity = embassy_stm32::usart::Parity::ParityNone;
                cfg.detect_previous_overrun = true;

                // UNAVOIDABLE-PANIC: the UART is configured from build constants (baud rate, 8N1) on the
                // fixed clock of the board: it fails at every boot or never (a baud rate that clock cannot
                // produce). The port is part of the board's types: there is no board without it to go on with
                let (serial_port_1_tx_device, serial_port_1_rx_device) = embassy_stm32::usart::Uart::new(
                    p.USART1, p.PA10, p.PA9,
                    p.DMA2_CH3, p.DMA2_CH2,
                    BoardIrqs,
                    cfg,
                ).expect("Ready").split();
                let serial_port_1_tx = hwa::make_static_async_controller!(
                    "SerialPort1Tx",
                    types::SerialPort1TxMutexStrategy,
                    hwa::SerialTxWrapper::new(serial_port_1_tx_device, Self::SERIAL_PORT1_BAUD_RATE)
                );
                let serial_port_1_rx_stream = device::SerialPort1Rx::new(serial_port_1_rx_device);
            }
        }

        //#endregion

        //#region "with-serial-port-2"

        cfg_if::cfg_if! {
            if #[cfg(all(feature = "with-serial-port-2"))] {

                {
                    use embassy_stm32::interrupt::InterruptExt;
                    embassy_stm32::interrupt::USART2_LPUART2.set_priority(irq_priority::PERIPHERAL);
                    embassy_stm32::interrupt::DMA1_CH4_7_DMA2_CH1_5_DMAMUX1_OVR.set_priority(irq_priority::PERIPHERAL);
                }

                let mut cfg = embassy_stm32::usart::Config::default();
                cfg.baudrate = Self::SERIAL_PORT2_BAUD_RATE;
                cfg.data_bits = embassy_stm32::usart::DataBits::DataBits8;
                cfg.stop_bits = embassy_stm32::usart::StopBits::STOP1;
                cfg.parity = embassy_stm32::usart::Parity::ParityNone;
                cfg.detect_previous_overrun = true;

                // UNAVOIDABLE-PANIC: the UART is configured from build constants (baud rate, 8N1) on the
                // fixed clock of the board: it fails at every boot or never (a baud rate that clock cannot
                // produce). The port is part of the board's types: there is no board without it to go on with
                let (serial_port_2_tx_device, serial_port_2_rx_device) = embassy_stm32::usart::Uart::new(
                    p.USART2, p.PA3, p.PA2,
                    p.DMA2_CH5, p.DMA2_CH4,
                    BoardIrqs,
                    cfg,
                ).expect("Ready").split();
                let serial_port_2_tx = hwa::make_static_async_controller!(
                    "SerialPort2Tx",
                    types::SerialPort2TxMutexStrategy,
                    hwa::SerialTxWrapper::new(serial_port_2_tx_device, Self::SERIAL_PORT2_BAUD_RATE)
                );
                let serial_port_2_rx_stream = device::SerialPort2Rx::new(serial_port_2_rx_device);
            }
        }

        //#endregion

        //#region "with-motion"

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-motion")] {
                let motion_pins = device::StepActuator {
                    #[cfg(feature = "with-x-axis")]
                    x_enable_pin: embassy_stm32::gpio::Output::new(p.PB14, embassy_stm32::gpio::Level::High, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-y-axis")]
                    y_enable_pin: embassy_stm32::gpio::Output::new(p.PB11, embassy_stm32::gpio::Level::High, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-z-axis")]
                    z_enable_pin: embassy_stm32::gpio::Output::new(p.PB1, embassy_stm32::gpio::Level::High, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-e-axis")]
                    e_enable_pin: embassy_stm32::gpio::Output::new(p.PD1, embassy_stm32::gpio::Level::High, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(all(feature = "with-endstops", feature = "with-x-axis"))]
                    x_endstop_pin: embassy_stm32::gpio::Input::new(p.PC0, embassy_stm32::gpio::Pull::Up),
                    #[cfg(all(feature = "with-endstops", feature = "with-y-axis"))]
                    y_endstop_pin: embassy_stm32::gpio::Input::new(p.PC1, embassy_stm32::gpio::Pull::Up),
                    #[cfg(all(feature = "with-endstops", feature = "with-z-axis"))]
                    z_endstop_pin: embassy_stm32::gpio::Input::new(p.PC2, embassy_stm32::gpio::Pull::Up),
                    #[cfg(all(feature = "with-endstops", feature = "with-e-axis"))]
                    e_endstop_pin: embassy_stm32::gpio::Input::new(p.PC15, embassy_stm32::gpio::Pull::Up),
                    #[cfg(feature = "with-x-axis")]
                    x_step_pin: embassy_stm32::gpio::Output::new(p.PB13, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-y-axis")]
                    y_step_pin: embassy_stm32::gpio::Output::new(p.PB10, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-z-axis")]
                    z_step_pin: embassy_stm32::gpio::Output::new(p.PB0, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-e-axis")]
                    e_step_pin: embassy_stm32::gpio::Output::new(p.PB3, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-x-axis")]
                    x_dir_pin: embassy_stm32::gpio::Output::new(p.PB12, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-y-axis")]
                    y_dir_pin: embassy_stm32::gpio::Output::new(p.PB2, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-z-axis")]
                    z_dir_pin: embassy_stm32::gpio::Output::new(p.PC5, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                    #[cfg(feature = "with-e-axis")]
                    e_dir_pin: embassy_stm32::gpio::Output::new(p.PB4, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::VeryHigh),
                };
                // The STEP pins above stay GPIO outputs (the step ticker's) until the engine starts
                #[cfg(feature = "step-engine-dma")]
                step_engine::init(p.TIM1, p.TIM2, p.DMA2_CH1, p.DMA2_CH2, p.DMA2_CH3);
            }
        }

        //#endregion

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-spi")] {

                {
                    use embassy_stm32::interrupt::InterruptExt;
                    embassy_stm32::interrupt::SPI1.set_priority(irq_priority::PERIPHERAL);
                    embassy_stm32::interrupt::DMA1_CHANNEL2_3.set_priority(irq_priority::PERIPHERAL);
                }

                let spi = {
                    let mut cfg = embassy_stm32::spi::Config::default();
                    cfg.frequency = embassy_stm32::time::Hertz(Self::SPI_FREQUENCY);
                    hwa::make_static_async_controller!(
                        "SPI1Controller",
                        types::Spi1MutexStrategyType,
                        device::Spi1::new(
                            p.SPI1, p.PA5, p.PA7, p.PA6, p.DMA1_CH3, p.DMA1_CH2, BoardIrqs, cfg
                        )
                    )
                };
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-sd-card")] {

                let sd_card_block_device = hwa::sd_card_spi::SPIAdapter::new(
                    spi.clone(),
                    embassy_stm32::gpio::Output::new(p.PA4,
                        embassy_stm32::gpio::Level::High,
                        embassy_stm32::gpio::Speed::VeryHigh
                    )
                )
                // The card is initialized at <= 400 kHz (SD spec), then used at SPI_FREQUENCY
                .with_frequency_control(
                    |spi, hz| {
                        let mut cfg = embassy_stm32::spi::Config::default();
                        cfg.frequency = embassy_stm32::time::Hertz(hz);
                        let _ = spi.set_config(&cfg);
                    },
                    Self::SPI_FREQUENCY,
                );
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-trinamic")] {
                {
                    use embassy_stm32::interrupt::InterruptExt;
                    embassy_stm32::interrupt::USART3_4_5_6_LPUART1.set_priority(irq_priority::PERIPHERAL);
                }
                let trinamic_uart = {
                    let mut cfg = embassy_stm32::usart::Config::default();
                    cfg.baudrate = Self::TRINAMIC_UART_BAUD_RATE;
                    cfg.data_bits = embassy_stm32::usart::DataBits::DataBits8;
                    cfg.stop_bits = embassy_stm32::usart::StopBits::STOP1;
                    cfg.parity = embassy_stm32::usart::Parity::ParityNone;
                    cfg.detect_previous_overrun = false;
                    // UNAVOIDABLE-PANIC: the UART of the drivers is configured from build constants (baud rate,
                    // 8N1) on the fixed clock of the board: it fails at every boot or never (a baud rate that clock
                    // cannot produce). It is part of the board's types: there is no board without it to go on with
                    io::TrinamicUartWrapper::new(
                        device::TrinamicUart::new(p.USART4, p.PC11, p.PC10,
                            p.DMA1_CH7, p.DMA1_CH6, BoardIrqs,
                            cfg).expect("Ready")
                        )
                };
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-eeprom")] {
                {
                    use embassy_stm32::interrupt::InterruptExt;
                    embassy_stm32::interrupt::I2C1.set_priority(irq_priority::PERIPHERAL);
                }
                let eeprom = {
                    let mut cfg = embassy_stm32::i2c::Config::default();
                    cfg.frequency = embassy_stm32::time::khz(400);
                    // The board has external pull-ups: the internal ones are just a fallback
                    cfg.sda_pullup = true;
                    cfg.scl_pullup = true;
                    let i2c = device::EepromI2c::new(
                        p.I2C1, p.PB6, p.PB7, p.DMA1_CH4, p.DMA1_CH5, BoardIrqs, cfg,
                    );
                    hwa::make_static_async_controller!(
                        "Eeprom",
                        types::EepromMutexStrategy,
                        device::Eeprom::new(i2c, hwa::eeprom::DEFAULT_I2C_24CXX_ADDRESS)
                    )
                };
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-ps-on")] {
                let ps_on = hwa::make_static_sync_controller!(
                    "PSOn",
                    types::PSOnMutexStrategy,
                    device::PsOnPin::new(p.PC13, embassy_stm32::gpio::Level::Low, embassy_stm32::gpio::Speed::Low)
                );
            }
        }
        
        cfg_if::cfg_if!{
            if #[cfg(all(feature = "with-probe", feature = "step-engine-dma"))] {
                // TIM2 is the step engine's: the servo on PA1's other timer output, TIM15_CH1N
                // (AF5). The driver enables CH1 and CH1N (complementary: OC1N is the inverse of
                // OC1REF), CC1NP inverts it back. CH1's pin (PA2) is not set to TIM15: no output
                let pwm_servo = hwa::make_static_sync_controller!(
                    "PwmServo",
                    types::ServoPwmMutexStrategy,
                    {
                        let servo = device::PwmServo::new(
                            p.TIM15,
                            None,
                            Some(embassy_stm32::timer::complementary_pwm::ComplementaryPwmPin::new(p.PA1, embassy_stm32::gpio::OutputType::PushPull)),
                            None, None, None, None, None, None,
                            embassy_stm32::time::hz(50),
                            embassy_stm32::timer::low_level::CountingMode::EdgeAlignedUp,
                        );
                        embassy_stm32::pac::TIM15.ccer().modify(|w| w.set_ccnp(0, true));
                        servo
                    }
                );
                let probe_pwm = pwm_servo.clone();
                let probe_pwm_channel = hwa::HwiResource::new(device::PwmProbeChannel::Ch1);
            } else if #[cfg(any(feature = "with-probe"))] {
                let pwm_servo = hwa::make_static_sync_controller!(
                    "PwmServo",
                    types::ServoPwmMutexStrategy,
                    device::PwmServo::new(
                        p.TIM2,
                        None, // PA0 | PA15 | PA5 | PC4
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PA1, embassy_stm32::gpio::OutputType::PushPull)), // PA1 | PB3 | PC5
                        None, // PA2 | PB10 | PC6
                        None, // PA3 | PB11 | PC7
                        embassy_stm32::time::hz(50),
                        embassy_stm32::timer::low_level::CountingMode::CenterAlignedBothInterrupts,
                    )
                );
                
            }
        }

        cfg_if::cfg_if!{
            if #[cfg(all(feature = "with-probe", not(feature = "step-engine-dma")))] {
                let probe_pwm = pwm_servo.clone();
                let probe_pwm_channel = hwa::HwiResource::new(device::PwmProbeChannel::Ch2);
            }
        }

        //#region "Fans and heaters (TIM3)"

        // Pinout (BTT SKR Mini E3 V3.0 schematic):
        //  FAN0  PC6 TIM3_CH1 | FAN1 PC7 TIM3_CH2 | HE0 PC8 TIM3_CH3 | BED PC9 TIM3_CH4
        // Low frequency PWM: it is fine for the heater MOSFETs (low switching losses) and fans.
        cfg_if::cfg_if!{
            if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-fan-layer", feature = "with-fan-extra-1"))] {
                let pwm_tim3 = hwa::make_static_sync_controller!(
                    "PwmTim3Controller",
                    types::Tim3PwmMutexStrategy,
                    device::PwmFan0Fan1HotendHotbed::new(
                        p.TIM3,
                        {
                            #[cfg(feature = "with-fan-layer")]
                            { Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PC6, embassy_stm32::gpio::OutputType::PushPull)) }
                            #[cfg(not(feature = "with-fan-layer"))]
                            { None }
                        },
                        {
                            #[cfg(feature = "with-fan-extra-1")]
                            { Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PC7, embassy_stm32::gpio::OutputType::PushPull)) }
                            #[cfg(not(feature = "with-fan-extra-1"))]
                            { None }
                        },
                        {
                            #[cfg(feature = "with-hot-end")]
                            { Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PC8, embassy_stm32::gpio::OutputType::PushPull)) }
                            #[cfg(not(feature = "with-hot-end"))]
                            { None }
                        },
                        {
                            #[cfg(feature = "with-hot-bed")]
                            { Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PC9, embassy_stm32::gpio::OutputType::PushPull)) }
                            #[cfg(not(feature = "with-hot-bed"))]
                            { None }
                        },
                        embassy_stm32::time::hz(100),
                        embassy_stm32::timer::low_level::CountingMode::EdgeAlignedUp,
                    )
                );
            }
        }

        cfg_if::cfg_if!{
            if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
                use embassy_stm32::adc::AdcChannel;
                let hotend_hotbed_adc = hwa::make_static_async_controller!(
                    "AdcHotendHotbedController",
                    types::HotEndHotBedAdcMutexStrategy,
                    device::HotEndHotBedAdc::new(p.ADC1, p.DMA1_CH1)
                );
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-end")] {
                let hot_end_adc = hotend_hotbed_adc.clone();
                let hot_end_adc_pin = hwa::HwiResource::new(p.PA0.degrade_adc());
                let hot_end_pwm = pwm_tim3.clone();
                let hot_end_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch3);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-hot-bed")] {
                let hot_bed_adc = hotend_hotbed_adc.clone();
                let hot_bed_adc_pin = hwa::HwiResource::new(p.PC4.degrade_adc());
                let hot_bed_pwm = pwm_tim3.clone();
                let hot_bed_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch4);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-layer")] {
                let fan_layer_pwm = pwm_tim3.clone();
                let fan_layer_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch1);
            }
        }

        cfg_if::cfg_if! {
            if #[cfg(feature = "with-fan-extra-1")] {
                let fan_extra1_pwm = pwm_tim3.clone();
                let fan_extra1_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch2);
            }
        }

        //#endregion

        //#region "Laser (LPTIM2)"

        // The TTL input of a laser module, on the Neopixel1 header (GND, PA8, PWR): PA8
        // (LPTIM2_OUT), 5 kHz (as the MKS Robin Nano and the Nucleo CNC hat). Not on PA8's TIM1_CH1:
        // TIM1 is the step engine's (see `io::laser`). The RGB LEDs are not driven by printhor.
        // Switched by the step executor along the motion (M3/M4 power, off on the rapids): a
        // critical section mutex (see `types::LaserMutexType`)
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-laser-or-spindle")] {
                let laser_pwm = hwa::make_static_sync_controller!(
                    "PwmLaser",
                    types::LaserPwmMutexStrategy,
                    device::PwmLaser::new(p.LPTIM2, p.PA8, embassy_stm32::time::hz(5_000))
                );
                let laser_pwm_channel = hwa::HwiResource::new(io::laser::LaserChannel);
            }
        }

        //#endregion

        //#region "Coolant (TIM15)"

        // FAN2 (PB15, TIM15_CH2), a switched power output like FAN0/FAN1: for the pump or the
        // valve of the coolant (through a relay when it is not a 24 V one). On/off: M7/M8 full on
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-coolant")] {
                let coolant_pwm = hwa::make_static_sync_controller!(
                    "PwmCoolant",
                    types::CoolantPwmMutexStrategy,
                    device::PwmCoolant::new(
                        p.TIM15,
                        None,
                        Some(embassy_stm32::timer::simple_pwm::PwmPin::new(p.PB15, embassy_stm32::gpio::OutputType::PushPull)),
                        None,
                        None,
                        embassy_stm32::time::hz(100),
                        embassy_stm32::timer::low_level::CountingMode::EdgeAlignedUp,
                    )
                );
                let coolant_pwm_channel = hwa::HwiResource::new(embassy_stm32::timer::Channel::Ch2);
            }
        }

        //#endregion

        // Return the HWI Context with HWI peripherals and controllers

        hwa::HwiContext {
            sys_watch_dog : hwa::make_static_async_controller!(
                "WatchDogController",
                types::WatchDogMutexStrategy,
                device::Watchdog::new(p.IWDG, Self::WATCHDOG_TIMEOUT_US),
            ),
            #[cfg(feature = "with-serial-usb")]
            serial_usb_tx,
            #[cfg(feature = "with-serial-usb")]
            serial_usb_rx_stream,
            #[cfg(feature = "with-serial-port-1")]
            serial_port_1_tx,
            #[cfg(feature = "with-serial-port-1")]
            serial_port_1_rx_stream,
            #[cfg(feature = "with-serial-port-2")]
            serial_port_2_tx,
            #[cfg(feature = "with-serial-port-2")]
            serial_port_2_rx_stream,
            #[cfg(feature = "with-spi")]
            spi,
            #[cfg(feature = "with-sd-card")]
            sd_card_block_device,
            #[cfg(feature = "with-i2c")]
            i2c,
            #[cfg(feature = "with-ps-on")]
            ps_on,
            #[cfg(feature = "with-eeprom")]
            eeprom,
            #[cfg(feature = "with-motion")]
            motion_pins,
            #[cfg(feature = "with-trinamic")]
            trinamic_uart,
            #[cfg(feature = "with-motion-broadcast")]
            motion_sender,
            #[cfg(feature = "with-probe")]
            probe_pwm,
            #[cfg(feature = "with-probe")]
            probe_pwm_channel,
            #[cfg(feature = "with-laser-or-spindle")]
            laser_pwm,
            #[cfg(feature = "with-laser-or-spindle")]
            laser_pwm_channel,
            #[cfg(feature = "with-coolant")]
            coolant_pwm,
            #[cfg(feature = "with-coolant")]
            coolant_pwm_channel,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm,
            #[cfg(feature = "with-fan-layer")]
            fan_layer_pwm_channel,
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra1_pwm,
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra1_pwm_channel,
            #[cfg(feature = "with-hot-end")]
            hot_end_adc,
            #[cfg(feature = "with-hot-end")]
            hot_end_adc_pin,
            #[cfg(feature = "with-hot-end")]
            hot_end_pwm,
            #[cfg(feature = "with-hot-end")]
            hot_end_pwm_channel,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_adc,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_adc_pin,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_pwm,
            #[cfg(feature = "with-hot-bed")]
            hot_bed_pwm_channel,
            #[cfg(feature = "with-motion-broadcast")]
            high_priority_core: hwa::NoDevice,
        }
    }

    fn sys_reset() {
        cortex_m::peripheral::SCB::sys_reset();
    }

    fn sys_stop() {
        // Not needed
    }

    // Execute closure f in an interrupt-free context.
    // In native this is not required, so does nothing
    fn interrupt_free<F, R>(f: F) -> R
    where
        F: FnOnce() -> R,
    {
        f()
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion")] {

            fn setup_ticker() {
                unsafe {
                    let mut p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    syst.set_clock_source(cortex_m::peripheral::syst::SystClkSource::Core);
                    let reload: u32 = ((Contract::PROCESSOR_SYS_CK_MHZ / Contract::STEP_PLANNER_CLOCK_FREQUENCY) - 1).max(1);
                    hwa::info!(
                        "SYST reload set to {} ({} Hz)",
                        reload,
                        Contract::STEP_PLANNER_CLOCK_FREQUENCY
                    );
                    syst.set_reload(reload);
                    syst.clear_current();
                    p.SCB.set_priority(cortex_m::peripheral::scb::SystemHandler::SysTick, irq_priority::STEP_TICKER);
                }
            }

            /// Also from the step interrupt (see [Self::TICKER_STOPS_WHEN_IDLE]): no logging
            fn pause_ticker() {
                unsafe {
                    let p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    syst.disable_counter();
                    syst.disable_interrupt();
                }
                // A tick pended meanwhile would still fire once
                cortex_m::peripheral::SCB::clear_pendst();
            }

            /// Also from a critical section (see [Self::TICKER_STOPS_WHEN_IDLE]): no logging. The
            /// first tick comes a whole period later
            fn resume_ticker() {
                unsafe {
                    let p = cortex_m::Peripherals::steal();
                    let mut syst = p.SYST;
                    syst.clear_current();
                    syst.enable_counter();
                    syst.enable_interrupt();
                }
            }

            /// The step interrupt costs nothing while there is nothing to step
            const TICKER_STOPS_WHEN_IDLE: bool = true;

            /// Every step pin is on GPIOB (see [step_pins])
            const STEP_TOGGLE_DIRECT: bool = true;

            /// One write to GPIOB's BSRR: the step pins of `channels` that are low are set, the high
            /// ones reset. The other pins of the port are left alone (the ticker reads ODR, but
            /// only writes the bits of its pins)
            #[inline(always)]
            fn step_toggle_direct(channels: hwa::CoordSel) {
                let pins = step_pins::of(channels);
                let gpiob = embassy_stm32::pac::GPIOB;
                let odr = gpiob.odr().read().0;
                gpiob.bsrr().write_value(embassy_stm32::pac::gpio::regs::Bsrr((pins & !odr) | ((pins & odr) << 16)));
            }
        }
    }

    cfg_if::cfg_if! {
        if #[cfg(feature = "with-motion-broadcast")] {

            type HighPriorityCore = hwa::NoDevice;

            fn launch_high_priotity<S: 'static + Sized + Send>(_core: Self::HighPriorityCore, _token: embassy_executor::SpawnToken<S>) -> Result<(),()>
            {
                pub static EXECUTOR_HIGH: embassy_executor::InterruptExecutor = embassy_executor::InterruptExecutor::new();

                #[interrupt]
                unsafe fn RTC_ALARM() {
                    EXECUTOR_HIGH.on_interrupt()
                }

                use embassy_stm32::interrupt;
                use embassy_stm32::interrupt::InterruptExt;
                interrupt::RTC_ALARM.set_priority(irq_priority::MOTION_EXECUTOR);

                let spawner = EXECUTOR_HIGH.start(interrupt::RTC_ALARM);
                spawner.spawn(_token);
                Ok(())
            }
        }
    }

}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion")] {
        unsafe extern "Rust" {
            fn do_tick();
        }

        use cortex_m_rt::exception;
        /// The step ticker. In RAM with the motion (`motion-in-ram`): a call from the flash to the
        /// step interrupt in RAM goes through a veneer, both fetched from the flash on every tick
        #[cfg(feature = "motion-in-ram")]
        #[exception]
        #[unsafe(link_section = ".data.ram_func")]
        fn SysTick() {
            unsafe {
                do_tick();
            }
        }
        #[cfg(not(feature = "motion-in-ram"))]
        #[exception]
        fn SysTick() {
            unsafe {
                do_tick();
            }
        }
    }
}
