//! This module defines the G-code processing logic for a 3D printer control system.
//!
//! The purpose of this module is to handle various aspects of G-code interpretation
//! and execution, including communication with hardware controllers and asynchronous
//! message handling. The module includes structures and functions that facilitate
//! the execution of G-codes on the hardware components of the 3D printer.
//!
//! # Structures
//!
//! - `GCodeProcessorParams`: Contains configuration parameters and references to
//!   various hardware controllers needed for G-code processing.
//! - `GCodeProcessor`: The main G-code processor structure that includes methods for
//!   writing responses to communication channels and handling G-code execution.
//!
//! # Features
//!
//! The module supports conditional compilation based on feature flags. The following
//! feature flags are used:
//!
//! - `with-motion`: Enables motion planning features.
//! - `with-serial-usb`: Enables serial USB communication.
//! - `with-serial-port-1`, `with-serial-port-2`: Enable serial port communication for two ports.
//! - `with-ps-on`: Enables PSU control.
//! - `with-probe`: Enables probe hardware support.
//! - `with-hot-end`, `with-hot-bed`: Enable hotend and hotbed control respectively.
//! - `with-fan-layer`, `with-fan-extra-1`: Enable additional fan control.
//! - `with-laser-or-spindle`: Enables laser PWM control.
//!
//! # Usage
//!
//! To use the GCodeProcessor, create an instance of `GCodeProcessorParams` with the
//! needed references and initialize `GCodeProcessor` using the `new` method. Utilize
//! the provided async methods to write to communication channels and handle G-code commands.
//!
//! # Remark
//! Do not **format** on f32 directly and use [math::Real] instead to avoid large code generation.
//!
//! Reasoning: core::fmt::float::impl_general_format macro expansion will take around:
//! - 7.6KiB by core::fmt::float::float_to_decimal_common_shortest
//! - 6.3KiB by core::fmt::float::float_to_decimal_common_exact
//!
//! Around 14KB in total
//!
//! Actually, 5.1KiB only using Debug format trait and/or defmt fmt trait with lexical_core/ryu.

use crate::hwa;

use crate::processing::{
    CodeExecutionFailure, CodeExecutionResult, CodeExecutionSuccess, GCodeCmd, GCodeValue,
};
use hwa::Contract;
#[cfg(feature = "with-probe")]
use hwa::controllers::ProbeTrait;
use hwa::math;
#[allow(unused)]
use hwa::{AsyncMutexStrategy, HwiContract, SyncMutexStrategy};
#[allow(unused)]
use hwa::{CommChannel, DeferAction, DeferEvent, EventFlags, EventStatus};
use strum::VariantNames;

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-serial-port-1", feature="with-serial-port-2"))]
    {
        #[allow(unused)]
        use embedded_io_async::Write;
    }
}

/// Min hot-end temperature to allow extrusion, as `f32` bits (M302 S)
#[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
static COLD_EXTRUSION_MIN_TEMP: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(<Contract as HwiContract>::EXTRUDE_MIN_TEMP.to_bits());

/// Power [0-100] of the extra fan requested with `M106 P1` (the hot-end fan may raise it: see
/// [FAN_EXTRA1_AUTO_POWER])
#[cfg(feature = "with-fan-extra-1")]
pub static FAN_EXTRA1_MANUAL_POWER: core::sync::atomic::AtomicU8 =
    core::sync::atomic::AtomicU8::new(0);

/// Power [0-100] the hot-end fan needs of the extra fan (`task_temperature`): the floor of the
/// power `M106 P1` sets, so that it can not stop the fan of a hot hot-end, as Klipper and Marlin
/// do not let `M106` drive their heater fans. 0 without a hot-end
#[cfg(feature = "with-fan-extra-1")]
pub static FAN_EXTRA1_AUTO_POWER: core::sync::atomic::AtomicU8 =
    core::sync::atomic::AtomicU8::new(0);

/// The power of the extra fan for a manual setting (`M106 P1`): not below the hot-end fan. Inlined:
/// the step ISR calls it, from RAM with `step-isr-in-ram`
#[cfg(feature = "with-fan-extra-1")]
#[inline(always)]
pub fn fan_extra1_power(manual: u8) -> u8 {
    manual.max(FAN_EXTRA1_AUTO_POWER.load(core::sync::atomic::Ordering::Relaxed))
}

/// The coolant requested without motion (see [hwa::controllers::coolant_state]). With motion, the
/// step executor keeps it (see `ToolOutputs`)
#[cfg(all(feature = "with-coolant", not(feature = "with-motion")))]
static COOLANT_STATE: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);

/// The extruder whose E motor extrudes (`T<n>`), with more than one (`NUM_EXTRUDERS` > 1). The
/// step actuator selects the same one (see [GCodeProcessor::select_extruder])
#[cfg(multi_extruder)]
static ACTIVE_EXTRUDER: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);

/// The extruder selected by `T<n>`: 0 with a single one. Read for its hot-end (and the motor of
/// several extruders)
#[cfg(all(feature = "with-e-axis", any(feature = "with-hot-end", multi_extruder)))]
#[inline(always)]
pub fn active_extruder() -> u8 {
    #[cfg(multi_extruder)]
    {
        ACTIVE_EXTRUDER.load(core::sync::atomic::Ordering::Relaxed)
    }
    #[cfg(not(multi_extruder))]
    {
        0
    }
}

/// The index of the laser/spindle tool, on an FDM machine with one: the tool after the extruders
/// (`T1` with a single extruder)
#[cfg(laser_spindle_tool)]
pub const LASER_SPINDLE_TOOL: u8 = hwa::NUM_EXTRUDERS as u8;

/// The laser/spindle is the active tool (`T<NUM_EXTRUDERS>`): the G-code positions are those of
/// its tip (see [GCodeProcessor::select_extruder])
#[cfg(laser_spindle_tool)]
static LASER_SPINDLE_SELECTED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Whether the laser/spindle is the active tool
#[cfg(laser_spindle_tool)]
#[inline(always)]
pub fn laser_spindle_selected() -> bool {
    LASER_SPINDLE_SELECTED.load(core::sync::atomic::Ordering::Relaxed)
}

/// Whether cold extrusion is allowed (M302 P1)
#[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
static COLD_EXTRUSION_ALLOWED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// The cold extrusion settings: (min temp, allowed)
#[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
#[allow(unused)]
pub(crate) fn cold_extrusion_settings() -> (f32, bool) {
    (
        f32::from_bits(COLD_EXTRUSION_MIN_TEMP.load(core::sync::atomic::Ordering::Relaxed)),
        COLD_EXTRUSION_ALLOWED.load(core::sync::atomic::Ordering::Relaxed),
    )
}

/// Updates the cold extrusion settings (the given ones)
#[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
#[allow(unused)]
pub(crate) fn set_cold_extrusion_settings(min_temp: Option<f32>, allowed: Option<bool>) {
    if let Some(t) = min_temp {
        COLD_EXTRUSION_MIN_TEMP.store(t.max(0.0).to_bits(), core::sync::atomic::Ordering::Relaxed);
    }
    if let Some(a) = allowed {
        COLD_EXTRUSION_ALLOWED.store(a, core::sync::atomic::Ordering::Relaxed);
    }
}

/// The set coordinates of a vector as GCode words (`X80.00 Y80.00 ...`), written straight into
/// the destination (no heap)
#[cfg(feature = "with-motion")]
struct AxisWords<'a>(&'a hwa::math::TVector<math::Real>);

#[cfg(feature = "with-motion")]
impl core::fmt::Display for AxisWords<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let mut result = Ok(());
        let mut first = true;
        self.0.foreach_values(|coord, value| {
            if result.is_ok() {
                let sep = if first { "" } else { " " };
                first = false;
                result = write!(f, "{}{}{:?}", sep, coord.name(), value.rdp(2));
            }
        });
        result
    }
}

/// The run currents of the Trinamic drivers as G-code words (`X580 Y580 Z580 E800`, mA)
#[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
struct CurrentWords(hwa::math::TVector<u16>);

#[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
impl core::fmt::Display for CurrentWords {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let mut result = Ok(());
        let mut first = true;
        self.0.foreach_values(|coord, value| {
            if result.is_ok() {
                let sep = if first { "" } else { " " };
                first = false;
                result = write!(f, "{}{}{}", sep, coord.name(), value);
            }
        });
        result
    }
}

/// `M503` setting: the G-code + per axis " X" + a number (16 chars is plenty for any setting)
const M503_LINE_CAPACITY: usize = {
    let per_axis = 18 * hwa::CoordSel::num_axis();
    if per_axis > 48 { 16 + per_axis } else { 64 }
};

/// M220 `B`/`R`: the backed up feed rate percentage (100 until the first `B`, as Marlin)
#[cfg(feature = "with-motion")]
static M220_BACKUP: core::sync::atomic::AtomicU16 = core::sync::atomic::AtomicU16::new(100);

/// M220/M221 percentages: clamped to [10, 999], as Marlin
#[cfg(feature = "with-motion")]
fn clamp_rate(v: i32) -> u16 {
    v.clamp(10, 999) as u16
}

/// Longest `M503` section title (77 chars). Longer ones are truncated
const M503_TITLE_CAPACITY: usize = 80;

/// One `M503` section: "echo:; " + title + "\n" + "echo:  " + setting + "\n"
const M503_SECTION_CAPACITY: usize = 7 + M503_TITLE_CAPACITY + 1 + 7 + M503_LINE_CAPACITY + 1;

/// Formats one `M503` section (the setting line, preceded by its title line when `detailed`)
/// into a stack buffer, to be written with a single write: no heap, and a single buffer alive
/// across the write `.await`.
///
/// Written in pieces, a display (BTT TFT) can get the bare `echo:  ` prefix as a line of its own
/// (it frames the reception by line idle, and other tasks may write between the pieces) and pops
/// it up as an empty message.
fn m503_section(
    detailed: bool,
    title: &str,
    setting: core::fmt::Arguments<'_>,
) -> LineBuf<M503_SECTION_CAPACITY> {
    let mut out = LineBuf::new();
    if detailed {
        out.push_str("echo:; ");
        out.push_str(title);
        out.push_newline();
    }
    out.push_str("echo:  ");
    let _ = core::fmt::Write::write_fmt(&mut out, setting);
    out.push_newline();
    out
}

/// The `M200` setting (`M200 S<enabled> D<diameter> L<flow limit>`), for its report and `M503`
#[cfg(all(feature = "with-motion", feature = "with-volumetric-extrusion"))]
struct M200Setting(hwa::controllers::VolumetricConfig);

#[cfg(all(feature = "with-motion", feature = "with-volumetric-extrusion"))]
impl core::fmt::Display for M200Setting {
    /// As Marlin: two decimals (`M200 S0 D1.75 L0.00`)
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let fixed2 = |v: math::Real| {
            let mut n = LineBuf::<FIXED2_LEN>::new();
            n.push_fixed2(v.to_f64() as f32);
            n
        };
        write!(
            f,
            "M200 S{} D{} L{}",
            u32::from(self.0.enabled),
            fixed2(self.0.diameter),
            fixed2(self.0.limit)
        )
    }
}

/// An `M593` setting (`M593 X F<frequency> D<damping> T<type>`), for its report and `M503`
#[cfg(all(feature = "with-motion", feature = "with-input-shaping"))]
struct M593Setting(&'static str, crate::motion::ShaperConfig);

#[cfg(all(feature = "with-motion", feature = "with-input-shaping"))]
impl core::fmt::Display for M593Setting {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "M593 {} F{:?} D{:?} T{}",
            self.0,
            self.1.frequency.rdp(2),
            self.1.damping.rdp(3),
            u32::from(self.1.kind.index())
        )
    }
}

#[derive(Clone)]
pub struct GCodeProcessor {
    pub event_bus: hwa::types::EventBus,

    #[cfg(feature = "with-motion")]
    pub motion_planner: hwa::controllers::MotionPlanner,

    #[cfg(feature = "with-serial-usb")]
    pub serial_usb_tx: hwa::types::SerialUsbTxController,

    #[cfg(feature = "with-serial-port-1")]
    pub serial_port1_tx: hwa::types::SerialPort1TxController,

    #[cfg(feature = "with-serial-port-2")]
    pub serial_port2_tx: hwa::types::SerialPort2TxController,

    #[cfg(feature = "with-ps-on")]
    pub ps_on: hwa::types::PSOnController,

    #[cfg(feature = "with-probe")]
    pub probe: hwa::types::ProbeController,

    #[cfg(feature = "with-hot-end")]
    pub hot_end: hwa::types::HotEndController,

    /// The hot-ends of the extruders past the first (`NUM_EXTRUDERS` > 1)
    #[cfg(all(feature = "with-hot-end", multi_extruder))]
    pub extra_hot_ends: hwa::types::ExtraHotEndControllers,

    #[cfg(feature = "with-hot-bed")]
    pub hot_bed: hwa::types::HotBedController,

    #[cfg(feature = "with-chamber")]
    pub chamber: hwa::types::ChamberController,

    #[cfg(feature = "with-fan-layer")]
    pub fan_layer: hwa::types::FanLayerController,

    #[cfg(feature = "with-fan-extra-1")]
    pub fan_extra1: hwa::types::FanExtra1Controller,

    #[cfg(feature = "with-laser-or-spindle")]
    pub _laser: hwa::types::LaserController,

    /// The coolant output (only driven from here without motion: with it, the step executor
    /// switches it along the motion)
    #[cfg(feature = "with-coolant")]
    pub _coolant: hwa::types::CoolantController,

    #[cfg(feature = "with-eeprom")]
    pub eeprom: hwa::types::EepromController,
}

impl GCodeProcessor {
    pub const fn new(
        event_bus: hwa::types::EventBus,
        #[cfg(feature = "with-serial-usb")] serial_usb_tx: hwa::types::SerialUsbTxController,
        #[cfg(feature = "with-serial-port-1")] serial_port1_tx: hwa::types::SerialPort1TxController,
        #[cfg(feature = "with-serial-port-2")] serial_port2_tx: hwa::types::SerialPort2TxController,
        #[cfg(feature = "with-motion")] motion_planner: hwa::controllers::MotionPlanner,
        #[cfg(feature = "with-ps-on")] ps_on: hwa::types::PSOnController,

        #[cfg(feature = "with-probe")] probe: hwa::types::ProbeController,

        #[cfg(feature = "with-hot-end")] hot_end: hwa::types::HotEndController,
        #[cfg(all(feature = "with-hot-end", multi_extruder))] extra_hot_ends: hwa::types::ExtraHotEndControllers,
        #[cfg(feature = "with-hot-bed")] hot_bed: hwa::types::HotBedController,
        #[cfg(feature = "with-chamber")] chamber: hwa::types::ChamberController,

        #[cfg(feature = "with-fan-layer")] fan_layer: hwa::types::FanLayerController,

        #[cfg(feature = "with-fan-extra-1")] fan_extra1: hwa::types::FanExtra1Controller,

        #[cfg(feature = "with-laser-or-spindle")] _laser: hwa::types::LaserController,

        #[cfg(feature = "with-coolant")] _coolant: hwa::types::CoolantController,

        #[cfg(feature = "with-eeprom")] eeprom: hwa::types::EepromController,
    ) -> Self {
        Self {
            event_bus,
            #[cfg(feature = "with-serial-usb")]
            serial_usb_tx,
            #[cfg(feature = "with-serial-port-1")]
            serial_port1_tx,
            #[cfg(feature = "with-serial-port-2")]
            serial_port2_tx,
            #[cfg(feature = "with-ps-on")]
            ps_on,
            #[cfg(feature = "with-motion")]
            motion_planner,
            #[cfg(feature = "with-probe")]
            probe,
            #[cfg(feature = "with-hot-end")]
            hot_end,
            #[cfg(all(feature = "with-hot-end", multi_extruder))]
            extra_hot_ends,
            #[cfg(feature = "with-hot-bed")]
            hot_bed,
            #[cfg(feature = "with-chamber")]
            chamber,
            #[cfg(feature = "with-fan-layer")]
            fan_layer,
            #[cfg(feature = "with-fan-extra-1")]
            fan_extra1,
            #[cfg(feature = "with-laser-or-spindle")]
            _laser,
            #[cfg(feature = "with-coolant")]
            _coolant,
            #[cfg(feature = "with-eeprom")]
            eeprom,
        }
    }

    /// `M800`: the motion execution metrics (see [hwa::controllers::motion_control::motion_metrics])
    #[cfg(feature = "with-motion")]
    async fn report_motion_metrics(&self, channel: CommChannel) {
        // The step engine: its trains, the entries written, the periods stretched (an event too
        // close to a step), the steps nudged off their time (too close to another motor's), the
        // underruns (the renderer late) and the outputs written early
        #[cfg(feature = "step-engine-dma")]
        {
            let e = hwa::controllers::engine_stats();
            self.write_line(channel, LineBuf::<160>::from_fmt(format_args!(
                    "echo:M800 engine starts={} entries={} stretched={} stretched_clocks={} nudged={} underruns={} early_outputs={}\n",
                    e.starts, e.entries, e.stretched, e.stretched_clocks, e.nudged, e.underruns, e.early_outputs
                ))).await;
            // The step streams: the motors parked (ran out of steps), the ticks their DDA ran (a
            // motor-tick each), and the time their interrupt took (counts: 2⁻⁶ of a tick)
            // ... and the batches armed later (the counter past their first time once written),
            // the compares armed again (a time missed)
            #[cfg(step_streams)]
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 streams parks={} motor_ticks={} busy_counts={} late_arms={} rearms={}\n",
                    e.parks, e.ticks, e.produce_counts, e.late_arms, e.rearms
                ))).await;
            // The time of its interrupt (at the highest priority: the CPU it takes from the rest)
            #[cfg(feature = "motion-metrics")]
            self.write_line(channel, LineBuf::<96>::from_fmt(format_args!(
                    "echo:M800 engine irqs={} busy={}ms max={}us\n",
                    e.irqs, e.irq_us / 1000, e.irq_max_us
                ))).await;
        }
        #[cfg(not(feature = "motion-metrics"))]
        self.write(channel, "echo:M800: build with the motion-metrics feature\n").await;
        #[cfg(feature = "motion-metrics")]
        {
            use hwa::controllers::motion_control::motion_metrics as mm;
            let m = mm::snapshot();
            // Right after the snapshot: the ticks lost compare the ticks counted with this time,
            // and the soft divisions below take tens of µs on the M0+
            let now_us = mm::now_us();
            let avg = |sum: u64, n: u32| if n > 0 { sum / n as u64 } else { 0 };
            // Thousandths, written as a percentage with one decimal
            let thousandths = |part: u64, total: u64| if total > 0 { part * 1000 / total } else { 0 };
            let window_us = now_us.saturating_sub(m.since_us);
            let stall_ms = m.stall_ticks as u64
                * crate::tasks::task_stepper::STEPPER_PLANNER_CLOCK_PERIOD_US as u64
                / 1000;
            // The step interrupt is timed in processor cycles (the cycle clock of the ticker)
            let clock_mhz = (Contract::PROCESSOR_SYS_CK_MHZ / 1_000_000).max(1) as u64;
            let isr_load = thousandths(m.isr_cycles(), window_us * clock_mhz);
            // Tenths of µs
            let isr_max = m.isr_max_cycles() as u64 * 10 / clock_mhz;
            let efficiency = thousandths(m.planned_us, m.wall_us);
            let avg_speed = if m.wall_us > 0 { m.distance_um * 1000 / m.wall_us } else { 0 };
            // One line at a time: only one buffer is alive across each write. First the timing of
            // this build: what the figures are measured against
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 timing clock={}Hz sampling={}Hz queue={} windows={}\n",
                    Contract::STEP_PLANNER_CLOCK_FREQUENCY,
                    Contract::MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY,
                    Contract::SEGMENT_QUEUE_SIZE,
                    Contract::U_SEGMENT_QUEUE_SIZE
                ))).await;
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 window={}ms\n",
                    window_us / 1000
                ))).await;
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 isr ticks={} load={}.{}% max={}.{}us stalls={}ms episodes={}\n",
                    m.isr_ticks, isr_load / 10, isr_load % 10, isr_max / 10, isr_max % 10, stall_ms,
                    m.stall_episodes
                ))).await;
            // The ticks in processor cycles: the clock and the period of the ticker, the entry
            // (from the tick to the start of the interrupt: its shortest is the exception entry,
            // the rest a delay), and the ticks lost (delayed past a whole period)
            let entry_min = if m.isr_ticks > 0 { m.entry_min } else { 0 };
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 tick clock={}Hz period={}cy entry_min={}cy entry_avg={}cy entry_max={}cy lost={}\n",
                    Contract::PROCESSOR_SYS_CK_MHZ, <Contract as HwiContract>::ticker_period_cycles(),
                    entry_min, avg(m.entry_sum, m.isr_ticks), m.entry_max,
                    m.lost_ticks(now_us)
                ))).await;
            // Per kind of tick (idle, a window without a step, steps on 1 to 4+ motors): the
            // average and the longest cycles inside the interrupt, and how many
            for (label, values) in [
                ("tick_cycles", core::array::from_fn::<u32, { mm::TICK_KINDS }, _>(|k| {
                    avg(m.tick_cycles[k], m.tick_count[k]).min(u32::MAX as u64) as u32
                })),
                ("tick_max", m.tick_max),
                ("tick_count", m.tick_count),
            ] {
                let mut line = LineBuf::<128>::new();
                line.push_str("echo:M800 ");
                line.push_str(label);
                for (name, value) in mm::TICK_KIND_NAMES.iter().zip(values.iter()) {
                    line.push_str(" ");
                    line.push_str(name);
                    line.push_str("=");
                    line.push_u32(*value);
                }
                line.push_str("\n");
                self.write(channel, line.as_str()).await;
            }
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 segments n={} dist={}mm planned={}ms wall={}ms eff={}.{}%\n",
                    m.segments, m.distance_um / 1000, m.planned_us / 1000, m.wall_us / 1000,
                    efficiency / 10, efficiency % 10
                ))).await;
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 speed avg={}mm/s full_stops={} starved_gaps={} ({}ms)\n",
                    avg_speed, m.full_stops, m.starved_gaps, m.starved_us / 1000
                ))).await;
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 stepper profile avg={}us max={}us interp avg={}us max={}us push_wait={}ms\n",
                    avg(m.profile_us, m.segments), m.profile_max_us,
                    avg(m.interp_us, m.segments), m.interp_max_us, m.push_wait_us / 1000
                ))).await;
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 planner n={} lock avg={}us max={}us chain avg={}us max={}us\n",
                    m.plans, avg(m.plan_us, m.plans), m.plan_max_us,
                    avg(m.chain_us, m.plans), m.chain_max_us
                ))).await;
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 queue full_waits={} no_lookahead={} min_lookahead={}\n",
                    m.queue_full_waits, m.no_lookahead,
                    if m.min_lookahead == u8::MAX { 0 } else { m.min_lookahead }
                ))).await;
            self.write_line(channel, LineBuf::<128>::from_fmt(format_args!(
                    "echo:M800 slowdown n={} move_period avg={}us max={}us\n",
                    m.slowdowns, avg(m.move_period_us, m.move_periods), m.move_period_max_us
                ))).await;
        }
    }

    /// `M801`'s step interrupt section (see [crate::motion::mcu_bench::step_interrupt]): what the
    /// interrupt takes per tick, idle and stepping, and the step rate of Klipper's benchmark. It
    /// waits for the motors to park (a few seconds after the last move)
    #[cfg(all(feature = "mcu-bench", feature = "with-motion"))]
    async fn report_step_interrupt(&self, channel: CommChannel) {
        use crate::motion::mcu_bench::{StepInterruptSkip, step_interrupt};
        if hwa::controllers::motion_control::ticker_running() {
            self.write(channel, "echo:M801 step interrupt: waiting for the motors to park\n").await;
        }
        let measured = self
            .motion_planner
            .run_parked(embassy_time::Duration::from_secs(15), async || step_interrupt().await)
            .await;
        let r = match measured {
            Some(Ok(r)) => r,
            None => {
                self.write(channel, "echo:M801 step interrupt: skipped (the motion did not stop)\n").await;
                return;
            }
            Some(Err(StepInterruptSkip::NoCycleClock)) => {
                self.write(channel, "echo:M801 step interrupt: not measured (no cycle clock of the ticker)\n")
                    .await;
                return;
            }
            Some(Err(StepInterruptSkip::CutterOn)) => {
                self.write(channel, "echo:M801 step interrupt: skipped (the laser or spindle is on)\n").await;
                return;
            }
        };
        self.write_line(
            channel,
            LineBuf::<64>::from_fmt(format_args!("echo:M801 tick period: {} cycles\n", r.period)),
        )
        .await;
        for (motors, cycles) in r.cycles.iter().enumerate() {
            if motors > 0 && *cycles == 0 {
                continue;
            }
            // The share of the CPU, in thousandths
            let load = *cycles as u64 * 1000 / r.period.max(1) as u64;
            let line = match motors {
                0 => LineBuf::<80>::from_fmt(format_args!(
                    "echo:M801 isr idle: {} cycles ({}.{} %)\n",
                    cycles,
                    load / 10,
                    load % 10
                )),
                _ => LineBuf::<80>::from_fmt(format_args!(
                    "echo:M801 isr {} motor{}: {} cycles ({}.{} %)\n",
                    motors,
                    if motors > 1 { "s" } else { "" },
                    cycles,
                    load / 10,
                    load % 10
                )),
            };
            self.write_line(channel, line).await;
        }
        for (steppers, interval) in r.interval.iter() {
            if *steppers == 0 {
                continue;
            }
            let rate = match *interval {
                0 => 0,
                i => *steppers as u64 * r.clock_hz as u64 / i as u64,
            };
            self.write_line(
                channel,
                LineBuf::<96>::from_fmt(format_args!(
                    "echo:M801 step rate {} stepper{}: {} steps/s (interval {} cycles)\n",
                    steppers,
                    if *steppers > 1 { "s" } else { "" },
                    rate,
                    interval
                )),
            )
            .await;
        }
    }

    /// Writes a formatted line (the buffer only lives during the write)
    #[allow(unused)]
    async fn write_line<const N: usize>(&self, channel: CommChannel, line: LineBuf<N>) {
        self.write(channel, line.as_str()).await;
    }

    pub async fn write_ok(&self, channel: CommChannel) {
        self.write(channel, "ok\n").await;
    }

    pub async fn write(&self, channel: CommChannel, _msg: &str) {
        match channel {
            #[cfg(feature = "with-serial-usb")]
            CommChannel::SerialUsb => {
                // A USB packet can not exceed the endpoint max packet size (the driver rejects it
                // with BufferOverflow), so the message is split. A trailing full-size packet is
                // followed by a zero-length one so that the host delivers the data right away.
                let mut tx = self.serial_usb_tx.lock().await;
                // Full-speed USB bulk endpoints use 64-byte packets
                const MAX: usize = 64;
                let bytes = _msg.as_bytes();
                for chunk in bytes.chunks(MAX) {
                    let _ = tx.write_packet(chunk).await;
                }
                if !bytes.is_empty() && bytes.len() % MAX == 0 {
                    let _ = tx.write_packet(&[]).await;
                }
            }
            #[cfg(feature = "with-serial-port-1")]
            CommChannel::SerialPort1 => {
                #[allow(unused)]
                use hwa::AsyncWrapperWriter;
                let mut mg = self.serial_port1_tx.lock().await;
                let _ = mg.wrapped_write(_msg.as_bytes()).await;
                mg.wrapped_flush().await;
            }
            #[cfg(feature = "with-serial-port-2")]
            CommChannel::SerialPort2 => {
                #[allow(unused)]
                use hwa::AsyncWrapperWriter;
                let mut mg = self.serial_port2_tx.lock().await;
                let _ = mg.wrapped_write(_msg.as_bytes()).await;
                mg.wrapped_flush().await;
            }
            CommChannel::Sink => {}
            CommChannel::Internal => {
                cfg_if::cfg_if! {
                    if #[cfg(feature="native")] {
                        use std::io::Write;
                        // In native backend, we will use stdout as convention for internal output
                        std::print!("<< {}", _msg);
                        if std::io::stdout().flush().is_err() {
                            hwa::error!("[Internal] Could not flush (unexpectedly)");
                        }
                    }
                    else {
                        // A message shall be always end by \n, so we need to trim it for pretty printing
                        hwa::info!("[Internal] {}", _msg.trim_end());
                    }
                }
            }
        }
    }

    #[allow(unused)]
    pub async fn flush(&self, channel: CommChannel) {
        match channel {
            #[cfg(feature = "with-serial-usb")]
            CommChannel::SerialUsb => {
                //let _ = self.serial_usb_tx.lock().await.write_packet(b"").await;
            }
            #[cfg(feature = "with-serial-port-1")]
            CommChannel::SerialPort1 => {
                use hwa::AsyncWrapperWriter;
                let mut mg = self.serial_port1_tx.lock().await;
                mg.wrapped_flush().await;
            }
            #[cfg(feature = "with-serial-port-2")]
            CommChannel::SerialPort2 => {
                use hwa::AsyncWrapperWriter;
                let mut mg = self.serial_port2_tx.lock().await;
                mg.wrapped_flush().await;
            }
            CommChannel::Internal => {}
            CommChannel::Sink => {}
        }
    }

    /// Writes the reason of a command failure: to `channel`, or, when the command was run with no
    /// output (a print job runs with [CommChannel::Sink]), to every host channel (and the log), so
    /// that the reason of a job aborted by the failure is not lost.
    /// Shows a message on the display channel (`M117`): `parts`, one after another (no heap). As a
    /// Marlin host status notification with `marlin-compat` (the BTT TFT shows it in its status
    /// bar), an `echo:` line otherwise. Unbounded, as [Self::write]
    pub async fn display_message(&self, parts: &[&str]) {
        #[cfg(feature = "marlin-compat")]
        let prefix = "//action:notification ";
        #[cfg(not(feature = "marlin-compat"))]
        let prefix = "echo: ";
        self.write(Contract::DISPLAY_CHANNEL, prefix).await;
        for part in parts {
            self.write(Contract::DISPLAY_CHANNEL, part).await;
        }
        self.write(Contract::DISPLAY_CHANNEL, "\n").await;
    }

    pub async fn write_failure_reason(&self, channel: CommChannel, msg: &str) {
        match channel {
            CommChannel::Sink => self.write_all(msg).await,
            _ => self.write(channel, msg).await,
        }
    }

    /// Writes the message to every host channel.
    ///
    /// Each write is bounded in time: it is used by safety tasks (temperature control), which must
    /// never block because of a host not reading (e.g. USB connected without a host).
    pub async fn write_all(&self, _msg: &str) {
        let timeout = embassy_time::Duration::from_millis(250);
        #[cfg(feature = "with-serial-usb")]
        let _ = embassy_time::with_timeout(timeout, self.write(CommChannel::SerialUsb, _msg)).await;
        #[cfg(feature = "with-serial-port-1")]
        let _ =
            embassy_time::with_timeout(timeout, self.write(CommChannel::SerialPort1, _msg)).await;
        #[cfg(feature = "with-serial-port-2")]
        let _ =
            embassy_time::with_timeout(timeout, self.write(CommChannel::SerialPort2, _msg)).await;
        let _ = embassy_time::with_timeout(timeout, self.write(CommChannel::Internal, _msg)).await;
    }

    /// Fails with [CodeExecutionFailure::PowerRequired] when the ATX power is off
    /// `M900`/`M572`: sets the pressure advance factor `k` (0 to 10 s, as Marlin) of the extruder
    /// `tool` (0 only), or reports it without `k`. Synchronized with the motion: each move takes
    /// the factor in effect when it is planned, so a new one applies from the next move in G-code
    /// order, never to the moves already queued (see `motion::pressure_advance`)
    #[cfg(all(feature = "with-motion", feature = "with-pressure-advance"))]
    async fn pressure_advance(
        &self,
        channel: CommChannel,
        k: Option<math::Real>,
        tool: Option<math::Real>,
        k_out_of_range: &str,
        tool_out_of_range: &str,
    ) -> Result<CodeExecutionSuccess, CodeExecutionFailure> {
        let cfg = self.motion_planner.motion_config();
        // A single extruder (E0)
        #[cfg(not(multi_extruder))]
        let out_of_range = tool.is_some_and(|t| !t.is_zero());
        // Every extruder shares the factor: any of them sets it
        #[cfg(multi_extruder)]
        let out_of_range = tool.is_some_and(|t| t.to_i32().and_then(|t| usize::try_from(t).ok()).is_none_or(|t| t >= hwa::NUM_EXTRUDERS));
        if out_of_range {
            self.write(channel, tool_out_of_range).await;
            return Ok(CodeExecutionSuccess::OK);
        }
        match k {
            None => {
                let msg = LineBuf::<{ 15 + 24 + 1 }>::from_fmt(format_args!(
                    "echo:Advance K={:?}\n",
                    cfg.get_pressure_advance().rdp(4)
                ));
                self.write(channel, msg.as_str()).await;
            }
            Some(k) if k >= math::ZERO && k <= math::TEN => cfg.set_pressure_advance(k),
            Some(_) => self.write(channel, k_out_of_range).await,
        }
        Ok(CodeExecutionSuccess::OK)
    }

    /// Applies the run currents of the configuration (`M907`, `M501`) to the drivers of `axes`
    /// right away (see `TrinamicController::apply_currents`) when they are configured. Otherwise
    /// their next configuration takes them (one in progress, begun before, is done again).
    /// Returns whether they were applied (or will be)
    #[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
    pub(crate) async fn apply_motor_currents(&self, axes: hwa::CoordSel) -> bool {
        // Written by the task of the drivers (see `task_trinamic::apply_currents`)
        crate::tasks::task_trinamic::apply_currents(&self.event_bus, axes).await
    }

    #[allow(unused)]
    async fn require_power(&self) -> Result<(), CodeExecutionFailure> {
        #[cfg(feature = "with-ps-on")]
        if !self
            .event_bus
            .get_status()
            .await
            .contains(EventFlags::ATX_ON)
        {
            return Err(CodeExecutionFailure::PowerRequired);
        }
        Ok(())
    }

    /// [EventFlags::TMC_OK] when something manages it (`with-trinamic`): only then it is cleared
    /// (without, it must stay set: nothing would set it again)
    #[allow(unused)]
    const TMC_OK_IF_MANAGED: EventFlags = {
        #[cfg(feature = "with-trinamic")]
        {
            EventFlags::TMC_OK
        }
        #[cfg(not(feature = "with-trinamic"))]
        {
            EventFlags::empty()
        }
    };

    /// Requires the machine to be ready for motion (moves, homing, probing): the power on (fails at
    /// once with [CodeExecutionFailure::PowerRequired] otherwise) and the drivers configured
    /// ([EventFlags::TMC_OK], always set without `with-trinamic`). The drivers are configured by
    /// their own task (e.g. right after `M80`), so they are waited for, with a timeout: on
    /// timeout (or in alarm mode) the command fails with [CodeExecutionFailure::PowerRequired].
    #[cfg(feature = "with-motion")]
    // Out of line: awaited from several commands (its future is not repeated in each one)
    #[inline(never)]
    async fn require_motion_ready(&self, _channel: CommChannel) -> Result<(), CodeExecutionFailure> {
        self.require_power().await?;
        if crate::helpers::wait_for_flags_timeout(
            &self.event_bus,
            crate::helpers::MOTION_READY_FLAGS,
            embassy_time::Duration::from_millis(crate::helpers::MOTION_READY_TIMEOUT_MS),
        )
        .await
        .is_err()
        {
            let status = self.event_bus.get_status().await;
            if !status.contains(EventFlags::TMC_OK) {
                hwa::warn!("[GCodeProcessor] Motion rejected: TMC drivers not ready");
                self.write(_channel, "echo: TMC drivers not ready\n").await;
            }
            return Err(CodeExecutionFailure::PowerRequired);
        }
        Ok(())
    }

    /// Waits until every queued move has been executed
    #[cfg(feature = "with-motion")]
    /// Shifts the logical position (current and last planned) by `delta` (only the axes set):
    /// the machine does not move, its coordinates change. After the queued motion, which was
    /// planned in the former coordinates. Nothing to do when the position is unknown.
    #[cfg(feature = "with-motion")]
    async fn shift_logical_position(&self, order_num: u32, delta: &hwa::math::TVector<math::Real>) {
        let mut any = false;
        delta.foreach_values(|_, d| any |= !d.is_zero());
        let status = self.motion_planner.motion_status();
        if !any || !status.get_last_planned_position().is_set {
            return;
        }
        self.wait_for_motion_idle().await;
        let shift = |p: hwa::controllers::Position| {
            let mut world = p.world_pos;
            delta.foreach_values(|c, d| {
                if let Some(v) = world.get_coord(c) {
                    world.set_coord(c, Some(v + *d));
                }
            });
            hwa::controllers::Position::new_with_world_projection(&world)
        };
        status.update_last_planned_position(order_num, &shift(status.get_last_planned_position()));
        status.update_current_position(order_num, &shift(status.get_current_position()));
    }

    /// Puts the offset of a tool from the nozzle into the logical frame: the laser/spindle one
    /// (`laser_spindle`: `M218` from the probe, plus `M851` with a probe) or none (a nozzle). The
    /// logical position follows (now that of the tip of the tool): the machine does not move.
    /// After the queued motion, planned in the former frame
    #[cfg(laser_spindle_tool)]
    async fn set_tool_frame(&self, order_num: u32, laser_spindle: bool) {
        let cfg = self.motion_planner.motion_config();
        let offset = match laser_spindle {
            true => cfg.get_laser_spindle_tool_offset(),
            false => hwa::math::TVector::new_with_coord(hwa::CoordSel::motion_relevant_axis(), Some(math::ZERO)),
        };
        let delta = offset - cfg.get_tool_offset();
        let mut any = false;
        delta.foreach_values(|_, d| any |= !d.is_zero());
        if !any {
            return;
        }
        self.wait_for_motion_idle().await;
        cfg.set_tool_offset(offset);
        self.shift_logical_position(order_num, &delta).await;
    }

    pub async fn wait_for_motion_idle(&self) {
        loop {
            let status = self.event_bus.get_status().await;
            if status.contains(EventFlags::MOV_QUEUE_EMPTY) && !status.contains(EventFlags::MOVING)
            {
                break;
            }
            embassy_time::Timer::after_millis(10).await;
        }
    }

    /// `M27` report (Marlin format): `SD printing byte <pos>/<size>`, or `Not SD printing`
    #[cfg(feature = "with-print-job")]
    pub async fn write_sd_status(&self, channel: CommChannel) {
        match hwa::controllers::JOB_PROGRESS.sd_bytes() {
            Some((pos, size)) => {
                let mut line = LineBuf::<SD_STATUS_CAPACITY>::new();
                line.push_str("SD printing byte ");
                line.push_u32(pos);
                line.push_str("/");
                line.push_u32(size);
                line.push_str("\n");
                let _ = self.write(channel, line.as_str()).await;
            }
            None => {
                let _ = self.write(channel, "Not SD printing\n").await;
            }
        }
    }

    /// The hot-end of the extruder `index` (0 to `NUM_EXTRUDERS` - 1): its temperature, target,
    /// power and thermistor resistance. The first one for any other index
    #[cfg(feature = "with-hot-end")]
    async fn hot_end_status(&self, _index: usize) -> (f32, f32, f32, f32) {
        #[cfg(multi_extruder)]
        if let Some(h) = self.extra_hot_end(_index) {
            let mut h = h.lock().await;
            return (h.get_current_temp(), h.get_target_temp(), h.get_current_power(), h.get_current_resistance());
        }
        let mut h = self.hot_end.lock().await;
        (h.get_current_temp(), h.get_target_temp(), h.get_current_power(), h.get_current_resistance())
    }

    /// The hot-end of the extra extruder `index` (1 to `NUM_EXTRUDERS` - 1), `None` for the first
    /// one (see [Self::hot_end]) or one the machine does not have
    #[cfg(all(feature = "with-hot-end", multi_extruder))]
    fn extra_hot_end(&self, index: usize) -> Option<&hwa::types::ExtraHotEndController> {
        index.checked_sub(1).and_then(|i| self.extra_hot_ends.get(i))
    }

    /// The extruder of a `T` word (or `E` in `M301`): the active one without it. An extruder the
    /// machine does not have is reported as Marlin does (`echo:T<n> Invalid extruder`)
    #[cfg(all(feature = "with-hot-end", multi_extruder))]
    async fn extruder_word(&self, channel: CommChannel, word: Option<math::Real>, default: u8) -> Result<usize, CodeExecutionFailure> {
        let tool = word.and_then(|v| v.to_i32()).unwrap_or(i32::from(default));
        match usize::try_from(tool).ok().filter(|t| *t < hwa::NUM_EXTRUDERS) {
            Some(tool) => Ok(tool),
            None => Err(self.invalid_extruder(channel, tool).await),
        }
    }

    /// `echo:T<n> Invalid extruder` (as Marlin): an extruder the machine does not have
    #[cfg(feature = "with-e-axis")]
    async fn invalid_extruder(&self, channel: CommChannel, tool: i32) -> CodeExecutionFailure {
        let mut line = LineBuf::<{ 6 + I32_LEN + 18 }>::new();
        line.push_str("echo:T");
        line.push_i32(tool);
        line.push_str(" Invalid extruder\n");
        self.write(channel, line.as_str()).await;
        CodeExecutionFailure::ERR
    }

    /// `T<n>`: the extruder `n` extrudes from now on. The moves already queued end first, with the
    /// former one (as Marlin); then the step actuator sends the steps of E to its motor (a swap of
    /// pins, so the steps are not slower) and `M104`/`M109` without `T` heat its hot-end. The
    /// position, the flow (M221), the pressure advance (M900) and the firmware retraction are
    /// shared by every extruder: the nozzle offsets are the slicer's. With one extruder, `T0`
    /// only (slicers send it).
    ///
    /// On an FDM machine with a laser or a spindle, that tool is the next one
    /// (`LASER_SPINDLE_TOOL`, `T1` with one extruder): once the queued moves end, the G-code
    /// positions are those of its tip, shifted by its offset (`M218`, from the probe: plus the
    /// probe offset `M851`; from the nozzle without a probe), so that
    /// `G0 X0 Y0 Z0` puts it at the origin. The machine does not move at the tool change (as
    /// Marlin's `T<n> S1`); the soft end-stops follow the tip. A nozzle selected again switches
    /// the laser/spindle off (`M5`) after the queued moves
    #[cfg(feature = "with-e-axis")]
    async fn select_extruder(&self, channel: CommChannel, _order_num: u32, tool: u8) -> CodeExecutionResult {
        #[cfg(laser_spindle_tool)]
        if tool == LASER_SPINDLE_TOOL {
            if !laser_spindle_selected() {
                LASER_SPINDLE_SELECTED.store(true, core::sync::atomic::Ordering::Relaxed);
                self.set_tool_frame(_order_num, true).await;
            }
            return Ok(CodeExecutionSuccess::OK);
        }
        if tool as usize >= hwa::NUM_EXTRUDERS {
            return Err(self.invalid_extruder(channel, i32::from(tool)).await);
        }
        #[cfg(laser_spindle_tool)]
        if laser_spindle_selected() {
            self.queue_tool_actions(channel, _order_num, hwa::controllers::ToolActions {
                cutter: Some(hwa::controllers::CutterState::Off),
                ..hwa::controllers::ToolActions::NONE
            })
            .await?;
            LASER_SPINDLE_SELECTED.store(false, core::sync::atomic::Ordering::Relaxed);
            self.set_tool_frame(_order_num, false).await;
        }
        #[cfg(multi_extruder)]
        if tool != active_extruder() {
            self.wait_for_motion_idle().await;
            self.motion_planner.step_actuator().select_extruder(tool);
            ACTIVE_EXTRUDER.store(tool, core::sync::atomic::Ordering::Relaxed);
        }
        Ok(CodeExecutionSuccess::OK)
    }

    /// The temperatures as `M105` reports them (` T:<temp> /<target> T@:<power> B:...`)
    pub async fn push_temperatures<const N: usize>(&self, report: &mut LineBuf<N>) {
        // `T:` the hot-end of the active extruder (as Marlin), the first one with a single extruder
        #[cfg(feature = "with-hot-end")]
        {
            #[cfg(feature = "with-e-axis")]
            let active = active_extruder() as usize;
            #[cfg(not(feature = "with-e-axis"))]
            let active = 0;
            let (temp, target, power, _resistance) = self.hot_end_status(active).await;
            report.push_str(" T:");
            report.push_fixed2(temp);
            report.push_str(" /");
            report.push_fixed2(target);
            report.push_str(" T@:");
            report.push_fixed2(power);
            #[cfg(not(feature = "marlin-compat"))]
            {
                report.push_str(" TZ:");
                report.push_fixed2(_resistance);
            }
        }
        #[cfg(not(feature = "with-hot-end"))]
        report.push_str(" T:0 /0 T@:0");
        #[cfg(feature = "with-hot-bed")]
        {
            let mut h = self.hot_bed.lock().await;
            let (temp, target, power) =
                (h.get_current_temp(), h.get_target_temp(), h.get_current_power());
            let _resistance = h.get_current_resistance();
            drop(h);
            report.push_str(" B:");
            report.push_fixed2(temp);
            report.push_str(" /");
            report.push_fixed2(target);
            report.push_str(" B@:");
            report.push_fixed2(power);
            #[cfg(not(feature = "marlin-compat"))]
            {
                report.push_str(" BZ:");
                report.push_fixed2(_resistance);
            }
        }
        #[cfg(not(feature = "with-hot-bed"))]
        report.push_str(" B:0 /0 B@:0");
        // Every hot-end, as Marlin with more than one: ` T0:<temp> /<target> @0:<power> T1:...`
        #[cfg(all(feature = "with-hot-end", multi_extruder))]
        for index in 0..hwa::NUM_EXTRUDERS {
            let (temp, target, power, _) = self.hot_end_status(index).await;
            report.push_str(" T");
            report.push_u32(index as u32);
            report.push_str(":");
            report.push_fixed2(temp);
            report.push_str(" /");
            report.push_fixed2(target);
            report.push_str(" @");
            report.push_u32(index as u32);
            report.push_str(":");
            report.push_fixed2(power);
        }
        // The chamber, as Marlin (` C:` only with it)
        #[cfg(feature = "with-chamber")]
        {
            let mut h = self.chamber.lock().await;
            let (temp, target, power) =
                (h.get_current_temp(), h.get_target_temp(), h.get_current_power());
            let _resistance = h.get_current_resistance();
            drop(h);
            report.push_str(" C:");
            report.push_fixed2(temp);
            report.push_str(" /");
            report.push_fixed2(target);
            report.push_str(" C@:");
            report.push_fixed2(power);
            #[cfg(not(feature = "marlin-compat"))]
            {
                report.push_str(" CZ:");
                report.push_fixed2(_resistance);
            }
        }
    }

    /// Writes `prefix`, `value` and `suffix` (no heap)
    #[cfg(feature = "with-print-job")]
    pub async fn write_u32(&self, channel: CommChannel, prefix: &str, value: u32, suffix: &str) {
        let mut num = LineBuf::<{ I32_LEN }>::new();
        num.push_u32(value);
        let _ = self.write(channel, prefix).await;
        let _ = self.write(channel, num.as_str()).await;
        let _ = self.write(channel, suffix).await;
    }

    /// `M73` report: `echo: Progress: <p>%; Remaining: <r> min` (the unknown parts omitted)
    #[cfg(feature = "with-print-job")]
    pub async fn write_progress(&self, channel: CommChannel) {
        let progress = &hwa::controllers::JOB_PROGRESS;
        let mut line = LineBuf::<PROGRESS_CAPACITY>::new();
        line.push_str("echo: Progress:");
        match progress.percent() {
            Some(p) => {
                line.push_str(" ");
                line.push_u32(u32::from(p));
                line.push_str("%");
            }
            None => line.push_str(" -"),
        }
        if let Some(r) = progress.remaining_min() {
            line.push_str("; Remaining: ");
            line.push_u32(r);
            line.push_str(" min");
        }
        line.push_str("\n");
        let _ = self.write(channel, line.as_str()).await;
    }

    /// `G30`: single probe at the current position, or at `x`, `y` (absolute, where the probe
    /// goes), as the Z sample of the homing (see [hwa::drivers::MotionDriver::probe_action]):
    ///
    /// 1. Z goes up to `PROBE_DEPLOY_CLEARANCE_MM` above the bed plane of the homing, never down
    ///    (Marlin's `do_z_clearance`; up that much from where it is when Z was not homed), so that
    ///    neither the travel nor the probe deploy hit the bed or the part. A probe after another
    ///    one starts there without a raise. At the speed the homing raises Z (see
    ///    [hwa::drivers::motion_driver::z_probe_speed]), not at the modal feed rate (capped by the
    ///    max Z speed only).
    /// 2. The probe travels to `x`, `y` (when given).
    /// 3. The probe is deployed, Z descends until it triggers (fast, then the fine approach), the
    ///    probe is stowed and Z is raised `Z_AFTER_HOMING_MM` above where it triggered, where the
    ///    nozzle is left (as after the homing).
    ///
    /// The reported Z is the height of the bed at the probed point above the bed plane the homing
    /// found (where the nozzle triggered then, see [hwa::controllers::MotionConfig::get_logical_trigger_z]):
    /// `0` on a flat bed, whatever the Z of the homing point (Marlin's `Z_MIN_POS`) and the home
    /// offset (`M206`) are.
    ///
    /// Only scalars are kept across the awaits (positions and offsets are read again when needed):
    /// this future is part of the command execution of every task that runs commands.
    ///
    /// With the bed leveling, the mesh is not applied while probing (as Marlin): the probed height
    /// is the one of the bed, not what is left after the leveling.
    #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
    async fn probe_single(
        &self,
        channel: CommChannel,
        order_num: u32,
        line_tag: Option<u32>,
        x: Option<math::Real>,
        y: Option<math::Real>,
    ) -> CodeExecutionResult {
        self.require_motion_ready(channel).await?;
        #[cfg(feature = "with-mesh-leveling")]
        let leveled = self
            .change_mesh(order_num, |m| {
                let enabled = m.is_enabled();
                m.set_enabled(false);
                enabled
            })
            .await;
        let aborts = crate::tasks::task_stepper::aborts();
        let result = self.probe_at(channel, order_num, line_tag, x, y, false, aborts).await;
        #[cfg(feature = "with-mesh-leveling")]
        if leveled {
            self.change_mesh(order_num, |m| m.set_enabled(true)).await;
        }
        result.map(|_| CodeExecutionSuccess::OK)
    }

    /// The probing of [Self::probe_single]: the height of the bed at the probe (reported as
    /// `Bed X: Y: Z:`). Z goes up to the deploy clearance above the bed plane of the homing, never
    /// down (Marlin's `do_z_clearance`): a probe after another one (the screws, the corners) starts
    /// where the last one left the nozzle, the clearance above the bed, without a raise. Up the
    /// clearance from where it is when Z was not homed (the bed plane unknown) unless `above_bed`
    /// (`G29`: the bed is clear). `aborts`: the motion
    /// aborts when the command began (see [crate::tasks::task_stepper::aborts]): a stop (M410,
    /// M112) since then ends it, also when it came between two of its motions
    #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
    #[allow(clippy::too_many_arguments)]
    async fn probe_at(
        &self,
        channel: CommChannel,
        order_num: u32,
        line_tag: Option<u32>,
        x: Option<math::Real>,
        y: Option<math::Real>,
        above_bed: bool,
        aborts: u32,
    ) -> Result<math::Real, CodeExecutionFailure> {
        self.require_motion_ready(channel).await?;
        // After the queued motion (e.g. a G28 just sent): the position is known then
        self.wait_for_motion_idle().await;
        if self.event_bus.has_flags(EventFlags::HOMING).await {
            return Err(CodeExecutionFailure::BUSY);
        }
        if !self.motion_planner.motion_status().get_last_planned_position().is_set {
            return Err(CodeExecutionFailure::HomingRequired);
        }
        // The travel (in the current G90/G91 mode): Z up the deploy clearance, then the nozzle to
        // the point minus the probe offset
        let mut raise: hwa::math::TVector<math::Real> = hwa::math::TVector::new();
        let mut travel: hwa::math::TVector<math::Real> = hwa::math::TVector::new();
        {
            let status = self.motion_planner.motion_status();
            let offset = self.motion_planner.motion_config().get_probe_offset();
            let planned = status.get_last_planned_position().world_pos;
            let absolute = status.is_absolute_positioning();
            // As Marlin: a point the nozzle can not reach (soft end-stops) is not probed, instead
            // of probing elsewhere (the move would be clipped)
            let check_reach = status.soft_endstops() && status.is_homed();
            let (min, max) = self.motion_planner.motion_config().get_logical_travel();
            for (coord, value) in [(Self::PROBE_X, x), (Self::PROBE_Y, y)] {
                if let (Some(coord), Some(v)) = (coord, value) {
                    let nozzle = v - offset.get_coord(coord).unwrap_or(math::ZERO);
                    let reaches = hwa::drivers::motion_driver::probe_reaches(
                        nozzle,
                        min.get_coord(coord),
                        max.get_coord(coord),
                    );
                    if check_reach && !reaches {
                        self.write(channel, "echo:?Position out of reach\n").await;
                        return Err(CodeExecutionFailure::ERR);
                    }
                    let current = planned.get_coord(coord).unwrap_or(math::ZERO);
                    travel.set_coord(coord, Some(if absolute { nozzle } else { nozzle - current }));
                }
            }
            let clearance = hwa::drivers::motion_driver::probe_deploy_clearance();
            let z = planned.z.unwrap_or(math::ZERO);
            let target = match above_bed || status.homed_axes().contains(hwa::CoordSel::Z) {
                // Below by less than the slack (the bed lower there than at the homing: the last
                // probe left the nozzle the clearance above it), not worth a raise
                true => {
                    let target = self.motion_planner.motion_config().get_logical_trigger_z() + clearance;
                    match z + PROBE_RAISE_SLACK_WU >= target {
                        true => z,
                        false => target,
                    }
                }
                false => z + clearance,
            };
            if target > z {
                raise.z = Some(if absolute { target } else { target - z });
            }
        }
        // Planned moves (the soft end-stops clip the raise at the top of the Z travel): the raise at
        // the probing speed, the travel at the default travel speed (as Marlin's
        // XY_PROBE_FEEDRATE: not the modal feed rate, which the last `F` may have left at a crawl,
        // e.g. a Z move at F300)
        let raise_speed = hwa::drivers::motion_driver::z_probe_speed(
            &self.motion_planner.motion_config().get_steps_per_space_unit_as_vector(),
        );
        if !raise.not_nan_coords().is_empty() {
            self.motion_planner
                .plan_rapid_move(channel, raise, Some(raise_speed), &self.event_bus, order_num, line_tag)
                .await?;
        }
        if !travel.not_nan_coords().is_empty() {
            let travel_speed = self.motion_planner.motion_config().get_default_travel_speed();
            self.motion_planner
                .plan_rapid_move(channel, travel, Some(travel_speed), &self.event_bus, order_num, line_tag)
                .await?;
        }
        self.wait_for_motion_idle().await;
        // Stopped on the way (the position is the one where it stopped): not probed
        if crate::tasks::task_stepper::aborts() != aborts {
            let _ = self.write(channel, "echo: G30: probing aborted\n").await;
            return Err(CodeExecutionFailure::ERR);
        }
        // Down to the nozzle height where the probe triggered on the bed during the homing
        // (`-probe_offset.z` above the bed plane), plus some overtravel (the bed may be lower
        // elsewhere)
        let start_z = self.probe_nozzle_z();
        let trigger_plane = self.motion_planner.motion_config().get_logical_trigger_z();
        let max_descent = (start_z - trigger_plane).max(math::ZERO) + PROBE_OVERTRAVEL_WU;
        let result = self
            .motion_planner
            .motion_driver()
            .lock()
            .await
            .probe_action(&self.motion_planner.motion_config(), max_descent)
            .await;
        match result {
            Ok(descent) => {
                // The probe moves are not planned: the nozzle is now the clearance above where the
                // probe triggered (the same coordinates as M114)
                let trigger_z = start_z - descent;
                self.set_nozzle_z(order_num, trigger_z + hwa::drivers::motion_driver::homing_z_clearance());
                // At the probe XY, the height of the bed above the bed plane of the homing: where
                // the nozzle triggered now minus where it triggered then (Marlin's measured Z, the
                // nozzle height at the trigger plus the probe Z offset, with Z_MIN_POS 0)
                let pos = self.motion_planner.motion_status().get_current_position().world_pos;
                let offset = self.motion_planner.motion_config().get_probe_offset();
                let at = |coord: Option<hwa::CoordSel>| match coord {
                    Some(c) => {
                        (pos.get_coord(c).unwrap_or(math::ZERO)
                            + offset.get_coord(c).unwrap_or(math::ZERO))
                        .to_f64() as f32
                    }
                    None => 0.0,
                };
                let mut line = LineBuf::<G30_REPORT_CAPACITY>::new();
                line.push_str("Bed X: ");
                line.push_fixed2(at(Self::PROBE_X));
                line.push_str(" Y: ");
                line.push_fixed2(at(Self::PROBE_Y));
                let height = trigger_z - trigger_plane;
                line.push_str(" Z: ");
                line.push_fixed2(height.to_f64() as f32);
                line.push_str("\n");
                let _ = self.write(channel, line.as_str()).await;
                Ok(height)
            }
            Err(hwa::drivers::motion_driver::ProbeError::Aborted) => {
                // Interrupted somewhere along the probe moves: Z is not known any more
                self.motion_planner.motion_status().invalidate_position();
                let _ = self
                    .write(channel, "echo: G30: probing aborted. Homing (G28) is required\n")
                    .await;
                Err(CodeExecutionFailure::ERR)
            }
            Err(hwa::drivers::motion_driver::ProbeError::NotTriggered) => {
                // A safeguard tripped (probe failure, or no bed below): alarm mode, recoverable
                // with M999 (and homing)
                let _ = self.write(channel, "Error:Probing failed\n").await;
                self.emergency_stop("Probing failed").await;
                Err(CodeExecutionFailure::ERR)
            }
        }
    }

    /// Sets the Z of the current and planned positions (`z`, logical): after the moves done out
    /// of the planner (the probe)
    #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
    fn set_nozzle_z(&self, order_num: u32, z: math::Real) {
        let status = self.motion_planner.motion_status();
        let position = status
            .get_current_position()
            .complete_and_project(&hwa::math::TVector::new().with_coord(hwa::CoordSel::Z, Some(z)));
        status.update_current_position(order_num, &position);
        status.update_last_planned_position(order_num, &position);
    }

    /// Changes the bed mesh (see [hwa::controllers::motion_control::bed_mesh]) once the motion is
    /// idle, keeping the motors where they are: the current and planned positions are rebased,
    /// their logical Z follows the new correction
    #[cfg(feature = "with-mesh-leveling")]
    pub(crate) async fn change_mesh<R>(
        &self,
        order_num: u32,
        f: impl FnOnce(&mut hwa::controllers::motion_control::bed_mesh::BedMesh) -> R,
    ) -> R {
        self.wait_for_motion_idle().await;
        self.rebase_mesh(order_num, f)
    }

    /// Changes the bed mesh now (see [Self::change_mesh]), with the motion idle
    #[cfg(feature = "with-mesh-leveling")]
    pub(crate) fn rebase_mesh<R>(
        &self,
        order_num: u32,
        f: impl FnOnce(&mut hwa::controllers::motion_control::bed_mesh::BedMesh) -> R,
    ) -> R {
        let status = self.motion_planner.motion_status();
        let (current, planned) = (status.get_current_position(), status.get_last_planned_position());
        let (current_world, planned_world) = (current.physical_world(), planned.physical_world());
        let result = hwa::controllers::motion_control::bed_mesh::update(f);
        if current.is_set {
            status.update_current_position(order_num, &current.complete_from_physical(&current_world));
        }
        if planned.is_set {
            status.update_last_planned_position(order_num, &planned.complete_from_physical(&planned_world));
        }
        result
    }

    /// `G29`: probes the grid of the bed mesh (`MESH_LEVELING_POINTS_X` × `_Y` points, along rows
    /// from the front, serpentine) over the bed within `MESH_LEVELING_INSET_MM` where the probe can
    /// go (its offset, `M851`), centered on the world center, as [Self::probe_single] does at each point (each one reported
    /// as `Bed X: Y: Z:`), then applies it (as Marlin's bilinear `G29`) and reports it (`M420 V`).
    /// The mesh is not applied while probing; a probing that fails leaves no mesh (`M420 S1`
    /// fails until a `G29` ends well). Then the head parks at the minimum of the X/Y travel
    #[cfg(feature = "with-mesh-leveling")]
    async fn probe_mesh(&self, channel: CommChannel, order_num: u32, line_tag: Option<u32>) -> CodeExecutionResult {
        use hwa::controllers::motion_control::bed_mesh::{self, POINTS_X, POINTS_Y};
        self.require_motion_ready(channel).await?;
        self.wait_for_motion_idle().await;
        if self.event_bus.has_flags(EventFlags::HOMING).await {
            return Err(CodeExecutionFailure::BUSY);
        }
        if !self.motion_planner.motion_status().is_homed() {
            return Err(CodeExecutionFailure::HomingRequired);
        }
        // The probed area: the bed (the world size around the world center, frame coordinates) less
        // the margin, where the probe can go (the nozzle within the travel), centered on the world
        // center
        let config = self.motion_planner.motion_config();
        let (min, max) = config.get_logical_travel();
        let (size, center, offset) = (config.get_machine_bounds(), config.get_world_center(), config.get_probe_offset());
        let zero = [math::ZERO; 2];
        let (mut travel, mut middle, mut extent, mut probe) = ((zero, zero), zero, zero, zero);
        for (k, coord) in [hwa::CoordSel::X, hwa::CoordSel::Y].into_iter().enumerate() {
            let (Some(low), Some(high), Some(len)) = (min.get_coord(coord), max.get_coord(coord), size.get_coord(coord)) else {
                return Err(CodeExecutionFailure::ERR);
            };
            (travel.0[k], travel.1[k]) = (low, high);
            (middle[k], extent[k]) = (center.get_coord(coord).unwrap_or(math::ZERO), len);
            probe[k] = offset.get_coord(coord).unwrap_or(math::ZERO);
        }
        let Some((lo, hi)) = bed_mesh::probed_area(travel, middle, extent, probe) else {
            self.write(channel, "echo:?Mesh area out of reach (probe offset, MESH_LEVELING_INSET_MM)\n").await;
            return Err(CodeExecutionFailure::ERR);
        };
        // A new mesh, not applied (nor valid) until every point is probed. A stop (M410, M112: read
        // while it runs, see `task_control`) ends it, whichever point it is at
        let aborts = crate::tasks::task_stepper::aborts();
        self.change_mesh(order_num, |m| m.begin(lo, hi)).await;
        for j in 0..POINTS_Y {
            for k in 0..POINTS_X {
                let i = if j % 2 == 0 { k } else { POINTS_X - 1 - k };
                let [x, y] = bed_mesh::with(|m| m.point(i, j));
                let z = self.probe_at(channel, order_num, line_tag, Some(x), Some(y), true, aborts).await?;
                bed_mesh::update(|m| m.set_height(i, j, z));
            }
        }
        self.change_mesh(order_num, |m| {
            m.finish();
            m.set_enabled(true)
        })
        .await;
        // As the homing, the head parks at the minimum of the X/Y travel (Z stays): out of the way
        self.park_xy(channel, order_num, line_tag, travel.0).await?;
        self.report_leveling(channel, true).await;
        Ok(CodeExecutionSuccess::OK)
    }

    /// A rapid move of the nozzle to `xy` (logical X and Y, Z stays) at the default travel speed,
    /// in the current G90/G91 mode, ended before returning
    #[cfg(feature = "with-mesh-leveling")]
    async fn park_xy(
        &self,
        channel: CommChannel,
        order_num: u32,
        line_tag: Option<u32>,
        xy: [math::Real; 2],
    ) -> Result<(), CodeExecutionFailure> {
        let park = hwa::math::TVector::new()
            .with_coord(hwa::CoordSel::X, Some(xy[0]))
            .with_coord(hwa::CoordSel::Y, Some(xy[1]));
        self.motion_planner
            .plan_park(channel, &park, &self.event_bus, order_num, line_tag)
            .await?;
        self.wait_for_motion_idle().await;
        Ok(())
    }

    /// The state of the bed leveling (`M420`): `Bed Leveling ON`/`OFF` and the fade height, and with
    /// `verbose` (`M420 V`) the mesh as Marlin's bilinear one (`Bilinear Leveling Grid:`, the rows
    /// from the front, the heights with three decimals), after the probed area (`echo:Mesh X:min..max
    /// Y:min..max`)
    #[cfg(feature = "with-mesh-leveling")]
    async fn report_leveling(&self, channel: CommChannel, verbose: bool) {
        use hwa::controllers::motion_control::bed_mesh::{self, POINTS_X, POINTS_Y};
        let (enabled, valid, fade, area) =
            bed_mesh::with(|m| (m.is_enabled(), m.is_valid(), m.fade_height(), m.area()));
        self.write(channel, if enabled { "echo:Bed Leveling ON\n" } else { "echo:Bed Leveling OFF\n" }).await;
        let mut line = LineBuf::<{ 18 + FIXED2_LEN + 1 }>::new();
        line.push_str("echo:Fade Height ");
        line.push_fixed2(fade.to_f64() as f32);
        line.push_str("\n");
        self.write(channel, line.as_str()).await;
        if !verbose {
            return;
        }
        if !valid {
            self.write(channel, "echo:No mesh: probe it (G29)\n").await;
            return;
        }
        let mut line = LineBuf::<{ 13 + 4 * FIXED2_LEN + 6 }>::new();
        let (lo, hi) = area;
        line.push_str("echo:Mesh X:");
        line.push_fixed2(lo[0].to_f64() as f32);
        line.push_str("..");
        line.push_fixed2(hi[0].to_f64() as f32);
        line.push_str(" Y:");
        line.push_fixed2(lo[1].to_f64() as f32);
        line.push_str("..");
        line.push_fixed2(hi[1].to_f64() as f32);
        line.push_str("\n");
        self.write(channel, line.as_str()).await;
        self.write(channel, "Bilinear Leveling Grid:\n").await;
        // Each column 7 chars wide: " +0.123"
        let mut line = LineBuf::<{ 3 + 7 * POINTS_X + 1 }>::new();
        line.push_str("  ");
        for i in 0..POINTS_X {
            line.push_str(if i < 10 { "      " } else { "     " });
            line.push_u32(i as u32);
        }
        line.push_str("\n");
        self.write(channel, line.as_str()).await;
        for j in 0..POINTS_Y {
            let mut line = LineBuf::<{ 3 + 7 * POINTS_X + 1 }>::new();
            line.push_str(if j < 10 { " " } else { "" });
            line.push_u32(j as u32);
            for i in 0..POINTS_X {
                // Thousandths, rounded half away from zero
                let t = bed_mesh::with(|m| m.height_at(i, j)).to_f64() * 1000.0;
                let t = if t < 0.0 { t - 0.5 } else { t + 0.5 } as i32;
                line.push_str(if t < 0 { " -" } else { " +" });
                let a = t.unsigned_abs();
                line.push_u32(a / 1000);
                line.push_str(".");
                let frac = a % 1000;
                if frac < 100 {
                    line.push_str("0");
                }
                if frac < 10 {
                    line.push_str("0");
                }
                line.push_u32(frac);
            }
            line.push_str("\n");
            self.write(channel, line.as_str()).await;
        }
    }

    /// The X axis of the probe report, when enabled
    #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
    const PROBE_X: Option<hwa::CoordSel> = {
        #[cfg(feature = "with-x-axis")]
        {
            Some(hwa::CoordSel::X)
        }
        #[cfg(not(feature = "with-x-axis"))]
        {
            None
        }
    };

    /// The Y axis of the probe report, when enabled
    #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
    const PROBE_Y: Option<hwa::CoordSel> = {
        #[cfg(feature = "with-y-axis")]
        {
            Some(hwa::CoordSel::Y)
        }
        #[cfg(not(feature = "with-y-axis"))]
        {
            None
        }
    };

    /// The current nozzle Z (world units)
    #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
    fn probe_nozzle_z(&self) -> math::Real {
        self.motion_planner
            .motion_status()
            .get_current_position()
            .world_pos
            .z
            .unwrap_or(math::ZERO)
    }

    /// Discards every queued move and interrupts the ongoing one (M410, M112).
    ///
    /// The planned position is synchronized with the real one afterward.
    #[cfg(feature = "with-motion")]
    pub async fn quick_stop(&self) {
        crate::tasks::task_stepper::abort_motion(true);
        let _ = embassy_time::with_timeout(embassy_time::Duration::from_secs(5), async {
            self.wait_for_motion_idle().await;
            // Also the plans already handed to the step executor, while the abort is still set:
            // the tool actions among them are discarded instead of applied after the stop
            hwa::controllers::motion_control::STEP_DRIVER.flush().await;
        })
        .await;
        // The queued tool actions were discarded with the motion. A laser (or spindle) left on
        // over a still head burns a spot: it is turned off (and the coolant)
        self.cutter_off_now().await;
        // The planned position is where the head stopped. Not when that is unknown: a homing
        // stopped lost it, and copying it would mark its stale coordinates as known (the next move
        // accepted from a wrong position, instead of requiring a homing)
        let status = self.motion_planner.motion_status();
        let current = status.get_current_position();
        if current.is_set {
            status.update_last_planned_position(0, &current);
        }
        crate::tasks::task_stepper::abort_motion(false);
    }

    /// A tool power word (`S` of M106, M3, M4) in [0, 255], full power by default, as a
    /// percentage [0, 100]
    fn power_percent(s: Option<math::Real>) -> u8 {
        let s = s.and_then(|v| v.to_i32()).unwrap_or(255).clamp(0, 255);
        ((s * 100 + 127) / 255) as u8
    }

    /// The tool actions of `M106`: `S` in [0, 255] (full power without `S`, as Marlin) mapped to
    /// the PWM scale [0, 100] of the fan `P` (0, the layer fan, by default). `D` switches the
    /// dynamic power of the layer fan (`D1` on, `D0` off, see
    /// `hwa::controllers::dynamic_fan_thousandths`): it persists until changed, so the plain `M106
    /// S` of a sliced file only change its power. `M106 D1` alone switches the mode without
    /// changing the power. `None`: an unknown fan index. The layer fan (P0) of a machine without it
    /// is ignored (sliced files always set it)
    #[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))]
    pub(crate) fn fan_actions(fan: &crate::processing::SPD) -> Option<hwa::controllers::ToolActions> {
        let percent = match (fan.s, fan.d) {
            (None, Some(_)) => None,
            (s, _) => Some(Self::power_percent(s)),
        };
        #[allow(unused_mut)]
        let mut actions = hwa::controllers::ToolActions::NONE;
        match fan.p.and_then(|v| v.to_i32()).unwrap_or(0) {
            #[cfg(feature = "with-fan-layer")]
            0 => {
                actions.fan_layer = percent;
                actions.fan_layer_dynamic = fan.d.map(|d| hwa::controllers::Switch::from_bool(!d.is_zero()));
            }
            #[cfg(not(feature = "with-fan-layer"))]
            0 => hwa::debug!("M106: no layer fan (ignored)"),
            #[cfg(feature = "with-fan-extra-1")]
            1 => actions.fan_extra1 = percent,
            _ => return None,
        }
        let _ = percent;
        Some(actions)
    }

    /// Tool actions (fans, laser/spindle, coolant). With motion, they are queued with it: they
    /// take effect right after the motion queued before them and right before the motion queued
    /// after them, without breaking the motion chaining nor delaying the motion (see
    /// `MotionPlanner::schedule_tool_action`). Without motion, they are applied right away.
    async fn queue_tool_actions(
        &self,
        _channel: CommChannel,
        _order_num: u32,
        actions: hwa::controllers::ToolActions,
    ) -> CodeExecutionResult {
        #[cfg(feature = "with-motion")]
        {
            self.motion_planner
                .schedule_tool_action(_channel, actions, &self.event_bus, _order_num)
                .await
        }
        #[cfg(not(feature = "with-motion"))]
        {
            #[cfg(feature = "with-fan-layer")]
            if let Some(power) = actions.fan_layer {
                self.fan_layer.lock().await.set_power(power);
            }
            #[cfg(feature = "with-fan-extra-1")]
            if let Some(power) = actions.fan_extra1 {
                FAN_EXTRA1_MANUAL_POWER.store(power, core::sync::atomic::Ordering::Relaxed);
                self.fan_extra1.lock().await.set_power(fan_extra1_power(power));
            }
            #[cfg(feature = "with-laser-or-spindle")]
            if let Some(cutter) = actions.cutter {
                // Without motion, the dynamic power (M4) is always off
                let power = match cutter {
                    hwa::controllers::CutterState::CounterClockwise(_) => 0,
                    _ => cutter.power(),
                };
                self._laser.lock().await.set_power(power);
            }
            #[cfg(feature = "with-coolant")]
            if actions.coolant_mist.is_some() || actions.coolant_flood.is_some() {
                // A single output: on while mist or flood is on
                use core::sync::atomic::Ordering::Relaxed;
                let state = hwa::controllers::coolant_state(COOLANT_STATE.load(Relaxed), &actions);
                COOLANT_STATE.store(state, Relaxed);
                self._coolant.lock().await.set_power(if state != 0 { 100 } else { 0 });
            }
            let _ = actions;
            Ok(CodeExecutionSuccess::OK)
        }
    }

    /// Turns the laser/spindle and the coolant off right away, out of the motion queue
    /// (emergency stop, M410)
    async fn cutter_off_now(&self) {
        #[cfg(feature = "with-motion")]
        hwa::controllers::motion_control::STEP_DRIVER
            .apply_tools_now(&hwa::controllers::ToolActions::CUTTER_AND_COOLANT_OFF);
        #[cfg(all(not(feature = "with-motion"), feature = "with-laser-or-spindle"))]
        self._laser.lock().await.set_power(0);
        #[cfg(all(not(feature = "with-motion"), feature = "with-coolant"))]
        {
            COOLANT_STATE.store(0, core::sync::atomic::Ordering::Relaxed);
            self._coolant.lock().await.set_power(0);
        }
    }

    /// The power supply on at boot (`with-ps-on-default-on`), as Marlin without `PSU_DEFAULT_OFF`:
    /// the PS-ON pin active and [EventFlags::ATX_ON] set right after, so that the machine heats and
    /// moves without an `M80`. `M81` and `M80` switch it off and on as usual. The drivers
    /// (`with-trinamic`) reset while their supply ramps up: their task configures them after
    /// [PSU_POWERUP_DELAY_MS], as after an `M80` (the motion waits for them)
    #[cfg(all(feature = "with-ps-on", feature = "with-ps-on-default-on"))]
    pub async fn power_on_at_boot(&self) {
        hwa::info!("[GCodeProcessor] Power supply on at boot (PS-ON)");
        self.ps_on.apply_mut(|pin| pin.set_high());
        self.event_bus
            .publish_event(EventStatus::containing(EventFlags::ATX_ON))
            .await;
    }

    /// Turns every heater off (target = 0)
    pub async fn shutdown_heaters(&self) {
        #[cfg(feature = "with-hot-end")]
        self.hot_end.lock().await.shutdown();
        #[cfg(all(feature = "with-hot-end", multi_extruder))]
        for h in self.extra_hot_ends.iter() {
            h.lock().await.shutdown();
        }
        #[cfg(feature = "with-hot-bed")]
        self.hot_bed.lock().await.shutdown();
        #[cfg(feature = "with-chamber")]
        self.chamber.lock().await.shutdown();
    }

    /// Halts the machine: raises SYS_ALARM, shuts the heaters down, stops the motion and disables
    /// the steppers. The position is lost, so homing is required after `M999`.
    pub async fn emergency_stop(&self, reason: &str) {
        hwa::warn!("[GCodeProcessor] Emergency stop: {}", reason);
        self.event_bus
            .publish_event(EventStatus::containing(EventFlags::SYS_ALARM))
            .await;
        self.shutdown_heaters().await;
        #[cfg(feature = "with-fan-layer")]
        self.fan_layer.lock().await.set_power(0);
        // At once (and again by the quick stop, once the queued motion is discarded)
        self.cutter_off_now().await;
        #[cfg(feature = "with-motion")]
        {
            self.quick_stop().await;
            // Not through the motion driver, which a TMC operation may hold for seconds
            self.motion_planner
                .step_actuator()
                .disable_steppers(hwa::CoordSel::all_axis());
            // The next move must enable its drivers again
            hwa::controllers::motion_control::STEP_DRIVER.reset();
            self.motion_planner.motion_status().invalidate_position();
        }
        // In pieces: no heap in the emergency path
        self.write_all("Error:").await;
        self.write_all(reason).await;
        self.write_all("\nError:Printer halted. kill() called!\n").await;
    }

    /// Whether the command sets or waits for a temperature
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    fn is_temperature_command(value: &GCodeValue) -> bool {
        match value {
            #[cfg(feature = "with-hot-end")]
            GCodeValue::M104(_) | GCodeValue::M109(_) => true,
            #[cfg(feature = "with-hot-bed")]
            GCodeValue::M140(_) | GCodeValue::M190(_) => true,
            #[cfg(feature = "with-chamber")]
            GCodeValue::M141(_) | GCodeValue::M191(_) => true,
            GCodeValue::M303(_) => true,
            _ => false,
        }
    }

    /// Whether the command can be executed while the machine is halted (SYS_ALARM)
    fn allowed_while_halted(value: &GCodeValue) -> bool {
        match value {
            GCodeValue::Nop
            | GCodeValue::G
            | GCodeValue::M
            | GCodeValue::M100
            | GCodeValue::M105
            | GCodeValue::M110(_)
            | GCodeValue::M112
            | GCodeValue::M115
            | GCodeValue::M117(_)
            | GCodeValue::M118(_)
            | GCodeValue::M503(_)
            | GCodeValue::M79
            | GCodeValue::M999 => true,
            #[cfg(feature = "with-motion")]
            GCodeValue::M114 | GCodeValue::M119 | GCodeValue::M800(_) | GCodeValue::M801 => true,
            #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
            GCodeValue::M802 => true,
            #[cfg(feature = "with-ps-on")]
            GCodeValue::M81 => true,
            _ => false,
        }
    }

    /// Prevents extrusion when the hot-end is too cold (see M302).
    ///
    /// Returns the command to execute instead: the same one with the extruder words removed when
    /// the extrusion is prevented. The logical extruder position is updated as if the extrusion
    /// took place, so that later absolute E moves do not try to recover the skipped amount.
    #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
    async fn prevent_cold_extrusion(&self, channel: CommChannel, gc: &GCodeCmd) -> Option<GCodeCmd> {
        let min_temp = self.cold_extrusion_min_temp();
        let e = match &gc.value {
            GCodeValue::G1(t) => t.e,
            #[cfg(all(feature = "with-arcs", feature = "with-motion"))]
            GCodeValue::G2(arc) | GCodeValue::G3(arc) => arc.coords.e,
            #[cfg(all(feature = "with-beziers", feature = "with-motion"))]
            GCodeValue::G5(bz) => bz.coords.e,
            #[cfg(feature = "with-firmware-retraction")]
            GCodeValue::G11 => Some(math::ONE),
            _ => None,
        };
        let e = e?;
        let min_temp = min_temp?;
        if self.event_bus.has_flags(EventFlags::DRY_RUN).await {
            return None;
        }
        let current = self.hot_end_status(active_extruder() as usize).await.0;
        if current >= min_temp {
            return None;
        }
        let status = self.motion_planner.motion_status();
        #[cfg(feature = "with-firmware-retraction")]
        let recover = matches!(gc.value, GCodeValue::G11);
        #[cfg(not(feature = "with-firmware-retraction"))]
        let recover = false;
        if !recover {
            let target = match status.is_e_relative() {
                true => status.get_logical_e() + e,
                false => e,
            };
            status.set_logical_e(target);
        }
        let _ = self
            .write(channel, "echo: cold extrusion prevented\n")
            .await;
        let mut cmd = GCodeCmd::new(gc.order_num, gc.line_tag, gc.value.clone());
        match &mut cmd.value {
            GCodeValue::G1(t) => t.e = None,
            #[cfg(all(feature = "with-arcs", feature = "with-motion"))]
            GCodeValue::G2(arc) | GCodeValue::G3(arc) => arc.coords.e = None,
            #[cfg(all(feature = "with-beziers", feature = "with-motion"))]
            GCodeValue::G5(bz) => bz.coords.e = None,
            _ => cmd.value = GCodeValue::Nop,
        }
        Some(cmd)
    }

    /// The min hot-end temperature to extrude, or `None` when cold extrusion is allowed
    #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
    fn cold_extrusion_min_temp(&self) -> Option<f32> {
        match COLD_EXTRUSION_ALLOWED.load(core::sync::atomic::Ordering::Relaxed) {
            true => None,
            false => Some(f32::from_bits(
                COLD_EXTRUSION_MIN_TEMP.load(core::sync::atomic::Ordering::Relaxed),
            )),
        }
    }

    /// Writes an error report when a heater rejects a target temperature
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    // Out of line: awaited from several commands (its future is not repeated in each one)
    #[inline(never)]
    async fn report_heater_error(
        &self,
        channel: CommChannel,
        err: hwa::controllers::HeaterError,
        max: f32,
    ) -> CodeExecutionFailure {
        use core::fmt::Write;
        let mut msg = LineBuf::<128>::new();
        let _ = match err {
            hwa::controllers::HeaterError::Faulted(f) => write!(
                msg,
                "echo: Heater in fault state ({}). Send M999 to clear\n",
                f.description()
            ),
            hwa::controllers::HeaterError::TargetTooHigh => write!(
                msg,
                "echo: Target temperature too high (max: {:?})\n",
                math::Real::from_f32(max)
            ),
            hwa::controllers::HeaterError::Busy => write!(msg, "echo: PID Autotune running\n"),
        };
        self.write_failure_reason(channel, msg.as_str()).await;
        CodeExecutionFailure::ERR
    }

    /// Executes the given GCode command.
    ///
    /// # Arguments
    ///
    /// * `channel` - The communication channel to use for the execution.
    /// * `gc` - The GCode command to execute.
    /// * `_blocking` - A boolean indicating whether the execution should be blocking or not.
    ///
    /// # Returns
    ///
    /// * `CodeExecutionResult` - The result of the GCode command execution.
    ///
    /// # Errors
    ///
    /// This method may return `CodeExecutionFailure::PowerRequired` if the ATX power is not on
    /// and the command requires power. It may also return `CodeExecutionFailure::BUSY` if the
    /// system is currently busy, for instance during homing or probing.
    ///
    /// # Features
    ///
    /// This method supports conditional compilation flags such as `grbl-compat`, `with-motion`,
    /// and `with-probe`. Based on these features, the behavior and supported GCode commands
    /// will vary.
    ///
    /// # Async
    ///
    /// This is an asynchronous method and should be awaited.
    pub async fn execute(
        &mut self,
        channel: CommChannel,
        gc: &GCodeCmd,
        _blocking: bool,
    ) -> CodeExecutionResult {
        // Its moves not queued yet when the motion is aborted are discarded
        #[cfg(feature = "with-motion")]
        crate::tasks::task_stepper::command_begins(channel);
        // The moves of a host are built here and queued on the motion core, the other motion
        // commands run there, and the rest after the moves handed to it (see
        // `tasks::task_motion_core`)
        #[cfg(feature = "with-motion-core")]
        {
            if crate::tasks::task_motion_core::builds_on_main_core(&gc.value, _blocking) {
                return self.execute_built_move(channel, gc).await;
            }
            if crate::tasks::task_motion_core::runs_on_motion_core(&gc.value) {
                return crate::tasks::task_motion_core::execute(channel, gc, _blocking).await;
            }
            // A stop acts at once, as without the motion core: not after the moves built before it
            // (with the queue full, a whole move each). Those are discarded by it (see `BuiltMove`)
            if !matches!(gc.value, GCodeValue::M410 | GCodeValue::M112) {
                crate::tasks::task_motion_core::barrier().await;
            }
        }
        self.execute_here(channel, gc, _blocking).await
    }

    /// A `G0`/`G1` of a host (`with-motion-core`): the checks of [Self::execute_here] for a move,
    /// then its segment is built here (committed) and queued by the motion core
    #[cfg(feature = "with-motion-core")]
    async fn execute_built_move(&mut self, channel: CommChannel, gc: &GCodeCmd) -> CodeExecutionResult {
        self.refuse_when_halted(channel, &gc.value).await?;
        #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
        let replacement = self.prevent_cold_extrusion(channel, gc).await;
        #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
        let gc = replacement.as_ref().unwrap_or(gc);
        self.require_motion_ready(channel).await?;
        match self.motion_planner.build_move(channel, gc)? {
            None => Ok(CodeExecutionSuccess::OK),
            Some(built) => crate::tasks::task_motion_core::queue_built_move(channel, gc, built).await,
        }
    }

    /// Fails a command that is not allowed in alarm mode (M112, a fault) while in it
    async fn refuse_when_halted(&self, channel: CommChannel, value: &GCodeValue) -> Result<(), CodeExecutionFailure> {
        if !Self::allowed_while_halted(value) && self.event_bus.has_flags(EventFlags::SYS_ALARM).await {
            self.write_failure_reason(channel, "echo: Printer halted. Send M999 to resume\n")
                .await;
            return Err(CodeExecutionFailure::ERR);
        }
        Ok(())
    }

    /// The settings report (M503): one section per setting, as Marlin. Out of the future of
    /// [Self::execute_reports] (see [Self::execute_heaters])
    #[inline(never)]
    async fn report_settings(&self, channel: CommChannel, detailed: bool) {
        self.write(channel, m503_section(detailed, "Units in mm", format_args!("G21")).as_str()).await;
        #[cfg(feature = "with-motion")]
        {
            let cfg = self.motion_planner.motion_config();
            let status = self.motion_planner.motion_status();
            self.write(channel, m503_section(detailed,
                "Steps per unit:",
                format_args!("M92 {}", AxisWords(&cfg.get_steps_per_space_unit_as_vector())),
            ).as_str()).await;
            self.write(channel, m503_section(detailed,
                "Maximum feedrates (units/s):",
                format_args!("M203 {}", AxisWords(&cfg.get_max_speed())),
            ).as_str()).await;
            self.write(channel, m503_section(detailed,
                "Maximum Acceleration (units/s2):",
                format_args!("M201 {}", AxisWords(&cfg.get_max_accel())),
            ).as_str()).await;
            self.write(channel, m503_section(detailed,
                "Acceleration (units/s2): P<print> R<retract> T<travel> (0 = per axis limits)",
                format_args!(
                    "M204 P{:?} R{:?} T{:?}",
                    cfg.get_print_accel().unwrap_or(math::ZERO).rdp(2),
                    cfg.get_retract_accel().unwrap_or(math::ZERO).rdp(2),
                    cfg.get_travel_accel().unwrap_or(math::ZERO).rdp(2)
                ),
            ).as_str()).await;
            // As Marlin's classic jerk (`Advanced:` section): the largest speed change at a
            // corner, one value for X and Y
            let corner = cfg.get_corner_speed_change().rdp(2);
            self.write(channel, m503_section(detailed,
                "Advanced: X<max_x_jerk> Y<max_y_jerk> (units/s, corner speed change)",
                format_args!("M205 X{:?} Y{:?}", corner, corner),
            ).as_str()).await;
            self.write(channel, m503_section(detailed,
                "Jerk (units/s3, S-curve profile):",
                format_args!("M800 {}", AxisWords(&cfg.get_max_jerk())),
            ).as_str()).await;
            #[cfg(feature = "with-probe")]
            self.write(channel, m503_section(detailed,
                "Z-Probe Offset (mm):",
                format_args!(
                    "M851 {}",
                    AxisWords(&cfg.get_probe_offset().selecting(hwa::CoordSel::motion_relevant_axis()))
                ),
            ).as_str()).await;
            #[cfg(laser_spindle_tool)]
            self.write(channel, m503_section(detailed,
                "Laser/spindle tool offset (mm):",
                format_args!(
                    "M218 T{} {}",
                    LASER_SPINDLE_TOOL,
                    AxisWords(&cfg.get_laser_spindle_offset().selecting(hwa::CoordSel::motion_relevant_axis()))
                ),
            ).as_str()).await;
            self.write(channel, m503_section(detailed,
                "Home offset:",
                format_args!("M206 {}", AxisWords(&cfg.get_home_offset())),
            ).as_str()).await;
            self.write(channel, m503_section(detailed,
                "Feedrate / Flow percentage:",
                format_args!("M220 S{} ; M221 S{}", cfg.get_speed_rate(), cfg.get_flow_rate()),
            ).as_str()).await;
            self.write(channel, m503_section(detailed,
                "Extruder mode:",
                format_args!("{}", match status.is_relative_extrusion() {
                    true => "M83",
                    false => "M82",
                }),
            ).as_str()).await;
            #[cfg(feature = "with-e-axis")]
            {
                #[cfg(feature = "with-firmware-retraction")]
                {
                    let r = cfg.get_retraction();
                    self.write(channel, m503_section(detailed,
                        "Retract: S<length> F<units/m> Z<lift>",
                        format_args!(
                            "M207 S{:?} F{:?} Z{:?}",
                            r.length.rdp(2),
                            (r.feed_rate * math::Real::from_lit(60, 0)).rdp(2),
                            r.z_hop.rdp(2)
                        ),
                    ).as_str()).await;
                    self.write(channel, m503_section(detailed,
                        "Recover: S<length> F<units/m>",
                        format_args!(
                            "M208 S{:?} F{:?}",
                            r.recover_extra.rdp(2),
                            (r.recover_feed_rate * math::Real::from_lit(60, 0)).rdp(2)
                        ),
                    ).as_str()).await;
                }
                #[cfg(feature = "with-volumetric-extrusion")]
                {
                    let v = cfg.get_volumetric();
                    self.write(channel, m503_section(detailed,
                        match v.enabled {
                            true => "Filament settings:",
                            false => "Filament settings (Disabled):",
                        },
                        format_args!("{}", M200Setting(v)),
                    ).as_str()).await;
                }
                #[cfg(feature = "with-pressure-advance")]
                self.write(channel, m503_section(detailed,
                    "Linear Advance:",
                    format_args!("M900 K{:?}", cfg.get_pressure_advance().rdp(4)),
                ).as_str()).await;
            }
            #[cfg(feature = "with-mesh-leveling")]
            {
                let (enabled, fade) = hwa::controllers::motion_control::bed_mesh::with(|m| (m.is_enabled(), m.fade_height()));
                self.write(channel, m503_section(detailed,
                    "Auto Bed Leveling:",
                    format_args!("M420 S{} Z{:?}", enabled as u8, fade.rdp(2)),
                ).as_str()).await;
            }
            #[cfg(feature = "with-trinamic")]
            if {
                let mut any = false;
                cfg.get_motor_current_ma().foreach_values(|_, _| any = true);
                any
            } {
                self.write(channel, m503_section(detailed,
                    "Stepper driver current (mA RMS):",
                    format_args!("M907 {}", CurrentWords(cfg.get_motor_current_ma())),
                ).as_str()).await;
            }
            #[cfg(feature = "with-input-shaping")]
            for (k, (axis, shaper)) in ["X", "Y"].into_iter().zip(cfg.get_input_shaping()).enumerate() {
                self.write(channel, m503_section(detailed && k == 0,
                    "Input Shaping:",
                    format_args!("{}", M593Setting(axis, shaper)),
                ).as_str()).await;
            }
        }
        #[cfg(feature = "with-hot-end")]
        {
            let (kp, ki, kd) = self.hot_end.lock().await.get_pid();
            self.write(channel, m503_section(detailed,
                "Hotend PID settings:",
                format_args!(
                    "M301 P{:?} I{:?} D{:?}",
                    math::Real::from_f32(kp).rdp(2),
                    math::Real::from_f32(ki).rdp(3),
                    math::Real::from_f32(kd).rdp(2)
                ),
            ).as_str()).await;
        }
        // The hot-ends of the other extruders: `M301 E<n> ...`, as Marlin
        #[cfg(all(feature = "with-hot-end", multi_extruder))]
        for (i, h) in self.extra_hot_ends.iter().enumerate() {
            let (kp, ki, kd) = h.lock().await.get_pid();
            self.write(channel, m503_section(false,
                "",
                format_args!(
                    "M301 E{} P{:?} I{:?} D{:?}",
                    i + 1,
                    math::Real::from_f32(kp).rdp(2),
                    math::Real::from_f32(ki).rdp(3),
                    math::Real::from_f32(kd).rdp(2)
                ),
            ).as_str()).await;
        }
        #[cfg(feature = "with-hot-bed")]
        {
            let (kp, ki, kd) = self.hot_bed.lock().await.get_pid();
            self.write(channel, m503_section(detailed,
                "Bed PID settings:",
                format_args!(
                    "M304 P{:?} I{:?} D{:?}",
                    math::Real::from_f32(kp).rdp(2),
                    math::Real::from_f32(ki).rdp(3),
                    math::Real::from_f32(kd).rdp(2)
                ),
            ).as_str()).await;
        }
        #[cfg(feature = "with-chamber")]
        {
            let (kp, ki, kd) = self.chamber.lock().await.get_pid();
            self.write(channel, m503_section(detailed,
                "Chamber PID settings:",
                format_args!(
                    "M309 P{:?} I{:?} D{:?}",
                    math::Real::from_f32(kp).rdp(2),
                    math::Real::from_f32(ki).rdp(3),
                    math::Real::from_f32(kd).rdp(2)
                ),
            ).as_str()).await;
        }
        #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
        self.write(channel, m503_section(detailed,
            "Cold extrusion: S<min temp> P<1 = allowed>",
            format_args!(
                "M302 S{:?} P{}",
                math::Real::from_f32(f32::from_bits(
                    COLD_EXTRUSION_MIN_TEMP.load(core::sync::atomic::Ordering::Relaxed)
                )),
                u32::from(COLD_EXTRUSION_ALLOWED.load(core::sync::atomic::Ordering::Relaxed))
            ),
        ).as_str()).await;
    }

    /// Executes the command on the calling task (see [Self::execute])
    pub(crate) async fn execute_here(
        &mut self,
        channel: CommChannel,
        gc: &GCodeCmd,
        _blocking: bool,
    ) -> CodeExecutionResult {
        self.refuse_when_halted(channel, &gc.value).await?;
        // Dry run (M37): temperatures are ignored (as in Marlin)
        #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
        if Self::is_temperature_command(&gc.value)
            && self.event_bus.has_flags(EventFlags::DRY_RUN).await
        {
            hwa::debug!("DRY_RUN: Ignoring temperature command");
            return Ok(CodeExecutionSuccess::OK);
        }
        #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
        let replacement = self.prevent_cold_extrusion(channel, gc).await;
        #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
        let gc = replacement.as_ref().unwrap_or(gc);
        let result = match &gc.value {
            #[cfg(feature = "with-motion")]
            GCodeValue::G0(_) | GCodeValue::G1(_) => {
                self.require_motion_ready(channel).await?;
                Ok(self
                    .motion_planner
                    .plan(channel, &gc, _blocking, &self.event_bus)
                    .await?)
            }
            #[cfg(all(feature = "with-arcs", feature = "with-motion"))]
            GCodeValue::G2(_) | GCodeValue::G3(_) => {
                self.require_motion_ready(channel).await?;
                Ok(self
                    .motion_planner
                    .plan(channel, &gc, _blocking, &self.event_bus)
                    .await?)
            }
            #[cfg(all(feature = "with-beziers", feature = "with-motion"))]
            GCodeValue::G5(_) => {
                self.require_motion_ready(channel).await?;
                Ok(self
                    .motion_planner
                    .plan(channel, &gc, _blocking, &self.event_bus)
                    .await?)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::G4(_) => Ok(self
                .motion_planner
                .plan(channel, &gc, _blocking, &self.event_bus)
                .await?),

            #[cfg(feature = "with-firmware-retraction")]
            GCodeValue::G10 | GCodeValue::G11 => {
                self.require_motion_ready(channel).await?;
                Ok(self
                    .motion_planner
                    .plan(channel, &gc, _blocking, &self.event_bus)
                    .await?)
            }
            // Without the firmware retraction (or an extruder): accepted, nothing to do
            #[cfg(all(feature = "with-motion", not(feature = "with-firmware-retraction")))]
            GCodeValue::G10 | GCodeValue::G11 => Ok(CodeExecutionSuccess::OK),
            // The plane of the arcs (modal): read when an arc is planned. The arcs and moves already
            // queued keep theirs
            #[cfg(feature = "with-motion")]
            GCodeValue::G17 => {
                self.motion_planner.motion_status().set_plane(hwa::controllers::Plane::XY);
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(all(feature = "with-motion", feature = "with-z-axis"))]
            GCodeValue::G18 | GCodeValue::G19 => {
                let plane = match gc.value {
                    GCodeValue::G18 => hwa::controllers::Plane::ZX,
                    _ => hwa::controllers::Plane::YZ,
                };
                self.motion_planner.motion_status().set_plane(plane);
                Ok(CodeExecutionSuccess::OK)
            }
            // The ZX and YZ planes need a Z axis
            #[cfg(all(feature = "with-motion", not(feature = "with-z-axis")))]
            GCodeValue::G18 | GCodeValue::G19 => {
                hwa::error!("[GCodeProcessor] G18/G19: the plane needs a Z axis");
                Err(CodeExecutionFailure::ERR)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::G21 => Ok(CodeExecutionSuccess::OK),
            #[cfg(all(feature = "with-motion", not(feature = "with-mesh-leveling")))]
            GCodeValue::G29 => Ok(CodeExecutionSuccess::OK),
            // The probing runs in the frame of the nozzle, the origin of the probe offset (as
            // Marlin probes with T0): a laser/spindle selected gets its frame back after it
            #[cfg(feature = "with-mesh-leveling")]
            GCodeValue::G29 => {
                #[cfg(laser_spindle_tool)]
                self.set_tool_frame(gc.order_num, false).await;
                let result = self.probe_mesh(channel, gc.order_num, gc.line_tag).await;
                #[cfg(laser_spindle_tool)]
                self.set_tool_frame(gc.order_num, laser_spindle_selected()).await;
                result
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::G29_1 => Ok(CodeExecutionSuccess::OK),
            #[cfg(feature = "with-motion")]
            GCodeValue::G29_2 => Ok(CodeExecutionSuccess::OK),
            GCodeValue::G80 => Ok(CodeExecutionSuccess::OK),
            #[cfg(feature = "with-motion")]
            GCodeValue::G90 => {
                self.motion_planner
                    .motion_status()
                    .set_absolute_positioning(true);
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::G91 => {
                self.motion_planner
                    .motion_status()
                    .set_absolute_positioning(false);
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            // The planner's answer is returned as is: when the position change fills the queue,
            // it is DEFERRED (answered by the defer task once a slot is freed). Answering OK here
            // as well gave the host two `ok` for one command
            GCodeValue::G92(_pos) => Ok(self
                .motion_planner
                .plan(channel, &gc, _blocking, &self.event_bus)
                .await?),
            #[cfg(feature = "with-motion")]
            GCodeValue::G94 => Ok(CodeExecutionSuccess::OK),
            // Laser/spindle and coolant: queued with the motion
            GCodeValue::M3(p) => {
                let power = Self::power_percent(p.s);
                self.queue_tool_actions(channel, gc.order_num, hwa::controllers::ToolActions {
                    cutter: Some(hwa::controllers::CutterState::Clockwise(power)),
                    ..hwa::controllers::ToolActions::NONE
                })
                .await
            }
            GCodeValue::M4(p) => {
                let power = Self::power_percent(p.s);
                self.queue_tool_actions(channel, gc.order_num, hwa::controllers::ToolActions {
                    cutter: Some(hwa::controllers::CutterState::CounterClockwise(power)),
                    ..hwa::controllers::ToolActions::NONE
                })
                .await
            }
            GCodeValue::M5 => {
                self.queue_tool_actions(channel, gc.order_num, hwa::controllers::ToolActions {
                    cutter: Some(hwa::controllers::CutterState::Off),
                    ..hwa::controllers::ToolActions::NONE
                })
                .await
            }
            GCodeValue::M7 => {
                self.queue_tool_actions(channel, gc.order_num, hwa::controllers::ToolActions {
                    coolant_mist: Some(hwa::controllers::Switch::On),
                    ..hwa::controllers::ToolActions::NONE
                })
                .await
            }
            GCodeValue::M8 => {
                self.queue_tool_actions(channel, gc.order_num, hwa::controllers::ToolActions {
                    coolant_flood: Some(hwa::controllers::Switch::On),
                    ..hwa::controllers::ToolActions::NONE
                })
                .await
            }
            GCodeValue::M9 => {
                self.queue_tool_actions(channel, gc.order_num, hwa::controllers::ToolActions {
                    coolant_mist: Some(hwa::controllers::Switch::Off),
                    coolant_flood: Some(hwa::controllers::Switch::Off),
                    ..hwa::controllers::ToolActions::NONE
                })
                .await
            }
            GCodeValue::M73(_p) => {
                #[cfg(feature = "with-print-job")]
                {
                    let percent = _p.p.map(|v| v.int().clamp(0, 100) as u8);
                    let remaining = _p.r.map(|v| v.int().clamp(0, i64::from(u32::MAX - 1)) as u32);
                    if percent.is_none() && remaining.is_none() {
                        self.write_progress(channel).await;
                    } else {
                        hwa::controllers::JOB_PROGRESS.set_slicer_progress(percent, remaining);
                    }
                }
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M82 => {
                self.motion_planner
                    .motion_status()
                    .set_relative_extrusion(false);
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M83 => {
                self.motion_planner
                    .motion_status()
                    .set_relative_extrusion(true);
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M105 => {
                // Hosts poll M105 every few seconds, also while moving or homing. The report is
                // built in a stack buffer with integer arithmetic (no heap, no float formatting
                // machinery), which matters on FPU-less cores (e.g. the Cortex-M0+ of the SKR)
                let mut report = LineBuf::<M105_CAPACITY>::new();
                report.push_str("ok");
                self.push_temperatures(&mut report).await;
                report.push_str("\n");
                let _ = self.write(channel, report.as_str()).await;
                Ok(CodeExecutionSuccess::CONSUMED)
            }
            // Available with any fan. The layer fan (P0) of a machine without it is ignored (sliced
            // files always set it: the job must go on), an unknown index is rejected. Queued with
            // the motion (see `queue_tool_actions`)
            #[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))]
            GCodeValue::M106(_fan) => {
                // No power required (as Marlin): only the duty is set, the fan spins once the ATX
                // power is on
                match Self::fan_actions(_fan) {
                    Some(actions) => self.queue_tool_actions(channel, gc.order_num, actions).await,
                    None => {
                        self.write(channel, "echo: M106: unknown fan index\n").await;
                        Err(CodeExecutionFailure::ERR)
                    }
                }
            }
            #[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))]
            GCodeValue::M107 => {
                // No layer fan: nothing to turn off (sliced files always send it)
                #[cfg(not(feature = "with-fan-layer"))]
                hwa::debug!("M107: no layer fan (ignored)");
                self.queue_tool_actions(channel, gc.order_num, hwa::controllers::ToolActions {
                    #[cfg(feature = "with-fan-layer")]
                    fan_layer: Some(0),
                    ..hwa::controllers::ToolActions::NONE
                })
                .await
            }
            GCodeValue::M110(_n) => Ok(CodeExecutionSuccess::OK),
            GCodeValue::M117(_msg) => {
                // An empty M117 only clears the status: nothing to show (an empty `echo:` line is
                // popped up as a blank message by the displays)
                if let Some(msg) = _msg.as_ref().map(|m| m.trim()).filter(|m| !m.is_empty()) {
                    self.display_message(&[msg]).await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M118(_msg) => {
                if let Some(msg) = _msg {
                    let _ = self.write(Contract::HOST_CHANNEL, "echo: ").await;
                    let _ = self.write(Contract::HOST_CHANNEL, msg.as_str()).await;
                    let _ = self.write(Contract::HOST_CHANNEL, "\n").await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M400 => Ok(self
                .motion_planner
                .plan(channel, &gc, _blocking, &self.event_bus)
                .await?),
            #[cfg(feature = "with-e-axis")]
            GCodeValue::T(tool) => self.select_extruder(channel, gc.order_num, *tool).await,
            // The rest: out of this future (see `execute_heaters`)
            _ => self.execute_heaters(channel, gc, _blocking).await,
        };
        result
    }

    /// M104/M140 (`wait` false: sets the target) and M109/M190 (`wait` true: `R` waits for heating
    /// and cooling, `S` only for heating, none for the current target). One code for both heaters:
    /// compiled once when they are of the same type (most boards)
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    #[allow(clippy::too_many_arguments)]
    #[inline(never)]
    async fn set_heater_target<HA, HP>(
        &self,
        heater: &hwa::StaticAsyncController<
            hwa::AsyncStandardStrategy<hwa::types::ControllerMutexType, hwa::controllers::HeaterController<HA, HP>>,
        >,
        channel: CommChannel,
        action: DeferAction,
        reached: EventFlags,
        s: Option<math::Real>,
        r: Option<math::Real>,
        order_num: u32,
        wait: bool,
    ) -> CodeExecutionResult
    where
        HA: hwa::AsyncMutexStrategy + 'static,
        HA::Resource: hwa::traits::UnifiedAdc16 + 'static,
        HP: hwa::SyncMutexStrategy + 'static,
        HP::Resource: hwa::traits::Pwm + 'static,
        <HP::Resource as hwa::traits::Pwm>::Channel: Copy,
        <HP::Resource as hwa::traits::Pwm>::Duty:
            core::fmt::Debug + Copy + Ord + Into<u32> + From<u16> + TryFrom<u32>,
    {
        #[cfg(feature = "with-ps-on")]
        if !self.event_bus.get_status().await.contains(EventFlags::ATX_ON) {
            return Err(CodeExecutionFailure::PowerRequired);
        }
        let mut h = heater.lock().await;
        let max = h.max_target_temp();
        let result = match (wait, s, r) {
            // M104/M140: the target (0 when not given), nobody waits for it
            (false, s, _) => h
                .set_target_temp(CommChannel::Internal, action, s.map_or(0.0, |v| v.to_f64() as f32), order_num, false)
                .await
                .map(|_| false),
            // M109/M190 R: wait for heating and cooling
            (true, _, Some(r)) => h.set_target_temp(channel, action, r.to_f64() as f32, order_num, true).await,
            // M109/M190 S: wait only when heating
            (true, Some(v), None) => h.set_target_temp(channel, action, v.to_f64() as f32, order_num, false).await,
            // M109/M190: wait for the current target
            (true, None, None) => Ok(h.ping_subscribe(channel, action, order_num).await),
        };
        drop(h);
        match result {
            Ok(true) => Ok(CodeExecutionSuccess::DEFERRED(EventStatus::containing(reached))),
            Ok(false) => Ok(CodeExecutionSuccess::OK),
            Err(e) => Err(self.report_heater_error(channel, e, max).await),
        }
    }

    /// The response of `M303` once its autotune started (`result`): deferred (the `ok` comes at
    /// its end) or at once, or its failure, reported as Marlin does
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    async fn autotune_started(
        &self,
        channel: CommChannel,
        deferred: bool,
        result: Result<(), (hwa::controllers::HeaterError, f32)>,
    ) -> CodeExecutionResult {
        match result {
            Ok(()) if deferred => Ok(CodeExecutionSuccess::DEFERRED(EventStatus::containing(EventFlags::empty()))),
            Ok(()) => Ok(CodeExecutionSuccess::OK),
            Err((hwa::controllers::HeaterError::TargetTooHigh, _)) => {
                self.write(channel, "PID Autotune failed! Temperature too high\n").await;
                Err(CodeExecutionFailure::ERR)
            }
            Err((e, max)) => Err(self.report_heater_error(channel, e, max).await),
        }
    }

    /// M303: starts the autotune of a heater and, unless deferred, waits (a print job) for its end.
    /// The error comes with the maximum target of the heater
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    #[inline(never)]
    async fn run_autotune<HA, HP>(
        &self,
        heater: &hwa::StaticAsyncController<
            hwa::AsyncStandardStrategy<hwa::types::ControllerMutexType, hwa::controllers::HeaterController<HA, HP>>,
        >,
        channel: CommChannel,
        request: hwa::controllers::AutotuneRequest,
    ) -> Result<(), (hwa::controllers::HeaterError, f32)>
    where
        HA: hwa::AsyncMutexStrategy + 'static,
        HA::Resource: hwa::traits::UnifiedAdc16 + 'static,
        HP: hwa::SyncMutexStrategy + 'static,
        HP::Resource: hwa::traits::Pwm + 'static,
        <HP::Resource as hwa::traits::Pwm>::Channel: Copy,
        <HP::Resource as hwa::traits::Pwm>::Duty:
            core::fmt::Debug + Copy + Ord + Into<u32> + From<u16> + TryFrom<u32>,
    {
        let mut h = heater.lock().await;
        let max = h.max_target_temp();
        let started = h.start_autotune(request).await.map_err(|e| (e, max));
        drop(h);
        if started.is_ok() {
            self.write(channel, "PID Autotune start\n").await;
            if !request.deferred {
                while heater.lock().await.is_autotuning() {
                    embassy_time::Timer::after_millis(500).await;
                }
            }
        }
        started
    }

    /// M802 of a heater: `echo:M802 T R:98765.43 C:24.90 R25:100000.00 beta:3950.00
    /// pullup:4700.00 adc:3923 vadc:3161 vref:3300`, what the ADC measures and the model that turns
    /// it into a temperature: the resistance (ratiometric), the 12-bit sample, its voltage and the
    /// reference of the ADC (the full scale) in millivolts: `vref` when the board measured it
    /// (its internal reference, at boot), `vnom` when it is the nominal one
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    #[inline(never)]
    async fn report_thermistor<HA, HP>(
        &self,
        heater: &hwa::StaticAsyncController<
            hwa::AsyncStandardStrategy<hwa::types::ControllerMutexType, hwa::controllers::HeaterController<HA, HP>>,
        >,
        channel: CommChannel,
        name: &str,
    ) where
        HA: hwa::AsyncMutexStrategy + 'static,
        HA::Resource: hwa::traits::UnifiedAdc16 + 'static,
        HP: hwa::SyncMutexStrategy + 'static,
        HP::Resource: hwa::traits::Pwm + 'static,
        <HP::Resource as hwa::traits::Pwm>::Channel: Copy,
        <HP::Resource as hwa::traits::Pwm>::Duty:
            core::fmt::Debug + Copy + Ord + Into<u32> + From<u16> + TryFrom<u32>,
    {
        let mut h = heater.lock().await;
        let (r25, beta, pull_up) = h.thermistor_model();
        let line = Self::thermistor_line(
            name,
            [h.get_current_resistance(), h.get_current_temp(), r25, beta, pull_up],
            h.adc_reading(),
        );
        drop(h);
        self.write(channel, line.as_str()).await;
    }

    /// The `M802` line of a heater (see [Self::report_thermistor]): the resistance, the temperature
    /// and the model (`R`, `C`, `R25`, `beta`, `pullup`), then what the ADC measured (see
    /// [hwa::controllers::HeaterController::adc_reading]). Not generic: one copy for every heater
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    #[inline(never)]
    fn thermistor_line(name: &str, model: [f32; 5], adc: (u16, f32, f32, bool)) -> LineBuf<M802_CAPACITY> {
        let mut line = LineBuf::<M802_CAPACITY>::new();
        line.push_str("echo:M802 ");
        line.push_str(name);
        for (key, value) in [" R:", " C:", " R25:", " beta:", " pullup:"].into_iter().zip(model) {
            line.push_str(key);
            if value.is_finite() {
                line.push_fixed2(value);
            } else {
                line.push_str("nan");
            }
        }
        let (sample, millivolts, reference, measured) = adc;
        let reference_key = if measured { " vref:" } else { " vnom:" };
        for (key, value) in [(" adc:", f32::from(sample)), (" vadc:", millivolts), (reference_key, reference)] {
            line.push_str(key);
            line.push_u32((value + 0.5) as u32);
        }
        line.push_str("\n");
        line
    }

    /// The heater commands of [Self::execute_here], split from its future: a smaller async state
    /// machine is noticeably smaller code (the Thumb-1 loads and stores reach only small offsets)
    #[inline(never)]
    async fn execute_heaters(&self, channel: CommChannel, gc: &GCodeCmd, _blocking: bool) -> CodeExecutionResult {
        match &gc.value {
            // Set the hot-end temperature: an immediate command
            #[cfg(feature = "with-hot-end")]
            GCodeValue::M104(s) => {
                // `T`: the hot-end of that extruder (with more than one)
                #[cfg(multi_extruder)]
                {
                    let index = self.extruder_word(channel, s.t, active_extruder()).await?;
                    if let Some(h) = self.extra_hot_end(index) {
                        let (action, reached) = (DeferAction::ExtraHotEndTemperature(index as u8), EventFlags::hot_end_temp_ok(index));
                        return self.set_heater_target(h, channel, action, reached, s.s, None, gc.order_num, false).await;
                    }
                }
                self.set_heater_target(&self.hot_end, channel, DeferAction::HotEndTemperature, EventFlags::HOT_END_TEMP_OK, s.s, None, gc.order_num, false)
                    .await
            }
            // Wait for the hot-end temperature: mostly deferred
            #[cfg(feature = "with-hot-end")]
            GCodeValue::M109(s) => {
                #[cfg(multi_extruder)]
                {
                    let index = self.extruder_word(channel, s.t, active_extruder()).await?;
                    if let Some(h) = self.extra_hot_end(index) {
                        let (action, reached) = (DeferAction::ExtraHotEndTemperature(index as u8), EventFlags::hot_end_temp_ok(index));
                        return self.set_heater_target(h, channel, action, reached, s.s, s.r, gc.order_num, true).await;
                    }
                }
                self.set_heater_target(&self.hot_end, channel, DeferAction::HotEndTemperature, EventFlags::HOT_END_TEMP_OK, s.s, s.r, gc.order_num, true)
                    .await
            }
            // Set the hot-bed temperature: an immediate command
            #[cfg(feature = "with-hot-bed")]
            GCodeValue::M140(s) => {
                self.set_heater_target(&self.hot_bed, channel, DeferAction::HotBedTemperature, EventFlags::HOT_BED_TEMP_OK, s.s, None, gc.order_num, false)
                    .await
            }
            // Wait for the hot-bed temperature: normally deferred
            #[cfg(feature = "with-hot-bed")]
            GCodeValue::M190(s) => {
                self.set_heater_target(&self.hot_bed, channel, DeferAction::HotBedTemperature, EventFlags::HOT_BED_TEMP_OK, s.s, s.r, gc.order_num, true)
                    .await
            }
            // Set the chamber temperature: an immediate command
            #[cfg(feature = "with-chamber")]
            GCodeValue::M141(s) => {
                self.set_heater_target(&self.chamber, channel, DeferAction::ChamberTemperature, EventFlags::CHAMBER_TEMP_OK, s.s, None, gc.order_num, false)
                    .await
            }
            // Wait for the chamber temperature: normally deferred
            #[cfg(feature = "with-chamber")]
            GCodeValue::M191(s) => {
                self.set_heater_target(&self.chamber, channel, DeferAction::ChamberTemperature, EventFlags::CHAMBER_TEMP_OK, s.s, s.r, gc.order_num, true)
                    .await
            }
            #[cfg(feature = "with-chamber")]
            GCodeValue::M309(pid) => {
                let f = |v: Option<math::Real>| v.map(|x| x.to_f64() as f32);
                self.chamber.lock().await.set_pid(f(pid.p), f(pid.i), f(pid.d));
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-hot-end")]
            GCodeValue::M301(pid) => {
                let f = |v: Option<math::Real>| v.map(|x| x.to_f64() as f32);
                // `E`: the hot-end of that extruder (with more than one; the first without it)
                #[cfg(multi_extruder)]
                if let Some(h) = self.extra_hot_end(self.extruder_word(channel, pid.e, 0).await?) {
                    h.lock().await.set_pid(f(pid.p), f(pid.i), f(pid.d));
                    return Ok(CodeExecutionSuccess::OK);
                }
                self.hot_end.lock().await.set_pid(f(pid.p), f(pid.i), f(pid.d));
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-hot-bed")]
            GCodeValue::M304(pid) => {
                let f = |v: Option<math::Real>| v.map(|x| x.to_f64() as f32);
                self.hot_bed.lock().await.set_pid(f(pid.p), f(pid.i), f(pid.d));
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
            GCodeValue::M302(p) => {
                match (p.s, p.p) {
                    (None, None) => {
                        let msg = match self.cold_extrusion_min_temp() {
                            Some(t) => LineBuf::<128>::from_fmt(format_args!(
                                "echo: Cold extrudes are disabled (min temp {:?}C)\n",
                                math::Real::from_f32(t)
                            )),
                            None => LineBuf::<128>::from_fmt(format_args!("echo: Cold extrudes are enabled\n")),
                        };
                        self.write(channel, msg.as_str()).await;
                    }
                    (s, p) => {
                        if let Some(s) = s {
                            COLD_EXTRUSION_MIN_TEMP.store(
                                (s.to_f64() as f32).max(0.0).to_bits(),
                                core::sync::atomic::Ordering::Relaxed,
                            );
                        }
                        if let Some(p) = p {
                            COLD_EXTRUSION_ALLOWED
                                .store(!p.is_zero(), core::sync::atomic::Ordering::Relaxed);
                        }
                    }
                }
                Ok(CodeExecutionSuccess::OK)
            }
            // PID autotune (see `heater_controller::autotune`), reported as Marlin does. It runs in
            // the temperature control loop: a host gets the response (`ok`) once it ends, and can
            // go on polling the temperatures meanwhile. A print job waits for it
            #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
            GCodeValue::M303(p) => {
                self.require_power().await?;
                let heater = p.e.and_then(|v| v.to_i32()).unwrap_or(0);
                let mut request = hwa::controllers::AutotuneRequest {
                    target: 0.0,
                    cycles: p.c.and_then(|v| v.to_i32()).unwrap_or(5).clamp(3, 20) as u8,
                    rule: hwa::controllers::TuningRule::ClassicPid,
                    apply: p.u.is_some_and(|u| !u.is_zero()),
                    channel,
                    order_num: gc.order_num,
                    deferred: !_blocking && !matches!(channel, CommChannel::Internal | CommChannel::Sink),
                };
                let target = |default: f32| p.s.map_or(default, |v| v.to_f64() as f32);
                // The hot-ends of the other extruders (`E1`... with more than one), as the first
                #[cfg(all(feature = "with-hot-end", multi_extruder))]
                if let Some(h) = usize::try_from(heater).ok().and_then(|i| self.extra_hot_end(i)) {
                    request.target = target(150.0);
                    let result = self.run_autotune(h, channel, request).await;
                    return self.autotune_started(channel, request.deferred, result).await;
                }
                let result = match heater {
                    // The chamber, as Marlin (`H_CHAMBER`): slow, no overshoot
                    #[cfg(feature = "with-chamber")]
                    -2 => {
                        request.target = target(50.0);
                        request.rule = hwa::controllers::TuningRule::NoOvershoot;
                        self.run_autotune(&self.chamber, channel, request).await
                    }
                    #[cfg(feature = "with-hot-bed")]
                    -1 => {
                        request.target = target(70.0);
                        request.rule = hwa::controllers::TuningRule::NoOvershoot;
                        self.run_autotune(&self.hot_bed, channel, request).await
                    }
                    #[cfg(feature = "with-hot-end")]
                    0 => {
                        request.target = target(150.0);
                        self.run_autotune(&self.hot_end, channel, request).await
                    }

                    _ => {
                        self.write(channel, "PID Autotune failed! Bad heater id\n").await;
                        return Err(CodeExecutionFailure::ERR);
                    }
                };
                self.autotune_started(channel, request.deferred, result).await
            }
            #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
            GCodeValue::M802 => {
                #[cfg(feature = "with-hot-end")]
                self.report_thermistor(&self.hot_end, channel, "T").await;
                #[cfg(feature = "with-hot-bed")]
                self.report_thermistor(&self.hot_bed, channel, "B").await;
                #[cfg(feature = "with-chamber")]
                self.report_thermistor(&self.chamber, channel, "C").await;
                Ok(CodeExecutionSuccess::OK)
            }
            _ => self.execute_machine(channel, gc, _blocking).await,
        }
    }

    /// The commands of [Self::execute_here] that drive the machine: power, probe, homing, stops
    /// (see [Self::execute_heaters])
    #[inline(never)]
    async fn execute_machine(&self, channel: CommChannel, gc: &GCodeCmd, _blocking: bool) -> CodeExecutionResult {
        match &gc.value {
            // The homing: only with `with-homing` (otherwise not implemented: the board does not take
            // the end-stops)
            #[cfg(all(feature = "with-motion", feature = "with-homing"))]
            GCodeValue::G28(_) => match self.event_bus.has_flags(EventFlags::HOMING).await {
                true => Err(CodeExecutionFailure::BUSY),
                false => {
                    self.require_motion_ready(channel).await?;
                    hwa::debug!("Planing homing");
                    let result = self
                        .motion_planner
                        .plan(channel, &gc, _blocking, &self.event_bus)
                        .await;
                    hwa::debug!("Homing planned");
                    // Z is homed at the safe homing point: X and Y must be known (Marlin's message)
                    if let Err(CodeExecutionFailure::HomingRequired) = result {
                        self.write(channel, "echo:Home XY first\n").await;
                    }
                    result
                }
            },
            #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
            GCodeValue::G30(_xy) => {
                #[cfg(feature = "with-x-axis")]
                let x = _xy.x;
                #[cfg(not(feature = "with-x-axis"))]
                let x = None;
                #[cfg(feature = "with-y-axis")]
                let y = _xy.y;
                #[cfg(not(feature = "with-y-axis"))]
                let y = None;
                // In the frame of the nozzle, as G29
                #[cfg(laser_spindle_tool)]
                self.set_tool_frame(gc.order_num, false).await;
                let result = self.probe_single(channel, gc.order_num, gc.line_tag, x, y).await;
                #[cfg(laser_spindle_tool)]
                self.set_tool_frame(gc.order_num, laser_spindle_selected()).await;
                result
            }
            #[cfg(feature = "with-probe")]
            GCodeValue::G31 => {
                if self.event_bus.has_flags(EventFlags::HOMING).await {
                    Err(CodeExecutionFailure::BUSY)
                } else {
                    #[cfg(feature = "with-motion")]
                    self.require_motion_ready(channel).await?;
                    self.probe
                        .lock()
                        .await
                        .probe_pin_up(hwa::controllers::PROBE_SETTLE_US)
                        .await;
                    Ok(CodeExecutionSuccess::OK)
                }
            }
            #[cfg(feature = "with-probe")]
            GCodeValue::G32 => {
                if self.event_bus.has_flags(EventFlags::HOMING).await {
                    Err(CodeExecutionFailure::BUSY)
                } else {
                    #[cfg(feature = "with-motion")]
                    self.require_motion_ready(channel).await?;
                    let mut md = self.probe.lock().await;
                    md.probe_deploy_latched(
                        hwa::controllers::PROBE_SETTLE_US,
                        hwa::controllers::PROBE_SW_MODE_SETTLE_US,
                    ).await;
                    Ok(CodeExecutionSuccess::OK)
                }
            }
            #[cfg(feature = "with-probe")]
            GCodeValue::M280(_sp) => {
                if _sp.p.and_then(|v| v.to_i32()).unwrap_or(0) != 0 {
                    self.write(channel, "echo: M280: unknown servo index\n").await;
                    return Err(CodeExecutionFailure::ERR);
                }
                match _sp.s.and_then(|v| v.to_i32()) {
                    Some(angle) if (0..=180).contains(&angle) => {
                        self.probe.lock().await.probe_set_angle(angle as u16, 0).await;
                        Ok(CodeExecutionSuccess::OK)
                    }
                    None => {
                        // No angle: report the PWM state (diagnostic)
                        let (duty, max) = self.probe.lock().await.probe_pwm_state();
                        // Pulse width assuming the nominal 50Hz (20ms) servo period
                        let msg = LineBuf::<128>::from_fmt(format_args!(
                            "echo: M280 P0 duty: {} max: {} pulse: {}us\n",
                            duty,
                            max,
                            // Formatted as u32 (at most 20000): no u64 formatting code just for it
                            (duty as u64 * 20_000 / max.max(1) as u64) as u32
                        ));
                        self.write(channel, msg.as_str()).await;
                        Ok(CodeExecutionSuccess::OK)
                    }
                    _ => {
                        self.write(channel, "echo: M280: S<angle> in [0, 180] required\n").await;
                        Err(CodeExecutionFailure::ERR)
                    }
                }
            }
            #[cfg(feature = "with-probe")]
            GCodeValue::M401 => {
                self.probe
                    .lock()
                    .await
                    .probe_deploy_latched(
                        hwa::controllers::PROBE_SETTLE_US,
                        hwa::controllers::PROBE_SW_MODE_SETTLE_US,
                    )
                    .await;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-probe")]
            GCodeValue::M402 => {
                self.probe
                    .lock()
                    .await
                    .probe_pin_up(hwa::controllers::PROBE_SETTLE_US)
                    .await;
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M37(t) => {
                let dry_run_set = !t.s.unwrap_or(math::ZERO).is_zero();
                let _ = self
                    .event_bus
                    .publish_event(if dry_run_set {
                        EventStatus::containing(EventFlags::DRY_RUN)
                    } else {
                        EventStatus::not_containing(EventFlags::DRY_RUN)
                    })
                    .await;
                if dry_run_set {
                    let _ = self.write(channel, "echo: DRY_RUN mode enabled\n").await;
                } else {
                    let _ = self.write(channel, "echo: DRY_RUN mode disabled\n").await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M79 => {
                let _ = self.write(channel, "echo: Software reset\n").await;
                self.flush(channel).await;
                hwa::Contract::sys_reset();
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-ps-on")]
            GCodeValue::M80 => {
                hwa::debug!("Received PowerOn");
                cfg_if::cfg_if! {
                    if #[cfg(feature = "with-ps-on")] {
                        self.ps_on.apply_mut(|pin| pin.set_high());
                        // The drivers reset while their motor supply (VM) ramps up: they are
                        // configured once it is stable (Marlin's PSU_POWERUP_DELAY)
                        embassy_time::Timer::after_millis(PSU_POWERUP_DELAY_MS).await;
                    }
                }
                // The drivers reset while their supply ramps up: the power is reported on with the
                // drivers to be (re)configured, which their task does (M80 again only retries the
                // configuration). The answer waits for it (bounded) to report the result: when a
                // driver can not be configured, M80 fails and the motion is rejected (TMC_OK is
                // missing) while the task keeps retrying
                #[cfg(feature = "with-trinamic")]
                crate::tasks::task_trinamic::request_configuration();
                #[cfg(feature = "with-trinamic")]
                self.event_bus
                    .publish_event(
                        EventStatus::containing(EventFlags::ATX_ON)
                            .and_not_containing(EventFlags::TMC_OK),
                    )
                    .await;
                #[cfg(not(feature = "with-trinamic"))]
                self.event_bus
                    .publish_event(EventStatus::containing(EventFlags::ATX_ON))
                    .await;
                // In alarm mode they are configured after M999 (the motion is rejected meanwhile)
                #[cfg(feature = "with-trinamic")]
                if !self.event_bus.has_flags(EventFlags::SYS_ALARM).await
                    && crate::helpers::wait_for_flags_timeout(
                        &self.event_bus,
                        EventFlags::TMC_OK,
                        embassy_time::Duration::from_millis(crate::helpers::MOTION_READY_TIMEOUT_MS),
                    )
                    .await
                    .is_err()
                {
                    self.write(channel, "Error:TMC drivers not configured\n").await;
                    return Err(CodeExecutionFailure::ERR);
                }
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-ps-on")]
            GCodeValue::M81 => {
                hwa::info!("Received PowerOff");
                cfg_if::cfg_if! {
                    if #[cfg(feature = "with-ps-on")] {
                        self.ps_on.apply_mut(
                            |pin| pin.set_low()
                        );
                    }
                }
                // The drivers lose their configuration without power
                self.event_bus
                    .publish_event(EventStatus::not_containing(
                        EventFlags::ATX_ON | Self::TMC_OK_IF_MANAGED,
                    ))
                    .await;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M84 => {
                // Wait for the queued moves before disabling the steppers (bounded, so that a
                // stalled motion, e.g. ATX power off, can not block the issuer forever)
                let _ = embassy_time::with_timeout(
                    embassy_time::Duration::from_secs(120),
                    self.wait_for_motion_idle(),
                )
                .await;
                // Not through the motion driver, which a TMC operation may hold for seconds
                self.motion_planner
                    .step_actuator()
                    .disable_steppers(hwa::CoordSel::all_axis());
                // The next move must enable its drivers again
                hwa::controllers::motion_control::STEP_DRIVER.reset();
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M410 => {
                self.quick_stop().await;
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M112 => {
                self.emergency_stop("Emergency stop (M112)").await;
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M999 => {
                #[cfg(feature = "with-hot-end")]
                self.hot_end.lock().await.clear_fault();
                #[cfg(all(feature = "with-hot-end", multi_extruder))]
                for h in self.extra_hot_ends.iter() {
                    h.lock().await.clear_fault();
                }
                #[cfg(feature = "with-hot-bed")]
                self.hot_bed.lock().await.clear_fault();
                #[cfg(feature = "with-chamber")]
                self.chamber.lock().await.clear_fault();
                self.event_bus
                    .publish_event(EventStatus::not_containing(EventFlags::SYS_ALARM))
                    .await;
                #[cfg(feature = "with-motion")]
                if !self
                    .motion_planner
                    .motion_status()
                    .get_last_planned_position()
                    .is_set
                {
                    self.write(channel, "echo: Resumed. Homing (G28) is required\n").await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            _ => self.execute_settings(channel, gc, _blocking).await,
        }
    }

    /// The settings commands of [Self::execute_here] (see [Self::execute_heaters])
    #[inline(never)]
    async fn execute_settings(&self, channel: CommChannel, gc: &GCodeCmd, _blocking: bool) -> CodeExecutionResult {
        match &gc.value {
            #[cfg(feature = "with-motion")]
            GCodeValue::M92(steps) => {
                let v: hwa::math::TVector<math::Real> = steps.into();
                self.motion_planner
                    .motion_config()
                    .update_steps_per_space_unit(&v);
                Ok(CodeExecutionSuccess::OK)
            }
            // Volumetric extrusion (Marlin semantics): `D` sets the filament diameter and enables
            // it (`D0` disables it), `S` enables or disables it, `L` limits the volumetric flow.
            // Without words, the settings are reported. Without `with-volumetric-extrusion` (Marlin's
            // `NO_VOLUMETRICS`) it is not supported
            #[cfg(all(feature = "with-motion", feature = "with-volumetric-extrusion"))]
            GCodeValue::M200(p) => {
                let cfg = self.motion_planner.motion_config();
                if p.d.is_none() && p.s.is_none() && p.l.is_none() {
                    self.write(channel, m503_section(false, "", format_args!("{}", M200Setting(cfg.get_volumetric()))).as_str())
                        .await;
                    return Ok(CodeExecutionSuccess::OK);
                }
                // A single extruder (E0): any other one is reported as invalid (as Marlin)
                let t = p.t.and_then(|t| t.to_i32()).unwrap_or(0);
                if t != 0 {
                    let mut msg = LineBuf::<{ 27 + I32_LEN + 1 }>::new();
                    msg.push_str("echo:M200 Invalid extruder ");
                    msg.push_i32(t);
                    msg.push_str("\n");
                    self.write(channel, msg.as_str()).await;
                    return Ok(CodeExecutionSuccess::OK);
                }
                let mut v = cfg.get_volumetric();
                let (mut enable, mut can_enable) = (v.enabled, true);
                if let Some(d) = p.d {
                    if d.is_defined_positive() {
                        v.diameter = d;
                        enable = true;
                    } else {
                        can_enable = false;
                    }
                }
                v.enabled = can_enable && p.s.map_or(enable, |s| !s.is_zero());
                if let Some(l) = p.l {
                    if hwa::controllers::VolumetricConfig::accepts_limit(l) {
                        v.limit = l;
                    } else {
                        self.write(channel, hwa::controllers::VolumetricConfig::LIMIT_REFUSAL).await;
                    }
                }
                cfg.set_volumetric(v);
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M201(accel) => {
                let v: hwa::math::TVector<math::Real> = accel.into();
                self.motion_planner
                    .motion_config()
                    .update_max_accel(&v.map_values(|_, x| x.is_defined_positive().then_some(x)));
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M203(speed) => {
                let v: hwa::math::TVector<math::Real> = speed.into();
                self.motion_planner
                    .motion_config()
                    .update_max_speed(&v.map_values(|_, x| x.is_defined_positive().then_some(x)));
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M204(accel) => {
                let positive = |v: Option<math::Real>| v.filter(|x| x.is_defined_positive());
                let cfg = self.motion_planner.motion_config();
                if let Some(s) = positive(accel.s) {
                    cfg.set_print_accel(Some(s));
                    cfg.set_travel_accel(Some(s));
                }
                if let Some(p) = positive(accel.p) {
                    cfg.set_print_accel(Some(p));
                }
                if let Some(t) = positive(accel.t) {
                    cfg.set_travel_accel(Some(t));
                }
                if let Some(r) = positive(accel.r) {
                    cfg.set_retract_accel(Some(r));
                }
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M205(_param) => {
                // X (or Y): the largest velocity change at a corner, as Marlin's classic jerk. Each
                // one only on a machine with that axis
                #[cfg(feature = "with-motion")]
                {
                    let dv: Option<math::Real> = None;
                    #[cfg(feature = "with-x-axis")]
                    let dv = dv.or(_param.x);
                    #[cfg(feature = "with-y-axis")]
                    let dv = dv.or(_param.y);
                    if let Some(dv) = dv.filter(|dv| !(*dv < math::ZERO)) {
                        self.motion_planner.motion_config().set_corner_speed_change(dv);
                    }
                }
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M206(offset) => {
                // As Marlin: the logical coordinates shift right away (the machine does not move),
                // and the next homings keep the offset
                let v: hwa::math::TVector<math::Real> = offset.into();
                let cfg = self.motion_planner.motion_config();
                let before = cfg.get_home_offset();
                cfg.update_home_offset(&v);
                let delta = cfg.get_home_offset() - before;
                self.shift_logical_position(gc.order_num, &delta).await;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-firmware-retraction")]
            GCodeValue::M207(p) => {
                let cfg = self.motion_planner.motion_config();
                let mut r = cfg.get_retraction();
                if let Some(s) = p.s {
                    r.length = s.abs();
                }
                if let Some(f) = p.f.filter(|f| f.is_defined_positive()) {
                    r.feed_rate = f / math::Real::from_lit(60, 0);
                }
                if let Some(z) = p.z {
                    r.z_hop = z.abs();
                }
                cfg.set_retraction(r);
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-firmware-retraction")]
            GCodeValue::M208(p) => {
                let cfg = self.motion_planner.motion_config();
                let mut r = cfg.get_retraction();
                if let Some(s) = p.s {
                    r.recover_extra = s;
                }
                if let Some(f) = p.f.filter(|f| f.is_defined_positive()) {
                    r.recover_feed_rate = f / math::Real::from_lit(60, 0);
                }
                cfg.set_retraction(r);
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-eeprom")]
            GCodeValue::M500 => match crate::processing::settings_store::store(self).await {
                Ok((size, crc)) => {
                    let msg = LineBuf::<128>::from_fmt(format_args!("echo:Settings Stored ({} bytes; crc {})\n", size, crc));
                    self.write(channel, msg.as_str()).await;
                    Ok(CodeExecutionSuccess::OK)
                }
                Err(e) => {
                    let msg = LineBuf::<128>::from_fmt(format_args!("echo:EEPROM error: {}\n", e.description()));
                    self.write(channel, msg.as_str()).await;
                    Err(CodeExecutionFailure::ERR)
                }
            },
            #[cfg(feature = "with-eeprom")]
            GCodeValue::M501 => match crate::processing::settings_store::retrieve(self).await {
                Ok((size, crc)) => {
                    let msg = LineBuf::<128>::from_fmt(format_args!(
                        "echo:Stored settings retrieved ({} bytes; crc {})\n",
                        size,
                        crc
                    ));
                    self.write(channel, msg.as_str()).await;
                    // A laser/spindle selected: the positions follow its offset retrieved
                    #[cfg(laser_spindle_tool)]
                    self.set_tool_frame(gc.order_num, laser_spindle_selected()).await;
                    Ok(CodeExecutionSuccess::OK)
                }
                Err(e) => {
                    let msg = LineBuf::<128>::from_fmt(format_args!("echo:EEPROM error: {}\n", e.description()));
                    self.write(channel, msg.as_str()).await;
                    Err(CodeExecutionFailure::ERR)
                }
            },
            GCodeValue::M502 => {
                // Restore the default settings
                #[cfg(feature = "with-motion")]
                self.motion_planner.motion_config().apply_defaults();
                // A laser/spindle selected: the positions follow its default offset
                #[cfg(laser_spindle_tool)]
                self.set_tool_frame(gc.order_num, laser_spindle_selected()).await;
                // No mesh (as Marlin's reset of the bed leveling): the motors stay, the logical Z
                // follows
                #[cfg(feature = "with-mesh-leveling")]
                self.change_mesh(gc.order_num, |m| m.reset()).await;
                #[cfg(feature = "with-hot-end")]
                self.hot_end.lock().await.reset_pid();
                #[cfg(all(feature = "with-hot-end", multi_extruder))]
                for h in self.extra_hot_ends.iter() {
                    h.lock().await.reset_pid();
                }
                #[cfg(feature = "with-hot-bed")]
                self.hot_bed.lock().await.reset_pid();
                #[cfg(feature = "with-chamber")]
                self.chamber.lock().await.reset_pid();
                #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
                {
                    COLD_EXTRUSION_MIN_TEMP.store(
                        <Contract as HwiContract>::EXTRUDE_MIN_TEMP.to_bits(),
                        core::sync::atomic::Ordering::Relaxed,
                    );
                    COLD_EXTRUSION_ALLOWED.store(false, core::sync::atomic::Ordering::Relaxed);
                }
                // The drivers are configured again (by their task) with the defaults. Waited for
                // (bounded) when they can be configured (powered, not in alarm mode)
                #[cfg(feature = "with-trinamic")]
                {
                    crate::tasks::task_trinamic::request_configuration();
                    self.event_bus
                        .publish_event(EventStatus::not_containing(EventFlags::TMC_OK))
                        .await;
                    if self.require_power().await.is_ok()
                        && !self.event_bus.has_flags(EventFlags::SYS_ALARM).await
                        && crate::helpers::wait_for_flags_timeout(
                            &self.event_bus,
                            EventFlags::TMC_OK,
                            embassy_time::Duration::from_millis(crate::helpers::MOTION_READY_TIMEOUT_MS),
                        )
                        .await
                        .is_err()
                    {
                        self.write(channel, "echo: M502 Trinamic init failed\n").await;
                    }
                }
                self.write(channel, "echo: Hardcoded Default Settings Loaded\n").await;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M862_1 => Ok(CodeExecutionSuccess::OK),
            #[cfg(feature = "with-motion")]
            GCodeValue::M862_3 => Ok(CodeExecutionSuccess::OK),
            #[cfg(all(feature = "with-motion", not(feature = "with-pressure-advance")))]
            GCodeValue::M900 | GCodeValue::M572 => Ok(CodeExecutionSuccess::OK),
            // Input shaping (Marlin's semantics): `F` sets the frequency (0 disables it, else 20 Hz
            // or above), `D` the damping ratio (0 to 0.5), `T` the type (0 ZV, 1 EI, 2 MZV, 3 ZVD),
            // of the axes given (`X`, `Y`; both without them). Without values, they are reported.
            // Applied from the next stop (see `motion::input_shaping`)
            #[cfg(all(feature = "with-motion", feature = "with-input-shaping"))]
            GCodeValue::M593(p) => {
                use crate::motion::{ShaperConfig, ShaperKind};
                let cfg = self.motion_planner.motion_config();
                let mut shapers = cfg.get_input_shaping();
                if p.d.is_none() && p.f.is_none() && p.t.is_none() {
                    for (k, axis) in ["X", "Y"].into_iter().enumerate() {
                        let section = m503_section(k == 0, "Input Shaping:", format_args!("{}", M593Setting(axis, shapers[k])));
                        self.write(channel, section.as_str()).await;
                    }
                    return Ok(CodeExecutionSuccess::OK);
                }
                let axes = match (p.x.is_some(), p.y.is_some()) {
                    (false, false) => [true, true],
                    (x, y) => [x, y],
                };
                let mut set = |apply: &dyn Fn(&mut ShaperConfig)| {
                    for (k, shaper) in shapers.iter_mut().enumerate() {
                        if axes[k] {
                            apply(shaper);
                        }
                    }
                };
                if let Some(d) = p.d {
                    match ShaperConfig::is_valid_damping(d) {
                        true => set(&|s| s.damping = d),
                        false => self.write(channel, "echo:?Zeta (D) value out of range (0-0.5)\n").await,
                    }
                }
                if let Some(f) = p.f {
                    match ShaperConfig::is_valid_frequency(f) {
                        true => set(&|s| s.frequency = f),
                        false => {
                            self.write(channel, "echo:?Frequency (F) must be greater than 20.00 or 0 to disable\n")
                                .await
                        }
                    }
                }
                if let Some(t) = p.t {
                    match t.to_i32().and_then(ShaperKind::from_index) {
                        Some(kind) => set(&|s| s.kind = kind),
                        None => self.write(channel, "echo:?Type (T) value out of range (0-3)\n").await,
                    }
                }
                cfg.set_input_shaping(shapers);
                Ok(CodeExecutionSuccess::OK)
            }
            // Bed leveling: `Z` the fade height (0: no fade), `S1`/`S0` applies the mesh or not (a
            // mesh is needed: G29), `V` reports the mesh. The state is reported always (Marlin)
            #[cfg(feature = "with-mesh-leveling")]
            GCodeValue::M420(p) => {
                let mut result = Ok(CodeExecutionSuccess::OK);
                if let Some(z) = p.z {
                    match z.is_positive() {
                        true => {
                            self.change_mesh(gc.order_num, |m| m.set_fade_height(Some(z))).await;
                        }
                        false => {
                            self.write(channel, "echo:?Z value out of range.\n").await;
                            result = Err(CodeExecutionFailure::ERR);
                        }
                    }
                }
                if let Some(s) = p.s {
                    let on = !s.is_zero();
                    if !self.change_mesh(gc.order_num, |m| m.set_enabled(on)).await {
                        self.write(channel, "echo:?Bed leveling needs a mesh: probe it (G29)\n").await;
                        result = Err(CodeExecutionFailure::ERR);
                    }
                }
                self.report_leveling(channel, p.v.is_some()).await;
                result
            }
            // Pressure advance (Marlin's linear advance): `K` sets the factor (seconds, 0 disables
            // it, 0 to 10 as Marlin). Without `K`, it is reported
            #[cfg(all(feature = "with-motion", feature = "with-pressure-advance"))]
            GCodeValue::M900(p) => {
                self.pressure_advance(channel, p.k, p.t, "echo:?K value out of range (0-10).\n", "echo:?T value out of range.\n")
                    .await
            }
            // Pressure advance as RepRapFirmware and Prusa: `S` is the same factor as `M900 K`, `D`
            // the extruder (0 only). Prusa's smoothing time (`W`) is not modelled: ignored
            #[cfg(all(feature = "with-motion", feature = "with-pressure-advance"))]
            GCodeValue::M572(p) => {
                self.pressure_advance(channel, p.s, p.d, "echo:?S value out of range (0-10).\n", "echo:?D value out of range.\n")
                    .await
            }
            #[cfg(all(feature = "with-motion", not(feature = "with-trinamic")))]
            GCodeValue::M907 => Ok(CodeExecutionSuccess::OK),
            // Run current of the Trinamic drivers (mA RMS, as Prusa's firmware; Marlin's M906): the
            // axes given (positive values; above the full scale of the driver, it saturates).
            // Applied right away, as Marlin and Prusa (the motion is not waited for), when the
            // drivers are configured; otherwise from their next configuration. Without values,
            // reported. In `M503`/`M500`, reset by `M502`
            #[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
            GCodeValue::M907(coord) => {
                let cfg = self.motion_planner.motion_config();
                let words: hwa::math::TVector<math::Real> = coord.into();
                let mut axes = hwa::CoordSel::empty();
                let mut currents = hwa::math::TVector::<u16>::new();
                words.foreach_values(|axis, ma| {
                    axes.set(axis, true);
                    if ma.is_defined_positive() {
                        currents.set_coord(axis, Some(ma.round().int().clamp(1, u16::MAX as i64) as u16));
                    }
                });
                if axes.is_empty() {
                    let msg = LineBuf::<M503_LINE_CAPACITY>::from_fmt(format_args!(
                        "echo:M907 {}\n",
                        CurrentWords(cfg.get_motor_current_ma())
                    ));
                    self.write(channel, msg.as_str()).await;
                    return Ok(CodeExecutionSuccess::OK);
                }
                cfg.update_motor_current_ma(&currents);
                if !self.apply_motor_currents(axes).await {
                    self.write(channel, "echo: M907 Trinamic current not applied\n").await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            _ => self.execute_reports(channel, gc, _blocking).await,
        }
    }

    /// The reporting commands of [Self::execute_here] (see [Self::execute_heaters])
    #[inline(never)]
    async fn execute_reports(&self, channel: CommChannel, gc: &GCodeCmd, _blocking: bool) -> CodeExecutionResult {
        match &gc.value {
            #[cfg(feature = "grbl-compat")]
            GCodeValue::GRBLCmd => {
                for piece in [
                    "[VER:1.1 ",
                    Contract::FIRMWARE_NAME,
                    " v",
                    Contract::FIRMWARE_VERSION,
                    ":]\n[MSG: Machine: ",
                    Contract::MACHINE_BOARD,
                    " ",
                    Contract::MACHINE_TYPE,
                    "]\n",
                ] {
                    self.write(channel, piece).await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::G => {
                for x in GCodeValue::VARIANTS.iter().filter(|x| x.starts_with("G")) {
                    self.write(channel, "echo: ").await;
                    self.write(channel, x).await;
                    self.write(channel, "\n").await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M => {
                for x in GCodeValue::VARIANTS.iter().filter(|x| x.starts_with("M")) {
                    self.write(channel, "echo: ").await;
                    self.write(channel, x).await;
                    self.write(channel, "\n").await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M100 => {
                let heap_current = hwa::Contract::heap_current_size();
                let stack_current = hwa::Contract::stack_reservation_current_size();
                use core::fmt::Write;
                // Heap-free: the report must work also with the heap exhausted
                let mut z1 = LineBuf::<96>::new();
                if Contract::MAX_HEAP_SIZE_BYTES > 0 {
                    let _ = write!(
                        z1,
                        "echo: {}/{} bytes ({:?}%) of heap usage\n",
                        heap_current,
                        Contract::MAX_HEAP_SIZE_BYTES,
                        math::Real::from_f32(
                            100.0f32 * heap_current as f32 / Contract::MAX_HEAP_SIZE_BYTES as f32
                        ),
                    );
                } else {
                    let _ = write!(z1, "echo: {} bytes of heap usage\n", heap_current);
                }
                self.write(channel, z1.as_str()).await;

                let mut z2 = LineBuf::<96>::new();
                let _ = write!(
                    z2,
                    "echo: {}/{} bytes ({:?}%) of expected stack reservation\n",
                    stack_current,
                    Contract::MAX_EXPECTED_STATIC_ALLOC_BYTES,
                    math::Real::from_f32(
                        100.0f32 * stack_current as f32
                            / Contract::MAX_EXPECTED_STATIC_ALLOC_BYTES as f32
                    ),
                );
                self.write(channel, z2.as_str()).await;

                let status = self.event_bus.get_status().await;
                let mut z3 = LineBuf::<192>::new();
                let _ = write!(z3, "echo: Status: {:?}", status);
                self.write(channel, z3.as_str()).await;
                self.write(channel, "\n").await;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M114 => {
                let _pos: hwa::controllers::Position = self
                    .motion_planner
                    .motion_status()
                    .get_last_planned_position();
                let _rpos: hwa::controllers::Position =
                    self.motion_planner.motion_status().get_current_position();
                hwa::debug!(
                    "M114: p_pos: [ {:?}], [{:?}] ] r_pos: [ {:?}], [{:?}] ]",
                    _pos.world_pos,
                    _pos.space_pos,
                    _rpos.world_pos,
                    _rpos.space_pos
                );
                let step_pos: hwa::math::TVector<i32> = (_rpos.world_pos
                    * self
                        .motion_planner
                        .motion_config()
                        .get_steps_per_space_unit_as_vector())
                .map_values(|_c, _v| Some(_v.to_i32().unwrap_or(0)));
                // Only the enabled axes, in Marlin order: the geometric ones (X, Y, Z, A, B, C,
                // I...W) and then E. Built in a stack buffer sized for the enabled axes (no heap)
                #[cfg(feature = "with-e-axis")]
                let logical_e = self.motion_planner.motion_status().get_logical_e();
                let axes = || {
                    let geometric = hwa::CoordSel::motion_relevant_axis().iter();
                    #[cfg(feature = "with-e-axis")]
                    return geometric.chain(core::iter::once(hwa::CoordSel::E));
                    #[cfg(not(feature = "with-e-axis"))]
                    geometric
                };
                let mut line = LineBuf::<M114_CAPACITY>::new();
                for (i, coord) in axes().enumerate() {
                    #[cfg(feature = "with-e-axis")]
                    let pos = if coord == hwa::CoordSel::E {
                        logical_e
                    } else {
                        _pos.world_pos.get_coord(coord).unwrap_or(math::ZERO)
                    };
                    #[cfg(not(feature = "with-e-axis"))]
                    let pos = _pos.world_pos.get_coord(coord).unwrap_or(math::ZERO);
                    if i > 0 {
                        line.push_str(" ");
                    }
                    line.push_str(coord.name());
                    line.push_str(":");
                    line.push_fixed2(pos.to_f64() as f32);
                }
                line.push_str(" Count:");
                for coord in axes() {
                    line.push_str(" ");
                    line.push_str(coord.name());
                    line.push_str(":");
                    line.push_i32(step_pos.get_coord(coord).unwrap_or(0));
                }
                line.push_str("\n");
                let _ = self.write(channel, line.as_str()).await;
                // Motor (space) coordinates: debug aid only (heap allocated, multi-line)
                #[cfg(feature = "debug-position")]
                {
                    let z2 = alloc::format!("echo: Space: {:#?}\n", _rpos.space_pos);
                    let _ = self.write(channel, z2.as_str()).await;
                }
                let _ = self.write(channel, "ok\n").await;
                Ok(CodeExecutionSuccess::CONSUMED)
            }
            #[cfg(feature = "marlin-compat")]
            GCodeValue::M115 => {
                // Marlin protocol format (no `echo:` prefix, no space after the colons), but the
                // firmware identifies itself: its own name and the version it was compiled from
                // Written in pieces: a formatted line (~300 bytes) does not fit in the heap of the
                // smaller boards (512 bytes on the SKR Mini E3), and the TFTs send M115 at boot
                for piece in [
                    "FIRMWARE_NAME:",
                    hwa::Contract::FIRMWARE_NAME,
                    " ",
                    FIRMWARE_VERSION,
                    " SOURCE_CODE_URL:",
                    hwa::Contract::FIRMWARE_URL,
                    " PROTOCOL_VERSION:1.0 MACHINE_TYPE:",
                    hwa::Contract::MACHINE_TYPE,
                    " EXTRUDER_COUNT:",
                    hwa::Contract::EXTRUDER_COUNT,
                    " UUID:",
                    hwa::Contract::MACHINE_UUID,
                    "\n",
                ] {
                    let _ = self.write(channel, piece).await;
                }
                // One line per capability, from the enabled features (no heap)
                for (name, enabled) in M115_CAPABILITIES {
                    let mut line = LineBuf::<M115_CAP_LINE_CAPACITY>::new();
                    line.push_str("Cap:");
                    line.push_str(name);
                    line.push_str(if *enabled { ":1\n" } else { ":0\n" });
                    let _ = self.write(channel, line.as_str()).await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(not(feature = "marlin-compat"))]
            GCodeValue::M115 => {
                let _ = self.write(channel, "echo: FIRMWARE_NAME: ").await;
                let _ = self.write(channel, hwa::Contract::FIRMWARE_NAME).await;
                let _ = self.write(channel, " FIRMWARE_VERSION: ").await;
                let _ = self.write(channel, FIRMWARE_VERSION).await;
                let _ = self.write(channel, " FIRMWARE_URL: ").await;
                let _ = self.write(channel, hwa::Contract::FIRMWARE_URL).await;
                let _ = self.write(channel, " MACHINE_TYPE: ").await;
                let _ = self.write(channel, hwa::Contract::MACHINE_TYPE).await;
                let _ = self.write(channel, " MACHINE_BOARD: ").await;
                let _ = self.write(channel, hwa::Contract::MACHINE_BOARD).await;
                let _ = self.write(channel, " MACHINE_PROCESSOR: ").await;
                let _ = self.write(channel, hwa::Contract::MACHINE_PROCESSOR).await;
                let _ = self.write(channel, " MACHINE_UUID: ").await;
                let _ = self.write(channel, hwa::Contract::MACHINE_UUID).await;
                let _ = self.write(channel, " EXTRUDER_COUNT: ").await;
                let _ = self.write(channel, hwa::Contract::EXTRUDER_COUNT).await;
                let _ = self.write(channel, "\n").await;
                Ok(CodeExecutionSuccess::OK)
            }
            // The end-stops: only when the board takes them (`with-endstops`)
            #[cfg(all(feature = "with-motion", feature = "with-endstops"))]
            GCodeValue::M119 => {
                // A disabled axis has no end-stop: reported as not triggered. Not through the
                // motion driver, which a TMC operation may hold for seconds
                let step_actuator = self.motion_planner.step_actuator();
                #[allow(unused_variables)]
                let triggered = |c: hwa::CoordSel| step_actuator.end_stop_triggered(c);
                #[cfg(feature = "with-x-axis")]
                let x_endstop = triggered(hwa::CoordSel::X);
                #[cfg(not(feature = "with-x-axis"))]
                let x_endstop = false;
                #[cfg(feature = "with-y-axis")]
                let y_endstop = triggered(hwa::CoordSel::Y);
                #[cfg(not(feature = "with-y-axis"))]
                let y_endstop = false;
                #[cfg(feature = "with-z-axis")]
                let z_endstop = triggered(hwa::CoordSel::Z);
                #[cfg(not(feature = "with-z-axis"))]
                let z_endstop = false;
                // Marlin format: hosts and displays (BTT TFT) parse it. Each end-stop named after
                // its side: `x_max`/`y_max` for the ones at the maximum (`X/Y_HOME_TO_MAX`)
                #[cfg(feature = "marlin-compat")]
                {
                    let state = |t: bool| if t { "TRIGGERED\n" } else { "open\n" };
                    #[allow(unused)]
                    let to_max = <hwa::Contract as hwa::HwiContract>::HOMING_TO_MAX;
                    let mut r = LineBuf::<M119_CAPACITY>::new();
                    r.push_str("Reporting endstop status\n");
                    #[cfg(feature = "with-x-axis")]
                    {
                        r.push_str(if to_max.contains(hwa::CoordSel::X) { "x_max: " } else { "x_min: " });
                        r.push_str(state(x_endstop));
                    }
                    #[cfg(feature = "with-y-axis")]
                    {
                        r.push_str(if to_max.contains(hwa::CoordSel::Y) { "y_max: " } else { "y_min: " });
                        r.push_str(state(y_endstop));
                    }
                    #[cfg(feature = "with-z-axis")]
                    { r.push_str("z_min: "); r.push_str(state(z_endstop)); }
                    let _ = self.write(channel, r.as_str()).await;
                    let _ = (x_endstop, y_endstop, z_endstop);
                }
                // Single write (no interleaving with other output) from a 17 bytes stack buffer
                #[cfg(not(feature = "marlin-compat"))]
                let mut line = *b"M119 X 0 Y 0 Z 0\n";
                #[cfg(not(feature = "marlin-compat"))]
                {
                    let bit = |t: bool| if t { b'1' } else { b'0' };
                    (line[7], line[11], line[15]) = (bit(x_endstop), bit(y_endstop), bit(z_endstop));
                    let _ = self
                        .write(channel, core::str::from_utf8(&line).unwrap_or(""))
                        .await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            // The micro-step counters of the Trinamic drivers once the motion is done (`?`: a
            // driver not answering). Through the motion driver, bounded: a homing or a
            // configuration of the drivers may hold it for seconds
            #[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
            GCodeValue::M122 => {
                if !hwa::controllers::TrinamicController::can_read() {
                    self.write(channel, "echo:M122 the drivers cannot be read\n").await;
                    return Ok(CodeExecutionSuccess::OK);
                }
                self.wait_for_motion_idle().await;
                let motion_driver = self.motion_planner.motion_driver();
                let timeout = embassy_time::Duration::from_secs(2);
                let mut line = LineBuf::<{ 16 + 6 * hwa::CoordSel::num_axis() }>::new();
                line.push_str("echo:M122 MSCNT");
                match embassy_time::with_timeout(timeout, motion_driver.lock()).await {
                    Ok(mut driver) => {
                        for &axis in hwa::controllers::TrinamicController::axes() {
                            let read = embassy_time::with_timeout(timeout, driver.trinamic_controller.read_mscnt(axis));
                            line.push_str(" ");
                            line.push_str(axis.name());
                            match read.await {
                                Ok(Ok(mscnt)) => line.push_u32(mscnt as u32),
                                _ => line.push_str("?"),
                            }
                        }
                    }
                    Err(_) => line.push_str(" busy"),
                }
                line.push_str("\n");
                self.write(channel, line.as_str()).await;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M851(offset) => {
                let v: hwa::math::TVector<math::Real> = offset.into();
                let cfg = self.motion_planner.motion_config();
                let mut given = false;
                v.foreach_values(|_, _| given = true);
                if !given {
                    // Marlin format: "echo:Probe Offset X0.00 Y0.00 Z-1.50"
                    let o = cfg.get_probe_offset();
                    let mut line = LineBuf::<96>::from("echo:Probe Offset");
                    o.selecting(hwa::CoordSel::motion_relevant_axis()).foreach_values(|c, v| {
                        line.push_str(" ");
                        line.push_str(c.name());
                        line.push_fixed2(v.to_f64() as f32);
                    });
                    line.push_str("\n");
                    self.write(channel, line.as_str()).await;
                } else {
                    // The positioning uses it from now on (G30, the next homing)
                    cfg.update_probe_offset(&v);
                    // The laser/spindle offset is from the probe: selected, its tip moves with it
                    #[cfg(all(laser_spindle_tool, feature = "with-probe"))]
                    if laser_spindle_selected() {
                        self.set_tool_frame(gc.order_num, true).await;
                    }
                }
                Ok(CodeExecutionSuccess::OK)
            }
            // The laser/spindle tool offset: its tip relative to the probe, or to the nozzle tip
            // without a probe (`T` its index, optional: the nozzles have none, the slicer's as for
            // several extruders)
            #[cfg(laser_spindle_tool)]
            GCodeValue::M218(p) => {
                if p.t.is_some_and(|t| t.to_i32() != Some(i32::from(LASER_SPINDLE_TOOL))) {
                    let msg = LineBuf::<80>::from_fmt(format_args!(
                        "echo:M218: only T{} (the laser/spindle) has an offset\n",
                        LASER_SPINDLE_TOOL
                    ));
                    self.write(channel, msg.as_str()).await;
                    return Err(CodeExecutionFailure::ERR);
                }
                let mut v: hwa::math::TVector<math::Real> = hwa::math::TVector::new();
                #[cfg(feature = "with-x-axis")]
                v.set_coord(hwa::CoordSel::X, p.x);
                #[cfg(feature = "with-y-axis")]
                v.set_coord(hwa::CoordSel::Y, p.y);
                #[cfg(feature = "with-z-axis")]
                v.set_coord(hwa::CoordSel::Z, p.z);
                let mut given = false;
                v.foreach_values(|_, _| given = true);
                let cfg = self.motion_planner.motion_config();
                if !given {
                    // As its line of M503
                    let o = cfg.get_laser_spindle_offset().selecting(hwa::CoordSel::motion_relevant_axis());
                    let msg = LineBuf::<96>::from_fmt(format_args!("echo:M218 T{} {}\n", LASER_SPINDLE_TOOL, AxisWords(&o)));
                    self.write(channel, msg.as_str()).await;
                } else {
                    cfg.update_laser_spindle_offset(&v);
                    // Selected: the G-code positions follow its tip right away
                    if laser_spindle_selected() {
                        self.set_tool_frame(gc.order_num, true).await;
                    }
                }
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M211(_s) => {
                // M211 S<0|1>: soft end-stops off/on (on by default: moves are clipped to the
                // travel of the axes, shifted by the M206 offsets). Reported in Marlin format (and
                // logical coordinates), so hosts/TFTs can parse it
                #[cfg(feature = "with-motion")]
                {
                    let status = self.motion_planner.motion_status();
                    if let Some(s) = _s.s.and_then(|v| v.to_i32()) {
                        status.set_soft_endstops(s != 0);
                    }
                    let (min, max) = self.motion_planner.motion_config().get_logical_travel();
                    // Written with push_fixed2: `{:.2}` would link core's float formatting (~10 KB)
                    let mut msg = LineBuf::<128>::new();
                    msg.push_str("echo:Soft endstops: ");
                    msg.push_str(if status.soft_endstops() { "On" } else { "Off" });
                    for (label, _v) in [("  Min:", &min), ("  Max:", &max)] {
                        msg.push_str(label);
                        // The axes of the machine (typed: a machine may have none of them)
                        let words: &[(&str, Option<math::Real>)] = &[
                            #[cfg(feature = "with-x-axis")]
                            (" X", _v.x),
                            #[cfg(feature = "with-y-axis")]
                            (" Y", _v.y),
                            #[cfg(feature = "with-z-axis")]
                            (" Z", _v.z),
                        ];
                        for &(name, c) in words {
                            msg.push_str(name);
                            msg.push_fixed2(c.unwrap_or(math::ZERO).to_f64() as f32);
                        }
                    }
                    msg.push_str("\n");
                    self.write(channel, msg.as_str()).await;
                }
                #[cfg(not(feature = "with-motion"))]
                self.write(channel, "echo:Soft endstops: Off\n").await;
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M220(_args) => {
                // Marlin semantics: no word reports `FR:<percentage>%`; otherwise, in this order,
                // `R` restores the backed up percentage, `B` backs up the one there was before,
                // and `S` sets a new one
                #[cfg(feature = "with-motion")]
                {
                    use core::sync::atomic::Ordering::Relaxed;
                    let cfg = self.motion_planner.motion_config();
                    if _args.s.is_none() && _args.b.is_none() && _args.r.is_none() {
                        let mut msg = LineBuf::<{ 3 + 3 + 2 }>::new();
                        msg.push_str("FR:");
                        msg.push_u32(u32::from(cfg.get_speed_rate()));
                        msg.push_str("%\n");
                        self.write(channel, msg.as_str()).await;
                    } else {
                        let current = cfg.get_speed_rate();
                        if _args.r.is_some() {
                            cfg.set_speed_rate(M220_BACKUP.load(Relaxed));
                        }
                        if _args.b.is_some() {
                            M220_BACKUP.store(current, Relaxed);
                        }
                        if let Some(v) = _args.s.and_then(|v| v.to_i32()) {
                            cfg.set_speed_rate(clamp_rate(v));
                        }
                    }
                }
                #[cfg(not(feature = "with-motion"))]
                let _ = _args;
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M221(_args) => {
                #[cfg(feature = "with-motion")]
                {
                    let cfg = self.motion_planner.motion_config();
                    // A single extruder (E0): any other one is reported as invalid (as Marlin)
                    match _args.t.and_then(|t| t.to_i32()).unwrap_or(0) {
                        0 => match _args.s.and_then(|v| v.to_i32()) {
                            Some(v) => cfg.set_flow_rate(clamp_rate(v)),
                            None => {
                                let mut msg = LineBuf::<{ 14 + 3 + 2 }>::new();
                                msg.push_str("echo:E0 Flow: ");
                                msg.push_u32(u32::from(cfg.get_flow_rate()));
                                msg.push_str("%\n");
                                self.write(channel, msg.as_str()).await;
                            }
                        },
                        t => {
                            let mut msg = LineBuf::<{ 27 + I32_LEN + 1 }>::new();
                            msg.push_str("echo:M221 Invalid extruder ");
                            msg.push_i32(t);
                            msg.push_str("\n");
                            self.write(channel, msg.as_str()).await;
                        }
                    }
                }
                #[cfg(not(feature = "with-motion"))]
                let _ = _args;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M801 => {
                #[cfg(not(feature = "mcu-bench"))]
                self.write(channel, "echo:M801: build with the mcu-bench feature\n").await;
                // The timing of this build first: what the window figures are measured against
                #[cfg(feature = "mcu-bench")]
                self.write_line(
                    channel,
                    LineBuf::<96>::from_fmt(format_args!(
                        "echo:M801 step clock: {} Hz\necho:M801 sampling: {} Hz\n",
                        Contract::STEP_PLANNER_CLOCK_FREQUENCY,
                        Contract::MOTION_PLANNER_MICRO_SEGMENT_FREQUENCY
                    )),
                )
                .await;
                #[cfg(feature = "mcu-bench")]
                for (name, value, unit) in crate::motion::mcu_bench::run().await.iter() {
                    if !name.is_empty() {
                        self.write_line(
                            channel,
                            LineBuf::<64>::from_fmt(format_args!("echo:M801 {}: {} {}\n", name, value, unit)),
                        )
                        .await;
                    }
                }
                // Then the step interrupt, which owns the ticker: with the motors parked
                #[cfg(feature = "mcu-bench")]
                self.report_step_interrupt(channel).await;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "with-motion")]
            GCodeValue::M800(_param) => {
                // The S-curve jerk (the queued moves keep theirs): J on every motion axis, then
                // the axis words on each one
                let axes: hwa::math::TVector<math::Real> = (&_param.axes).into();
                let set_jerk = _param.j.is_some() || !axes.is_nan_or_zero();
                if set_jerk {
                    let positive = |v: &hwa::math::TVector<math::Real>| {
                        v.map_values(|_, x| x.is_defined_positive().then_some(x))
                    };
                    let cfg = self.motion_planner.motion_config();
                    let mut jerk = cfg.get_max_jerk();
                    if let Some(j) = _param.j.filter(|j| j.is_defined_positive()) {
                        jerk.assign_if_set(
                            hwa::CoordSel::motion_relevant_axis(),
                            &jerk.map_values(|_, _| Some(j)),
                        );
                    }
                    jerk.assign_if_set(hwa::CoordSel::all_axis(), &positive(&axes));
                    cfg.set_max_jerk(jerk);
                }
                if _param.s.is_some_and(|s| s.is_zero()) {
                    #[cfg(feature = "motion-metrics")]
                    hwa::controllers::motion_control::motion_metrics::reset();
                    #[cfg(all(feature = "motion-metrics", feature = "step-engine-dma"))]
                    hwa::controllers::reset_engine_stats();
                } else if !set_jerk {
                    self.report_motion_metrics(channel).await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            GCodeValue::M503(_param) => {
                self.report_settings(channel, !_param.s.unwrap_or(hwa::math::ONE).is_zero()).await;
                Ok(CodeExecutionSuccess::OK)
            }
            _ => Err(CodeExecutionFailure::NotYetImplemented),
        }
    }
}

impl Drop for GCodeProcessor {
    fn drop(&mut self) {}
}

/// Fixed-capacity, stack-allocated line buffer for status reports (`M105`, `M114`): no heap.
///
/// It is alive across the write `.await`, so it is part of the command future state: each report
/// sizes it to the exact worst case of its enabled fields (see [M105_CAPACITY], [M114_CAPACITY]).
/// Pushes beyond the capacity are truncated, never panic.
#[derive(Clone)]
pub struct LineBuf<const N: usize> {
    buf: [u8; N],
    len: u16,
}

/// Values are clamped to +/-999999.99 (in hundredths), so a fixed point number takes at most
/// `FIXED2_LEN` chars. The clamp is integer: 99999999 is not representable as `f32`
const MAX_HUNDREDTHS: i32 = 99_999_999;
/// "-999999.99"
const FIXED2_LEN: usize = 10;
/// "-2147483648"
const I32_LEN: usize = 11;

/// `M105`: "ok" + hot-end + hot-bed (+ chamber) + "\n". Per heater: " T:" + " /" + " T@:"
/// (+ " TZ:" without marlin-compat) and their numbers
pub(crate) const M105_CAPACITY: usize = {
    let heater = if cfg!(feature = "marlin-compat") {
        3 + 2 + 4 + 3 * FIXED2_LEN
    } else {
        3 + 2 + 4 + 4 + 4 * FIXED2_LEN
    };
    let heaters = if cfg!(feature = "with-chamber") { 3 } else { 2 };
    2 + heaters * heater + M105_EXTRA_HOT_ENDS + 1
};

/// With more than one extruder, `M105` reports every hot-end: " T<n>:" + " /" + " @<n>:" and their
/// numbers
#[cfg(all(feature = "with-hot-end", feature = "with-e-axis", multi_extruder))]
const M105_EXTRA_HOT_ENDS: usize = hwa::NUM_EXTRUDERS * (4 + 2 + 4 + 3 * FIXED2_LEN);
#[cfg(not(all(feature = "with-hot-end", feature = "with-e-axis", multi_extruder)))]
const M105_EXTRA_HOT_ENDS: usize = 0;

/// `M27`: "SD printing byte " + position + "/" + size + "\n" (u32 numbers: 10 digits)
#[cfg(feature = "with-print-job")]
const SD_STATUS_CAPACITY: usize = 17 + 10 + 1 + 10 + 1;

/// `M73`: "echo: Progress: " + "100%" + "; Remaining: " + minutes + " min" + "\n"
#[cfg(feature = "with-print-job")]
const PROGRESS_CAPACITY: usize = 16 + 4 + 13 + 10 + 4 + 1;

/// `M115` capabilities (Marlin names), each one enabled only when the firmware really supports it
/// with the enabled features
#[cfg(feature = "marlin-compat")]
const M115_CAPABILITIES: &[(&str, bool)] = &[
    // Host protocol
    ("SERIAL_XON_XOFF", false),
    ("BINARY_FILE_TRANSFER", false),
    // M112/M410 act at once while a command runs (read meanwhile: a move waiting for a slot of a
    // full queue, the probing), and the waits are deferred; no M108: not Marlin's emergency parser
    ("EMERGENCY_PARSER", false),
    ("HOST_ACTION_COMMANDS", false),
    ("PROMPT_SUPPORT", false),
    // M500/M501
    ("EEPROM", cfg!(feature = "with-eeprom")),
    // M200 (as Marlin: the support, whether it is enabled now or not)
    ("VOLUMETRIC", cfg!(all(feature = "with-motion", feature = "with-volumetric-extrusion"))),
    // No M154/M155
    ("AUTOREPORT_POS", false),
    ("AUTOREPORT_TEMP", false),
    // M27 (SD byte progress) and M73 (slicer progress)
    ("PROGRESS", cfg!(feature = "with-print-job")),
    ("BUILD_PERCENT", cfg!(feature = "with-print-job")),
    ("PRINT_JOB", cfg!(feature = "with-print-job")),
    // G29 probes the bed mesh, M420 V reports it (with-mesh-leveling)
    ("AUTOLEVEL", cfg!(feature = "with-mesh-leveling")),
    ("LEVELING_DATA", cfg!(feature = "with-mesh-leveling")),
    ("RUNOUT", false),
    // G30 single probe (also M280/M401/M402 and G31/G32)
    ("Z_PROBE", cfg!(all(feature = "with-probe", feature = "with-z-axis"))),
    // M80/M81
    ("SOFTWARE_POWER", cfg!(feature = "with-ps-on")),
    ("TOGGLE_LIGHTS", false),
    ("CASE_LIGHT_BRIGHTNESS", false),
    // M20/M21/M23...
    ("SDCARD", cfg!(feature = "with-sd-card")),
    ("MULTI_VOLUME", false),
    ("REPEAT", false),
    // No M28
    ("SD_WRITE", false),
    // M27 S
    ("AUTOREPORT_SD_STATUS", cfg!(feature = "with-print-job")),
    // M20 L and M33 (and the long names in the paths)
    ("LONG_FILENAME", cfg!(feature = "with-sd-card")),
    ("EXTENDED_M20", cfg!(feature = "with-sd-card")),
    // Heater safeguards (thermal runaway, heating failed, MINTEMP/MAXTEMP)
    (
        "THERMAL_PROTECTION",
        cfg!(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber")),
    ),
    // G80 is accepted only
    ("MOTION_MODES", false),
    // G2/G3
    ("ARCS", cfg!(all(feature = "with-arcs", feature = "with-motion"))),
    ("BABYSTEPPING", false),
    ("CHAMBER_TEMPERATURE", false),
    ("COOLER_TEMPERATURE", false),
    ("MEATPACK", false),
];

/// "Cap:" + the longest name + ":1\n"
#[cfg(feature = "marlin-compat")]
const M115_CAP_LINE_CAPACITY: usize = 4 + 21 + 3;

/// Wait after turning the power supply on (M80, or at boot with `with-ps-on-default-on`) before
/// configuring the drivers (Marlin's `PSU_POWERUP_DELAY`). Overridable at build time
#[cfg(all(feature = "with-ps-on", not(test)))]
#[const_env::env_item("PSU_POWERUP_DELAY_MS")]
pub(crate) const PSU_POWERUP_DELAY_MS: u64 = 500;
/// Shorter in the tests: the simulated supply has no ramp up, and every scenario powers on
#[cfg(all(feature = "with-ps-on", test))]
pub(crate) const PSU_POWERUP_DELAY_MS: u64 = 50;

/// `M119` (marlin-compat): "Reporting endstop status\n" + per axis "x_min: TRIGGERED\n" (or
/// "x_max: ", as long)
#[cfg(all(feature = "with-motion", feature = "marlin-compat"))]
const M119_CAPACITY: usize = 25 + 3 * 17;

/// `G30`: probing overtravel below the plane where the homing found the bed (world units)
#[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
const PROBE_OVERTRAVEL_WU: math::Real = hwa::make_real!(5.0);

/// `G30`, `G29`: the nozzle below the deploy clearance above the bed plane by less than this
/// (world units) is not raised first: the bed lower there than at the homing, where the last probe
/// left the nozzle the clearance above it (a tilted bed, a few tenths), keeps the clearance, less
/// so little. Saves a stop-and-go raise at every point
#[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
const PROBE_RAISE_SLACK_WU: math::Real = hwa::make_real!(1.0);

/// `G30`: "Bed X: " + n + " Y: " + n + " Z: " + n + "\n"
#[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
const G30_REPORT_CAPACITY: usize = 7 + FIXED2_LEN + 4 + FIXED2_LEN + 4 + FIXED2_LEN + 1;

/// The version of the firmware, as compiled (the version of this crate)
const FIRMWARE_VERSION: &str = env!("CARGO_PKG_VERSION");

/// `M802`: "echo:M802 T" + five " key:" + fixed2 numbers (up to 10 digits each), then " adc:",
/// " vadc:" and " vref:" (or " vnom:") + integers (u32: up to 10 digits each) + "\n"
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
const M802_CAPACITY: usize = 12 + 5 * (8 + 14) + 3 * (6 + 10) + 1;

/// `M114`: per enabled axis (E included) " X:" + position and " X:" + step count, plus
/// " Count:" and "\n"
#[cfg(feature = "with-motion")]
const M114_CAPACITY: usize = {
    let axes = hwa::CoordSel::all_axis().bits().count_ones() as usize;
    axes * (3 + FIXED2_LEN) + 7 + axes * (3 + I32_LEN) + 1
};

impl<const N: usize> LineBuf<N> {
    /// Formats into a new buffer: `LineBuf::<N>::from_fmt(format_args!(...))`, the heap-free
    /// `alloc::format!`
    pub(crate) fn from_fmt(args: core::fmt::Arguments<'_>) -> Self {
        let mut line = Self::new();
        let _ = core::fmt::Write::write_fmt(&mut line.cursor(), args);
        line
    }

    pub(crate) const fn new() -> Self {
        Self {
            buf: [0u8; N],
            len: 0,
        }
    }

    /// The (non generic) writer of the buffer. Every method delegates to it, so that the code is
    /// not instantiated once per capacity (a dozen of them)
    #[inline(always)]
    fn cursor(&mut self) -> LineCursor<'_> {
        LineCursor {
            buf: &mut self.buf,
            len: &mut self.len,
        }
    }

    #[inline(always)]
    pub(crate) fn push_str(&mut self, s: &str) {
        self.cursor().push_str(s)
    }

    /// Appends `v` with two decimals (e.g. `-12.30`). NaN (sensor error) is written as `NaN`.
    /// Out of range values saturate to +/-999999.99.
    #[allow(dead_code)]
    #[inline(always)]
    pub(crate) fn push_fixed2(&mut self, v: f32) {
        self.cursor().push_fixed2(v)
    }

    /// Appends `v` as a plain integer
    #[allow(dead_code)]
    #[inline(always)]
    pub(crate) fn push_u32(&mut self, v: u32) {
        self.cursor().push_digits(false, v, false)
    }

    /// Appends `v` as a plain integer
    #[allow(dead_code)]
    #[inline(always)]
    pub(crate) fn push_i32(&mut self, v: i32) {
        self.cursor().push_digits(v < 0, v.unsigned_abs(), false)
    }

    /// Ends the line with "\n". When full, its last chars are dropped to make room: a line never
    /// loses its end (it would be merged with the next one)
    fn push_newline(&mut self) {
        let s = self.as_str();
        let mut end = s.len().min(N.saturating_sub(1));
        while !s.is_char_boundary(end) {
            end -= 1;
        }
        self.len = end as u16;
        self.push_str("\n");
    }

    #[inline(always)]
    pub(crate) fn as_str(&self) -> &str {
        line_str(&self.buf, self.len)
    }

    /// The length of the text (bytes)
    #[allow(dead_code)]
    pub(crate) fn len(&self) -> usize {
        self.len as usize
    }

    /// Shortens the text to `len` bytes (a length it had: never at the middle of a char)
    #[allow(dead_code)]
    pub(crate) fn truncate(&mut self, len: usize) {
        if len < self.len as usize && self.as_str().is_char_boundary(len) {
            self.len = len as u16;
        }
    }
}

/// The text of a [LineBuf] (only whole UTF-8 chars are pushed, see [LineCursor::push_str])
fn line_str(buf: &[u8], len: u16) -> &str {
    core::str::from_utf8(buf.get(..len as usize).unwrap_or(&[])).unwrap_or("")
}

/// A [LineBuf] seen without its capacity in the type
struct LineCursor<'a> {
    buf: &'a mut [u8],
    len: &'a mut u16,
}

impl LineCursor<'_> {
    /// Truncated when it does not fit, never at the middle of a char
    fn push_str(&mut self, s: &str) {
        let room = self.buf.len().saturating_sub(*self.len as usize);
        let mut end = s.len().min(room);
        while !s.is_char_boundary(end) {
            end -= 1;
        }
        self.push_bytes(s.as_bytes().get(..end).unwrap_or(&[]));
    }

    fn push_bytes(&mut self, bytes: &[u8]) {
        let len = *self.len as usize;
        // zip: no length checks (panic paths)
        let mut n = 0;
        for (dst, src) in self.buf.iter_mut().skip(len).zip(bytes) {
            *dst = *src;
            n += 1;
        }
        *self.len = (len + n) as u16;
    }

    fn push_fixed2(&mut self, v: f32) {
        if v.is_nan() {
            self.push_str("NaN");
            return;
        }
        // Round half away from zero to hundredths
        let scaled = v * 100.0;
        let hundredths = ((if scaled < 0.0 { scaled - 0.5 } else { scaled + 0.5 }) as i32)
            .clamp(-MAX_HUNDREDTHS, MAX_HUNDREDTHS);
        self.push_digits(hundredths < 0, hundredths.unsigned_abs(), true);
    }

    /// Writes `magnitude` (in hundredths when `fixed2`), with the sign when `negative`
    fn push_digits(&mut self, negative: bool, mut magnitude: u32, fixed2: bool) {
        // Digits in reverse order (and the point when `fixed2`): at least one integer digit.
        // Without indexing (no panic paths)
        let mut tmp = [0u8; I32_LEN];
        let mut i = tmp.len();
        let mut put = |b: u8| {
            if let Some(slot) = i.checked_sub(1).and_then(|k| tmp.get_mut(k)) {
                *slot = b;
                i -= 1;
            }
        };
        let int_pos = if fixed2 { 2 } else { 0 };
        for pos in 0.. {
            if fixed2 && pos == 2 {
                put(b'.');
            }
            put(b'0' + (magnitude % 10) as u8);
            magnitude /= 10;
            if magnitude == 0 && pos >= int_pos {
                break;
            }
        }
        if negative {
            put(b'-');
        }
        self.push_bytes(tmp.get(i..).unwrap_or(&[]));
    }
}

impl core::fmt::Write for LineCursor<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.push_str(s);
        Ok(())
    }
}

impl<const N: usize> core::fmt::Debug for LineBuf<N> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Debug::fmt(self.as_str(), f)
    }
}

impl<const N: usize> core::fmt::Display for LineBuf<N> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.as_str())
    }
}

impl<const N: usize> PartialEq for LineBuf<N> {
    fn eq(&self, other: &Self) -> bool {
        self.as_str() == other.as_str()
    }
}

/// Truncated when it does not fit
impl<const N: usize> From<&str> for LineBuf<N> {
    fn from(s: &str) -> Self {
        let mut line = Self::new();
        line.push_str(s);
        line
    }
}

/// `write!` into the stack buffer: the heap-free replacement of `alloc::format!` (the heap is
/// 256 bytes on the smallest boards). The text is truncated when it does not fit, never at the
/// middle of a char, and it never fails (a truncated report is better than an OOM panic).
impl<const N: usize> core::fmt::Write for LineBuf<N> {
    #[inline(always)]
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.cursor().push_str(s);
        Ok(())
    }

    #[inline(always)]
    fn write_fmt(&mut self, args: core::fmt::Arguments<'_>) -> core::fmt::Result {
        self.cursor().write_fmt(args)
    }
}

#[cfg(test)]
mod line_buf_tests {
    use super::*;

    #[test]
    fn fmt_write_truncates_at_char_boundary() {
        use core::fmt::Write;
        let mut b = LineBuf::<8>::new();
        assert!(write!(b, "ab{}", 12345).is_ok());
        assert_eq!(b.as_str(), "ab12345");
        // Full: the rest is dropped, without failing
        assert!(write!(b, "xyz").is_ok());
        assert_eq!(b.as_str(), "ab12345x");
        // A multi-byte char that does not fit is not split
        let mut b = LineBuf::<4>::new();
        let _ = write!(b, "abcñ");
        assert_eq!(b.as_str(), "abc");
    }

    /// A full line keeps its end of line, dropping whole chars to make room; it shows as its text
    #[test]
    fn a_full_line_keeps_its_end_and_shows_as_text() {
        use core::fmt::Write;
        // "abcñ" fills the 5 bytes: the "ñ" (2 bytes) is dropped whole, not split
        let mut b = LineBuf::<5>::from("abcñ");
        assert_eq!(b.as_str(), "abcñ");
        b.push_newline();
        assert_eq!(b.as_str(), "abc\n");
        assert_eq!(alloc::format!("{:?}", LineBuf::<8>::from("a\"b")), "\"a\\\"b\"");
        // `write!` through the cursor of the line
        let mut b = LineBuf::<8>::new();
        let _ = write!(b.cursor(), "x{}", 1);
        assert_eq!(b.as_str(), "x1");
    }

    fn fixed2(v: f32) -> alloc::string::String {
        let mut r = LineBuf::<16>::new();
        r.push_fixed2(v);
        alloc::string::String::from(r.as_str())
    }

    fn int(v: i32) -> alloc::string::String {
        let mut r = LineBuf::<16>::new();
        r.push_i32(v);
        alloc::string::String::from(r.as_str())
    }

    #[test]
    fn fixed2_formatting() {
        assert_eq!(fixed2(0.0), "0.00");
        assert_eq!(fixed2(0.05), "0.05");
        assert_eq!(fixed2(23.456), "23.46");
        assert_eq!(fixed2(200.0), "200.00");
        assert_eq!(fixed2(-0.004), "0.00");
        assert_eq!(fixed2(-1.5), "-1.50");
        assert_eq!(fixed2(-0.25), "-0.25");
        assert_eq!(fixed2(100000.0), "100000.00");
        assert_eq!(fixed2(f32::NAN), "NaN");
        assert_eq!(fixed2(f32::INFINITY), "999999.99");
        assert_eq!(fixed2(f32::NEG_INFINITY), "-999999.99");
    }

    #[test]
    fn i32_formatting() {
        assert_eq!(int(0), "0");
        assert_eq!(int(7), "7");
        assert_eq!(int(-800), "-800");
        assert_eq!(int(i32::MAX), "2147483647");
        assert_eq!(int(i32::MIN), "-2147483648");
    }

    #[test]
    fn truncates_instead_of_panicking() {
        let mut r = LineBuf::<4>::new();
        r.push_str("abcdef");
        assert_eq!(r.as_str(), "abcd");
    }

    #[test]
    fn m105_worst_case_fits() {
        assert!(M105_CAPACITY <= u16::MAX as usize);
        let mut r = LineBuf::<M105_CAPACITY>::new();
        r.push_str("ok");
        let labels: &[&str] = if cfg!(feature = "marlin-compat") {
            &[" T:", " /", " T@:", " B:", " /", " B@:"]
        } else {
            &[" T:", " /", " T@:", " TZ:", " B:", " /", " B@:", " BZ:"]
        };
        for label in labels {
            r.push_str(label);
            r.push_fixed2(-1.0e9);
        }
        r.push_str("\n");
        assert!(r.as_str().ends_with('\n'), "report truncated: {}", r.as_str());
    }

    #[cfg(feature = "marlin-compat")]
    #[test]
    fn m115_capability_lines_fit_and_are_unique() {
        for (i, (name, _)) in M115_CAPABILITIES.iter().enumerate() {
            assert!(4 + name.len() + 3 <= M115_CAP_LINE_CAPACITY, "{} does not fit", name);
            assert!(
                M115_CAPABILITIES[..i].iter().all(|(other, _)| other != name),
                "{} is repeated",
                name
            );
        }
    }

    #[cfg(feature = "with-motion")]
    #[test]
    fn m114_worst_case_fits() {
        let mut r = LineBuf::<M114_CAPACITY>::new();
        for c in hwa::CoordSel::all_axis().iter() {
            r.push_str(" ");
            r.push_str(c.name());
            r.push_str(":");
            r.push_fixed2(-1.0e9);
        }
        r.push_str(" Count:");
        for c in hwa::CoordSel::all_axis().iter() {
            r.push_str(" ");
            r.push_str(c.name());
            r.push_str(":");
            r.push_i32(i32::MIN);
        }
        r.push_str("\n");
        assert!(r.as_str().ends_with('\n'), "report truncated: {}", r.as_str());
    }
}
