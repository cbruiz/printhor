//! Auxiliary commandline program to check a milling job before cutting it: whether every tooth of
//! the tool takes the same chip along the whole path, whatever the speed of the motion.
//!
//! It is the milling counterpart of `laser_plot`: the job runs through the motion pipeline of the
//! firmware (the planner, the look-ahead chaining and the sampling of each motion profile into step
//! windows), and the speed of the spindle is computed once per step window, as the step executor
//! drives the cutter output:
//!
//! * `M4`, adaptive speed: the spindle starts from its lowest speed and follows the speed of the
//!   path, `S·v/F` (the `S` of the job is the speed at the programmed feed, the `F` of the move), never
//!   below the lowest one (`MILLING_PLOT_MIN_SPEED`, capped at `S`): it slows down with the motion
//!   in the corners and at the ends of a stroke, and speeds up with it, so that the chip taken by
//!   each tooth stays the programmed one. While stopped and over the rapids (`G0`) it turns at the
//!   lowest speed: a spindle never stops with the tool in the material.
//! * `M3`, constant speed: `S` all along the job, whatever the motion. The slow parts (corners,
//!   starts and ends of a stroke) take thinner chips: the tool rubs instead of cutting (heat, wear,
//!   a burnished surface).
//!
//! Unlike a laser, a spindle does not follow its command at once: its speed approaches it as a first
//! order system (`MILLING_PLOT_SPINDLE_TAU_S`, the time constant of the spindle and its driver). In a
//! fast corner the motion brakes and accelerates again before the spindle has followed: thicker
//! chips (an overload) while it brakes, thinner ones after.
//!
//! The chip load (feed per tooth) is the length of path travelled between two teeth: over a length
//! of path, `length / tooth passes`, where the tooth passes are `rpm · teeth · dt`. The programmed
//! one is `F / (S · teeth)`. It is measured over `MILLING_PLOT_WINDOW_MM` of path: 100 % means a
//! uniform milling, as programmed; above it the tool is overloaded (it may chatter or break), below
//! it rubs.
//!
//! The material is cut while the spindle turns, the move is a cutting one (it has a programmed feed)
//! and the tool is at or below the surface (`Z ≤ MILLING_PLOT_CUT_Z`).
//!
//! Output, per mode (`-m4`, `-m3`):
//!
//! * `milling_plot_map-<mode>.pdf`: the object as it would be milled. The path is colored by the
//!   chip load: green as programmed (within the tolerance), blue thinner (rubbing), orange to dark
//!   red thicker (overload). The travel moves (above the material) are light gray.
//! * `milling_plot-<mode>.pdf`: along the time, the speed of the path and the programmed one; the
//!   spindle speed commanded, the one reached, and the one that keeps the chip load constant
//!   (`S·v/F`); the chip load; and its distribution over the milled length.
//! * `milling_plot-<mode>.csv` (every sample) and `milling_plot_windows-<mode>.csv` (every window
//!   of the milled path).
//!
//! The job is `MILLING_PLOT_GCODE`, by default the pen test of `s_plot` (`pen-test.gcode`): the
//! same object. A job without spindle commands (`M3`/`M4`) is a pen job: the spindle is started
//! before the first plunge (`M3`/`M4` and a dwell to spin up), the pen moves are the plunges (pen
//! down: into the material) and the retracts, and the spindle stops at the end. In a milling job,
//! the `M3`/`M4` commands keep their speed and take the mode of the run.
//!
//! Environment:
//! * `MILLING_PLOT_GCODE`: the job (default: `pen-test.gcode` of the repository)
//! * `MILLING_PLOT_MODE`: `m4`, `m3` or `both` (default: both, M4 then M3)
//! * `MILLING_PLOT_SPEED`: the spindle speed of a pen job, `S` in [0, 255] (default: 255)
//! * `MILLING_PLOT_MIN_SPEED`: the lowest speed of the spindle in M4, % of the full speed (default:
//!   30)
//! * `MILLING_PLOT_SPINDLE_TAU_S`: the time constant of the spindle (s, default: 0.05; 0: it follows
//!   its command at once)
//! * `MILLING_PLOT_MAX_RPM`: the full speed of the spindle (default: 24000), and
//!   `MILLING_PLOT_TEETH`: the teeth of the tool (default: 2), for the chip load in mm per tooth
//! * `MILLING_PLOT_CUT_Z`: the surface of the material (default: 0; for a pen job, half way
//!   between the pen heights)
//! * `MILLING_PLOT_WINDOW_MM`: the length of path the chip load is measured over (default: 0.5)
//! * `MILLING_PLOT_TOLERANCE`: the tolerance of a uniform milling, % (default: 10)
//! * `MILLING_PLOT_ZOOM=<t0>,<t1>`: the interval (s) of the time figure (default: the whole job)
//! * `MILLING_PLOT_SPEED_XY`, `MILLING_PLOT_ACCEL_XY`, `MILLING_PLOT_JERK_XY`,
//!   `MILLING_PLOT_CORNER_DV`: the motion limits (as `s_plot`, see
//!   `instrumentation::machinery::configure_plot_machine`)
//! * `MILLING_PLOT_NO_SHOW`: only the files (no window); `MILLING_PLOT_WINDOW=<w>x<h>`: its size
//!
//! ```shell
//! cargo run --profile release --bin milling_plot --features milling-plot-bin
//! ```
extern crate alloc;
extern crate core;

pub mod helpers;
pub mod hwa;
pub mod motion;
pub mod processing;
pub mod tasks;

// Shared with s_plot, partly unused here (its data points)
#[allow(dead_code)]
mod instrumentation;

use hwa::CommChannel;
use hwa::HwiContract;
#[allow(unused)]
use hwa::RawHwiResource;
use hwa::controllers;
use hwa::controllers::CutterState;
use hwa::math::Real;
use instrumentation::plot_layout::PlotLayout;
use motion::{HybridMotionProfile, MotionProfile, SegmentSampler};
use std::io::Write;
use tasks::task_stepper::STEPPER_PLANNER_MICROSEGMENT_PERIOD_US;

#[embassy_executor::main]
async fn main(spawner: embassy_executor::Spawner) {
    milling_plot_main(spawner).await;
}

async fn milling_plot_main(spawner: embassy_executor::Spawner) {
    hwa::Contract::init_logger();
    hwa::Contract::init_heap();

    let c = instrumentation::machinery::init_splot(spawner).await;
    c.motion_planner.start(&c.event_bus).await;
    #[cfg(feature = "with-ps-on")]
    c.event_bus
        .publish_event(hwa::EventStatus::containing(hwa::EventFlags::ATX_ON))
        .await;

    let settings = Settings::from_env();
    let source = load_gcode();
    let mut summaries: Vec<(SpindleMode, Summary)> = Vec::new();
    for mode in settings.modes.iter().copied() {
        instrumentation::machinery::configure_plot_machine(&c.motion_planner, "MILLING_PLOT");
        let job = milling_job(&source, mode, &settings);
        if job.pen_job {
            hwa::info!(
                "[milling_plot] A pen job: the spindle starts (M{} S{}) before the first plunge, the material is below Z {:.2}",
                mode.code(),
                settings.speed,
                job.cut_z
            );
        }
        hwa::info!("[milling_plot] Run: {}", mode.title());
        let samples = run_job(&c, &job, &settings).await;
        let windows = windows(&samples, settings.window);
        let summary = Summary::new(&samples, &windows, settings.tolerance);
        summary.log(mode, &settings);
        report(&samples, &windows, &summary, mode, &settings);
        summaries.push((mode, summary));
    }
    if summaries.len() > 1 {
        for (mode, s) in summaries.iter() {
            hwa::info!(
                "[milling_plot] {}: {:.1} % of the milled length within ±{}% of the programmed chip load (min {:.0} %, max {:.0} %)",
                mode.code_name(),
                s.within_tolerance,
                settings.tolerance,
                s.min,
                s.max
            );
        }
    }

    #[cfg(not(test))]
    std::process::exit(0);
}

// ── Settings ─────────────────────────────────────────────────────────────────────────────────

/// How the spindle speed follows the motion (see the module doc)
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum SpindleMode {
    /// `M3`
    Constant,
    /// `M4`
    Adaptive,
}

impl SpindleMode {
    fn code(&self) -> u8 {
        match self {
            SpindleMode::Constant => 3,
            SpindleMode::Adaptive => 4,
        }
    }

    fn code_name(&self) -> &'static str {
        match self {
            SpindleMode::Constant => "M3",
            SpindleMode::Adaptive => "M4",
        }
    }

    fn title(&self) -> &'static str {
        match self {
            SpindleMode::Constant => "M3 constant spindle speed",
            SpindleMode::Adaptive => "M4 adaptive spindle speed",
        }
    }

    /// Of the file names
    fn suffix(&self) -> &'static str {
        match self {
            SpindleMode::Constant => "-m3",
            SpindleMode::Adaptive => "-m4",
        }
    }
}

struct Settings {
    modes: Vec<SpindleMode>,
    /// `S` of a pen job, [0, 255]
    speed: u32,
    /// Lowest spindle speed in M4 (per mille of the full speed)
    min_permille: u16,
    /// Time constant of the spindle (s), 0: it follows its command at once
    tau: f64,
    /// Full speed of the spindle (rpm) and teeth of the tool
    max_rpm: f64,
    teeth: f64,
    /// Surface of the material (Z), when set
    cut_z: Option<f64>,
    /// Length of path the chip load is measured over (space units)
    window: f64,
    /// Tolerance of a uniform milling (%)
    tolerance: f64,
    /// Interval of the time figure (s)
    zoom: Option<(f64, f64)>,
}

impl Settings {
    fn from_env() -> Self {
        let env = |name: &str| std::env::var(name).ok();
        let num = |name: &str| env(name).and_then(|v| v.trim().parse::<f64>().ok());
        let modes = match env("MILLING_PLOT_MODE").map(|v| v.trim().to_ascii_lowercase()).as_deref() {
            Some("m3") => vec![SpindleMode::Constant],
            Some("m4") => vec![SpindleMode::Adaptive],
            _ => vec![SpindleMode::Adaptive, SpindleMode::Constant],
        };
        let zoom = env("MILLING_PLOT_ZOOM").and_then(|v| {
            let (a, b) = v.split_once(',')?;
            let (a, b) = (a.trim().parse::<f64>().ok()?, b.trim().parse::<f64>().ok()?);
            (b > a).then_some((a, b))
        });
        Self {
            modes,
            speed: num("MILLING_PLOT_SPEED").map_or(255, |v| v.clamp(0.0, 255.0) as u32),
            min_permille: (num("MILLING_PLOT_MIN_SPEED").unwrap_or(30.0).clamp(0.0, 100.0) * 10.0) as u16,
            tau: num("MILLING_PLOT_SPINDLE_TAU_S").filter(|v| *v >= 0.0).unwrap_or(0.05),
            max_rpm: num("MILLING_PLOT_MAX_RPM").filter(|v| *v > 0.0).unwrap_or(24000.0),
            teeth: num("MILLING_PLOT_TEETH").filter(|v| *v >= 1.0).unwrap_or(2.0),
            cut_z: num("MILLING_PLOT_CUT_Z"),
            window: num("MILLING_PLOT_WINDOW_MM").filter(|v| *v > 0.0).unwrap_or(0.5),
            tolerance: num("MILLING_PLOT_TOLERANCE").filter(|v| *v > 0.0).unwrap_or(10.0),
            zoom,
        }
    }

    /// The chip load (space units per tooth) at `speed` (space units/s) with the spindle at
    /// `spindle` (% of its full speed)
    fn chip_load(&self, speed: f64, spindle: f64) -> f64 {
        match spindle > 0.0 {
            true => speed * 60.0 / (spindle / 100.0 * self.max_rpm * self.teeth),
            false => f64::INFINITY,
        }
    }
}

/// The G-code to mill: `MILLING_PLOT_GCODE`, or the pen test of the repository (as `s_plot`)
fn load_gcode() -> String {
    let path = std::env::var("MILLING_PLOT_GCODE")
        .unwrap_or_else(|_| concat!(env!("CARGO_MANIFEST_DIR"), "/../pen-test.gcode").to_string());
    match std::fs::read_to_string(&path) {
        Ok(text) => {
            hwa::info!("[milling_plot] G-code: {}", path.as_str());
            text
        }
        Err(_e) => {
            hwa::error!("[milling_plot] Unable to read {}: {:?}", path.as_str(), _e);
            String::new()
        }
    }
}

// ── The job ──────────────────────────────────────────────────────────────────────────────────

/// The words of a G-code line, without its comments: the letter (upper case) and its value, as
/// written
fn words(line: &str) -> Vec<(char, String)> {
    let code = line.split(';').next().unwrap_or("");
    let mut words: Vec<(char, String)> = Vec::new();
    let mut depth = 0u32;
    for ch in code.chars() {
        match ch {
            '(' => depth += 1,
            ')' => depth = depth.saturating_sub(1),
            _ if depth > 0 => {}
            c if c.is_ascii_alphabetic() => words.push((c.to_ascii_uppercase(), String::new())),
            c if c.is_ascii_digit() || c == '.' || c == '-' || c == '+' => {
                if let Some((_, value)) = words.last_mut() {
                    value.push(c);
                }
            }
            _ => {}
        }
    }
    words
}

fn value_of(words: &[(char, String)], letter: char) -> Option<f64> {
    words
        .iter()
        .find(|(l, _)| *l == letter)
        .and_then(|(_, v)| v.parse::<f64>().ok())
}

fn line_of(words: &[(char, String)]) -> String {
    let mut line = words
        .iter()
        .map(|(l, v)| format!("{}{}", l, v))
        .collect::<Vec<_>>()
        .join(" ");
    line.push('\n');
    line
}

/// The job milled in a mode
struct MillingJob {
    gcode: String,
    /// Whether it was a pen job (see the module doc)
    pen_job: bool,
    /// The surface of the material: the tool cuts at or below it
    cut_z: f64,
}

/// A move to `Z` only (no X/Y): a pen move, a plunge or a retract
fn z_only(w: &[(char, String)]) -> Option<f64> {
    let g = value_of(w, 'G').map(|g| g as i32);
    let draws = w.iter().any(|(l, _)| matches!(l, 'X' | 'Y'));
    match (g, draws) {
        (Some(0) | Some(1), false) => value_of(w, 'Z'),
        _ => None,
    }
}

/// The job milled in `mode` (see the module doc)
fn milling_job(source: &str, mode: SpindleMode, settings: &Settings) -> MillingJob {
    let is_spindle = |w: &[(char, String)]| matches!(value_of(w, 'M').map(|m| m as i32), Some(3) | Some(4));
    let mut job = String::new();
    if source.lines().any(|l| is_spindle(&words(l))) {
        for line in source.lines() {
            let mut w = words(line);
            if is_spindle(&w) {
                for (letter, value) in w.iter_mut() {
                    if *letter == 'M' {
                        *value = mode.code().to_string();
                    }
                }
                job.push_str(&line_of(&w));
            } else {
                job.push_str(line);
                job.push('\n');
            }
        }
        return MillingJob { gcode: job, pen_job: false, cut_z: settings.cut_z.unwrap_or(0.0) };
    }
    // A pen job: the pen heights give the surface of the material, half way between them
    let heights: Vec<f64> = source.lines().filter_map(|l| z_only(&words(l))).collect();
    let (lo, hi) = heights
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), z| (lo.min(*z), hi.max(*z)));
    let cut_z = settings.cut_z.unwrap_or(match lo < hi {
        true => (lo + hi) / 2.0,
        false => 0.0,
    });
    // The spindle starts before the first plunge, with the time to reach its speed
    let spin_up_ms = (5.0 * settings.tau * 1000.0).ceil() as u32;
    let mut started = false;
    let mut z: Option<f64> = None;
    for line in source.lines() {
        let w = words(line);
        if let Some(new_z) = z_only(&w) {
            let plunge = z.is_some_and(|old| new_z < old - 1e-6) && new_z <= cut_z;
            if plunge && !started {
                job.push_str(&format!("M{} S{}\n", mode.code(), settings.speed));
                if spin_up_ms > 0 {
                    job.push_str(&format!("G4 P{}\n", spin_up_ms));
                }
                started = true;
            }
            z = Some(new_z);
            job.push_str(line);
            job.push('\n');
            continue;
        }
        if matches!(value_of(&w, 'G').map(|g| g as i32), Some(0) | Some(1)) {
            // Without its S words: the firmware ignores them, but a controller (GRBL) would take
            // them as the spindle speed
            let w: Vec<(char, String)> = w.into_iter().filter(|(l, _)| *l != 'S').collect();
            job.push_str(&line_of(&w));
        } else {
            job.push_str(line);
            job.push('\n');
        }
    }
    job.push_str("M5\n");
    MillingJob { gcode: job, pen_job: true, cut_z }
}

/// A speed word (`S` of M3, M4) in [0, 255], full speed by default, as a percentage [0, 100]
/// (as `GCodeProcessor::power_percent`)
fn speed_percent(s: Option<Real>) -> u8 {
    let s = s.and_then(|v| v.to_i32()).unwrap_or(255).clamp(0, 255);
    ((s * 100 + 127) / 255) as u8
}

// ── The spindle ──────────────────────────────────────────────────────────────────────────────

/// The adaptive spindle speed (`M4` at `speed` percent, per mille of the full speed) over a step
/// window whose speed is `speed_ratio` per mille of the programmed one: the speed that keeps the
/// chip load constant, `speed · speed_ratio` (as the laser dynamic power, see
/// [controllers::dynamic_power_permille]), never below the lowest one (`min_permille`, capped at
/// `speed`). At the lowest one without a programmed speed (`None`: rapids, homing, stopped)
const fn adaptive_spindle_permille(speed: u8, speed_ratio: Option<u16>, min_permille: u16) -> u16 {
    let full = speed as u16 * 10;
    let floor = if min_permille < full { min_permille } else { full };
    let follow = controllers::dynamic_power_permille(speed, speed_ratio);
    if follow > floor { follow } else { floor }
}

/// The spindle: its command, set by the step executor once per window, and the speed it reaches
struct Spindle {
    /// The spindle state applied (`M3`, `M4`, `M5`), None before any
    cutter: Option<CutterState>,
    /// The speed commanded (per mille of the full speed)
    command: u16,
    /// The speed reached (% of the full speed)
    speed: f64,
    /// Lowest speed in M4 (per mille), time constant (s)
    min_permille: u16,
    tau: f64,
}

impl Spindle {
    fn new(settings: &Settings) -> Self {
        Self { cutter: None, command: 0, speed: 0.0, min_permille: settings.min_permille, tau: settings.tau }
    }

    /// A tool action: `M3` at its speed, `M4` from its lowest speed until a window sets it
    fn apply(&mut self, cutter: CutterState) {
        self.cutter = Some(cutter);
        self.command = match cutter {
            CutterState::Clockwise(speed) => u16::from(speed) * 10,
            CutterState::CounterClockwise(speed) => adaptive_spindle_permille(speed, None, self.min_permille),
            CutterState::Off => 0,
        };
    }

    /// A window starts (`speed_ratio`, see the stepper task; None without a programmed speed) or
    /// the motion stops (None). `M3` keeps its speed
    fn window(&mut self, speed_ratio: Option<u16>) {
        if let Some(CutterState::CounterClockwise(speed)) = self.cutter {
            self.command = adaptive_spindle_permille(speed, speed_ratio, self.min_permille);
        }
    }

    /// The speed reached after `dt` (s) of the command: a first order system
    fn advance(&mut self, dt: f64) -> f64 {
        let target = self.command as f64 / 10.0;
        self.speed = match self.tau > 0.0 {
            true => target + (self.speed - target) * (-dt / self.tau).exp(),
            false => target,
        };
        self.speed
    }

    /// The programmed speed (%) while on
    fn programmed(&self) -> Option<f64> {
        match self.cutter {
            Some(CutterState::Clockwise(s) | CutterState::CounterClockwise(s)) if s > 0 => Some(s as f64),
            _ => None,
        }
    }
}

// ── The simulation ───────────────────────────────────────────────────────────────────────────

/// An interval of the job: a fraction of a step window (the command is the one of its window), or
/// a dwell
#[derive(Clone, Copy, Debug)]
struct Sample {
    /// End of the interval (s)
    t: f64,
    /// Duration (s) and length of path (space units) of the interval
    dt: f64,
    ds: f64,
    /// Position at its end (space units)
    x: f64,
    y: f64,
    z: f64,
    /// Speed of the path at its end (space units/s)
    v: f64,
    /// Programmed speed of the move (its `F`, space units/s), 0 for a rapid (`G0`) or a dwell
    feed: f64,
    /// Spindle speed commanded and reached (mean over the interval), % of the full speed
    command: f64,
    spindle: f64,
    /// The programmed spindle speed (%, the `S` of M3/M4) when the interval cuts: the spindle on,
    /// in the material and a cutting move (or a dwell). None otherwise (travel)
    programmed: Option<f64>,
}

impl Sample {
    /// The tooth passes (% · s, times `full rpm · teeth / 60`) of the interval
    fn passes(&self) -> f64 {
        self.spindle * self.dt
    }

    /// The tooth passes the programmed speed at the programmed feed gives to its length
    fn nominal_passes(&self) -> f64 {
        match (self.programmed, self.feed > 0.0) {
            (Some(s), true) => s * self.ds / self.feed,
            _ => 0.0,
        }
    }

    /// A stop (dwell) in the material with the spindle turning: the tool rubs in place
    fn is_rubbing_still(&self) -> bool {
        self.ds == 0.0 && self.dt > 0.0 && self.programmed.is_some() && self.spindle > 0.0
    }

    /// The spindle speed that keeps the chip load constant at the speed (`S·v/F`)
    fn uniform_speed(&self) -> Option<f64> {
        match (self.programmed, self.feed > 0.0) {
            (Some(s), true) => Some((s * self.v / self.feed).min(100.0)),
            _ => None,
        }
    }

    /// The chip load at its end, % of the programmed one
    fn relative_chip_load(&self) -> Option<f64> {
        match (self.programmed, self.feed > 0.0) {
            (Some(s), true) if self.spindle > 0.0 => Some(100.0 * self.v * s / (self.feed * self.spindle)),
            (Some(_), true) => Some(f64::INFINITY),
            _ => None,
        }
    }
}

/// Longest interval of a sample (s): the windows are split into intervals of this duration at
/// most, and of a tenth of the measuring window at most
const SAMPLE_DT: f64 = 0.0005;

/// Plans and executes the job as the firmware does (see `s_plot`), recording the spindle speed
/// along the motion
async fn run_job(c: &instrumentation::machinery::SplotContext, job: &MillingJob, settings: &Settings) -> Vec<Sample> {
    let event_bus = c.event_bus.clone();
    let motion_planner = c.motion_planner.clone();
    let gcode_buff = {
        let mut b = instrumentation::gcode::GCodeBuffer::new();
        b.append(&job.gcode);
        b
    };
    let (cut_z, max_ds) = (job.cut_z, settings.window / 10.0);

    // Producer: plans the job while the consumer executes it. M206 shifts the coordinates and
    // M800 J sets the jerk (as `s_plot`); the spindle commands are queued with the motion, as the
    // G-code processor does; the other commands are skipped
    let producer_done = core::sync::atomic::AtomicBool::new(false);
    let producer_draining = core::sync::atomic::AtomicBool::new(false);
    let producer = async {
        let mut parser =
            processing::GCodeLineParser::new(instrumentation::gcode::BufferStream::new(gcode_buff));
        loop {
            match parser.next_gcode(CommChannel::Internal).await {
                Ok(gcode) => {
                    let cutter = match &gcode.value {
                        processing::GCodeValue::M3(p) => Some(CutterState::Clockwise(speed_percent(p.s))),
                        processing::GCodeValue::M4(p) => Some(CutterState::CounterClockwise(speed_percent(p.s))),
                        processing::GCodeValue::M5 => Some(CutterState::Off),
                        _ => None,
                    };
                    match &gcode.value {
                        _ if cutter.is_some() => {
                            let _ = motion_planner
                                .schedule_tool_action(
                                    CommChannel::Internal,
                                    controllers::ToolActions {
                                        cutter,
                                        ..controllers::ToolActions::NONE
                                    },
                                    &event_bus,
                                    gcode.order_num,
                                )
                                .await;
                        }
                        processing::GCodeValue::M206(offset) => {
                            let cfg = motion_planner.motion_config();
                            let v: hwa::math::TVector<Real> = offset.into();
                            let before = cfg.get_home_offset();
                            cfg.update_home_offset(&v);
                            let delta = cfg.get_home_offset() - before;
                            // After the queued motion, as the firmware
                            producer_draining.store(true, core::sync::atomic::Ordering::Release);
                            while motion_planner.num_queued().await > 0 {
                                embassy_time::Timer::after_millis(1).await;
                            }
                            producer_draining.store(false, core::sync::atomic::Ordering::Release);
                            let status = motion_planner.motion_status();
                            let shift = |p: controllers::Position| {
                                let mut world = p.world_pos;
                                delta.foreach_values(|c, d| {
                                    if let Some(v) = world.get_coord(c) {
                                        world.set_coord(c, Some(v + *d));
                                    }
                                });
                                controllers::Position::new_with_world_projection(&world)
                            };
                            status.update_last_planned_position(gcode.order_num, &shift(status.get_last_planned_position()));
                            status.update_current_position(gcode.order_num, &shift(status.get_current_position()));
                        }
                        processing::GCodeValue::M800(param) => {
                            if let Some(j) = param.j.filter(|j| j.is_defined_positive()) {
                                let cfg = motion_planner.motion_config();
                                let mut jerk = cfg.get_max_jerk();
                                jerk.assign_if_set(
                                    hwa::CoordSel::motion_relevant_axis(),
                                    &jerk.map_values(|_, _| Some(j)),
                                );
                                cfg.set_max_jerk(jerk);
                            }
                        }
                        _ => {
                            // Blocking: waits for room in the queue. Non-motion commands are rejected
                            let _ = motion_planner.plan(CommChannel::Internal, &gcode, true, &event_bus).await;
                        }
                    }
                }
                Err(processing::GCodeLineParserError::EOF) => break,
                Err(_e) => hwa::warn!("[milling_plot] G-code skipped: {:?}", _e),
            }
        }
        producer_done.store(true, core::sync::atomic::Ordering::Release);
        // A final dwell, planned after the flag: the consumer always sees the end
        let mut tail = instrumentation::gcode::GCodeBuffer::new();
        tail.append("G4 P0\n");
        let mut parser = processing::GCodeLineParser::new(instrumentation::gcode::BufferStream::new(tail));
        if let Ok(gcode) = parser.next_gcode(CommChannel::Internal).await {
            let _ = motion_planner.plan(CommChannel::Internal, &gcode, true, &event_bus).await;
        }
    };

    let period: Real = Real::from_lit(STEPPER_PLANNER_MICROSEGMENT_PERIOD_US as i64, 6).rdp(6);
    let mut samples: Vec<Sample> = Vec::new();
    let consumer = async {
        let mut spindle = Spindle::new(settings);
        let mut t = 0.0f64;
        // Where the tool is (X, Y, Z)
        let mut at = [0.0f64; 3];
        loop {
            // As a machine whose planner runs ahead of the motion (see `s_plot`)
            while !producer_done.load(core::sync::atomic::Ordering::Acquire)
                && !producer_draining.load(core::sync::atomic::Ordering::Acquire)
                && motion_planner.num_queued().await + 1 < hwa::Contract::SEGMENT_QUEUE_SIZE
            {
                embassy_futures::yield_now().await;
            }
            match motion_planner.next_plan(&event_bus).await {
                controllers::motion_control::ExecPlan::Segment(mut segment, _channel, order_num) => {
                    let current = motion_planner.motion_status().get_current_position();
                    let offset = segment.src_pos - current.space_pos;
                    segment.fix_deviation(&offset);
                    match HybridMotionProfile::compute(
                        segment.displacement_su,
                        segment.speed_enter_su_s,
                        segment.speed_exit_su_s,
                        #[cfg(feature = "with-motion-chaining")]
                        segment.accel_enter_su_s,
                        #[cfg(feature = "with-motion-chaining")]
                        segment.accel_exit_su_s,
                        &segment.constraints,
                        false,
                    ) {
                        Ok(trajectory) => {
                            use hwa::CoordSel;
                            let axes = [CoordSel::X, CoordSel::Y, CoordSel::Z];
                            let origin = {
                                let mut o = at;
                                for (i, c) in axes.iter().enumerate() {
                                    if let Some(v) = segment.src_pos.get_coord(*c).or(current.space_pos.get_coord(*c)) {
                                        o[i] = v.to_f64();
                                    }
                                }
                                o
                            };
                            let dir = axes.map(|c| segment.unit_vector_dir.get_coord(c).map_or(0.0, |v| v.to_f64()));
                            // As the stepper task: the mean speed of each window relative to the
                            // programmed one, per mille. None without a programmed speed (G0)
                            let feed = segment.speed_programmed_su_s;
                            let ratio_scale = match feed.is_defined_positive() {
                                true => Some(Real::from_lit(500, 0) / feed),
                                false => None,
                            };
                            let mut sampler = SegmentSampler::new(&trajectory, period);
                            let mut v_window_start = trajectory.eval_velocity(hwa::math::ZERO);
                            let mut s_prev = 0.0f64;
                            while sampler.next().is_some() {
                                let v_window_end = sampler.current_speed();
                                let speed_ratio = ratio_scale.map(|scale| {
                                    ((v_window_start + v_window_end) * scale)
                                        .int()
                                        .clamp(0, u16::MAX as i64) as u16
                                });
                                spindle.window(speed_ratio);
                                let (t_end, dt) = (sampler.current_time().to_f64(), sampler.dt().to_f64());
                                let s_end = sampler.current_position().to_f64();
                                let n = ((dt / SAMPLE_DT).ceil() as usize)
                                    .max(((s_end - s_prev) / max_ds).ceil() as usize)
                                    .max(1);
                                let t_window_start = t;
                                for k in 1..=n {
                                    let frac = k as f64 / n as f64;
                                    let (s, v) = if k == n {
                                        (s_end, v_window_end.to_f64())
                                    } else {
                                        let tk = Real::from_f32((t_end - dt * (1.0 - frac)) as f32);
                                        (trajectory.eval_position(tk).to_f64(), trajectory.eval_velocity(tk).to_f64())
                                    };
                                    let before = spindle.speed;
                                    let after = spindle.advance(dt / n as f64);
                                    at = [0, 1, 2].map(|i| origin[i] + dir[i] * s);
                                    let in_material = at[2] <= cut_z + 1e-6;
                                    samples.push(Sample {
                                        t: t_window_start + dt * frac,
                                        dt: dt / n as f64,
                                        ds: (s - s_prev).max(0.0),
                                        x: at[0],
                                        y: at[1],
                                        z: at[2],
                                        v,
                                        feed: feed.to_f64(),
                                        command: spindle.command as f64 / 10.0,
                                        spindle: (before + after) / 2.0,
                                        programmed: spindle
                                            .programmed()
                                            .filter(|_| feed.is_defined_positive() && in_material),
                                    });
                                    s_prev = s;
                                }
                                t = t_window_start + dt;
                                v_window_start = v_window_end;
                            }
                            let mut pos = current.clone();
                            pos.update_from_space_coordinates(&segment.dest_pos);
                            motion_planner.motion_status().update_current_position(order_num, &pos);
                        }
                        Err(_e) => {
                            hwa::error!("[milling_plot] Unable to compute the motion profile: {:?}", _e);
                        }
                    }
                }
                controllers::motion_control::ExecPlan::Dwell(duration_ms, _channel, _order_num) => {
                    // The head stops: the spindle keeps turning (M4 at its lowest speed)
                    spindle.window(None);
                    let dt = duration_ms.unwrap_or(0) as f64 / 1000.0;
                    if dt > 0.0 {
                        t += dt;
                        // In pieces: the spindle reaches its speed along the dwell
                        let n = ((dt / 0.005).ceil() as usize).clamp(1, 2000);
                        for k in 1..=n {
                            let before = spindle.speed;
                            let after = spindle.advance(dt / n as f64);
                            samples.push(Sample {
                                t: t - dt + dt * k as f64 / n as f64,
                                dt: dt / n as f64,
                                ds: 0.0,
                                x: at[0],
                                y: at[1],
                                z: at[2],
                                v: 0.0,
                                feed: 0.0,
                                command: spindle.command as f64 / 10.0,
                                spindle: (before + after) / 2.0,
                                programmed: spindle.programmed().filter(|_| at[2] <= cut_z + 1e-6),
                            });
                        }
                    }
                }
                controllers::motion_control::ExecPlan::SetPosition(position, _channel, order_num) => {
                    motion_planner.motion_status().update_current_position(order_num, &position);
                }
                controllers::motion_control::ExecPlan::Homing(_channel, order_num, plan) => {
                    // Virtual homing: where the firmware ends it (see the stepper task)
                    let position = motion_planner
                        .homing_end_position(&motion_planner.motion_status().get_current_position(), &plan);
                    motion_planner.motion_status().update_current_position(order_num, &position);
                }
                controllers::motion_control::ExecPlan::Tools(..) => {}
            }
            let consumed = motion_planner.consume_current_plan(&event_bus).await;
            if let Some(cutter) = consumed.tools.cutter {
                spindle.apply(cutter);
            }
            if producer_done.load(core::sync::atomic::Ordering::Acquire) && motion_planner.num_queued().await == 0 {
                break;
            }
        }
    };
    // Drains the deferred command events (the firmware's task_defer), see `s_plot`
    let defer_drain = async {
        while !producer_done.load(core::sync::atomic::Ordering::Acquire) || motion_planner.num_queued().await > 0 {
            let _ = embassy_futures::select::select(
                c.defer_channel.receive(),
                embassy_time::Timer::after_millis(10),
            )
            .await;
        }
        while c.defer_channel.try_receive().is_ok() {}
    };
    embassy_futures::join::join3(producer, consumer, defer_drain).await;
    samples
}

// ── The analysis ─────────────────────────────────────────────────────────────────────────────

/// A window of the milled path: the chip load over its length
#[derive(Clone, Copy, Debug)]
struct Window {
    /// The milled length at its end (space units)
    s: f64,
    /// Its length (space units): the measuring window, less at the end of a stroke
    length: f64,
    /// When the tool leaves it (s), and where (space units)
    t: f64,
    x: f64,
    y: f64,
    /// Where the tool enters it (space units)
    from: (f64, f64),
    /// The milling stroke (a continuous milled path, between two travels)
    stroke: u32,
    /// The chip load, % of the programmed one (infinite: motion without the spindle turning, a
    /// stalled tool)
    relative: f64,
}

/// The windows (`window` long) of the milled path. The dwells (no motion) are left out: they take
/// no chip (see [Sample::is_rubbing_still])
fn windows(samples: &[Sample], window: f64) -> Vec<Window> {
    let mut windows: Vec<Window> = Vec::new();
    let (mut s, mut stroke, mut milling) = (0.0f64, 0u32, false);
    // Where the previous sample ended: where the next one begins
    let mut last = (0.0f64, 0.0f64);
    // The window being measured: where it begins, its length, tooth passes and nominal passes,
    // and when and where it ends
    type Measure = ((f64, f64), f64, f64, f64, f64, f64, f64);
    let mut current: Option<Measure> = None;
    let flush = |current: &mut Option<Measure>, windows: &mut Vec<Window>, s: f64, stroke: u32| {
        if let Some((from, length, passes, nominal, t, x, y)) = current.take() {
            if nominal > 0.0 {
                windows.push(Window {
                    s,
                    length,
                    t,
                    x,
                    y,
                    from,
                    stroke,
                    relative: match passes > 0.0 {
                        true => 100.0 * nominal / passes,
                        false => f64::INFINITY,
                    },
                });
            }
        }
    };
    for sample in samples {
        let cutting = sample.programmed.is_some() && sample.feed > 0.0;
        if !cutting {
            if milling && sample.ds > 0.0 {
                flush(&mut current, &mut windows, s, stroke);
                milling = false;
            }
            if sample.ds > 0.0 || !milling {
                last = (sample.x, sample.y);
            }
            continue;
        }
        if !milling {
            milling = true;
            stroke += 1;
        }
        s += sample.ds;
        let c = current.get_or_insert((last, 0.0, 0.0, 0.0, sample.t, sample.x, sample.y));
        c.1 += sample.ds;
        c.2 += sample.passes();
        c.3 += sample.nominal_passes();
        (c.4, c.5, c.6) = (sample.t, sample.x, sample.y);
        last = (sample.x, sample.y);
        if c.1 >= window {
            flush(&mut current, &mut windows, s, stroke);
        }
    }
    flush(&mut current, &mut windows, s, stroke);
    windows
}

/// The uniformity of a milling
struct Summary {
    /// Milled length (space units) and time (s); duration of the job (s)
    length: f64,
    milling_time: f64,
    job_time: f64,
    /// % of the milled length within the tolerance, and within half of it
    within_tolerance: f64,
    within_half: f64,
    /// % of the milled length above (overload) and below (rubbing) the tolerance
    above: f64,
    below: f64,
    /// Lowest and highest chip load (%), the windows with the spindle turning
    min: f64,
    max: f64,
    /// Where the highest is
    max_at: Option<Window>,
    /// Windows milled with the spindle stopped (a stalled tool)
    stalled: usize,
    /// Time (s) the tool stands still in the material with the spindle turning (rubbing in place)
    rubbing_still: f64,
    /// Largest difference between the spindle speed reached and the one of a uniform milling
    /// (S·v/F), percentage points
    speed_error: f64,
}

impl Summary {
    fn new(samples: &[Sample], windows: &[Window], tolerance: f64) -> Self {
        let turning = || windows.iter().filter(|w| w.relative.is_finite());
        let length: f64 = turning().map(|w| w.length).sum();
        let share = |f: &dyn Fn(f64) -> bool| -> f64 {
            match length > 0.0 {
                // `+ 0.0`: the sum of nothing is -0.0
                true => 100.0 * turning().filter(|w| f(w.relative)).map(|w| w.length).sum::<f64>() / length + 0.0,
                false => 0.0,
            }
        };
        let max_at = turning().copied().max_by(|a, b| a.relative.total_cmp(&b.relative));
        Self {
            length,
            milling_time: samples.iter().filter(|s| s.programmed.is_some() && s.ds > 0.0).map(|s| s.dt).sum(),
            job_time: samples.last().map_or(0.0, |s| s.t),
            within_tolerance: share(&|r| (r - 100.0).abs() <= tolerance),
            within_half: share(&|r| (r - 100.0).abs() <= tolerance / 2.0),
            above: share(&|r| r > 100.0 + tolerance),
            below: share(&|r| r < 100.0 - tolerance),
            min: turning().map(|w| w.relative).fold(f64::INFINITY, f64::min),
            max: max_at.map_or(0.0, |w| w.relative),
            max_at,
            stalled: windows.iter().filter(|w| !w.relative.is_finite()).count(),
            // `+ 0.0`: the sum of nothing is -0.0
            rubbing_still: samples.iter().filter(|s| s.is_rubbing_still()).map(|s| s.dt).sum::<f64>() + 0.0,
            speed_error: samples
                .iter()
                .filter_map(|s| s.uniform_speed().map(|u| (s.spindle - u).abs()))
                .fold(0.0, f64::max),
        }
    }

    fn log(&self, mode: SpindleMode, settings: &Settings) {
        let unit = hwa::Contract::SPACE_UNIT_MAGNITUDE;
        hwa::info!(
            "[milling_plot] {}: {:.1} {} milled in {:.2} s (job {:.2} s)",
            mode.title(),
            self.length,
            unit,
            self.milling_time,
            self.job_time
        );
        hwa::info!(
            "[milling_plot] {}: chip load within ±{}% of the programmed: {:.1} % of the length (±{}%: {:.1} %); overloaded {:.1} %, rubbing {:.1} %; min {:.0} %, max {:.0} %",
            mode.code_name(),
            settings.tolerance,
            self.within_tolerance,
            settings.tolerance / 2.0,
            self.within_half,
            self.above,
            self.below,
            self.min,
            self.max
        );
        if let Some(w) = self.max_at {
            hwa::info!(
                "[milling_plot] {}: thickest chip {:.0} % at X{:.2} Y{:.2} (t {:.3} s); spindle off the uniform speed (S·v/F) by {:.1} points at most; {} windows with the spindle stopped; {:.2} s still in the material",
                mode.code_name(),
                w.relative,
                w.x,
                w.y,
                w.t,
                self.speed_error,
                self.stalled,
                self.rubbing_still
            );
        }
    }
}

// ── The report ───────────────────────────────────────────────────────────────────────────────

/// Highest chip load the figures show (%): beyond, as this one
const RELATIVE_CAP: f64 = 300.0;

/// The colors of the chip load (0-200 %): blue (thinner, rubbing), green (as programmed, within the
/// tolerance), orange to dark red (thicker, overload). `tolerance` (%) sets the green band
fn palette(tolerance: f64) -> Vec<(f32, f32, f32, f32)> {
    let band = (tolerance / 200.0).clamp(0.005, 0.2) as f32;
    vec![
        (0.0, 0.05, 0.10, 0.45),
        (0.5 - 2.0 * band, 0.25, 0.55, 0.95),
        (0.5 - band, 0.30, 0.75, 0.30),
        (0.5, 0.15, 0.65, 0.20),
        (0.5 + band, 0.30, 0.75, 0.30),
        (0.5 + 2.0 * band, 1.00, 0.65, 0.10),
        (0.75, 0.85, 0.20, 0.10),
        (1.0, 0.35, 0.00, 0.00),
    ]
}

fn report(samples: &[Sample], windows: &[Window], summary: &Summary, mode: SpindleMode, settings: &Settings) {
    let suffix = mode.suffix();
    write_csv(samples, windows, suffix, settings);
    map_figure(samples, windows, summary, mode, settings);
    time_figure(samples, windows, summary, mode, settings);
}

fn write_csv(samples: &[Sample], windows: &[Window], suffix: &str, settings: &Settings) {
    let write = |name: String, header: &str, rows: &mut dyn Iterator<Item = String>| {
        let result = std::fs::File::create(&name).and_then(|f| {
            let mut w = std::io::BufWriter::new(f);
            writeln!(w, "{}", header)?;
            for row in rows {
                writeln!(w, "{}", row)?;
            }
            w.flush()
        });
        match result {
            Ok(()) => hwa::info!("[milling_plot] Written {}", name.as_str()),
            Err(_e) => hwa::error!("[milling_plot] Unable to write {}: {:?}", name.as_str(), _e),
        }
    };
    let opt = |v: Option<f64>, digits: usize| v.filter(|v| v.is_finite()).map_or(String::new(), |v| format!("{:.*}", digits, v));
    write(
        format!("milling_plot{}.csv", suffix),
        "t_s,dt_s,x,y,z,ds,speed,programmed_speed,spindle_command_pct,spindle_pct,programmed_spindle_pct,uniform_spindle_pct,chip_load_pct,chip_load_per_tooth",
        &mut samples.iter().map(|s| {
            format!(
                "{:.6},{:.6},{:.4},{:.4},{:.4},{:.5},{:.3},{:.3},{:.1},{:.2},{},{},{},{}",
                s.t,
                s.dt,
                s.x,
                s.y,
                s.z,
                s.ds,
                s.v,
                s.feed,
                s.command,
                s.spindle,
                opt(s.programmed, 1),
                opt(s.uniform_speed(), 2),
                opt(s.relative_chip_load(), 2),
                opt(s.programmed.map(|_| settings.chip_load(s.v, s.spindle)), 5),
            )
        }),
    );
    write(
        format!("milling_plot_windows{}.csv", suffix),
        "milled_length,window_length,t_s,x,y,stroke,chip_load_pct",
        &mut windows.iter().map(|w| {
            format!("{:.4},{:.4},{:.6},{:.4},{:.4},{},{:.2}", w.s, w.length, w.t, w.x, w.y, w.stroke, w.relative)
        }),
    );
}

/// The programmed chip load (space units per tooth) of the first cutting sample, for the titles
fn programmed_chip_load(samples: &[Sample], settings: &Settings) -> Option<f64> {
    samples
        .iter()
        .find_map(|s| s.programmed.filter(|_| s.feed > 0.0).map(|p| settings.chip_load(s.feed, p)))
}

/// The milling map: the path colored by the chip load
fn map_figure(samples: &[Sample], windows: &[Window], summary: &Summary, mode: SpindleMode, settings: &Settings) {
    use gnuplot::{AutoOption::Fix, AxesCommon, ColorType, Figure, PaletteType, PlotOption};
    let unit = hwa::Contract::SPACE_UNIT_MAGNITUDE;
    // The travel moves (above the material), broken where the tool cuts (NaN: no line)
    let (mut tx, mut ty) = (Vec::new(), Vec::new());
    let mut last_travel = false;
    for s in samples.iter() {
        let travel = s.programmed.is_none();
        if travel {
            tx.push(s.x);
            ty.push(s.y);
        } else if last_travel {
            tx.push(s.x);
            ty.push(s.y);
            tx.push(f64::NAN);
            ty.push(f64::NAN);
        }
        last_travel = travel;
    }
    // The milled path, window by window, each stroke from its first point
    let (mut ex, mut ey, mut ec) = (Vec::new(), Vec::new(), Vec::new());
    let mut stroke = 0;
    for w in windows.iter() {
        let r = w.relative.min(RELATIVE_CAP);
        if w.stroke != stroke {
            if stroke != 0 {
                ex.push(f64::NAN);
                ey.push(f64::NAN);
                ec.push(f64::NAN);
            }
            stroke = w.stroke;
            // From where the stroke starts
            ex.push(w.from.0);
            ey.push(w.from.1);
            ec.push(r);
        }
        ex.push(w.x);
        ey.push(w.y);
        ec.push(r);
    }
    // The stops in the material with the spindle turning, as points (one per stop)
    let mut still: Vec<(f64, f64)> = Vec::new();
    for s in samples.iter().filter(|s| s.is_rubbing_still()) {
        if still.last() != Some(&(s.x, s.y)) {
            still.push((s.x, s.y));
        }
    }

    let chip = programmed_chip_load(samples, settings)
        .map_or(String::new(), |c| format!(", programmed {:.4} {}/tooth", c, unit));
    let title = format!(
        "Milling map, {}: chip load relative to the programmed (100 % = F/(S·teeth){}, window {} {})\n{:.1} % of the milled length within ±{}%, overloaded {:.1} %, rubbing {:.1} %; thickest {:.0} %",
        mode.title(),
        chip,
        settings.window,
        unit,
        summary.within_tolerance,
        settings.tolerance,
        summary.above,
        summary.below,
        summary.max
    );
    let build = |fg: &mut Figure| {
        let ax = fg.axes2d();
        ax.set_title(&title, &[])
            .set_x_label(&format!("X ({})", unit), &[])
            .set_y_label(&format!("Y ({})", unit), &[])
            .set_aspect_ratio(Fix(1.0))
            .set_palette(PaletteType::Custom(&palette(settings.tolerance)))
            .set_cb_range(Fix(0.0), Fix(200.0))
            .set_cb_label("chip load (% of the programmed)", &[])
            .lines(&tx, &ty, &[PlotOption::Color("gray80".into()), PlotOption::LineWidth(0.5), PlotOption::Caption("travel (above the material)")])
            .lines(
                &ex,
                &ey,
                &[PlotOption::Color(ColorType::VariablePaletteColor(ec.clone())), PlotOption::LineWidth(2.5), PlotOption::Caption("milled")],
            );
        if !still.is_empty() {
            ax.points(
                still.iter().map(|p| p.0),
                still.iter().map(|p| p.1),
                &[PlotOption::Color("black".into()), PlotOption::PointSymbol('O'), PlotOption::PointSize(2.0), PlotOption::Caption("stop in the material (rubbing)")],
            );
        }
    };
    let pdf = format!("milling_plot_map{}.pdf", mode.suffix());
    let mut figure = Figure::new();
    build(&mut figure);
    figure.set_terminal("pdfcairo size 9in,8.5in font ',9'", &pdf);
    match figure.show() {
        Ok(_) => hwa::info!("[milling_plot] Written {}", pdf.as_str()),
        Err(_e) => hwa::error!("[milling_plot] Unable to save {}: {:?}", pdf.as_str(), _e),
    }
    #[cfg(not(test))]
    if instrumentation::plot_layout::show_windows() {
        let mut figure = Figure::new();
        build(&mut figure);
        figure.set_pre_commands("eval sprintf(\"set terminal %s size 1000,950 font ',9'\", GPVAL_TERM)");
        if let Err(_e) = figure.show_and_keep_running() {
            hwa::error!("[milling_plot] Unable to show the map: {:?}", _e)
        }
    }
}

/// Along the time: the speed, the spindle speed, the chip load and its distribution
fn time_figure(samples: &[Sample], windows: &[Window], summary: &Summary, mode: SpindleMode, settings: &Settings) {
    use gnuplot::{AutoOption::Fix, AxesCommon, DashType, FillRegionType, PlotOption};
    let unit = hwa::Contract::SPACE_UNIT_MAGNITUDE;
    let (t0, t1) = settings.zoom.unwrap_or((0.0, summary.job_time.max(1e-3)));
    let shown = |t: f64| t >= t0 && t <= t1;
    let visible: Vec<&Sample> = samples.iter().filter(|s| shown(s.t)).collect();
    let nan_unless = |v: Option<f64>| v.unwrap_or(f64::NAN);
    let t: Vec<f64> = visible.iter().map(|s| s.t).collect();
    let speed: Vec<f64> = visible.iter().map(|s| s.v).collect();
    let feed: Vec<f64> = visible.iter().map(|s| if s.feed > 0.0 { s.feed } else { f64::NAN }).collect();
    let command: Vec<f64> = visible.iter().map(|s| s.command).collect();
    let spindle: Vec<f64> = visible.iter().map(|s| s.spindle).collect();
    let uniform: Vec<f64> = visible.iter().map(|s| nan_unless(s.uniform_speed())).collect();
    let programmed: Vec<f64> = visible.iter().map(|s| nan_unless(s.programmed)).collect();
    // The windows of each stroke, broken between the strokes
    let (mut wt, mut wr) = (Vec::new(), Vec::new());
    let mut stroke = 0;
    for w in windows.iter().filter(|w| shown(w.t)) {
        if w.stroke != stroke && stroke != 0 {
            wt.push(f64::NAN);
            wr.push(f64::NAN);
        }
        stroke = w.stroke;
        wt.push(w.t);
        wr.push(w.relative.min(RELATIVE_CAP));
    }
    // The distribution of the chip load over the milled length (bins of 2.5 %)
    const BIN: f64 = 2.5;
    let bins = (RELATIVE_CAP / BIN) as usize;
    let mut histogram = vec![0.0f64; bins + 1];
    for w in windows.iter().filter(|w| w.relative.is_finite()) {
        let i = ((w.relative / BIN) as usize).min(bins);
        histogram[i] += w.length;
    }
    let total: f64 = histogram.iter().sum::<f64>().max(1e-12);
    let hx: Vec<f64> = (0..=bins).map(|i| (i as f64 + 0.5) * BIN).collect();
    let hy: Vec<f64> = histogram.iter().map(|l| 100.0 * l / total).collect();
    let tol = settings.tolerance;
    let max_speed = speed.iter().chain(feed.iter()).filter(|v| v.is_finite()).fold(1.0f64, |a, b| a.max(*b));
    let chip = programmed_chip_load(samples, settings)
        .map_or(String::new(), |c| format!(" ({:.4} {}/tooth)", c, unit));

    let figure = |layout: &PlotLayout| {
        let mut fg = gnuplot::Figure::new();
        fg.set_multiplot_layout(layout.rows(), layout.columns()).set_title(&format!(
            "Milling, {}: {:.1} % of the milled length within ±{}% of the programmed chip load{}\n{:.1} {} milled in {:.2} s; spindle off the uniform speed (S·v/F) by {:.1} points at most (time constant {} s, lowest speed {} %)",
            mode.title(), summary.within_tolerance, tol, chip, summary.length, unit, summary.milling_time, summary.speed_error,
            settings.tau, settings.min_permille as f64 / 10.0
        ));
        let x_label = "time (s)";
        {
            let ax = fg.axes2d();
            layout.place(ax, 0, "Speed of the path, and the programmed one (F)", &format!("{}/s", unit), x_label);
            ax.set_x_range(Fix(t0), Fix(t1));
            layout.y_range(ax, 0.0, max_speed * 1.1);
            ax.lines(&t, &speed, &[PlotOption::Caption("speed"), PlotOption::Color("#1f77b4".into())])
                .lines(&t, &feed, &[PlotOption::Caption("programmed (F)"), PlotOption::Color("black".into()), PlotOption::LineStyle(DashType::Dash)]);
        }
        {
            let ax = fg.axes2d();
            layout.place(
                ax,
                1,
                &format!(
                    "Spindle speed: commanded, reached, and the one that keeps the chip load as programmed (S·v/F); 100 % = {:.0} rpm",
                    settings.max_rpm
                ),
                "% of full speed",
                x_label,
            );
            ax.set_x_range(Fix(t0), Fix(t1));
            layout.y_range(ax, 0.0, 105.0);
            ax.lines(&t, &programmed, &[PlotOption::Caption("programmed (S)"), PlotOption::Color("gray60".into()), PlotOption::LineStyle(DashType::Dash)])
                .lines(&t, &uniform, &[PlotOption::Caption("uniform (S·v/F)"), PlotOption::Color("#2ca02c".into()), PlotOption::LineWidth(2.5)])
                .lines(&t, &command, &[PlotOption::Caption("commanded"), PlotOption::Color("#ff7f0e".into()), PlotOption::LineStyle(DashType::Dot)])
                .lines(&t, &spindle, &[PlotOption::Caption("reached"), PlotOption::Color("#d62728".into())]);
        }
        {
            let ax = fg.axes2d();
            layout.place(
                ax,
                2,
                &format!(
                    "Chip load along the path (window {} {}): 100 % as programmed, more is an overload, less rubbing (shown up to {:.0} %)",
                    settings.window, unit, RELATIVE_CAP
                ),
                "% of programmed",
                x_label,
            );
            ax.set_x_range(Fix(t0), Fix(t1));
            let hi = wr.iter().filter(|v| v.is_finite()).fold(150.0f64, |a, b| a.max(*b)).min(RELATIVE_CAP);
            layout.y_range(ax, 0.0, hi * 1.05);
            ax.fill_between(
                [t0, t1],
                [100.0 - tol, 100.0 - tol],
                [100.0 + tol, 100.0 + tol],
                &[PlotOption::Color("#c7e9c0".into()), PlotOption::FillRegion(FillRegionType::Between), PlotOption::Caption(&format!("±{}%", tol))],
            )
            .lines([t0, t1], [100.0, 100.0], &[PlotOption::Color("#2ca02c".into()), PlotOption::Caption("programmed")])
            .lines(&wt, &wr, &[PlotOption::Caption("chip load"), PlotOption::Color("#d62728".into())]);
        }
        {
            let ax = fg.axes2d();
            layout.place(
                ax,
                3,
                &format!("Distribution over the milled length ({:.1} % within ±{}%)", summary.within_tolerance, tol),
                "% of the length",
                &format!("chip load (% of programmed; the last bar: {:.0} % or more)", RELATIVE_CAP),
            );
            ax.set_x_range(Fix(0.0), Fix(RELATIVE_CAP + BIN));
            let hi = hy.iter().fold(1.0f64, |a, b| a.max(*b));
            layout.y_range(ax, 0.0, hi * 1.1);
            ax.fill_between(
                [100.0 - tol, 100.0 + tol],
                [0.0, 0.0],
                [hi * 1.1, hi * 1.1],
                &[PlotOption::Color("#c7e9c0".into()), PlotOption::FillRegion(FillRegionType::Between), PlotOption::Caption(&format!("±{}%", tol))],
            )
            .boxes(&hx, &hy, &[PlotOption::Color("#1f77b4".into()), PlotOption::BoxWidth(vec![BIN * 0.9; hx.len()]), PlotOption::Caption("length")]);
        }
        fg
    };
    PlotLayout::output(figure, 4, true, &format!("milling_plot{}.pdf", mode.suffix()));
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings() -> Settings {
        Settings {
            modes: vec![SpindleMode::Adaptive],
            speed: 255,
            min_permille: 300,
            tau: 0.05,
            max_rpm: 24000.0,
            teeth: 2.0,
            cut_z: None,
            window: 0.1,
            tolerance: 10.0,
            zoom: None,
        }
    }

    #[test]
    fn a_pen_job_starts_the_spindle_before_the_first_plunge() {
        let pen = "G28\nG0 F3000. Z2.2\nG0 X10 Y10\nG0 Z1.2 F3000\nG1 X20 Y10 F7000 S0\nG0 Z2.2\nG4\n";
        let job = milling_job(pen, SpindleMode::Adaptive, &Settings { speed: 200, ..settings() });
        assert!(job.pen_job);
        assert!((job.cut_z - 1.7).abs() < 1e-9, "half way between the pen heights");
        assert_eq!(
            job.gcode,
            "G28\nG0 F3000. Z2.2\nG0 X10 Y10\nM4 S200\nG4 P250\nG0 Z1.2 F3000\nG1 X20 Y10 F7000\nG0 Z2.2\nG4\nM5\n",
            "the spindle starts once, spins up, the pen moves are the plunges and retracts, the S words removed"
        );
        let job = milling_job(pen, SpindleMode::Constant, &Settings { tau: 0.0, cut_z: Some(0.0), ..settings() });
        assert!(job.gcode.contains("G0 X10 Y10\nG0 Z1.2"), "never below the surface: never started");
        assert!(!job.gcode.contains("M3"));
        let job = milling_job(pen, SpindleMode::Constant, &Settings { tau: 0.0, ..settings() });
        assert!(job.gcode.contains("M3 S255\nG0 Z1.2"), "no spin-up dwell without inertia");
    }

    #[test]
    fn a_milling_job_keeps_its_speed_and_takes_the_mode() {
        let job = "M4 S128 ; on\nG1 X10 F600\nM3 S64\nM5\n";
        let m = milling_job(job, SpindleMode::Constant, &settings());
        assert!(!m.pen_job);
        assert_eq!(m.cut_z, 0.0);
        assert_eq!(m.gcode, "M3 S128\nG1 X10 F600\nM3 S64\nM5\n");
        let m = milling_job(job, SpindleMode::Adaptive, &Settings { cut_z: Some(-1.0), ..settings() });
        assert_eq!(m.gcode, "M4 S128\nG1 X10 F600\nM4 S64\nM5\n");
        assert_eq!(m.cut_z, -1.0);
    }

    /// M4: the speed follows the motion from the lowest one; M3: the speed all along
    #[test]
    fn the_spindle_speed_follows_the_motion_from_its_lowest_speed() {
        assert_eq!(adaptive_spindle_permille(80, Some(1000), 300), 800, "at the programmed feed: S");
        assert_eq!(adaptive_spindle_permille(80, Some(500), 300), 400, "half the feed: half the speed");
        assert_eq!(adaptive_spindle_permille(80, Some(200), 300), 300, "never below the lowest speed");
        assert_eq!(adaptive_spindle_permille(80, None, 300), 300, "rapids and stops: the lowest speed");
        assert_eq!(adaptive_spindle_permille(20, None, 300), 200, "the lowest speed is capped at S");
        assert_eq!(adaptive_spindle_permille(80, Some(1500), 300), 1000, "capped at full speed");

        let mut spindle = Spindle::new(&Settings { tau: 0.0, ..settings() });
        spindle.window(Some(1000));
        assert_eq!(spindle.command, 0, "no spindle state: off");
        spindle.apply(CutterState::CounterClockwise(80));
        assert_eq!(spindle.command, 300, "M4 starts at its lowest speed");
        spindle.window(Some(750));
        assert_eq!(spindle.command, 600);
        spindle.window(None);
        assert_eq!(spindle.command, 300, "it never stops with the motion");
        spindle.apply(CutterState::Clockwise(60));
        spindle.window(Some(100));
        assert_eq!(spindle.command, 600, "M3: whatever the speed");
        spindle.window(None);
        assert_eq!(spindle.command, 600, "M3: kept over the rapids and stops");
        spindle.apply(CutterState::Off);
        spindle.window(Some(1000));
        assert_eq!(spindle.command, 0, "M5");
    }

    /// The spindle approaches its command as a first order system
    #[test]
    fn the_spindle_follows_its_command_with_inertia() {
        let mut spindle = Spindle::new(&Settings { tau: 0.1, ..settings() });
        spindle.apply(CutterState::Clockwise(100));
        let reached = spindle.advance(0.1);
        assert!((reached - 100.0 * (1.0 - (-1.0f64).exp())).abs() < 1e-9, "63 % after a time constant");
        spindle.advance(1.0);
        assert!(spindle.speed > 99.99);
        let mut ideal = Spindle::new(&Settings { tau: 0.0, ..settings() });
        ideal.apply(CutterState::Clockwise(40));
        assert_eq!(ideal.advance(0.001), 40.0);
    }

    fn sample(t: f64, x: f64, v: f64, spindle: f64, programmed: Option<f64>) -> Sample {
        Sample { t, dt: 0.01, ds: v * 0.01, x, y: 0.0, z: -1.0, v, feed: 10.0, command: spindle, spindle, programmed }
    }

    #[test]
    fn the_chip_load_is_measured_per_window() {
        // 1 mm at the programmed feed and speed, then 1 mm at half the feed and the same speed
        // (M3), a travel, and 1 mm at half the feed and half the speed (M4)
        let mut samples = Vec::new();
        let mut x = 0.0;
        for i in 0..10 {
            x += 0.1;
            samples.push(sample(i as f64 * 0.01, x, 10.0, 50.0, Some(50.0)));
        }
        for i in 0..20 {
            x += 0.05;
            samples.push(sample(0.1 + i as f64 * 0.01, x, 5.0, 50.0, Some(50.0)));
        }
        samples.push(Sample { programmed: None, ..sample(0.31, 5.0, 10.0, 50.0, None) });
        for i in 0..20 {
            x += 0.05;
            samples.push(sample(0.32 + i as f64 * 0.01, x, 5.0, 25.0, Some(50.0)));
        }
        let windows = windows(&samples, 0.1);
        let first: Vec<f64> = windows.iter().filter(|w| w.stroke == 1).map(|w| w.relative).collect();
        assert!(first[..10].iter().all(|r| (r - 100.0).abs() < 1e-6), "as programmed: {:?}", first);
        assert!(first[10..].iter().all(|r| (r - 50.0).abs() < 1e-6), "half the feed: half the chip (rubbing)");
        assert!(windows.iter().filter(|w| w.stroke == 2).all(|w| (w.relative - 100.0).abs() < 1e-6), "the spindle follows the feed");
        assert!((samples[0].relative_chip_load().unwrap() - 100.0).abs() < 1e-9);
        let summary = Summary::new(&samples, &windows, 10.0);
        assert!((summary.length - 3.0).abs() < 1e-6);
        assert!((summary.within_tolerance - 100.0 * 2.0 / 3.0).abs() < 1e-6);
        assert!((summary.below - 100.0 / 3.0).abs() < 1e-6);
        assert_eq!(summary.min, 50.0);
        assert_eq!(summary.stalled, 0);
        // 0.025 mm/tooth: 600 mm/min at 12000 rpm with 2 teeth
        assert!((settings().chip_load(10.0, 50.0) - 0.025).abs() < 1e-12);
    }

    #[test]
    fn a_dwell_in_the_material_rubs_in_place() {
        let still = Sample { ds: 0.0, v: 0.0, feed: 0.0, ..sample(0.0, 0.0, 0.0, 30.0, Some(80.0)) };
        assert!(still.is_rubbing_still());
        assert!(still.relative_chip_load().is_none());
        assert!(!Sample { programmed: None, ..still }.is_rubbing_still());
    }
}
