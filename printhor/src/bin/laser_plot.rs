//! Auxiliary commandline program to check a laser engraving before engraving it: whether every
//! millimeter of the path receives the same energy, whatever the speed of the motion.
//!
//! The job runs through the motion pipeline of the firmware, as in `s_plot`: the planner, the
//! look-ahead chaining and the sampling of each motion profile into step windows. The power the
//! laser emits is computed exactly as the step executor sets it, once per step window:
//!
//! * `M4`, dynamic power: the programmed power scaled by the mean speed of the window relative to
//!   the programmed one (the `F` of the move). The energy per millimeter stays the programmed one
//!   while the motion accelerates, brakes or turns a corner.
//! * `M3`, constant power: the programmed power during every cutting move, whatever the speed. The
//!   slow parts (corners, starts and ends of a stroke) receive more energy: darker marks.
//!
//! The material receives `power · dt` along `speed · dt` of the path: the energy per millimeter is
//! `power / speed`, and the programmed one `S / F`. It is measured over the spot of the laser
//! (`LASER_PLOT_SPOT_MM`): what a point of the material receives while the beam passes. 100 %
//! means a uniform engraving, as programmed.
//!
//! Output, per mode (`-m4`, `-m3`):
//!
//! * `laser_plot_map-<mode>.pdf`: the object as it would be engraved. The path is colored by the
//!   energy per millimeter it receives: green as programmed (within the tolerance), blue less (a
//!   lighter engraving), orange to dark red more (darker, burnt). The travel moves (laser off) are
//!   light gray.
//! * `laser_plot-<mode>.pdf`: along the time, the speed of the path and the programmed one; the
//!   power emitted and the power that would keep the energy per millimeter constant (`S·v/F`); the
//!   energy per millimeter; and its distribution over the engraved length.
//! * `laser_plot-<mode>.csv` (every sample) and `laser_plot_spots-<mode>.csv` (every spot of the
//!   engraved path).
//!
//! The job is `LASER_PLOT_GCODE`, by default the pen test of `s_plot` (`pen-test.gcode`): the same
//! object. A job without laser commands (`M3`/`M4`) is a pen job: its pen moves (Z only) switch the
//! laser, on when the pen goes down and off when it goes up. In a laser job, the `M3`/`M4` commands
//! keep their power and take the mode of the run.
//!
//! Environment:
//! * `LASER_PLOT_GCODE`: the job (default: `pen-test.gcode` of the repository)
//! * `LASER_PLOT_MODE`: `m4`, `m3` or `both` (default: both, M4 then M3)
//! * `LASER_PLOT_POWER`: the power of a pen job, `S` in [0, 255] (default: 255)
//! * `LASER_PLOT_SPOT_MM`: the diameter of the laser spot (default: 0.1)
//! * `LASER_PLOT_TOLERANCE`: the tolerance of a uniform engraving, % (default: 10)
//! * `LASER_PLOT_ZOOM=<t0>,<t1>`: the interval (s) of the time figure (default: the whole job)
//! * `LASER_PLOT_SPEED_XY`, `LASER_PLOT_ACCEL_XY`, `LASER_PLOT_JERK_XY`, `LASER_PLOT_CORNER_DV`:
//!   the motion limits (as `s_plot`, see `instrumentation::machinery::configure_plot_machine`)
//! * `LASER_PLOT_NO_SHOW`: only the files (no window); `LASER_PLOT_WINDOW=<w>x<h>`: its size
//!
//! ```shell
//! cargo run --profile release --bin laser_plot --features laser-plot-bin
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
    laser_plot_main(spawner).await;
}

async fn laser_plot_main(spawner: embassy_executor::Spawner) {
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
    let mut summaries: Vec<(LaserMode, Summary)> = Vec::new();
    for mode in settings.modes.iter().copied() {
        instrumentation::machinery::configure_plot_machine(&c.motion_planner, "LASER_PLOT");
        let (job, pen_job) = laser_job(&source, mode, settings.power);
        if pen_job {
            hwa::info!(
                "[laser_plot] A pen job: the laser goes on (M{} S{}) when the pen goes down, off (M5) when it goes up",
                mode.code(),
                settings.power
            );
        }
        hwa::info!("[laser_plot] Run: {}", mode.title());
        let samples = run_job(&c, &job, settings.spot).await;
        let spots = spots(&samples, settings.spot);
        let summary = Summary::new(&samples, &spots, settings.tolerance);
        summary.log(mode, settings.tolerance);
        report(&samples, &spots, &summary, mode, &settings);
        summaries.push((mode, summary));
    }
    if summaries.len() > 1 {
        for (mode, s) in summaries.iter() {
            hwa::info!(
                "[laser_plot] {}: {:.1} % of the engraved length within ±{}% of the programmed energy per mm (min {:.0} %, max {:.0} %)",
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

/// How the laser power follows the motion (see the module doc)
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum LaserMode {
    /// `M3`
    Constant,
    /// `M4`
    Dynamic,
}

impl LaserMode {
    fn code(&self) -> u8 {
        match self {
            LaserMode::Constant => 3,
            LaserMode::Dynamic => 4,
        }
    }

    fn code_name(&self) -> &'static str {
        match self {
            LaserMode::Constant => "M3",
            LaserMode::Dynamic => "M4",
        }
    }

    fn title(&self) -> &'static str {
        match self {
            LaserMode::Constant => "M3 constant power",
            LaserMode::Dynamic => "M4 dynamic power",
        }
    }

    /// Of the file names
    fn suffix(&self) -> &'static str {
        match self {
            LaserMode::Constant => "-m3",
            LaserMode::Dynamic => "-m4",
        }
    }
}

struct Settings {
    modes: Vec<LaserMode>,
    /// `S` of a pen job, [0, 255]
    power: u32,
    /// Spot diameter (space units)
    spot: f64,
    /// Tolerance of a uniform engraving (%)
    tolerance: f64,
    /// Interval of the time figure (s)
    zoom: Option<(f64, f64)>,
}

impl Settings {
    fn from_env() -> Self {
        let env = |name: &str| std::env::var(name).ok();
        let num = |name: &str| env(name).and_then(|v| v.trim().parse::<f64>().ok());
        let modes = match env("LASER_PLOT_MODE").map(|v| v.trim().to_ascii_lowercase()).as_deref() {
            Some("m3") => vec![LaserMode::Constant],
            Some("m4") => vec![LaserMode::Dynamic],
            _ => vec![LaserMode::Dynamic, LaserMode::Constant],
        };
        let zoom = env("LASER_PLOT_ZOOM").and_then(|v| {
            let (a, b) = v.split_once(',')?;
            let (a, b) = (a.trim().parse::<f64>().ok()?, b.trim().parse::<f64>().ok()?);
            (b > a).then_some((a, b))
        });
        Self {
            modes,
            power: num("LASER_PLOT_POWER").map_or(255, |v| v.clamp(0.0, 255.0) as u32),
            spot: num("LASER_PLOT_SPOT_MM").filter(|v| *v > 0.0).unwrap_or(0.1),
            tolerance: num("LASER_PLOT_TOLERANCE").filter(|v| *v > 0.0).unwrap_or(10.0),
            zoom,
        }
    }
}

/// The G-code to engrave: `LASER_PLOT_GCODE`, or the pen test of the repository (as `s_plot`)
fn load_gcode() -> String {
    let path = std::env::var("LASER_PLOT_GCODE")
        .unwrap_or_else(|_| concat!(env!("CARGO_MANIFEST_DIR"), "/../pen-test.gcode").to_string());
    match std::fs::read_to_string(&path) {
        Ok(text) => {
            hwa::info!("[laser_plot] G-code: {}", path.as_str());
            text
        }
        Err(_e) => {
            hwa::error!("[laser_plot] Unable to read {}: {:?}", path.as_str(), _e);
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

/// The job engraved in `mode`, and whether it was a pen job (see the module doc)
fn laser_job(source: &str, mode: LaserMode, power: u32) -> (String, bool) {
    let is_cutter = |w: &[(char, String)]| {
        matches!(value_of(w, 'M').map(|m| m as i32), Some(3) | Some(4))
    };
    let laser_job = source.lines().any(|l| is_cutter(&words(l)));
    let mut job = String::new();
    if laser_job {
        for line in source.lines() {
            let mut w = words(line);
            if is_cutter(&w) {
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
        return (job, false);
    }
    // A pen job: the pen moves (Z only) switch the laser
    let mut z: Option<f64> = None;
    // The F of a pen move: modal, it applies to the next moves
    let mut pending_f: Option<String> = None;
    for line in source.lines() {
        let w = words(line);
        let g = value_of(&w, 'G').map(|g| g as i32);
        if matches!(g, Some(0) | Some(1)) {
            let draws = w.iter().any(|(l, _)| matches!(l, 'X' | 'Y'));
            if let (Some(new_z), false) = (value_of(&w, 'Z'), draws) {
                match z {
                    Some(old) if new_z < old - 1e-6 => job.push_str(&format!("M{} S{}\n", mode.code(), power)),
                    Some(old) if new_z > old + 1e-6 => job.push_str("M5\n"),
                    _ => {}
                }
                z = Some(new_z);
                if let Some((_, f)) = w.iter().find(|(l, _)| *l == 'F') {
                    pending_f = Some(f.clone());
                }
                continue;
            }
            // A drawing move, without its S words: the firmware ignores them, but a laser
            // controller (GRBL) would take them as the power. With the F of the pen moves before
            // it, when it has none
            let mut w: Vec<(char, String)> = w.into_iter().filter(|(l, _)| *l != 'S').collect();
            if let Some(f) = pending_f.take() {
                if !w.iter().any(|(l, _)| *l == 'F') {
                    w.push(('F', f));
                }
            }
            job.push_str(&line_of(&w));
        } else {
            job.push_str(line);
            job.push('\n');
        }
    }
    job.push_str("M5\n");
    (job, true)
}

/// A power word (`S` of M3, M4) in [0, 255], full power by default, as a percentage [0, 100]
/// (as `GCodeProcessor::power_percent`)
fn power_percent(s: Option<Real>) -> u8 {
    let s = s.and_then(|v| v.to_i32()).unwrap_or(255).clamp(0, 255);
    ((s * 100 + 127) / 255) as u8
}

// ── The simulation ───────────────────────────────────────────────────────────────────────────

/// An interval of the job: a fraction of a step window (the power is the one of its window), or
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
    /// Speed of the path at its end (space units/s)
    v: f64,
    /// Programmed speed of the move (its `F`, space units/s), 0 for a rapid (`G0`) or a dwell
    feed: f64,
    /// Power emitted, % of the full power (as the step executor sets it)
    power: f64,
    /// The programmed power (%, the `S` of M3/M4) when the interval engraves: the laser on and a
    /// cutting move (or a dwell with the laser emitting). None otherwise (travel)
    programmed: Option<f64>,
}

impl Sample {
    /// The energy (% · s) over the interval
    fn energy(&self) -> f64 {
        self.power * self.dt
    }

    /// The energy (% · s) the programmed power at the programmed speed gives to its length
    fn nominal_energy(&self) -> f64 {
        match (self.programmed, self.feed > 0.0) {
            (Some(p), true) => p * self.ds / self.feed,
            _ => 0.0,
        }
    }

    /// A stop (dwell) with the laser emitting: it burns the spot where the head stands
    fn is_burning_still(&self) -> bool {
        self.ds == 0.0 && self.dt > 0.0 && self.power > 0.0
    }

    /// The power that keeps the energy per unit of length constant at the speed (`S·v/F`)
    fn uniform_power(&self) -> Option<f64> {
        match (self.programmed, self.feed > 0.0) {
            (Some(p), true) => Some((p * self.v / self.feed).min(100.0)),
            _ => None,
        }
    }
}

/// The laser as the step executor drives it (see `StepPlanExecutor::apply_laser_power`)
struct Laser {
    /// The cutter state applied (`M3`, `M4`, `M5`), None before any
    cutter: Option<CutterState>,
    /// The power emitted (per mille)
    permille: u16,
}

impl Laser {
    /// A tool action: as `ToolOutputs::apply`, off in dynamic mode until a window sets it
    fn apply(&mut self, cutter: CutterState) {
        self.cutter = Some(cutter);
        self.permille = match cutter {
            CutterState::Clockwise(power) => u16::from(power) * 10,
            _ => 0,
        };
    }

    /// A window starts (`speed_ratio`, see the stepper task) or the motion stops (`stopped`)
    fn window(&mut self, speed_ratio: Option<u16>, stopped: bool) {
        self.permille = match (self.cutter, stopped) {
            (Some(CutterState::CounterClockwise(_)), true) => 0,
            (Some(CutterState::CounterClockwise(power)), false) => {
                controllers::dynamic_power_permille(power, speed_ratio)
            }
            (Some(CutterState::Clockwise(power)), false) => match speed_ratio {
                Some(_) => u16::from(power) * 10,
                None => 0,
            },
            _ => return,
        };
    }

    /// The programmed power (%) while on
    fn programmed(&self) -> Option<f64> {
        match self.cutter {
            Some(CutterState::Clockwise(p) | CutterState::CounterClockwise(p)) if p > 0 => Some(p as f64),
            _ => None,
        }
    }

    fn power(&self) -> f64 {
        self.permille as f64 / 10.0
    }
}

/// Longest interval of a sample (s): the windows are split into intervals of this duration at
/// most, and of half the spot at most
const SAMPLE_DT: f64 = 0.0005;

/// Plans and executes the job as the firmware does (see `s_plot`), recording the laser power along
/// the motion
async fn run_job(c: &instrumentation::machinery::SplotContext, gcode: &str, spot: f64) -> Vec<Sample> {
    let event_bus = c.event_bus.clone();
    let motion_planner = c.motion_planner.clone();
    let gcode_buff = {
        let mut b = instrumentation::gcode::GCodeBuffer::new();
        b.append(gcode);
        b
    };

    // Producer: plans the job while the consumer executes it. M206 shifts the coordinates and
    // M800 J sets the jerk (as `s_plot`); the laser commands are queued with the motion, as the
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
                        processing::GCodeValue::M3(p) => Some(CutterState::Clockwise(power_percent(p.s))),
                        processing::GCodeValue::M4(p) => Some(CutterState::CounterClockwise(power_percent(p.s))),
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
                Err(_e) => hwa::warn!("[laser_plot] G-code skipped: {:?}", _e),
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
        let mut laser = Laser { cutter: None, permille: 0 };
        let mut t = 0.0f64;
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
                            let origin = [CoordSel::X, CoordSel::Y].map(|c| {
                                segment
                                    .src_pos
                                    .get_coord(c)
                                    .or(current.space_pos.get_coord(c))
                                    .map_or(0.0, |v| v.to_f64())
                            });
                            let dir = [CoordSel::X, CoordSel::Y]
                                .map(|c| segment.unit_vector_dir.get_coord(c).map_or(0.0, |v| v.to_f64()));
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
                                laser.window(speed_ratio, false);
                                let (t_end, dt) = (sampler.current_time().to_f64(), sampler.dt().to_f64());
                                let s_end = sampler.current_position().to_f64();
                                let n = ((dt / SAMPLE_DT).ceil() as usize)
                                    .max(((s_end - s_prev) / (spot / 2.0)).ceil() as usize)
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
                                    samples.push(Sample {
                                        t: t_window_start + dt * frac,
                                        dt: dt / n as f64,
                                        ds: (s - s_prev).max(0.0),
                                        x: origin[0] + dir[0] * s,
                                        y: origin[1] + dir[1] * s,
                                        v,
                                        feed: feed.to_f64(),
                                        power: laser.power(),
                                        programmed: laser.programmed().filter(|_| feed.is_defined_positive()),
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
                            hwa::error!("[laser_plot] Unable to compute the motion profile: {:?}", _e);
                        }
                    }
                }
                controllers::motion_control::ExecPlan::Dwell(duration_ms, _channel, _order_num) => {
                    // The head stops: the laser goes off in dynamic mode, stays on in constant
                    // mode (a dwell burns a spot)
                    laser.window(None, true);
                    let dt = duration_ms.unwrap_or(0) as f64 / 1000.0;
                    if dt > 0.0 {
                        t += dt;
                        let (x, y) = samples.last().map_or((0.0, 0.0), |p| (p.x, p.y));
                        let emitting = laser.permille > 0;
                        samples.push(Sample {
                            t,
                            dt,
                            ds: 0.0,
                            x,
                            y,
                            v: 0.0,
                            feed: 0.0,
                            power: laser.power(),
                            programmed: laser.programmed().filter(|_| emitting),
                        });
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
                laser.apply(cutter);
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

/// A spot of the engraved path: the energy its length receives
#[derive(Clone, Copy, Debug)]
struct Spot {
    /// The engraved length at its end (space units)
    s: f64,
    /// Its length (space units): the spot diameter, less at the end of a stroke
    length: f64,
    /// When the beam leaves it (s), and where (space units)
    t: f64,
    x: f64,
    y: f64,
    /// Where the beam enters it (space units)
    from: (f64, f64),
    /// The engraving stroke (a continuous engraved path, between two travels)
    stroke: u32,
    /// The energy per unit of length, % of the programmed one (infinite: energy without motion,
    /// a dwell)
    relative: f64,
}

/// The spots (`spot` long) of the engraved path
fn spots(samples: &[Sample], spot: f64) -> Vec<Spot> {
    let mut spots: Vec<Spot> = Vec::new();
    let (mut s, mut stroke, mut engraving) = (0.0f64, 0u32, false);
    // Where the previous sample ended: where the next one begins
    let mut last = (0.0f64, 0.0f64);
    // The spot being measured: where it begins, its length, energy and nominal energy, and when
    // and where it ends
    type Measure = ((f64, f64), f64, f64, f64, f64, f64, f64);
    let mut current: Option<Measure> = None;
    let flush = |current: &mut Option<Measure>, spots: &mut Vec<Spot>, s: f64, stroke: u32| {
        if let Some((from, length, energy, nominal, t, x, y)) = current.take() {
            if energy > 0.0 || nominal > 0.0 {
                spots.push(Spot {
                    s,
                    length,
                    t,
                    x,
                    y,
                    from,
                    stroke,
                    relative: match nominal > 0.0 {
                        true => 100.0 * energy / nominal,
                        false => f64::INFINITY,
                    },
                });
            }
        }
    };
    for sample in samples {
        if sample.programmed.is_none() {
            if engraving {
                flush(&mut current, &mut spots, s, stroke);
                engraving = false;
            }
            last = (sample.x, sample.y);
            continue;
        }
        if !engraving {
            engraving = true;
            stroke += 1;
        }
        s += sample.ds;
        let c = current.get_or_insert((last, 0.0, 0.0, 0.0, sample.t, sample.x, sample.y));
        c.1 += sample.ds;
        c.2 += sample.energy();
        c.3 += sample.nominal_energy();
        (c.4, c.5, c.6) = (sample.t, sample.x, sample.y);
        last = (sample.x, sample.y);
        if c.1 >= spot {
            flush(&mut current, &mut spots, s, stroke);
        }
    }
    flush(&mut current, &mut spots, s, stroke);
    spots
}

/// The uniformity of an engraving
struct Summary {
    /// Engraved length (space units) and time (s); duration of the job (s)
    length: f64,
    engraving_time: f64,
    job_time: f64,
    /// % of the engraved length within the tolerance, and within half of it
    within_tolerance: f64,
    within_half: f64,
    /// % of the engraved length above (darker) and below (lighter) the tolerance
    above: f64,
    below: f64,
    /// Lowest and highest energy per unit of length (%), the spots of motion only
    min: f64,
    max: f64,
    /// Where the highest is
    max_at: Option<Spot>,
    /// Stops with the laser emitting (dwells in constant power): each one burns the spot where
    /// the head stands (its energy goes to that spot)
    burnt_still: usize,
    /// Largest difference between the power emitted and the power of a uniform engraving (S·v/F),
    /// percentage points
    power_error: f64,
}

impl Summary {
    fn new(samples: &[Sample], spots: &[Spot], tolerance: f64) -> Self {
        let length: f64 = spots.iter().filter(|s| s.relative.is_finite()).map(|s| s.length).sum();
        let share = |f: &dyn Fn(f64) -> bool| -> f64 {
            match length > 0.0 {
                // `+ 0.0`: the sum of nothing is -0.0
                true => {
                    100.0 * spots.iter().filter(|s| s.relative.is_finite() && f(s.relative)).map(|s| s.length).sum::<f64>()
                        / length
                        + 0.0
                }
                false => 0.0,
            }
        };
        let moving = || spots.iter().filter(|s| s.relative.is_finite());
        let max_at = moving().copied().max_by(|a, b| a.relative.total_cmp(&b.relative));
        Self {
            length,
            engraving_time: samples.iter().filter(|s| s.programmed.is_some()).map(|s| s.dt).sum(),
            job_time: samples.last().map_or(0.0, |s| s.t),
            within_tolerance: share(&|r| (r - 100.0).abs() <= tolerance),
            within_half: share(&|r| (r - 100.0).abs() <= tolerance / 2.0),
            above: share(&|r| r > 100.0 + tolerance),
            below: share(&|r| r < 100.0 - tolerance),
            min: moving().map(|s| s.relative).fold(f64::INFINITY, f64::min),
            max: max_at.map_or(0.0, |s| s.relative),
            max_at,
            burnt_still: samples.iter().filter(|s| s.is_burning_still()).count(),
            power_error: samples
                .iter()
                .filter_map(|s| s.uniform_power().map(|u| (s.power - u).abs()))
                .fold(0.0, f64::max),
        }
    }

    fn log(&self, mode: LaserMode, tolerance: f64) {
        let unit = hwa::Contract::SPACE_UNIT_MAGNITUDE;
        hwa::info!(
            "[laser_plot] {}: {:.1} {} engraved in {:.2} s (job {:.2} s)",
            mode.title(),
            self.length,
            unit,
            self.engraving_time,
            self.job_time
        );
        hwa::info!(
            "[laser_plot] {}: energy per {} within ±{}% of the programmed: {:.1} % of the length (±{}%: {:.1} %); darker {:.1} %, lighter {:.1} %; min {:.0} %, max {:.0} %",
            mode.code_name(),
            unit,
            tolerance,
            self.within_tolerance,
            tolerance / 2.0,
            self.within_half,
            self.above,
            self.below,
            self.min,
            self.max
        );
        if let Some(s) = self.max_at {
            hwa::info!(
                "[laser_plot] {}: darkest spot {:.0} % at X{:.2} Y{:.2} (t {:.3} s); emitted power off the uniform one (S·v/F) by {:.1} points at most; {} stops with the laser on (burnt spots)",
                mode.code_name(),
                s.relative,
                s.x,
                s.y,
                s.t,
                self.power_error,
                self.burnt_still
            );
        }
    }
}

// ── The report ───────────────────────────────────────────────────────────────────────────────

/// Highest energy per unit of length the figures show (%): beyond, as this one
const RELATIVE_CAP: f64 = 300.0;

/// The colors of the energy per unit of length (0-200 %): blue (lighter), green (as programmed,
/// within the tolerance), orange to dark red (darker, burnt). `tolerance` (%) sets the green band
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

fn report(samples: &[Sample], spots: &[Spot], summary: &Summary, mode: LaserMode, settings: &Settings) {
    let suffix = mode.suffix();
    write_csv(samples, spots, suffix);
    map_figure(samples, spots, summary, mode, settings);
    time_figure(samples, spots, summary, mode, settings);
}

fn write_csv(samples: &[Sample], spots: &[Spot], suffix: &str) {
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
            Ok(()) => hwa::info!("[laser_plot] Written {}", name.as_str()),
            Err(_e) => hwa::error!("[laser_plot] Unable to write {}: {:?}", name.as_str(), _e),
        }
    };
    write(
        format!("laser_plot{}.csv", suffix),
        "t_s,dt_s,x,y,ds,speed,programmed_speed,power_pct,programmed_power_pct,uniform_power_pct",
        &mut samples.iter().map(|s| {
            format!(
                "{:.6},{:.6},{:.4},{:.4},{:.5},{:.3},{:.3},{:.1},{},{}",
                s.t,
                s.dt,
                s.x,
                s.y,
                s.ds,
                s.v,
                s.feed,
                s.power,
                s.programmed.map_or(String::new(), |p| format!("{:.1}", p)),
                s.uniform_power().map_or(String::new(), |p| format!("{:.2}", p)),
            )
        }),
    );
    write(
        format!("laser_plot_spots{}.csv", suffix),
        "engraved_length,spot_length,t_s,x,y,stroke,energy_per_length_pct",
        &mut spots.iter().map(|s| {
            format!("{:.4},{:.4},{:.6},{:.4},{:.4},{},{:.2}", s.s, s.length, s.t, s.x, s.y, s.stroke, s.relative)
        }),
    );
}

/// The engraving map: the path colored by the energy per unit of length
fn map_figure(samples: &[Sample], spots: &[Spot], summary: &Summary, mode: LaserMode, settings: &Settings) {
    use gnuplot::{AutoOption::Fix, AxesCommon, ColorType, Figure, PaletteType, PlotOption};
    let unit = hwa::Contract::SPACE_UNIT_MAGNITUDE;
    // The travel moves (laser off), broken where the laser engraves (NaN: no line)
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
    // The engraved path, spot by spot, each stroke from its first point
    let (mut ex, mut ey, mut ec) = (Vec::new(), Vec::new(), Vec::new());
    let mut stroke = 0;
    for s in spots.iter().filter(|s| s.relative.is_finite()) {
        if s.stroke != stroke {
            if stroke != 0 {
                ex.push(f64::NAN);
                ey.push(f64::NAN);
                ec.push(f64::NAN);
            }
            stroke = s.stroke;
            // From where the stroke starts
            ex.push(s.from.0);
            ey.push(s.from.1);
            ec.push(s.relative.min(RELATIVE_CAP));
        }
        ex.push(s.x);
        ey.push(s.y);
        ec.push(s.relative.min(RELATIVE_CAP));
    }
    // The stops with the laser emitting (dwells), as points
    let burnt: Vec<&Sample> = samples.iter().filter(|s| s.is_burning_still()).collect();

    let title = format!(
        "Engraving map, {}: energy per {} relative to the programmed (100 % = S/F, spot {} {})\n{:.1} % of the engraved length within ±{}%, darker {:.1} %, lighter {:.1} %; darkest {:.0} %",
        mode.title(),
        unit,
        settings.spot,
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
            .set_cb_label(&format!("energy per {} (% of the programmed)", unit), &[])
            .lines(&tx, &ty, &[PlotOption::Color("gray80".into()), PlotOption::LineWidth(0.5), PlotOption::Caption("travel (laser off)")])
            .lines(
                &ex,
                &ey,
                &[PlotOption::Color(ColorType::VariablePaletteColor(ec.clone())), PlotOption::LineWidth(2.5), PlotOption::Caption("engraved")],
            );
        if !burnt.is_empty() {
            ax.points(
                burnt.iter().map(|s| s.x),
                burnt.iter().map(|s| s.y),
                &[PlotOption::Color("black".into()), PlotOption::PointSymbol('O'), PlotOption::PointSize(2.0), PlotOption::Caption("stop with the laser on (burnt)")],
            );
        }
    };
    let pdf = format!("laser_plot_map{}.pdf", mode.suffix());
    let mut figure = Figure::new();
    build(&mut figure);
    figure.set_terminal("pdfcairo size 9in,8.5in font ',9'", &pdf);
    match figure.show() {
        Ok(_) => hwa::info!("[laser_plot] Written {}", pdf.as_str()),
        Err(_e) => hwa::error!("[laser_plot] Unable to save {}: {:?}", pdf.as_str(), _e),
    }
    #[cfg(not(test))]
    if instrumentation::plot_layout::show_windows() {
        let mut figure = Figure::new();
        build(&mut figure);
        figure.set_pre_commands("eval sprintf(\"set terminal %s size 1000,950 font ',9'\", GPVAL_TERM)");
        if let Err(_e) = figure.show_and_keep_running() {
            hwa::error!("[laser_plot] Unable to show the map: {:?}", _e)
        }
    }
}

/// Along the time: the speed, the power, the energy per unit of length and its distribution
fn time_figure(samples: &[Sample], spots: &[Spot], summary: &Summary, mode: LaserMode, settings: &Settings) {
    use gnuplot::{AutoOption::Fix, AxesCommon, DashType, FillRegionType, PlotOption};
    let unit = hwa::Contract::SPACE_UNIT_MAGNITUDE;
    let (t0, t1) = settings.zoom.unwrap_or((0.0, summary.job_time.max(1e-3)));
    let shown = |t: f64| t >= t0 && t <= t1;
    let visible: Vec<&Sample> = samples.iter().filter(|s| shown(s.t)).collect();
    let nan_unless = |v: Option<f64>| v.unwrap_or(f64::NAN);
    let t: Vec<f64> = visible.iter().map(|s| s.t).collect();
    let speed: Vec<f64> = visible.iter().map(|s| s.v).collect();
    let feed: Vec<f64> = visible.iter().map(|s| if s.feed > 0.0 { s.feed } else { f64::NAN }).collect();
    let power: Vec<f64> = visible.iter().map(|s| s.power).collect();
    let uniform: Vec<f64> = visible.iter().map(|s| nan_unless(s.uniform_power())).collect();
    let programmed: Vec<f64> = visible.iter().map(|s| nan_unless(s.programmed)).collect();
    let spots_shown: Vec<&Spot> = spots.iter().filter(|s| shown(s.t) && s.relative.is_finite()).collect();
    // The spots of each stroke, broken between the strokes
    let (mut st, mut sr) = (Vec::new(), Vec::new());
    let mut stroke = 0;
    for s in spots_shown.iter() {
        if s.stroke != stroke && stroke != 0 {
            st.push(f64::NAN);
            sr.push(f64::NAN);
        }
        stroke = s.stroke;
        st.push(s.t);
        sr.push(s.relative.min(RELATIVE_CAP));
    }
    // The distribution of the energy per unit of length over the engraved length (bins of 2.5 %)
    const BIN: f64 = 2.5;
    let bins = (RELATIVE_CAP / BIN) as usize;
    let mut histogram = vec![0.0f64; bins + 1];
    for s in spots.iter().filter(|s| s.relative.is_finite()) {
        let i = ((s.relative / BIN) as usize).min(bins);
        histogram[i] += s.length;
    }
    let total: f64 = histogram.iter().sum::<f64>().max(1e-12);
    let hx: Vec<f64> = (0..=bins).map(|i| (i as f64 + 0.5) * BIN).collect();
    let hy: Vec<f64> = histogram.iter().map(|l| 100.0 * l / total).collect();
    let tol = settings.tolerance;
    let max_speed = speed.iter().chain(feed.iter()).filter(|v| v.is_finite()).fold(1.0f64, |a, b| a.max(*b));

    let figure = |layout: &PlotLayout| {
        let mut fg = gnuplot::Figure::new();
        fg.set_multiplot_layout(layout.rows(), layout.columns()).set_title(&format!(
            "Laser engraving, {}: {:.1} % of the engraved length within ±{}% of the programmed energy per {}\n{:.1} {} engraved in {:.2} s; power off the uniform one (S·v/F) by {:.1} points at most",
            mode.title(), summary.within_tolerance, tol, unit, summary.length, unit, summary.engraving_time, summary.power_error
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
                "Laser power: emitted, and the one that keeps the energy per length as programmed (S·v/F)",
                "% of full power",
                x_label,
            );
            ax.set_x_range(Fix(t0), Fix(t1));
            layout.y_range(ax, 0.0, 105.0);
            ax.lines(&t, &programmed, &[PlotOption::Caption("programmed (S)"), PlotOption::Color("gray60".into()), PlotOption::LineStyle(DashType::Dash)])
                .lines(&t, &uniform, &[PlotOption::Caption("uniform (S·v/F)"), PlotOption::Color("#2ca02c".into()), PlotOption::LineWidth(2.5)])
                .lines(&t, &power, &[PlotOption::Caption("emitted"), PlotOption::Color("#d62728".into())]);
        }
        {
            let ax = fg.axes2d();
            layout.place(
                ax,
                2,
                &format!(
                    "Energy per {} along the path (spot {} {}): 100 % as programmed, more is darker (shown up to {:.0} %)",
                    unit, settings.spot, unit, RELATIVE_CAP
                ),
                "% of programmed",
                x_label,
            );
            ax.set_x_range(Fix(t0), Fix(t1));
            let hi = sr.iter().filter(|v| v.is_finite()).fold(150.0f64, |a, b| a.max(*b)).min(RELATIVE_CAP);
            layout.y_range(ax, 0.0, hi * 1.05);
            ax.fill_between(
                [t0, t1],
                [100.0 - tol, 100.0 - tol],
                [100.0 + tol, 100.0 + tol],
                &[PlotOption::Color("#c7e9c0".into()), PlotOption::FillRegion(FillRegionType::Between), PlotOption::Caption(&format!("±{}%", tol))],
            )
            .lines([t0, t1], [100.0, 100.0], &[PlotOption::Color("#2ca02c".into()), PlotOption::Caption("programmed")])
            .lines(&st, &sr, &[PlotOption::Caption("energy per length"), PlotOption::Color("#d62728".into())]);
        }
        {
            let ax = fg.axes2d();
            layout.place(
                ax,
                3,
                &format!("Distribution over the engraved length ({:.1} % within ±{}%)", summary.within_tolerance, tol),
                "% of the length",
                &format!("energy per {} (% of programmed; the last bar: {:.0} % or more)", unit, RELATIVE_CAP),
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
    PlotLayout::output(figure, 4, true, &format!("laser_plot{}.pdf", mode.suffix()));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pen_job_switches_the_laser_with_the_pen() {
        let pen = "G28\nG0 F3000. Z2.2\nG0 X10 Y10\nG0 Z1.2 F3000\nG1 X20 Y10 F7000 S0\nG0 Z2.2\nG4\n";
        let (job, pen_job) = laser_job(pen, LaserMode::Dynamic, 200);
        assert!(pen_job);
        // The first pen move only sets the height (up); its F applies to the next move
        assert_eq!(
            job,
            "G28\nG0 X10 Y10 F3000.\nM4 S200\nG1 X20 Y10 F7000\nM5\nG4\nM5\n",
            "pen down: on, pen up: off, the S words removed"
        );
        let (job, _) = laser_job(pen, LaserMode::Constant, 255);
        assert!(job.contains("M3 S255\nG1 X20 Y10 F7000\n"));
    }

    #[test]
    fn a_laser_job_keeps_its_power_and_takes_the_mode() {
        let laser = "M4 S128 ; on\nG1 X10 F600\nM3 S64\nM5\n";
        let (job, pen_job) = laser_job(laser, LaserMode::Constant, 255);
        assert!(!pen_job);
        assert_eq!(job, "M3 S128\nG1 X10 F600\nM3 S64\nM5\n");
        let (job, _) = laser_job(laser, LaserMode::Dynamic, 255);
        assert_eq!(job, "M4 S128\nG1 X10 F600\nM4 S64\nM5\n");
    }

    #[test]
    fn the_words_skip_the_comments() {
        let w = words("g1 x1.5 (comment X9) Y-2 ; F100");
        assert_eq!(
            w,
            vec![('G', "1".to_string()), ('X', "1.5".to_string()), ('Y', "-2".to_string())]
        );
        assert_eq!(value_of(&w, 'Y'), Some(-2.0));
        assert_eq!(power_percent(Some(Real::from_f32(128.0))), 50);
        assert_eq!(power_percent(None), 100);
    }

    /// The laser power as the step executor sets it
    #[test]
    fn the_laser_follows_the_step_executor() {
        let mut laser = Laser { cutter: None, permille: 0 };
        laser.window(Some(500), false);
        assert_eq!(laser.permille, 0, "no cutter state: nothing");
        // M4: off until a window sets it, then the power times the speed ratio, off when stopped
        laser.apply(CutterState::CounterClockwise(80));
        assert_eq!(laser.permille, 0);
        laser.window(Some(500), false);
        assert_eq!(laser.permille, controllers::dynamic_power_permille(80, Some(500)));
        assert_eq!(laser.permille, 400);
        laser.window(None, false);
        assert_eq!(laser.permille, 0, "M4: off over a rapid");
        laser.window(Some(1000), false);
        laser.window(None, true);
        assert_eq!(laser.permille, 0, "M4: off when the motion stops");
        // M3: the power over the cutting moves, off over the rapids, kept while stopped
        laser.apply(CutterState::Clockwise(60));
        assert_eq!(laser.permille, 600);
        laser.window(Some(100), false);
        assert_eq!(laser.permille, 600, "M3: whatever the speed");
        laser.window(None, true);
        assert_eq!(laser.permille, 600, "M3: on while stopped (a dwell burns)");
        laser.window(None, false);
        assert_eq!(laser.permille, 0, "M3: off over a rapid");
        laser.apply(CutterState::Off);
        laser.window(Some(1000), false);
        assert_eq!(laser.permille, 0, "M5");
    }

    fn sample(t: f64, x: f64, v: f64, power: f64, programmed: Option<f64>) -> Sample {
        Sample { t, dt: 0.01, ds: v * 0.01, x, y: 0.0, v, feed: 10.0, power, programmed }
    }

    #[test]
    fn the_energy_per_length_is_measured_per_spot() {
        // 1 mm at the programmed speed and power, then 1 mm at half the speed and the same power
        // (M3), a travel, and 1 mm at half the speed and half the power (M4)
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
        samples.push(Sample { programmed: None, power: 0.0, ..sample(0.31, 5.0, 10.0, 0.0, None) });
        for i in 0..20 {
            x += 0.05;
            samples.push(sample(0.32 + i as f64 * 0.01, x, 5.0, 25.0, Some(50.0)));
        }
        let spots = spots(&samples, 0.1);
        let first: Vec<f64> = spots.iter().filter(|s| s.stroke == 1).map(|s| s.relative).collect();
        assert!(first[..10].iter().all(|r| (r - 100.0).abs() < 1e-6), "as programmed: {:?}", first);
        assert!(first[10..].iter().all(|r| (r - 200.0).abs() < 1e-6), "half the speed: twice the energy");
        assert!(spots.iter().filter(|s| s.stroke == 2).all(|s| (s.relative - 100.0).abs() < 1e-6), "the power follows the speed");
        let summary = Summary::new(&samples, &spots, 10.0);
        assert!((summary.length - 3.0).abs() < 1e-6);
        assert!((summary.within_tolerance - 100.0 * 2.0 / 3.0).abs() < 1e-6);
        assert!((summary.above - 100.0 / 3.0).abs() < 1e-6);
        assert_eq!(summary.max, 200.0);
        assert_eq!(summary.burnt_still, 0);
    }
}
