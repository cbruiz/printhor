//! The MCU bench of Verify and adjust (advanced view, with the `motion-metrics` or `mcu-bench`
//! features): the moves it runs (no extrusion), the reports it reads (`M800`: the motion execution
//! metrics, `M801`: the on-target micro-benchmarks) and what they mean for the limits of the
//! machine (speed, acceleration and jerk) and the timing of the build (step clock, sampling).
//!
//! The capacity of the MCU comes from the costs it measured on itself (the step interrupt, the
//! planning, the motion profile and the interpolation of each move), not from how the moves of the
//! test went: these come through the USB serial line, one line after the `ok` of the last, which may
//! starve the queue on its own. The times of `M800` are wall-clock: the step interrupt that preempts
//! the planner and the stepper task is already in them. Those of `M801` are CPU time (the executor
//! blocked, the machine parked): the interrupt load is taken away from the CPU they share.

use crate::geometry::GeometryLayout;
use crate::settings::gcode_number as n;
use crate::verify::{SPEED_TEST_Z, speed_square, speed_test_z_stroke};
use std::collections::BTreeMap;

/// The longest chord of the curve of the test when it is sent as lines (no `G2`): about what a
/// slicer sends along a curve
pub const CURVE_CHORD_MM: f64 = 1.0;

/// The timing of a build: the step clock (Hz: at most one step per tick and motor), the sampling
/// frequency of the micro-segments (Hz), the move queue (planner) and the step window queue
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Timing {
    pub clock: f64,
    pub sampling: f64,
    pub queue: Option<f64>,
    pub windows: Option<f64>,
}

impl Timing {
    /// The period of the step clock (µs)
    pub fn tick_us(&self) -> f64 {
        1e6 / self.clock
    }

    /// The period of a step window (µs)
    pub fn window_us(&self) -> f64 {
        1e6 / self.sampling
    }

    pub fn is_valid(&self) -> bool {
        self.clock > 0.0 && self.sampling > 0.0
    }
}

/// The figures of `M800` (motion-metrics), as `section.key` (units dropped): `isr.load`,
/// `lock.avg`, `segments.eff`... The section of a figure is the last bare word before it
/// (`stepper profile avg=3us max=5us interp avg=...`: `profile.avg`, `profile.max`, `interp.avg`)
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Metrics(pub BTreeMap<String, f64>);

impl Metrics {
    pub fn get(&self, key: &str) -> Option<f64> {
        self.0.get(key).copied()
    }

    /// The timing the board reports (`echo:M800 timing clock=40000Hz sampling=125Hz ...`)
    pub fn timing(&self) -> Option<Timing> {
        let t = Timing {
            clock: self.get("timing.clock")?,
            sampling: self.get("timing.sampling")?,
            queue: self.get("timing.queue"),
            windows: self.get("timing.windows"),
        };
        t.is_valid().then_some(t)
    }
}

/// The leading number of a figure (`12.5%`, `840us`, `3mm/s` → 12.5, 840, 3)
fn leading_number(text: &str) -> Option<f64> {
    let end = text.find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-')).unwrap_or(text.len());
    text[..end].parse().ok()
}

/// Reads the reply of `M800` (`echo:M800 isr ticks=12 load=3.4% max=9us ...` lines). `None` when it
/// has no figure (a build without `motion-metrics` says so instead)
pub fn parse_m800<S: AsRef<str>>(lines: &[S]) -> Option<Metrics> {
    let mut figures = BTreeMap::new();
    for line in lines {
        let Some(rest) = line.as_ref().trim().strip_prefix("echo:M800 ") else { continue };
        let mut section = String::new();
        for token in rest.split_whitespace() {
            match token.split_once('=') {
                Some((key, value)) => {
                    if let Some(v) = leading_number(value) {
                        let key = if section.is_empty() { key.to_string() } else { format!("{section}.{key}") };
                        figures.insert(key, v);
                    }
                }
                // `starved_gaps=3 (12ms)`: the time of the gaps
                None if token.starts_with('(') => {
                    if let Some(v) = leading_number(token.trim_start_matches('(')) {
                        figures.insert(format!("{section}.starved_ms"), v);
                    }
                }
                None => section = token.trim_end_matches(':').to_string(),
            }
        }
    }
    (!figures.is_empty()).then_some(Metrics(figures))
}

/// A micro-benchmark of `M801`: `echo:M801 f32 mul: 812 ns/op`
#[derive(Clone, Debug, PartialEq)]
pub struct Bench {
    pub name: String,
    pub value: f64,
    pub unit: String,
}

/// Reads the reply of `M801` (empty when the build has no `mcu-bench`)
pub fn parse_m801<S: AsRef<str>>(lines: &[S]) -> Vec<Bench> {
    lines
        .iter()
        .filter_map(|line| {
            let rest = line.as_ref().trim().strip_prefix("echo:M801 ")?;
            let (name, figure) = rest.rsplit_once(": ")?;
            let mut words = figure.split_whitespace();
            let value = words.next()?.parse().ok()?;
            Some(Bench { name: name.to_string(), value, unit: words.collect::<Vec<_>>().join(" ") })
        })
        .collect()
}

fn bench(benches: &[Bench], name: &str) -> Option<f64> {
    benches.iter().find(|b| b.name == name).map(|b| b.value).filter(|v| *v > 0.0)
}

/// The timing the board reports in `M801` (`echo:M801 step clock: 40000 Hz`, `sampling: 125 Hz`)
pub fn bench_timing(benches: &[Bench]) -> Option<Timing> {
    let t = Timing { clock: bench(benches, "step clock")?, sampling: bench(benches, "sampling")?, queue: None, windows: None };
    t.is_valid().then_some(t)
}

/// A capability of the reply of `M115` (`Cap:ARCS:1`): `None` when not reported
pub fn capability<S: AsRef<str>>(lines: &[S], name: &str) -> Option<bool> {
    lines.iter().find_map(|line| {
        let rest = line.as_ref().trim().strip_prefix("Cap:")?;
        let (key, value) = rest.split_once(':')?;
        (key == name).then(|| value.trim() == "1")
    })
}

/// The moves of the bench, without extruding, from the center of the travel at [SPEED_TEST_Z]:
/// three squares (`half` mm each side) and their diagonals at the top speeds of X and Y (`xy`,
/// mm/s: the step rate), a curve of short segments at the lower of both (the planner: two circles
/// of radius `half` with `G2` when the build has arcs, the board cuts them, otherwise one sent as
/// lines of [CURVE_CHORD_MM] at most), with `z` (its speed in mm/s and the stroke) three strokes up
/// and down; back at the center
pub fn bench_moves(layout: &GeometryLayout, half: f64, xy: [f64; 2], z: Option<(f64, f64)>, arcs: bool) -> Vec<String> {
    let square = speed_square(layout, half);
    let c = layout.travel_center();
    let feed = |mm_s: f64| n(mm_s * 60.0);
    let line = |p: [f64; 2], mm_s: f64| format!("G1 X{} Y{} F{}", n(p[0]), n(p[1]), feed(mm_s));
    let center = format!("G1 X{} Y{} F3000", n(c[0]), n(c[1]));
    let slower = xy[0].min(xy[1]);
    let mut moves = vec!["G90".to_string(), format!("G1 Z{} F300", n(SPEED_TEST_Z)), center.clone()];
    for _ in 0..3 {
        moves.push(line(square[0], slower));
        for k in 1..=4 {
            moves.push(line(square[k % 4], xy[(k - 1) % 2]));
        }
        moves.push(line(square[2], slower));
        moves.push(line(square[0], slower));
    }
    // The curve, clockwise from its right end
    let start = [c[0] + half, c[1]];
    moves.push(line(start, slower));
    if arcs {
        for _ in 0..2 {
            moves.push(format!("G2 X{} Y{} I{} J0 F{}", n(start[0]), n(start[1]), n(-half), feed(slower)));
        }
    } else {
        let chords = (std::f64::consts::TAU * half / CURVE_CHORD_MM).ceil().max(8.0) as usize;
        for k in 1..=chords {
            let a = std::f64::consts::TAU * k as f64 / chords as f64;
            moves.push(line([c[0] + half * a.cos(), c[1] - half * a.sin()], slower));
        }
    }
    if let Some((speed, stroke)) = z {
        for _ in 0..3 {
            moves.push(format!("G1 Z{} F{}", n(SPEED_TEST_Z + stroke), feed(speed)));
            moves.push(format!("G1 Z{} F{}", n(SPEED_TEST_Z), feed(speed)));
        }
    }
    moves.push(center);
    moves.push("M400".to_string());
    moves
}

/// The side of the squares of the bench (and the radius of its curve): as the speed test
pub fn bench_half(layout: &GeometryLayout) -> f64 {
    (layout.world_size[0].min(layout.world_size[1]) / 4.0).max(10.0)
}

/// The Z strokes of the bench (as the speed test)
pub fn bench_z_stroke(layout: &GeometryLayout) -> Option<f64> {
    speed_test_z_stroke(layout)
}

/// An axis as the board runs it: steps per mm (`M92`), top speed (mm/s, `M203`), acceleration
/// (mm/s², `M201`) and jerk (mm/s³, `M800`)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axis {
    pub name: char,
    pub steps_per_mm: f64,
    pub speed: f64,
    pub accel: f64,
    pub jerk: f64,
}

/// How a figure stands
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    Ok,
    Warn,
    Bad,
}

/// A line of the report: what, the figure measured (or computed), what it is compared with, and
/// what to do when it is not right (empty when it is)
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    pub what: String,
    pub measured: String,
    pub against: String,
    pub level: Level,
    pub advice: String,
}

/// The report of the bench
#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub rows: Vec<Row>,
    /// The worst level of the rows
    pub level: Level,
    /// The moves per second the MCU can plan and profile with the CPU left by the step interrupt
    /// and the interpolation
    pub moves_per_s: Option<f64>,
    /// The shortest segment that keeps the top speed of X and Y (mm)
    pub shortest_mm: Option<f64>,
}

impl Report {
    /// The verdict, in words
    pub fn verdict(&self) -> String {
        let capacity = match (self.moves_per_s, self.shortest_mm) {
            (Some(m), Some(s)) => crate::t!(" It plans {moves} moves/s: at the top speed, segments down to {mm} mm keep it.", moves = format!("{m:.0}"), mm = mm(s)),
            _ => String::new(),
        };
        match self.level {
            Level::Ok => crate::t!("The MCU keeps up with these limits.") + &capacity,
            Level::Warn => crate::t!("The MCU keeps up, with little margin: see the marked lines.") + &capacity,
            Level::Bad => crate::t!("The MCU limits the motion at these settings: see the marked lines.") + &capacity,
        }
    }
}

/// A length in mm: two decimals, three below 0.1 mm
fn mm(v: f64) -> String {
    match v {
        v if v >= 0.1 => format!("{v:.2}"),
        v if v >= 0.001 => format!("{v:.3}"),
        _ => "< 0.001".to_string(),
    }
}

fn pct(v: f64) -> String {
    format!("{v:.1}%")
}

fn us(v: f64) -> String {
    match v < 10.0 {
        true => format!("{v:.2} µs"),
        false => format!("{v:.0} µs"),
    }
}

/// The time an S-curve takes from rest to `speed` with `accel` and `jerk` (s), and the part of it
/// spent changing the acceleration (each jerk phase, s)
pub fn ramp_times(speed: f64, accel: f64, jerk: f64) -> Option<(f64, f64)> {
    if speed <= 0.0 || accel <= 0.0 || jerk <= 0.0 {
        return None;
    }
    // The acceleration reaches its maximum (a trapezoid of acceleration), or not (a triangle)
    if speed * jerk >= accel * accel {
        Some((speed / accel + accel / jerk, accel / jerk))
    } else {
        let tj = (speed / jerk).sqrt();
        Some((2.0 * tj, tj))
    }
}

/// What the measures mean for the MCU at the limits of the board (`axes`) and the timing of the
/// build. `metrics` from `M800` after the moves of [bench_moves] (reset before them: `M800 S0`),
/// `benches` from `M801`. A Core-XY machine drives one motor at √2 times the speed of a diagonal
pub fn analyze(timing: &Timing, axes: &[Axis], core_xy: bool, metrics: Option<&Metrics>, benches: &[Bench]) -> Report {
    let mut rows = Vec::new();
    let tick = timing.tick_us();
    let window = timing.window_us();
    let figure = |key: &str| metrics.and_then(|m| m.get(key));

    // The step rate of each axis at its top speed: one step per tick at most
    for axis in axes {
        let factor = if core_xy && matches!(axis.name, 'X' | 'Y') { std::f64::consts::SQRT_2 } else { 1.0 };
        let rate = axis.speed * axis.steps_per_mm * factor;
        if rate <= 0.0 {
            continue;
        }
        let share = rate / timing.clock;
        let level = match share {
            s if s > 1.0 => Level::Bad,
            s if s > 0.8 => Level::Warn,
            _ => Level::Ok,
        };
        rows.push(Row {
            what: crate::t!("{axis} step rate at {speed} mm/s ({steps} steps/mm)", axis = axis.name, speed = n(axis.speed), steps = n(axis.steps_per_mm)),
            measured: format!("{rate:.0} steps/s"),
            against: crate::t!("{share} of the {clock} Hz step clock", share = pct(share * 100.0), clock = n(timing.clock)),
            level,
            advice: match level {
                Level::Ok => String::new(),
                _ => crate::t!(
                    "The motor tops out at {top} mm/s{diagonal}: lower the top speed or the microsteps, or raise the step clock if the step interrupt has room.",
                    top = format!("{:.0}", timing.clock / (axis.steps_per_mm * factor)),
                    diagonal = if factor > 1.0 { crate::t!(" (Core-XY diagonal)") } else { String::new() }
                ),
            },
        });
    }

    // The step interrupt: its longest run within its tick, its share of the CPU
    let isr_load = figure("isr.load").map(|l| l / 100.0);
    if let Some(max) = figure("isr.max") {
        let share = max / tick;
        let load = isr_load.unwrap_or(0.0);
        let level = if share >= 1.0 {
            Level::Bad
        } else if share > 0.5 || load > 0.5 {
            Level::Warn
        } else {
            Level::Ok
        };
        rows.push(Row {
            what: crate::t!("Step interrupt"),
            measured: crate::t!("up to {max}, {load} of the CPU", max = us(max), load = pct(load * 100.0)),
            against: crate::t!("its tick: {tick} ({share} used at most)", tick = us(tick), share = pct(share * 100.0)),
            level,
            advice: match level {
                Level::Bad => crate::t!("A tick runs longer than its period: the steps come late. Lower the step clock."),
                Level::Warn => crate::t!("Little room left for the rest (planner, stepper task, host): lower the step clock if the other lines are tight."),
                Level::Ok => String::new(),
            },
        });
    }

    // The windows on time: none missing while moving
    if let (Some(episodes), Some(ms)) = (figure("isr.episodes"), figure("isr.stalls")) {
        let level = if episodes > 0.0 { Level::Bad } else { Level::Ok };
        rows.push(Row {
            what: crate::t!("Step windows on time"),
            measured: crate::t!("{n} stalls ({ms} ms)", n = episodes, ms = ms),
            against: crate::t!("none while moving"),
            level,
            advice: match level {
                Level::Ok => String::new(),
                _ => crate::t!("The motors waited for the next window: the stepper task fell behind. Lower the sampling frequency, or raise the step window queue."),
            },
        });
    }

    // The stepper task: the interpolation of the windows, a share of the time while moving
    let wall_us = figure("segments.wall").map(|ms| ms * 1000.0).filter(|w| *w > 0.0);
    let segments = figure("segments.n").filter(|s| *s > 0.0);
    let profile = figure("profile.avg");
    // Its share of the time, and whether it is wall-clock (M800) rather than CPU time (M801)
    let (interp_share, interp_wall) = match (figure("interp.avg"), segments, wall_us) {
        (Some(i), Some(s), Some(w)) => (Some(i * s / w), true),
        _ => (bench(benches, "window sample+interp").map(|ns| ns / 1000.0 / window), false),
    };
    if let Some(share) = interp_share {
        let per_window = share * window;
        let level = match share {
            s if s > 0.6 => Level::Bad,
            s if s > 0.3 => Level::Warn,
            _ => Level::Ok,
        };
        rows.push(Row {
            what: crate::t!("Step windows (sampling + interpolation)"),
            measured: crate::t!("{cost} per window, {share} of the CPU", cost = us(per_window), share = pct(share * 100.0)),
            against: crate::t!("a window every {window} ({hz} Hz)", window = us(window), hz = n(timing.sampling)),
            level,
            advice: match level {
                Level::Ok => String::new(),
                _ => crate::t!("The interpolation takes much of the CPU: lower the sampling frequency."),
            },
        });
    }

    // The planner: moves per second with the CPU left. In CPU time: a wall-clock time of M800 holds
    // the step interrupt that preempted it (a share `isr_load` of the time), a time of M801 does not
    let isr = isr_load.unwrap_or(0.0).clamp(0.0, 1.0);
    let cpu = |wall: bool| if wall { 1.0 - isr } else { 1.0 };
    let plan_wall = figure("lock.avg").is_some();
    let plan = figure("lock.avg").or_else(|| bench(benches, "chaining (pen, batched)").map(|ns| ns / 1000.0));
    let profile_wall = profile.is_some();
    let profile = profile.or_else(|| bench(benches, "profile 0.55mm blend 60->70").or_else(|| bench(benches, "profile 0.55mm 60->60")).map(|ns| ns / 1000.0));
    let xy_speed = axes.iter().filter(|a| matches!(a.name, 'X' | 'Y')).map(|a| a.speed).fold(None, |m: Option<f64>, v| Some(m.map_or(v, |m| m.min(v))));
    let mut moves_per_s = None;
    let mut shortest_mm = None;
    if let Some(plan) = plan {
        let per_move = plan + profile.unwrap_or(0.0);
        let per_move_cpu = plan * cpu(plan_wall) + profile.unwrap_or(0.0) * cpu(profile_wall);
        let left_cpu = (1.0 - isr - interp_share.unwrap_or(0.0) * cpu(interp_wall)).max(0.0);
        let capacity = left_cpu * 1e6 / per_move_cpu.max(1.0);
        // The share left in the time of the costs shown (wall-clock for M800): moves = left / per move
        let left = capacity * per_move / 1e6;
        moves_per_s = Some(capacity);
        let shortest = xy_speed.map(|v| v / capacity.max(1e-9));
        shortest_mm = shortest;
        let level = match shortest {
            Some(s) if s > 2.0 => Level::Bad,
            Some(s) if s > 0.5 => Level::Warn,
            _ => Level::Ok,
        };
        rows.push(Row {
            what: crate::t!("Planner"),
            measured: crate::t!("{moves} moves/s ({plan} to plan + {profile} to profile each, {left} of the CPU left)", moves = format!("{capacity:.0}"), plan = us(plan), profile = us(profile.unwrap_or(0.0)), left = pct(left * 100.0)),
            against: match (xy_speed, shortest) {
                (Some(v), Some(s)) => crate::t!("at {speed} mm/s, segments of {mm} mm or longer keep the speed", speed = n(v), mm = mm(s)),
                _ => String::new(),
            },
            level,
            advice: match level {
                Level::Ok => String::new(),
                _ => crate::t!("Shorter segments (fine curves) are slowed down: lower the top speed, the sampling frequency or the step clock (more CPU for the planner), or print with arcs (G2/G3)."),
            },
        });
    }

    // How the moves of the test went: the planned time against the time they took
    if let Some(eff) = figure("segments.eff") {
        let level = match eff {
            e if e < 90.0 => Level::Bad,
            e if e < 98.0 => Level::Warn,
            _ => Level::Ok,
        };
        let starved = figure("speed.starved_gaps").unwrap_or(0.0);
        let slowdowns = figure("slowdown.n").unwrap_or(0.0);
        rows.push(Row {
            what: crate::t!("The test moves"),
            measured: crate::t!("{eff} of the planned time ({slowdowns} slowed down, the queue empty {starved} times)", eff = pct(eff), slowdowns = slowdowns, starved = starved),
            against: crate::t!("as planned: 100%"),
            level,
            advice: match level {
                Level::Ok => String::new(),
                _ => crate::t!("The moves took longer than planned: the queue ran dry. With the planner within its capacity (above), it is the USB line (one line after each ok), not the MCU: arcs (G2/G3) or a print from the SD card avoid it."),
            },
        });
    }

    // The acceleration ramps: how many windows sample their jerk phases
    for axis in axes.iter().filter(|a| matches!(a.name, 'X' | 'Y')).take(1) {
        if let Some((ramp, tj)) = ramp_times(axis.speed, axis.accel, axis.jerk) {
            let windows = tj * timing.sampling;
            let level = if windows < 2.0 { Level::Warn } else { Level::Ok };
            rows.push(Row {
                what: crate::t!("{axis} ramp: 0 to {speed} mm/s at {accel} mm/s² and {jerk} mm/s³", axis = axis.name, speed = n(axis.speed), accel = n(axis.accel), jerk = n(axis.jerk)),
                measured: crate::t!("{ramp} ms, each jerk phase {tj} ms", ramp = format!("{:.1}", ramp * 1000.0), tj = format!("{:.1}", tj * 1000.0)),
                against: crate::t!("{windows} step windows per jerk phase", windows = format!("{windows:.1}")),
                level,
                advice: match level {
                    Level::Ok => String::new(),
                    _ => crate::t!("The change of acceleration falls within a couple of windows: it is coarsely sampled. Raise the sampling frequency (if the MCU has room) or lower the jerk."),
                },
            });
        }
    }

    // The speed of the CPU: an integer loop of about five instructions
    if let Some(ns) = bench(benches, "int lcg (~5 instr)") {
        rows.push(Row {
            what: crate::t!("CPU speed (integer loop)"),
            measured: format!("{ns:.0} ns/op"),
            against: crate::t!("about {mips} million instructions/s", mips = format!("{:.0}", 5000.0 / ns)),
            level: Level::Ok,
            advice: String::new(),
        });
    }

    let level = rows.iter().map(|r| r.level).max().unwrap_or(Level::Ok);
    Report { rows, level, moves_per_s, shortest_mm }
}

#[cfg(test)]
mod tests {
    use super::*;

    const M800: &str = "echo:M800 timing clock=40000Hz sampling=125Hz queue=16 windows=4
echo:M800 window=5230ms
echo:M800 isr ticks=209200 load=18.5% max=11us stalls=0ms episodes=0
echo:M800 segments n=420 dist=2950mm planned=4100ms wall=4150ms eff=98.7%
echo:M800 speed avg=710mm/s full_stops=3 starved_gaps=2 (14ms)
echo:M800 stepper profile avg=180us max=950us interp avg=1200us max=9000us push_wait=900ms
echo:M800 planner n=420 lock avg=640us max=2100us chain avg=310us max=1500us
echo:M800 queue full_waits=12 no_lookahead=1 min_lookahead=0
echo:M800 slowdown n=0 move_period avg=2100us max=5200us
echo:M800 tick clock=64000000Hz period=1600cy entry_min=31cy entry_avg=34cy entry_max=870cy lost=0
echo:M800 tick_cycles idle=170 s0=240 s1=270 s2=300 s3=330 s4=360
echo:M800 tick_max idle=410 s0=520 s1=560 s2=600 s3=640 s4=700
ok";

    #[test]
    fn the_m800_report_is_read() {
        let lines: Vec<&str> = M800.lines().collect();
        let m = parse_m800(&lines).unwrap();
        assert_eq!(m.timing(), Some(Timing { clock: 40000.0, sampling: 125.0, queue: Some(16.0), windows: Some(4.0) }));
        assert_eq!(m.get("window"), Some(5230.0));
        assert_eq!(m.get("isr.load"), Some(18.5));
        assert_eq!(m.get("isr.max"), Some(11.0));
        assert_eq!(m.get("segments.eff"), Some(98.7));
        assert_eq!(m.get("speed.starved_ms"), Some(14.0));
        assert_eq!(m.get("profile.avg"), Some(180.0));
        assert_eq!(m.get("interp.max"), Some(9000.0));
        assert_eq!(m.get("lock.avg"), Some(640.0));
        assert_eq!(m.get("chain.max"), Some(1500.0));
        assert_eq!(m.get("queue.min_lookahead"), Some(0.0));
        assert_eq!(m.get("move_period.avg"), Some(2100.0));
        // The step interrupt in processor cycles
        assert_eq!(m.get("tick.period"), Some(1600.0));
        assert_eq!(m.get("tick.entry_max"), Some(870.0));
        assert_eq!(m.get("tick_cycles.s1"), Some(270.0));
        assert_eq!(m.get("tick_max.idle"), Some(410.0));
        assert_eq!(parse_m800(&["echo:M800: build with the motion-metrics feature", "ok"]), None);
    }

    #[test]
    fn the_m801_report_is_read() {
        let lines = [
            "echo:M801 step clock: 40000 Hz",
            "echo:M801 sampling: 125 Hz",
            "echo:M801 int lcg (~5 instr): 95 ns/op",
            "echo:M801 chaining (pen, batched): 210000 ns/move",
            "echo:M801 windows measured: 160 ",
            "echo:M801 step interrupt: waiting for the motors to park",
            "echo:M801 isr 1 motor: 380 cycles (23.7 %)",
            "echo:M801 step rate 3 steppers: 480000 steps/s (interval 400 cycles)",
            "ok",
        ];
        let b = parse_m801(&lines);
        assert_eq!(b.len(), 7);
        assert_eq!(b[5], Bench { name: "isr 1 motor".into(), value: 380.0, unit: "cycles (23.7 %)".into() });
        assert_eq!(b[6].value, 480000.0);
        assert_eq!(b[2], Bench { name: "int lcg (~5 instr)".into(), value: 95.0, unit: "ns/op".into() });
        assert_eq!(b[4].unit, "");
        assert_eq!(bench_timing(&b), Some(Timing { clock: 40000.0, sampling: 125.0, queue: None, windows: None }));
        assert!(parse_m801(&["echo:M801: build with the mcu-bench feature"]).is_empty());
    }

    fn skr() -> Vec<Axis> {
        vec![
            Axis { name: 'X', steps_per_mm: 80.0, speed: 200.0, accel: 3000.0, jerk: 50_000.0 },
            Axis { name: 'Y', steps_per_mm: 80.0, speed: 200.0, accel: 3000.0, jerk: 50_000.0 },
            Axis { name: 'Z', steps_per_mm: 400.0, speed: 10.0, accel: 200.0, jerk: 2500.0 },
        ]
    }

    #[test]
    fn the_report_follows_the_measures() {
        let lines: Vec<&str> = M800.lines().collect();
        let m = parse_m800(&lines).unwrap();
        let t = m.timing().unwrap();
        let r = analyze(&t, &skr(), false, Some(&m), &[]);
        // X at 200 mm/s: 16000 steps/s of 40000
        assert_eq!(r.rows[0].measured, "16000 steps/s");
        assert_eq!(r.rows[0].level, Level::Ok);
        // The interrupt: 11 µs of a 25 µs tick (44%), 18.5% of the CPU
        let isr = r.rows.iter().find(|r| r.what == "Step interrupt").unwrap();
        assert_eq!(isr.level, Level::Ok);
        assert!(isr.against.contains("44.0%"), "{isr:?}");
        // The interpolation: 1200 µs × 420 segments in 4.15 s, 12.1% of the CPU
        let windows = r.rows.iter().find(|r| r.what.starts_with("Step windows (")).unwrap();
        assert!(windows.measured.contains("12.1%"), "{windows:?}");
        // The planner: its times are wall-clock, the interrupt already in them, so it gets what
        // the interpolation leaves: (1 − 0.121) × 1e6 / (640 + 180) ≈ 1071 moves/s; at 200 mm/s,
        // segments of 0.19 mm keep the speed
        let moves = r.moves_per_s.unwrap();
        assert!((moves - 1071.0).abs() < 2.0, "{moves}");
        assert!((r.shortest_mm.unwrap() - 0.187).abs() < 0.01);
        let planner = r.rows.iter().find(|r| r.what == "Planner").unwrap();
        assert!(planner.measured.contains("87.9% of the CPU left"), "{planner:?}");
        // The ramp of X: 200/3000 + 3000/50000 = 126.7 ms, a jerk phase of 60 ms (7.5 windows)
        let ramp = r.rows.iter().find(|r| r.what.starts_with("X ramp")).unwrap();
        assert_eq!(ramp.measured, "126.7 ms, each jerk phase 60.0 ms");
        assert_eq!(r.level, Level::Ok);
        assert!(r.verdict().starts_with("The MCU keeps up with these limits."));
    }

    /// The times of M800 (planning, profile, interpolation) are wall-clock (`Instant`): the step
    /// interrupt that preempts them is already in them, and it is not taken away a second time. The
    /// SKR report of 2026-12-08 (26 % interrupt, 32.7 % windows, 5526 + 700 µs per move): 108
    /// moves/s and segments of 4.6 mm at 500 mm/s, not 66 moves/s and 7.54 mm
    #[test]
    fn the_step_interrupt_is_counted_once_in_the_planner_capacity() {
        let lines: Vec<&str> = M800.lines().collect();
        let mut m = parse_m800(&lines).unwrap();
        m.0.insert("isr.load".into(), 26.0);
        m.0.insert("lock.avg".into(), 5526.0);
        m.0.insert("profile.avg".into(), 700.0);
        // 420 windows in 4.15 s: 32.7 % of the time
        m.0.insert("interp.avg".into(), 0.327 * 4_150_000.0 / 420.0);
        let mut axes = skr();
        axes[0].speed = 500.0;
        axes[1].speed = 500.0;
        let r = analyze(&m.timing().unwrap(), &axes, false, Some(&m), &[]);
        let moves = r.moves_per_s.unwrap();
        assert!((moves - 108.1).abs() < 0.5, "{moves}");
        assert!((r.shortest_mm.unwrap() - 4.63).abs() < 0.02, "{:?}", r.shortest_mm);
        // M801 costs are CPU time: there the interrupt load (from M800) is taken away
        let benches = parse_m801(&[
            "echo:M801 window sample+interp: 800000 ns/window",
            "echo:M801 chaining (pen, batched): 600000 ns/move",
            "echo:M801 profile 0.55mm blend 60->70: 400000 ns/op",
        ]);
        let mut isr_only = Metrics(BTreeMap::new());
        isr_only.0.insert("isr.load".into(), 20.0);
        let t = Timing { clock: 40000.0, sampling: 125.0, queue: None, windows: None };
        let r = analyze(&t, &skr(), false, Some(&isr_only), &benches);
        // (1 − 0.2 − 0.1) × 1e6 / (600 + 400) = 700 moves/s
        assert!((r.moves_per_s.unwrap() - 700.0).abs() < 1e-6, "{:?}", r.moves_per_s);
    }

    #[test]
    fn the_report_marks_what_the_mcu_can_not_do() {
        let lines: Vec<&str> = M800.lines().collect();
        let mut m = parse_m800(&lines).unwrap();
        m.0.insert("isr.max".into(), 30.0);
        m.0.insert("isr.episodes".into(), 4.0);
        let t = m.timing().unwrap();
        // Core-XY at 400 mm/s: 400 × 80 × √2 = 45255 steps/s, above the 40 kHz clock
        let mut axes = skr();
        axes[0].speed = 400.0;
        let r = analyze(&t, &axes, true, Some(&m), &[]);
        assert_eq!(r.rows[0].level, Level::Bad);
        assert!(r.rows[0].advice.contains("354 mm/s (Core-XY diagonal)"), "{:?}", r.rows[0]);
        assert_eq!(r.rows.iter().find(|r| r.what == "Step interrupt").unwrap().level, Level::Bad);
        assert_eq!(r.rows.iter().find(|r| r.what == "Step windows on time").unwrap().level, Level::Bad);
        assert_eq!(r.level, Level::Bad);
    }

    #[test]
    fn without_metrics_the_micro_benchmarks_tell_the_capacity() {
        let benches = parse_m801(&[
            "echo:M801 step clock: 40000 Hz",
            "echo:M801 sampling: 125 Hz",
            "echo:M801 profile 0.55mm blend 60->70: 400000 ns/op",
            "echo:M801 window sample+interp: 800000 ns/window",
            "echo:M801 chaining (pen, batched): 600000 ns/move",
        ]);
        let t = bench_timing(&benches).unwrap();
        let r = analyze(&t, &skr(), false, None, &benches);
        // A window: 800 µs of 8000 (10%); (1 − 0.1) × 1e6 / (600 + 400) = 900 moves/s
        assert!((r.moves_per_s.unwrap() - 900.0).abs() < 1e-6);
        assert!(r.rows.iter().all(|r| r.what != "Step interrupt"));
    }

    #[test]
    fn the_bench_moves_do_not_extrude() {
        let layout = GeometryLayout { world_size: [220.0, 220.0, 250.0], ..Default::default() };
        let half = bench_half(&layout);
        let lines = bench_moves(&layout, half, [200.0, 150.0], Some((10.0, 20.0)), false);
        assert!(lines.iter().all(|l| !l.contains('E')));
        assert_eq!(lines[..3], ["G90", "G1 Z10 F300", "G1 X110 Y110 F3000"]);
        // The curve: chords of 1 mm at most around a circle of 55 mm, at the lower speed
        let curve: Vec<&String> = lines.iter().filter(|l| l.ends_with("F9000")).collect();
        assert!(curve.len() > 340, "{}", curve.len());
        assert_eq!(lines[lines.len() - 2..], ["G1 X110 Y110 F3000", "M400"]);
        // With arcs: two full circles cut by the board
        let arcs = bench_moves(&layout, half, [200.0, 150.0], None, true);
        assert_eq!(arcs.iter().filter(|l| l.starts_with("G2 X165 Y110 I-55 J0 F9000")).count(), 2);
    }

    #[test]
    fn capabilities_of_m115() {
        let lines = ["FIRMWARE_NAME:PrinThor", "Cap:EEPROM:1", "Cap:ARCS:0", "ok"];
        assert_eq!(capability(&lines, "ARCS"), Some(false));
        assert_eq!(capability(&lines, "EEPROM"), Some(true));
        assert_eq!(capability(&lines, "AUTOLEVEL"), None);
    }

    #[test]
    fn s_curve_ramps() {
        // The acceleration reaches its maximum: v/a + a/j
        let (t, tj) = ramp_times(200.0, 3000.0, 50_000.0).unwrap();
        assert!((t - 0.12667).abs() < 1e-4 && (tj - 0.06).abs() < 1e-9);
        // Not: two jerk phases of √(v/j)
        let (t, tj) = ramp_times(10.0, 3000.0, 1000.0).unwrap();
        assert!((tj - 0.1).abs() < 1e-9 && (t - 0.2).abs() < 1e-9);
        assert_eq!(ramp_times(0.0, 1.0, 1.0), None);
    }

    #[test]
    fn lengths() {
        assert_eq!(mm(0.236), "0.24");
        assert_eq!(mm(0.0123), "0.012");
        assert_eq!(mm(0.0001), "< 0.001");
    }
}
