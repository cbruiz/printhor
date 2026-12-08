//! Verify and adjust (the last step of the studio): what the guided tests send to the running
//! printhor and how its replies are read, and the calculations of the calibrations. The page
//! (`studio-web`, `pages/verify.rs`) drives them; everything here runs and is tested natively.
//!
//! Safety, the rules every test follows:
//! - one STOP sends [STOP] (`M112`) past the queue of commands: printhor stops the motion, turns
//!   the heaters, the fans and the tool off and releases the motors; [RESUME] (`M999`) leaves the
//!   alarm, the position must be found again (homing);
//! - the Cancel of what runs sends [QUICK_STOP] (`M410`) the same way: the motion stops (also a
//!   probing, G29 or G30, which printhor reads while it runs), the machine stays on;
//! - the moves are short, slow and relative ([jog]), and the direction test runs before any
//!   homing, from the middle of each axis (`G92`, [middle_of_travel]), so that a motor turning the
//!   wrong way cannot crash the head into an end;
//! - the temperatures are capped ([Limits]: what printhor accepts, from the max temperatures of the
//!   build) and the heaters turned off when a test ends ([heaters_off]).

use crate::geometry::GeometryLayout;

/// The emergency stop: motion, heaters, fans and tool off, motors released
pub const STOP: &str = "M112";
/// Out of the emergency stop
pub const RESUME: &str = "M999";
/// The quick stop of what runs (Cancel): the queued moves discarded, the ongoing one interrupted
/// (a probing too), the heaters and the motors kept
pub const QUICK_STOP: &str = "M410";
/// The margin of printhor below the max temperature (MAXTEMP) of each heater: it refuses a higher
/// target (`TARGET_MAX_TEMP_MARGIN`)
pub const TARGET_MARGIN: f64 = 15.0;

/// The highest temperatures (°C) the tests set: what printhor accepts, the max temperature of each
/// heater in the build (`HOT_END_MAX_TEMP`, `HOT_BED_MAX_TEMP`, `CHAMBER_MAX_TEMP`, build-time
/// parameters) less [TARGET_MARGIN]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    pub hot_end: f64,
    pub bed: f64,
    pub chamber: f64,
}

impl Limits {
    /// Those of printhor's defaults: 310, 150 and 80 °C
    pub const DEFAULT: Limits =
        Limits { hot_end: 310.0 - TARGET_MARGIN, bed: 150.0 - TARGET_MARGIN, chamber: 80.0 - TARGET_MARGIN };

    /// Those of a build: its max temperatures (a heater the build lacks keeps the default)
    pub fn of(r: &crate::spec::ResolvedSpec) -> Limits {
        let limit = |name: &str, default: f64| {
            r.scalar(name).filter(|t| t.is_finite() && *t > TARGET_MARGIN).map_or(default, |t| t - TARGET_MARGIN)
        };
        Limits {
            hot_end: limit("HOT_END_MAX_TEMP", Self::DEFAULT.hot_end),
            bed: limit("HOT_BED_MAX_TEMP", Self::DEFAULT.bed),
            chamber: limit("CHAMBER_MAX_TEMP", Self::DEFAULT.chamber),
        }
    }
}

impl Default for Limits {
    fn default() -> Self {
        Self::DEFAULT
    }
}
/// The feed rate of the test moves (mm/min): slow enough to stop by hand
pub const JOG_FEED: f64 = 600.0;
/// The feed rate of the Z test moves (mm/min)
pub const JOG_FEED_Z: f64 = 300.0;

/// The state of the end-stops, as `M119` reports it (`None`: the build has no such axis)
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Endstops {
    pub x: Option<bool>,
    pub y: Option<bool>,
    pub z: Option<bool>,
}

impl Endstops {
    pub fn get(&self, axis: usize) -> Option<bool> {
        [self.x, self.y, self.z][axis]
    }
}

/// Reads `M119`: Marlin's `x_min: TRIGGERED` / `open` (with `marlin-compat`), or printhor's own
/// `M119 X 0 Y 1 Z 0`
pub fn parse_m119<S: AsRef<str>>(lines: &[S]) -> Endstops {
    let mut out = Endstops::default();
    for line in lines.iter().map(|l| l.as_ref().trim()) {
        let lower = line.to_ascii_lowercase();
        for (i, name) in ["x", "y", "z"].iter().enumerate() {
            for suffix in ["_min:", "_max:"] {
                if let Some(rest) = lower.strip_prefix(&format!("{name}{suffix}")) {
                    let state = rest.trim().starts_with("triggered");
                    let slot = [&mut out.x, &mut out.y, &mut out.z];
                    *slot.into_iter().nth(i).unwrap() = Some(state);
                }
            }
        }
        if let Some(rest) = line.strip_prefix("M119") {
            let words: Vec<&str> = rest.split_whitespace().collect();
            for pair in words.chunks(2) {
                if let [axis, value] = pair {
                    let state = Some(*value == "1");
                    match *axis {
                        "X" => out.x = state,
                        "Y" => out.y = state,
                        "Z" => out.z = state,
                        _ => {}
                    }
                }
            }
        }
    }
    out
}

/// A heater as `M105` reports it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeaterTemp {
    pub current: f64,
    pub target: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Temps {
    /// The hot-end of the active extruder (`T:`)
    pub hot_end: Option<HeaterTemp>,
    pub bed: Option<HeaterTemp>,
    /// The chamber (`C:`, `with-chamber`)
    pub chamber: Option<HeaterTemp>,
    /// The hot-end of every extruder (`T0:`, `T1:`..., with more than one): empty with one
    pub hot_ends: Vec<HeaterTemp>,
}

impl Temps {
    /// Whether it reports any heater
    pub fn any(&self) -> bool {
        self.hot_end.is_some() || self.bed.is_some() || self.chamber.is_some()
    }
}

/// Reads `M105` (` T:25.1 /0.0 T@:0 B:24.8 /60.0 B@:127`, after `ok` or alone; ` T0:… /… @0:…
/// T1:…` with more than one extruder, ` C:… /… C@:…` with the chamber). The `echo:` lines are not
/// temperatures (`M802` has a `C:`, the temperature of its thermistor)
pub fn parse_m105<S: AsRef<str>>(lines: &[S]) -> Temps {
    let mut out = Temps::default();
    for line in lines.iter().map(|l| l.as_ref()) {
        if line.trim_start().starts_with("echo:") {
            continue;
        }
        let words: Vec<&str> = line.split_whitespace().collect();
        for (i, word) in words.iter().enumerate() {
            let Some((name, value)) = word.split_once(':') else { continue };
            let Ok(current) = value.parse::<f64>() else { continue };
            let target = words.get(i + 1).and_then(|w| w.strip_prefix('/')).and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.0);
            let heater = HeaterTemp { current, target };
            match name {
                "T" => out.hot_end = Some(heater),
                "B" => out.bed = Some(heater),
                "C" => out.chamber = Some(heater),
                _ => {
                    // `T<n>:` in order (`T0:` first)
                    if let Some(n) = name.strip_prefix('T').and_then(|n| n.parse::<usize>().ok())
                        && n == out.hot_ends.len()
                    {
                        out.hot_ends.push(heater);
                    }
                }
            }
        }
    }
    out
}

/// The commands that turn every heater of a build off: the hot-end of each extruder (`M104 T<n>
/// S0` with more than one), the bed and the chamber
pub fn heaters_off(hot_end: bool, extruders: usize, bed: bool, chamber: bool) -> Vec<String> {
    let mut out = Vec::new();
    if hot_end {
        match extruders {
            0 | 1 => out.push("M104 S0".to_string()),
            n => out.extend((0..n).map(|t| format!("M104 T{t} S0"))),
        }
    }
    if bed {
        out.push("M140 S0".to_string());
    }
    if chamber {
        out.push("M141 S0".to_string());
    }
    out
}

/// The command that turns off the heater of an autotune (`M303 E<heater>`): the hot-end of an
/// extruder (0..., `M104 T<n> S0` with more than one), the bed (-1) or the chamber (-2). A new
/// target ends the autotune that runs
pub fn heater_off(heater: i32, extruders: usize) -> String {
    match heater {
        -2 => "M141 S0".to_string(),
        -1 => "M140 S0".to_string(),
        n if extruders > 1 => format!("M104 T{n} S0"),
        _ => "M104 S0".to_string(),
    }
}

/// A temperature a thermistor reads at room temperature, with the heater off: below it, an open
/// thermistor (unplugged, broken wire); above, a short or the wrong thermistor type
pub fn plausible_room_temp(t: f64) -> bool {
    (5.0..=45.0).contains(&t)
}

/// A thermistor as `M802` reports it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thermistor {
    /// `T` (hot-end), `B` (bed) or `C` (chamber)
    pub heater: char,
    /// Measured resistance (Ohm)
    pub resistance: f64,
    /// The temperature it gives (°C)
    pub celsius: f64,
    /// The model: nominal resistance at 25 °C, beta, pull-up (Ohm)
    pub r25: f64,
    pub beta: f64,
    pub pull_up: f64,
    /// What the ADC measured, when the firmware reports it (`adc:`, `vadc:`, `vref:`/`vnom:`):
    /// the 12-bit sample, its voltage at the ADC pin and the reference of the ADC (its full scale),
    /// in millivolts
    pub sample: Option<f64>,
    pub adc_mv: Option<f64>,
    pub reference_mv: Option<f64>,
    /// The board measured its reference (its internal one, `vref:`); else it is the nominal one
    /// (`vnom:`)
    pub reference_measured: bool,
}

/// What a thermistor reading says
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThermistorState {
    /// A huge resistance: unplugged, or a broken wire
    Open,
    /// Close to 0: two wires touching, or a wrong connector
    Short,
    /// Within the range of the model at room temperature (heater cold)
    RoomOk,
    /// Plausible, but not at room temperature (the heater is warm, or the model is not this
    /// thermistor: check the beta and the nominal resistance)
    Other,
}

/// Reads `M802` (`echo:M802 T R:98765.43 C:24.90 R25:100000.00 beta:3950.00 pullup:4700.00
/// adc:3923 vadc:3161 vref:3300`; the ADC part only since printhor 0.1.0)
pub fn parse_m802<S: AsRef<str>>(lines: &[S]) -> Vec<Thermistor> {
    lines
        .iter()
        .filter_map(|l| {
            let rest = l.as_ref().trim().strip_prefix("echo:M802 ")?;
            let mut words = rest.split_whitespace();
            let heater = words.next()?.chars().next()?;
            let optional = |key: &str| rest.split_whitespace().find_map(|w| w.strip_prefix(key)).and_then(|v| v.parse::<f64>().ok());
            let value = |key: &str| optional(key).unwrap_or(f64::NAN);
            let measured = optional("vref:");
            Some(Thermistor {
                heater,
                resistance: value("R:"),
                celsius: value("C:"),
                r25: value("R25:"),
                beta: value("beta:"),
                pull_up: value("pullup:"),
                sample: optional("adc:"),
                adc_mv: optional("vadc:"),
                reference_mv: measured.or_else(|| optional("vnom:")),
                reference_measured: measured.is_some(),
            })
        })
        .collect()
}

impl Thermistor {
    /// What the reading says, with the heater cold (the room at 10 to 40 °C)
    pub fn state(&self) -> ThermistorState {
        if !self.resistance.is_finite() || self.resistance > 50.0 * self.r25 {
            ThermistorState::Open
        } else if self.resistance < 10.0 {
            ThermistorState::Short
        } else if (0.3 * self.r25..=1.7 * self.r25).contains(&self.resistance) {
            ThermistorState::RoomOk
        } else {
            ThermistorState::Other
        }
    }
}

/// Reads the position of `M114` (` X:10.00 Y:20.00 Z:5.00 E:0.00 Count X:...`): X, Y, Z, E
pub fn parse_m114<S: AsRef<str>>(lines: &[S]) -> [Option<f64>; 4] {
    let mut out = [None; 4];
    for line in lines.iter().map(|l| l.as_ref()) {
        // The step counts follow "Count": not positions
        let positions = line.split("Count").next().unwrap_or("");
        for word in positions.split_whitespace() {
            for (i, prefix) in ["X:", "Y:", "Z:", "E:"].iter().enumerate() {
                if out[i].is_none()
                    && let Some(v) = word.strip_prefix(prefix).and_then(|v| v.parse::<f64>().ok())
                {
                    out[i] = Some(v);
                }
            }
        }
    }
    out
}

/// The result of a PID autotune (`M303`): the final `#define DEFAULT_Kp 21.73` lines, else the
/// last ` Kp: … Ki: … Kd: …` estimate. `None` when it failed
pub fn parse_pid<S: AsRef<str>>(lines: &[S]) -> Option<[f64; 3]> {
    if lines.iter().any(|l| l.as_ref().contains("PID Autotune failed")) {
        return None;
    }
    let mut defines = [None; 3];
    let mut last = None;
    for line in lines.iter().map(|l| l.as_ref().trim()) {
        if let Some(rest) = line.strip_prefix("#define DEFAULT_") {
            let mut words = rest.split_whitespace();
            if let (Some(name), Some(value)) = (words.next(), words.next().and_then(|v| v.parse::<f64>().ok())) {
                for (i, k) in ["Kp", "Ki", "Kd"].iter().enumerate() {
                    if name.ends_with(k) {
                        defines[i] = Some(value);
                    }
                }
            }
        }
        let value = |key: &str| {
            let words: Vec<&str> = line.split_whitespace().collect();
            words.iter().position(|w| *w == key).and_then(|i| words.get(i + 1)).and_then(|v| v.parse::<f64>().ok())
        };
        if let (Some(p), Some(i), Some(d)) = (value("Kp:"), value("Ki:"), value("Kd:")) {
            last = Some([p, i, d]);
        }
    }
    match defines {
        [Some(p), Some(i), Some(d)] => Some([p, i, d]),
        _ => last,
    }
}

/// The steps per mm of the extruder from a test: `requested` mm asked for, `extruded` measured
pub fn e_steps(current: f64, requested: f64, extruded: f64) -> Option<f64> {
    (current > 0.0 && requested > 0.0 && extruded > 0.0 && extruded < 2.0 * requested).then(|| current * requested / extruded)
}

/// The query of the extrusion mode before the extruder tests: `M200` without words reports
/// `M200 S<0/1> D<diameter> L<limit>`
pub const VOLUMETRIC_QUERY: &str = "M200";
/// The volumetric extrusion back on after an extruder test that turned it off ([extrude])
pub const VOLUMETRIC_ON: &str = "M200 S1";

/// Whether the reply to [VOLUMETRIC_QUERY] reports the volumetric extrusion enabled (`S1`): the E
/// words are then volumes (mm³), as printhor boots with `with-volumetric-extrusion` (Marlin's
/// `VOLUMETRIC_DEFAULT_ON`). A firmware without it (Marlin's `NO_VOLUMETRICS`) does not know `M200`
/// (`Unknown command`, an error): disabled
pub fn volumetric_enabled<S: AsRef<str>>(reply: &[S]) -> bool {
    crate::console::parse_report(reply).get("M200").and_then(|words| words.get(&'S').copied()).is_some_and(|s| s != 0.0)
}

/// The commands that feed `mm` of filament at `feed` mm/min and wait for it: relative E (`M83`),
/// the move, `M400`. With the volumetric extrusion enabled (`volumetric`, [volumetric_enabled])
/// its E words would be mm³, 2.4 times less filament of 1.75 mm (the extruder calibration would
/// suggest 2.4 times its steps per mm): it is turned off for the move (`M200 S0`, the diameter
/// kept), and back on after it with [VOLUMETRIC_ON], also when the move fails
pub fn extrude(mm: f64, feed: f64, volumetric: bool) -> Vec<String> {
    let off = volumetric.then(|| "M200 S0".to_string());
    off.into_iter()
        .chain(["M83".to_string(), format!("G1 E{} F{}", crate::settings::gcode_number(mm), crate::settings::gcode_number(feed)), "M400".to_string()])
        .collect()
}

/// The probe Z offset after the paper test: the nozzle touched the paper at `touch_z` (it should
/// have been 0), as Marlin's `M851 Z` adjustment
pub fn probe_z_after_paper(offset_z: f64, touch_z: f64) -> f64 {
    offset_z + touch_z
}

/// The query of the probe offset of the board: `M851` without words reports it
pub const PROBE_OFFSET_QUERY: &str = "M851";

/// The tool to probe offset a board reports (X, Y, Z; `None`: not in the reply): the
/// `echo:Probe Offset X33.00 Y-4.00 Z-4.80` of `M851` without words, or the `M851 X33.00 Y-4.00
/// Z-4.80` of `M503`. The offset the board uses now: its EEPROM (`M500`) may hold another one than
/// the configuration
pub fn parse_probe_offset<S: AsRef<str>>(lines: &[S]) -> Option<[Option<f64>; 3]> {
    lines.iter().rev().find_map(|l| {
        let text = l.as_ref().trim();
        let text = text.strip_prefix("echo:").unwrap_or(text).trim();
        let rest = text.strip_prefix("Probe Offset").or_else(|| text.strip_prefix("M851"))?;
        let mut out = [None; 3];
        for word in rest.split(';').next().unwrap_or_default().split_whitespace() {
            let Some(i) = word.chars().next().and_then(|c| "XYZ".find(c.to_ascii_uppercase())) else { continue };
            if let Ok(v) = word[1..].trim_start_matches(':').parse::<f64>() {
                out[i] = Some(v);
            }
        }
        out.iter().any(Option::is_some).then_some(out)
    })
}

/// The laser/spindle of an FDM machine (`with-laser-or-spindle` with an extruder): the tool after
/// the extruders (`T1` with one). Selected, the G-code positions are those of its tip, shifted by
/// its offset (`M218`: from the probe, plus the probe offset `M851`; from the nozzle without a
/// probe)
pub fn laser_spindle_tool(extruders: usize) -> usize {
    extruders
}

/// The query of the laser/spindle tool offset of the board: `M218` without words reports it
pub const LASER_SPINDLE_OFFSET_QUERY: &str = "M218";

/// How far the tip goes up (and back down) along the test fire of the laser (mm)
pub const LASER_TEST_FIRE_RISE: f64 = 5.0;

/// The test fire of the laser, the tip at the height `z` (G-code coordinate): constant mode (`M3`,
/// also along `G1` jogs; a `G0` switches it off) at 1 % of its power (`S3` of 255: a dot to aim
/// with, not to burn), and a `G1` [LASER_TEST_FIRE_RISE] mm up and back down to `z` with it on.
/// `M3` fires while stopped too, but the dot shows up as well where the laser only fires along a
/// motion, and its size changing with the height marks the focus. Up first (never towards the
/// bed), and absolute: back at `z` exactly, also when the rise was clamped at the end of the travel.
/// The `M5` of after waits for the motion queued before it: a quick stop (`M410`) turns it off at once
pub fn laser_test_fire(z: f64) -> Vec<String> {
    let n = crate::settings::gcode_number;
    vec![
        "G90".into(),
        "M3 S3".into(),
        format!("G1 Z{} F{}", n(z + LASER_TEST_FIRE_RISE), n(JOG_FEED_Z)),
        format!("G1 Z{} F{}", n(z), n(JOG_FEED_Z)),
    ]
}

/// The laser (or the spindle) off
pub const LASER_OFF: &str = "M5";

/// The test fire lasts this long at most (seconds): then off by itself
pub const LASER_TEST_FIRE_S: u32 = 20;

/// How high the nozzle marks the paper: over the bed, the mark right under its tip
pub const MARK_Z: f64 = 1.0;

/// The laser/spindle tool offset a board reports (X, Y, Z; `None`: not in the reply): the
/// `echo:M218 T1 X20.00 Y-10.00 Z-2.00` of `M218` without words, or the same line of `M503`
pub fn parse_laser_spindle_offset<S: AsRef<str>>(lines: &[S]) -> Option<[Option<f64>; 3]> {
    lines.iter().rev().find_map(|l| {
        let text = l.as_ref().trim();
        let text = text.strip_prefix("echo:").unwrap_or(text).trim();
        let rest = text.strip_prefix("M218")?;
        let mut out = [None; 3];
        for word in rest.split(';').next().unwrap_or_default().split_whitespace() {
            let Some(i) = word.chars().next().and_then(|c| "XYZ".find(c.to_ascii_uppercase())) else { continue };
            if let Ok(v) = word[1..].parse::<f64>() {
                out[i] = Some(v);
            }
        }
        out.iter().any(Option::is_some).then_some(out)
    })
}

/// The nozzle over the point to mark (X, Y), [MARK_Z] above the bed: the nozzle selected (`T0`),
/// up first, then over the point, then down
pub fn nozzle_to_mark(mark: [f64; 2]) -> Vec<String> {
    let n = crate::settings::gcode_number;
    vec![
        "T0".into(),
        "G90".into(),
        format!("G1 Z{} F{}", n(MARK_Z + 5.0), n(JOG_FEED_Z)),
        format!("G1 X{} Y{} F{}", n(mark[0]), n(mark[1]), n(JOG_FEED * 5.0)),
        format!("G1 Z{} F{}", n(MARK_Z), n(JOG_FEED_Z)),
        "M400".into(),
    ]
}

/// The laser/spindle (tool `tool`) over the mark (X, Y): 5 mm up first, with the nozzle, then the
/// tool selected (its frame: the position does not change), then over the point. Its height stays:
/// it is lowered by hand to the focus (or to touch the paper)
pub fn laser_spindle_to_mark(tool: usize, mark: [f64; 2]) -> Vec<String> {
    let n = crate::settings::gcode_number;
    let mut commands = jog('Z', 5.0, JOG_FEED_Z);
    commands.extend([
        format!("T{tool}"),
        "G90".into(),
        format!("G1 X{} Y{} F{}", n(mark[0]), n(mark[1]), n(JOG_FEED * 5.0)),
        "M400".into(),
    ]);
    commands
}

/// The laser/spindle tool offset once its tip was brought over the mark left by the nozzle:
/// `reached` is the position read then (`M114`, in the frame of the laser/spindle, shifted by its
/// offset `current` and, with a probe, by the probe offset P too) and `mark` where the nozzle
/// marked (X, Y, and Z the surface of the paper). The nozzle is at `reached - P - current`, the tip
/// at `mark`: the offset is `mark - reached + current`, P out of it (the offset is from the
/// probe, P stays). `with_z`: Z too (the focus of the laser, the bit touching the paper), else kept
pub fn laser_spindle_offset_from_mark(current: [f64; 3], reached: [f64; 3], mark: [f64; 3], with_z: bool) -> [f64; 3] {
    let mut out = current;
    for i in 0..if with_z { 3 } else { 2 } {
        out[i] = mark[i] - reached[i] + current[i];
    }
    out
}

/// The check of the offset: away from the mark and back, with the tool still selected (its tip
/// must end over the mark)
pub fn away_and_back(mark: [f64; 2], away: f64) -> Vec<String> {
    let n = crate::settings::gcode_number;
    vec![
        "G90".into(),
        format!("G1 X{} Y{} F{}", n(mark[0] + away), n(mark[1] + away), n(JOG_FEED * 5.0)),
        format!("G1 X{} Y{} F{}", n(mark[0]), n(mark[1]), n(JOG_FEED * 5.0)),
        "M400".into(),
    ]
}

/// A probing (`G30`, each point of `G29`): where the probe touched the bed (X, Y) and the height
/// of the bed there above the bed plane of the homing (Z), from `Bed X: 110.00 Y: 110.00 Z: 0.12`
pub fn parse_probe<S: AsRef<str>>(lines: &[S]) -> Option<[f64; 3]> {
    lines.iter().rev().find_map(|l| {
        let words: Vec<&str> = l.as_ref().trim().strip_prefix("Bed")?.split_whitespace().collect();
        let value = |key: &str| words.iter().position(|w| *w == key).and_then(|i| words.get(i + 1)).and_then(|v| v.parse::<f64>().ok());
        Some([value("X:")?, value("Y:")?, value("Z:")?])
    })
}

/// The geometry after measuring where the true origin is: the head reports `measured` (G-code
/// coordinate) where `X0 Y0` (or `Z0`) should be. The offset to origin (the frame coordinate of the
/// travel minimum) moves by `-measured`; the world size and the world center stay
pub fn shift_origin(layout: &GeometryLayout, axis: usize, measured: f64) -> GeometryLayout {
    let mut out = *layout;
    out.homing_point[axis] -= measured;
    out
}

/// A relative test move of one axis (`mm`, negative backwards) at a slow feed rate
pub fn jog(axis: char, mm: f64, feed: f64) -> Vec<String> {
    vec!["G91".into(), format!("G1 {axis}{} F{}", crate::settings::gcode_number(mm), crate::settings::gcode_number(feed)), "G90".into()]
}

/// The middle of the travel of each axis (G-code coordinates): where `G92` puts the head the user
/// placed in the middle by hand, before the direction test
pub fn middle_of_travel(layout: &GeometryLayout) -> [f64; 3] {
    layout.travel_center()
}

/// The square of the speed test: around the center of the operating area (the travel), `half` mm
/// each side (the corners of the path)
pub fn speed_square(layout: &GeometryLayout, half: f64) -> [[f64; 2]; 4] {
    let c = layout.travel_center();
    [[c[0] - half, c[1] - half], [c[0] + half, c[1] - half], [c[0] + half, c[1] + half], [c[0] - half, c[1] + half]]
}

/// The dynamics of an axis: its top speed (mm/s), acceleration (mm/s²) and jerk (mm/s³, the slope
/// of the acceleration of the S-curve profile)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dynamics {
    pub speed: f64,
    pub accel: f64,
    pub jerk: f64,
}

impl Dynamics {
    /// The runtime commands of the speed, the acceleration and the jerk, in this order
    pub const CODES: [&'static str; 3] = ["M203", "M201", "M800"];

    pub const fn new(speed: f64, accel: f64, jerk: f64) -> Self {
        Self { speed, accel, jerk }
    }

    /// The speed (0), the acceleration (1) or the jerk (2)
    pub fn get(&self, i: usize) -> f64 {
        match i {
            0 => self.speed,
            1 => self.accel,
            _ => self.jerk,
        }
    }

    /// With the speed (0), the acceleration (1) or the jerk (2) set to `value`
    pub fn with(self, i: usize, value: f64) -> Self {
        match i {
            0 => Self { speed: value, ..self },
            1 => Self { accel: value, ..self },
            _ => Self { jerk: value, ..self },
        }
    }

    /// Each value, the larger of both
    pub fn max(self, other: Self) -> Self {
        Self::new(self.speed.max(other.speed), self.accel.max(other.accel), self.jerk.max(other.jerk))
    }

    /// The speed never above `max_speed` (the maximum of the board)
    pub fn capped(self, max_speed: Option<f64>) -> Self {
        match max_speed {
            Some(max) if max > 0.0 && self.speed > max => Self { speed: max, ..self },
            _ => self,
        }
    }

    /// Every value a number above zero (a value a test can send)
    pub fn is_valid(&self) -> bool {
        [self.speed, self.accel, self.jerk].iter().all(|v| v.is_finite() && *v > 0.0)
    }

    /// The dynamics of `axis` (`'X'`) a report of `M503` gives (`M203`, `M201`, `M800`): `None`
    /// when one of them is missing
    pub fn of_report(report: &crate::console::Report, axis: char) -> Option<Self> {
        let value = |i: usize| report.get(Self::CODES[i]).and_then(|w| w.get(&axis.to_ascii_uppercase()).copied());
        Some(Self::new(value(0)?, value(1)?, value(2)?))
    }
}

/// The runtime command that sets the speed (0, `M203`), the acceleration (1, `M201`) or the jerk
/// (2, `M800`) of `axes`: `M201 X3000 Y3000 Z200`
pub fn dynamics_command(i: usize, axes: &[(char, Dynamics)]) -> String {
    let words: Vec<String> = axes.iter().map(|(axis, d)| format!("{}{}", axis.to_ascii_uppercase(), crate::settings::gcode_number(d.get(i)))).collect();
    format!("{} {}", Dynamics::CODES[i.min(2)], words.join(" "))
}

/// The target of the speed test, picked in a list: the limits of the board as they are, a target
/// print speed (low, medium, high) or the values of the user
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SpeedProfile {
    /// The limits of the board now (`M203`, `M201`, `M800`)
    #[default]
    Board,
    /// Quality: fine details and overhangs
    Low,
    /// Everyday printing
    Medium,
    /// Fast drafts
    High,
    /// The values of the user: editing any value picks it
    Custom,
}

impl SpeedProfile {
    pub const ALL: [SpeedProfile; 5] = [SpeedProfile::Board, SpeedProfile::Low, SpeedProfile::Medium, SpeedProfile::High, SpeedProfile::Custom];

    pub fn id(self) -> &'static str {
        match self {
            SpeedProfile::Board => "board",
            SpeedProfile::Low => "low",
            SpeedProfile::Medium => "medium",
            SpeedProfile::High => "high",
            SpeedProfile::Custom => "custom",
        }
    }

    pub fn from_id(id: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.id() == id)
    }

    /// The target dynamics of a print speed for `axis` (`'X'`, `'Y'`, `'Z'`), before the cap of
    /// the board (see [Dynamics::capped]). X and Y: a slicer's print speed, the acceleration a well
    /// built printer keeps at it, and the jerk reaching that acceleration in 60-100 ms. Z: a lead
    /// screw's. `None` for the board and the custom values (not fixed) and for the other axes
    pub fn preset(self, axis: char) -> Option<Dynamics> {
        let xy = match axis.to_ascii_uppercase() {
            'X' | 'Y' => true,
            'Z' => false,
            _ => return None,
        };
        Some(match (self, xy) {
            (SpeedProfile::Low, true) => Dynamics::new(50.0, 1000.0, 10_000.0),
            (SpeedProfile::Medium, true) => Dynamics::new(100.0, 2500.0, 30_000.0),
            (SpeedProfile::High, true) => Dynamics::new(200.0, 5000.0, 80_000.0),
            (SpeedProfile::Low, false) => Dynamics::new(5.0, 100.0, 1000.0),
            (SpeedProfile::Medium, false) => Dynamics::new(10.0, 200.0, 2500.0),
            (SpeedProfile::High, false) => Dynamics::new(15.0, 400.0, 6000.0),
            (SpeedProfile::Board | SpeedProfile::Custom, _) => return None,
        })
    }
}

/// The nozzle diameters (mm) the ideal limits of the extruder can be computed for
pub const NOZZLES: [f64; 8] = [0.2, 0.25, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0];

/// What the ideal limits of the extruder depend on (see [extruder_dynamics]): the largest line the
/// nozzle extrudes, the filament, and the firmware retraction (`M207`, `M208`)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Extrusion {
    /// Nozzle diameter (mm)
    pub nozzle: f64,
    /// Filament diameter (mm)
    pub filament: f64,
    /// Retraction length (mm, `M207 S`)
    pub retract_length: f64,
    /// Retraction speed (mm/s, `M207 F` in mm/min)
    pub retract_speed: f64,
    /// Recover speed (mm/s, `M208 F` in mm/min)
    pub recover_speed: f64,
}

impl Default for Extrusion {
    /// A 0.4 mm nozzle, 1.75 mm filament and the firmware retraction of printhor (3 mm at 45 mm/s,
    /// recovered at 25 mm/s)
    fn default() -> Self {
        Self { nozzle: 0.4, filament: 1.75, retract_length: 3.0, retract_speed: 45.0, recover_speed: 25.0 }
    }
}

impl Extrusion {
    /// The filament fed per mm of path of the largest line: its cross-section, 4 × nozzle²
    /// (Klipper's `max_extrude_cross_section`), over the one of the filament. 0.27 for a 0.4 mm
    /// nozzle and 1.75 mm filament
    pub fn max_ratio(&self) -> f64 {
        if self.filament <= 0.0 {
            return 0.0;
        }
        4.0 * self.nozzle * self.nozzle / (std::f64::consts::PI * self.filament * self.filament / 4.0)
    }

    /// With the retraction of a report of `M503` (`M207 S F`, `M208 F`, in mm/min) and its filament
    /// (`M200 D`, when above zero), where it has them
    pub fn with_report(self, report: &crate::console::Report) -> Self {
        let word = |code: &str, w: char| report.get(code).and_then(|words| words.get(&w).copied()).filter(|v| v.is_finite() && *v >= 0.0);
        Self {
            filament: word("M200", 'D').filter(|d| *d > 0.0).unwrap_or(self.filament),
            retract_length: word("M207", 'S').unwrap_or(self.retract_length),
            retract_speed: word("M207", 'F').map_or(self.retract_speed, |f| f / 60.0),
            recover_speed: word("M208", 'F').map_or(self.recover_speed, |f| f / 60.0),
            ..self
        }
    }
}

/// `value` rounded up to a multiple of `step`
fn round_up(value: f64, step: f64) -> f64 {
    (value / step - 1e-9).ceil() * step
}

/// The ideal limits of the extruder for the dynamics `xy` of X and Y (the larger of both):
/// - the extrusion never limits X and Y: the largest line ([Extrusion::max_ratio]) follows their
///   speed, acceleration and jerk (as Klipper's extruder-only limits);
/// - the retraction keeps its speed (and the recover), and reaches it within half its length
///   (`v²/L`);
/// - the jerk lets the S-curve reach that acceleration (`a²/v`).
///
/// Rounded up (1 mm/s, 10 mm/s², 100 mm/s³)
pub fn extruder_dynamics(xy: Dynamics, extrusion: &Extrusion) -> Dynamics {
    let k = extrusion.max_ratio();
    let speed = (k * xy.speed).max(extrusion.retract_speed).max(extrusion.recover_speed);
    let retract_accel = match extrusion.retract_length > 0.0 {
        true => extrusion.retract_speed * extrusion.retract_speed / extrusion.retract_length,
        false => 0.0,
    };
    let accel = (k * xy.accel).max(retract_accel);
    let reach = match speed > 0.0 {
        true => accel * accel / speed,
        false => 0.0,
    };
    let jerk = (k * xy.jerk).max(reach);
    Dynamics::new(round_up(speed, 1.0), round_up(accel, 10.0), round_up(jerk, 100.0))
}

/// The height the speed test starts and ends at (Z, mm)
pub const SPEED_TEST_Z: f64 = 10.0;

/// The Z strokes of the speed test: up from [SPEED_TEST_Z], 20 mm at most and half the travel
/// left above (none when there is no room)
pub fn speed_test_z_stroke(layout: &GeometryLayout) -> Option<f64> {
    let stroke = ((layout.travel_max()[2] - SPEED_TEST_Z) / 2.0).min(20.0);
    (stroke >= 2.0).then_some(stroke)
}

/// The homing before the speed test (`G28` parks the head at the start of the X/Y travel), then
/// the nozzle over the center of the travel at [SPEED_TEST_Z]: where the test starts and ends
pub fn speed_test_home(layout: &GeometryLayout) -> Vec<String> {
    use crate::settings::gcode_number as n;
    let c = layout.travel_center();
    vec![
        "G28".to_string(),
        "G90".to_string(),
        format!("G1 Z{} F300", n(SPEED_TEST_Z)),
        format!("G1 X{} Y{} F3000", n(c[0]), n(c[1])),
        "M400".to_string(),
    ]
}

/// The moves of the speed test, from the center of the travel at [SPEED_TEST_Z]: three squares
/// (`half` mm each side) and their diagonals, each line at the speed of the axis it moves (`xy`,
/// mm/s; the diagonals at the lower of both, as a print line), then, with `z` (its speed in mm/s
/// and the stroke), three strokes up and down; back at the center
pub fn speed_test_moves(layout: &GeometryLayout, half: f64, xy: [f64; 2], z: Option<(f64, f64)>) -> Vec<String> {
    use crate::settings::gcode_number as n;
    let square = speed_square(layout, half);
    let c = layout.travel_center();
    let feed = |mm_s: f64| n(mm_s * 60.0);
    let line = |p: [f64; 2], mm_s: f64| format!("G1 X{} Y{} F{}", n(p[0]), n(p[1]), feed(mm_s));
    let center = format!("G1 X{} Y{} F3000", n(c[0]), n(c[1]));
    let diagonal = xy[0].min(xy[1]);
    let mut moves = vec!["G90".to_string(), format!("G1 Z{} F300", n(SPEED_TEST_Z)), center.clone()];
    for _ in 0..3 {
        moves.push(line(square[0], diagonal));
        // The sides: along X, Y, X and Y
        for k in 1..=4 {
            moves.push(line(square[k % 4], xy[(k - 1) % 2]));
        }
        // The diagonals: both motors at once
        moves.push(line(square[2], diagonal));
        moves.push(line(square[0], diagonal));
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

/// The bed mesh off (`M420 S0`): the moves before the leveling go by the bed plane of the homing
pub const MESH_OFF: &str = "M420 S0";

/// The bed mesh applied (`M420 S1`: it fails without a valid mesh)
pub const MESH_ON: &str = "M420 S1";

/// How far inside the printable area the tramming corners are (mm, see [tramming_corners])
pub const TRAMMING_INSET: f64 = 30.0;

/// The corners for the bed tramming (leveling screws), `inset` mm inside the printable area the
/// nozzle reaches (the bed, not the travel from the end-stops)
pub fn tramming_corners(layout: &GeometryLayout, inset: f64) -> [[f64; 2]; 4] {
    let (lo, hi) = (layout.reachable_min(), layout.reachable_max());
    [[lo[0] + inset, lo[1] + inset], [hi[0] - inset, lo[1] + inset], [hi[0] - inset, hi[1] - inset], [lo[0] + inset, hi[1] - inset]]
}

/// Where the probe measures the tramming corners (`G30 X Y`: the probe goes there): the
/// [tramming_corners], each within the reach of the probe (see [probe_points]). The points the
/// nozzle visits while tramming, unless the probe can not get there
pub fn probe_corners(layout: &GeometryLayout, inset: f64, probe: [f64; 2]) -> [[f64; 2]; 4] {
    tramming_corners(layout, inset).map(|c| probe_point_near(layout, c, probe))
}

/// How far inside the edge of the bed the probe measures (mm, printhor's `MESH_LEVELING_INSET_MM`,
/// Marlin's `PROBING_MARGIN`)
pub const PROBING_MARGIN: f64 = 10.0;

/// Where the probe measures the bed nearest `p` (`G30 X Y`): within the reach of the probe
/// (`probe`, the tool to probe offset X and Y: the nozzle within the travel, as printhor checks
/// it) and [PROBING_MARGIN] inside the bed
fn probe_point_near(layout: &GeometryLayout, p: [f64; 2], probe: [f64; 2]) -> [f64; 2] {
    let (lo, hi) = (layout.travel_min(), layout.travel_max());
    let (bed_lo, bed_hi) = (layout.box_min(), layout.box_max());
    std::array::from_fn(|k| {
        let (low, high) = ((lo[k] + probe[k]).max(bed_lo[k] + PROBING_MARGIN), (hi[k] + probe[k]).min(bed_hi[k] - PROBING_MARGIN));
        if low <= high { p[k].clamp(low, high) } else { p[k].min(hi[k] + probe[k]).max(lo[k] + probe[k]) }
    })
}

/// Where the probe measures the bed for the leveling screws at `screws` (see [probe_corners])
pub fn probe_points(layout: &GeometryLayout, screws: &[[f64; 2]], probe: [f64; 2]) -> Vec<[f64; 2]> {
    screws.iter().map(|s| probe_point_near(layout, *s, probe)).collect()
}

/// The difference to the bed plane of the homing up to which a tramming corner is level (mm): the
/// drag of the paper tells no less
pub const TRAMMING_TOLERANCE: f64 = 0.05;

/// A tramming corner measured by the probe (`G30`)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CornerReading {
    /// Where the probe touched (X, Y)
    pub at: [f64; 2],
    /// The height of the bed there above the bed plane of the homing (the Z probe point, where the
    /// paper test sets Z0), as `G30` reports it: below zero the nozzle stays above the paper at Z0
    /// there (that corner of the bed is low), above zero it presses it (high)
    pub bed: f64,
    /// The correction of the bed mesh there (`None`: no mesh)
    pub mesh: Option<f64>,
}

impl CornerReading {
    /// What the nozzle finds at Z0 there: the height of the bed, less the correction of the mesh
    /// with it applied (`with_mesh`, when there is one)
    pub fn left(&self, with_mesh: bool) -> f64 {
        match (with_mesh, self.mesh) {
            (true, Some(m)) => self.bed - m,
            _ => self.bed,
        }
    }
}

/// The metric threads of the leveling screws: (name, pitch in mm per turn)
pub const SCREW_PITCHES: [(&str, f64); 3] = [("M3", 0.5), ("M4", 0.7), ("M5", 0.8)];

/// The leveling screws of the bed: where they are and how their knobs move it
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BedScrews {
    /// The pitch of the thread (mm per turn, [SCREW_PITCHES])
    pub pitch: f64,
    /// A knob turned clockwise, seen from above, raises the bed there (closes the gap to the
    /// nozzle): the knobs under the bed of most printers (Klipper's `CW-M3`)
    pub clockwise_raises: bool,
    /// Where the screws are (X, Y), from the front left, counter-clockwise seen from above.
    /// `None`: at the [tramming_corners]
    #[serde(default)]
    pub at: Option<Vec<[f64; 2]>>,
}

impl Default for BedScrews {
    fn default() -> Self {
        Self { pitch: 0.5, clockwise_raises: true, at: None }
    }
}

impl BedScrews {
    /// Where the screws are: the ones given, else the [tramming_corners]
    pub fn positions(&self, layout: &GeometryLayout) -> Vec<[f64; 2]> {
        self.at.clone().filter(|a| !a.is_empty()).unwrap_or_else(|| tramming_corners(layout, TRAMMING_INSET).to_vec())
    }

    /// The turns of a knob (above zero clockwise, seen from above) that move the bed `mm` up there
    pub fn turns(&self, mm: f64) -> f64 {
        let turns = mm / self.pitch;
        if self.clockwise_raises { turns } else { -turns }
    }
}

/// What to do with a leveling screw
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScrewTurn {
    /// Where the screw is (X, Y)
    pub at: [f64; 2],
    /// The height of the bed there above the bed plane of the homing (mm), from the probed points
    pub height: f64,
    /// How much the bed must go up there (mm, below zero: down) to be as high as at the reference
    pub change: f64,
    /// The turns of its knob for it: above zero clockwise, seen from above
    pub turns: f64,
}

impl ScrewTurn {
    /// Within [TRAMMING_TOLERANCE]: nothing to turn
    pub fn level(&self) -> bool {
        self.change.abs() <= TRAMMING_TOLERANCE
    }
}

/// How to tram the bed by its screws, from the bed measured by the probe
#[derive(Clone, Debug, PartialEq)]
pub struct TrammingPlan {
    /// The screw left as it is: the one that makes the largest change of the others the smallest
    pub reference: usize,
    /// Every screw, in the order given
    pub screws: Vec<ScrewTurn>,
    /// With four screws, how far the fourth is from the plane of the other three (mm): the bed or
    /// the frame twisted that much. The knobs take it out only by bending the bed; the mesh
    /// corrects what is left
    pub twist: f64,
}

impl TrammingPlan {
    /// Every screw within [TRAMMING_TOLERANCE] of the reference
    pub fn level(&self) -> bool {
        self.screws.iter().all(ScrewTurn::level)
    }
}

/// Solves `a x = b` (Gaussian elimination, partial pivoting); `None` when singular
fn solve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for col in 0..N {
        let pivot = (col..N).max_by(|i, j| a[*i][col].abs().total_cmp(&a[*j][col].abs()))?;
        if a[pivot][col].abs() < 1e-9 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..N {
            let f = a[row][col] / a[col][col];
            for k in col..N {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; N];
    for row in (0..N).rev() {
        let s: f64 = (row + 1..N).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - s) / a[row][row];
    }
    Some(x)
}

/// The heights of the bed at `points` from the probed `readings` (at their X, Y): the surface
/// `a + b x + c y + d x y` through four of them (bilinear, as the mesh: exact at the probed
/// points), the plane that fits them best otherwise (three, or four that the bilinear surface can
/// not pass through). `None` with fewer than three, or all on a line
pub fn bed_heights(readings: &[CornerReading], points: &[[f64; 2]]) -> Option<Vec<f64>> {
    let n = readings.len() as f64;
    if readings.len() < 3 {
        return None;
    }
    // Around the middle of the probed points: better conditioned
    let mid = [0, 1].map(|k| readings.iter().map(|r| r.at[k]).sum::<f64>() / n);
    let local = |p: [f64; 2]| [p[0] - mid[0], p[1] - mid[1]];
    if readings.len() == 4 {
        let rows = std::array::from_fn(|i| {
            let [x, y] = local(readings[i].at);
            [1.0, x, y, x * y]
        });
        if let Some(c) = solve(rows, std::array::from_fn(|i| readings[i].bed)) {
            return Some(points.iter().map(|p| {
                let [x, y] = local(*p);
                c[0] + c[1] * x + c[2] * y + c[3] * x * y
            }).collect());
        }
    }
    // The least squares plane (normal equations)
    let mut a = [[0.0; 3]; 3];
    let mut b = [0.0; 3];
    for r in readings {
        let [x, y] = local(r.at);
        let row = [1.0, x, y];
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += row[i] * row[j];
            }
            b[i] += row[i] * r.bed;
        }
    }
    let c = solve(a, b)?;
    Some(points.iter().map(|p| {
        let [x, y] = local(*p);
        c[0] + c[1] * x + c[2] * y
    }).collect())
}

/// How to tram the bed by its `screws` from the bed probed near them (`readings`, [probe_points]):
/// the height of the bed at each screw ([bed_heights]), the screw left as it is (the reference) and
/// the turns of the others to bring the bed there as high as at the reference. `None` without a
/// screw, three probed points or a pitch
pub fn tramming_plan(readings: &[CornerReading], screws: &BedScrews, at: &[[f64; 2]]) -> Option<TrammingPlan> {
    if at.is_empty() || screws.pitch <= 0.0 {
        return None;
    }
    let heights = bed_heights(readings, at)?;
    // The largest change of the others with each one as the reference: the smallest wins. Two
    // alike (the middle two of a flat bed always are): the one nearer the bed plane of the homing,
    // the Z0 of the probe point moves less
    let worst = |i: usize| heights.iter().fold(0.0f64, |m, h| m.max((heights[i] - h).abs()));
    let best = (0..heights.len()).map(worst).fold(f64::INFINITY, f64::min);
    let alike: Vec<usize> = (0..heights.len()).filter(|i| worst(*i) <= best + 0.005).collect();
    let nearest = alike.iter().map(|i| heights[*i].abs()).fold(f64::INFINITY, f64::min);
    // The first of those as near (the rounding of the probe and of the fit does not choose)
    let reference = alike.into_iter().find(|i| heights[*i].abs() <= nearest + 0.005)?;
    let list = at
        .iter()
        .zip(&heights)
        .map(|(p, h)| {
            let change = heights[reference] - h;
            ScrewTurn { at: *p, height: *h, change, turns: screws.turns(change) }
        })
        .collect();
    let twist = match (at.len(), heights.as_slice()) {
        (4, [h0, h1, h2, h3]) => {
            // The plane through the first three, at the fourth
            let rows = [0, 1, 2].map(|i| [1.0, at[i][0], at[i][1]]);
            solve(rows, [*h0, *h1, *h2]).map_or(0.0, |c| (h3 - (c[0] + c[1] * at[3][0] + c[2] * at[3][1])).abs())
        }
        _ => 0.0,
    };
    Some(TrammingPlan { reference, screws: list, twist })
}

/// Whether the knobs moved the bed the other way than asked: the change at each screw since
/// `before` (the plan followed), against its reference, by the change asked for. `Some(true)`: the
/// other way (the knobs turn opposite to [BedScrews::clockwise_raises]), `Some(false)`: the way
/// asked, `None`: not turned enough to tell
pub fn turned_the_other_way(before: &TrammingPlan, now: &TrammingPlan) -> Option<bool> {
    if before.screws.len() != now.screws.len() {
        return None;
    }
    let r = before.reference;
    let (mut along, mut turned) = (0.0, 0);
    for (j, (b, n)) in before.screws.iter().zip(&now.screws).enumerate() {
        if j == r || b.change.abs() <= 2.0 * TRAMMING_TOLERANCE {
            continue;
        }
        // How much the bed went up there against the reference
        let moved = (n.height - now.screws[r].height) - (b.height - before.screws[r].height);
        if moved.abs() > TRAMMING_TOLERANCE {
            along += moved * b.change.signum();
            turned += 1;
        }
    }
    (turned > 0).then_some(along < 0.0)
}

/// What the paper finds at the tramming corners with the bed mesh applied: the Z where it drags
/// at each one (the paper test set it to drag at Z0 over the probe point)
#[derive(Clone, Debug, PartialEq)]
pub enum MeshCheck {
    /// Every corner within [TRAMMING_TOLERANCE] of Z0: the mesh matches the bed
    Matches,
    /// Every corner off alike (mm, the mean): the Z offset, not the mesh
    ZOffset(f64),
    /// The corners where the mesh leaves more than [TRAMMING_TOLERANCE] (indices)
    Corners(Vec<usize>),
}

/// The verdict of the paper at the tramming corners with the mesh applied (`z`: the Z where it
/// drags at each one). `None` without a corner
pub fn mesh_check(z: &[f64]) -> Option<MeshCheck> {
    if z.is_empty() {
        return None;
    }
    if z.iter().all(|v| v.abs() <= TRAMMING_TOLERANCE) {
        return Some(MeshCheck::Matches);
    }
    if z.len() > 1 && spread(z).is_some_and(|s| s <= TRAMMING_TOLERANCE) {
        return Some(MeshCheck::ZOffset(z.iter().sum::<f64>() / z.len() as f64));
    }
    Some(MeshCheck::Corners((0..z.len()).filter(|i| z[*i].abs() > TRAMMING_TOLERANCE).collect()))
}

/// The spread of repeated probe measurements at one point (mm) up to which the probe is good
pub const PROBE_REPEATABILITY: f64 = 0.02;

/// The spread (max - min) of repeated probe measurements: within [PROBE_REPEATABILITY] a good
/// probe
pub fn spread(values: &[f64]) -> Option<f64> {
    let max = values.iter().cloned().fold(None, |m: Option<f64>, v| Some(m.map_or(v, |m| m.max(v))))?;
    let min = values.iter().cloned().fold(f64::INFINITY, f64::min);
    Some(max - min)
}

/// The Z a `G30` reports (`Bed X: 110.00 Y: 110.00 Z: 0.12`)
pub fn parse_probe_z<S: AsRef<str>>(lines: &[S]) -> Option<f64> {
    lines.iter().rev().find_map(|l| {
        let line = l.as_ref();
        let i = line.find("Z:")?;
        line[i + 2..].split_whitespace().next()?.parse::<f64>().ok()
    })
}

/// The bed mesh a board reports (`M420 V`, the end of `G29`)
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshReport {
    /// Applied (`echo:Bed Leveling ON`)
    pub enabled: bool,
    /// The fade height (mm, 0: no fade)
    pub fade: Option<f64>,
    /// The probed area: [[x min, x max], [y min, y max]]
    pub area: Option<[[f64; 2]; 2]>,
    /// The heights (mm), the rows from the front, the points from the left. Empty: no mesh
    pub grid: Vec<Vec<f64>>,
}

impl MeshReport {
    /// The lowest and the highest point
    pub fn range(&self) -> Option<(f64, f64)> {
        let mut all = self.grid.iter().flatten().copied();
        let first = all.next()?;
        Some(all.fold((first, first), |(lo, hi), h| (lo.min(h), hi.max(h))))
    }

    /// The correction of the mesh at `x`, `y`, as printhor applies it: bilinear between the four
    /// points around it, the height of the nearest edge outside the probed area. `None` without a
    /// grid (two points at least each way) or its area
    pub fn height(&self, x: f64, y: f64) -> Option<f64> {
        let [[x0, x1], [y0, y1]] = self.area?;
        let (rows, columns) = (self.grid.len(), self.grid.first()?.len());
        if rows < 2 || columns < 2 || self.grid.iter().any(|r| r.len() != columns) {
            return None;
        }
        // The cell of a coordinate and where in it (0..1)
        let cell = |v: f64, lo: f64, hi: f64, n: usize| {
            let last = (n - 1) as f64;
            let u = if hi > lo { ((v - lo) / (hi - lo) * last).clamp(0.0, last) } else { 0.0 };
            let i = (u.floor() as usize).min(n - 2);
            (i, u - i as f64)
        };
        let ((i, tx), (j, ty)) = (cell(x, x0, x1, columns), cell(y, y0, y1, rows));
        let g = &self.grid;
        let front = g[j][i] + (g[j][i + 1] - g[j][i]) * tx;
        let back = g[j + 1][i] + (g[j + 1][i + 1] - g[j + 1][i]) * tx;
        Some(front + (back - front) * ty)
    }

    /// Whether `x`, `y` is within the probed area (outside it the mesh holds the height of its
    /// edge), up to the rounding of the report
    pub fn covers(&self, x: f64, y: f64) -> bool {
        self.area.is_some_and(|[[x0, x1], [y0, y1]]| (x0 - 0.01..=x1 + 0.01).contains(&x) && (y0 - 0.01..=y1 + 0.01).contains(&y))
    }
}

/// Parses the bed mesh of a report (`M420 V`): the state, the fade, the area and the grid
pub fn parse_mesh<S: AsRef<str>>(lines: &[S]) -> MeshReport {
    let mut out = MeshReport::default();
    let mut in_grid = false;
    for line in lines.iter().map(|l| l.as_ref().trim()) {
        let text = line.strip_prefix("echo:").unwrap_or(line).trim();
        if text == "Bed Leveling ON" {
            out.enabled = true;
        } else if text == "Bed Leveling OFF" {
            out.enabled = false;
        } else if let Some(v) = text.strip_prefix("Fade Height") {
            out.fade = v.trim().parse().ok();
        } else if let Some(rest) = text.strip_prefix("Mesh X:") {
            let range = |r: &str| -> Option<[f64; 2]> {
                let (a, b) = r.trim().split_once("..")?;
                Some([a.trim().parse().ok()?, b.trim().parse().ok()?])
            };
            out.area = rest.split_once(" Y:").and_then(|(x, y)| Some([range(x)?, range(y)?]));
        } else if text.starts_with("Bilinear Leveling Grid") {
            in_grid = true;
            out.grid.clear();
        } else if in_grid {
            let mut words = text.split_whitespace();
            // The header (the indices of the points), then a row per line: its index, its heights
            if words.next().and_then(|w| w.parse::<u32>().ok()).is_none() {
                in_grid = false;
                continue;
            }
            let heights: Vec<&str> = words.collect();
            if heights.is_empty() || !heights.iter().all(|w| w.starts_with('+') || w.starts_with('-')) {
                continue;
            }
            match heights.iter().map(|w| w.parse::<f64>()).collect::<Result<Vec<_>, _>>() {
                Ok(row) => out.grid.push(row),
                Err(_) => in_grid = false,
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    #[test]
    fn the_laser_spindle_offset_from_the_mark() {
        // Over the mark, the tip reads X113 Y109 Z0.5 in its frame (the mark is X110 Y110 Z0): its
        // offset was 3 mm too large in X, 1 mm too small in Y, 0.5 mm too large in Z
        let current = [20.0, -10.0, -2.0];
        let reached = [113.0, 109.0, 0.5];
        let mark = [110.0, 110.0, 0.0];
        assert_eq!(laser_spindle_offset_from_mark(current, reached, mark, true), [17.0, -9.0, -2.5]);
        assert_eq!(laser_spindle_offset_from_mark(current, reached, mark, false), [17.0, -9.0, -2.0]);
        // Already right: unchanged
        assert_eq!(laser_spindle_offset_from_mark(current, [110.0, 110.0, 0.0], mark, true), current);
        assert_eq!(laser_spindle_tool(1), 1);
        let to = laser_spindle_to_mark(1, [110.0, 110.0]);
        assert_eq!(to[..4], ["G91".to_string(), "G1 Z5 F300".into(), "G90".into(), "T1".into()]);
        assert_eq!(nozzle_to_mark([110.0, 110.0])[0], "T0");
        // The test fire: on, then the tip up and back down to where it was (absolute)
        assert_eq!(laser_test_fire(2.5), ["G90", "M3 S3", "G1 Z7.5 F300", "G1 Z2.5 F300"]);
        assert_eq!(laser_test_fire(-1.14)[2..], ["G1 Z3.86 F300", "G1 Z-1.14 F300"]);
    }

    #[test]
    fn the_mesh_report_is_read() {
        let report = super::parse_mesh(&[
            "echo:Bed Leveling ON",
            "echo:Fade Height 10.00",
            "echo:Mesh X:10.00..210.00 Y:10.00..210.00",
            "Bilinear Leveling Grid:",
            "        0      1      2",
            " 0 +0.000 +0.114 +0.227",
            " 1 +0.057 +0.170 -0.284",
            " 2 +0.114 +0.227 +0.341",
            "ok",
        ]);
        assert!(report.enabled);
        assert_eq!(report.fade, Some(10.0));
        assert_eq!(report.area, Some([[10.0, 210.0], [10.0, 210.0]]));
        assert_eq!(report.grid, vec![vec![0.0, 0.114, 0.227], vec![0.057, 0.17, -0.284], vec![0.114, 0.227, 0.341]]);
        assert_eq!(report.range(), Some((-0.284, 0.341)));
        let none = super::parse_mesh(&["echo:Bed Leveling OFF", "echo:Fade Height 0.00", "echo:No mesh: probe it (G29)", "ok"]);
        assert!(!none.enabled && none.grid.is_empty() && none.range().is_none());
    }

    #[test]
    fn the_extruder_tests_feed_filament_lengths_whatever_the_extrusion_mode() {
        // printhor with with-volumetric-extrusion, enabled (as it boots) or not
        assert!(super::volumetric_enabled(&["echo:  M200 S1 D1.75 L0.00", "ok"]));
        assert!(!super::volumetric_enabled(&["echo:  M200 S0 D1.75 L0.00", "ok"]));
        // Without it (Marlin's NO_VOLUMETRICS): unknown, with marlin-compat or without
        assert!(!super::volumetric_enabled(&["echo:Unknown command: \"M200\"", "ok"]));
        assert!(!super::volumetric_enabled(&["error; M200 (NotImplemented)", "ok"]));
        assert_eq!(super::extrude(100.0, 120.0, false), ["M83", "G1 E100 F120", "M400"]);
        // Enabled: off for the move (its E would be mm³), back on by the page after it
        assert_eq!(super::extrude(100.0, 120.0, true), ["M200 S0", "M83", "G1 E100 F120", "M400"]);
        assert_eq!(super::VOLUMETRIC_ON, "M200 S1");
    }

    use super::*;

    #[test]
    fn reads_the_endstops() {
        let marlin = ["Reporting endstop status", "x_min: open", "y_min: TRIGGERED", "z_min: open"];
        assert_eq!(parse_m119(&marlin), Endstops { x: Some(false), y: Some(true), z: Some(false) });
        assert_eq!(parse_m119(&["M119 X 1 Y 0 Z 0"]), Endstops { x: Some(true), y: Some(false), z: Some(false) });
        assert_eq!(parse_m119(&["x_max: TRIGGERED"]).x, Some(true));
        assert_eq!(parse_m119::<&str>(&[]), Endstops::default());
    }

    #[test]
    fn reads_the_temperatures() {
        let t = parse_m105(&["ok T:25.10 /0.00 T@:0 B:24.80 /60.00 B@:127"]);
        assert_eq!(t.hot_end, Some(HeaterTemp { current: 25.1, target: 0.0 }));
        assert_eq!(t.bed, Some(HeaterTemp { current: 24.8, target: 60.0 }));
        assert!(t.any() && t.chamber.is_none() && t.hot_ends.is_empty());
        // Two extruders and the chamber (printhor, without marlin-compat: the thermistor
        // resistances too)
        let t = parse_m105(&["ok T:200.00 /200.00 T@:80.00 TZ:1000.00 B:60.00 /60.00 B@:40.00 BZ:2000.00 T0:24.00 /0.00 @0:0.00 T1:200.00 /200.00 @1:80.00 C:35.50 /40.00 C@:255.00 CZ:50000.00"]);
        assert_eq!(t.hot_end, Some(HeaterTemp { current: 200.0, target: 200.0 }));
        assert_eq!(t.hot_ends, vec![HeaterTemp { current: 24.0, target: 0.0 }, HeaterTemp { current: 200.0, target: 200.0 }]);
        assert_eq!(t.chamber, Some(HeaterTemp { current: 35.5, target: 40.0 }));
        // M802: not temperatures
        assert!(!parse_m105(&["echo:M802 C R:98765.43 C:24.90 R25:100000.00 beta:3950.00 pullup:4700.00"]).any());
        assert_eq!(heaters_off(true, 1, true, false), ["M104 S0", "M140 S0"]);
        assert_eq!(heaters_off(true, 2, false, true), ["M104 T0 S0", "M104 T1 S0", "M141 S0"]);
        assert_eq!([heater_off(0, 1), heater_off(1, 2), heater_off(-1, 2), heater_off(-2, 1)], ["M104 S0", "M104 T1 S0", "M140 S0", "M141 S0"]);
        assert!(plausible_room_temp(22.0) && !plausible_room_temp(-14.0) && !plausible_room_temp(310.0));
    }

    #[test]
    fn reads_the_thermistors() {
        let t = parse_m802(&["echo:M802 T R:98765.43 C:24.90 R25:100000.00 beta:3950.00 pullup:4700.00", "echo:M802 B R:nan C:nan R25:100000.00 beta:3950.00 pullup:4700.00", "ok"]);
        assert_eq!(t.len(), 2);
        assert_eq!((t[0].heater, t[0].resistance, t[0].r25), ('T', 98765.43, 100000.0));
        // A firmware before 0.1.0: no ADC part
        assert_eq!((t[0].sample, t[0].adc_mv, t[0].reference_mv, t[0].reference_measured), (None, None, None, false));
        // The ADC part: the reference measured (`vref`) or nominal (`vnom`)
        let adc = parse_m802(&[
            "echo:M802 T R:111945.00 C:22.48 R25:100000.00 beta:3950.00 pullup:4700.00 adc:3930 vadc:3141 vref:3273",
            "echo:M802 B R:111945.00 C:22.48 R25:100000.00 beta:3950.00 pullup:4700.00 adc:3930 vadc:3167 vnom:3300",
        ]);
        assert_eq!((adc[0].sample, adc[0].adc_mv, adc[0].reference_mv, adc[0].reference_measured), (Some(3930.0), Some(3141.0), Some(3273.0), true));
        assert_eq!((adc[1].adc_mv, adc[1].reference_mv, adc[1].reference_measured), (Some(3167.0), Some(3300.0), false));
        assert_eq!((adc[0].resistance, adc[0].pull_up), (111945.0, 4700.0));
        assert_eq!(t[0].state(), ThermistorState::RoomOk);
        assert_eq!(t[1].state(), ThermistorState::Open);
        assert_eq!(Thermistor { resistance: 3.0, ..t[0] }.state(), ThermistorState::Short);
        assert_eq!(Thermistor { resistance: 6_000_000.0, ..t[0] }.state(), ThermistorState::Open);
        // Warm (about 100 °C on a 100k NTC): plausible, not the room
        assert_eq!(Thermistor { resistance: 6_700.0, ..t[0] }.state(), ThermistorState::Other);
    }

    #[test]
    fn reads_the_position() {
        let p = parse_m114(&["X:10.00 Y:20.50 Z:5.00 E:0.00 Count X:800 Y:1640 Z:2000"]);
        assert_eq!(p, [Some(10.0), Some(20.5), Some(5.0), Some(0.0)]);
    }

    #[test]
    fn reads_the_autotune() {
        let lines = [
            "PID Autotune start",
            " bias: 92 d: 92 min: 196.2 max: 203.9 Ku: 30.6 Tu: 38.1",
            " Classic PID",
            " Kp: 18.36 Ki: 0.96 Kd: 87.45",
            "PID Autotune finished! Put the last Kp, Ki and Kd constants from below into Configuration.h",
            "#define DEFAULT_Kp 18.40",
            "#define DEFAULT_Ki 0.97",
            "#define DEFAULT_Kd 87.50",
        ];
        assert_eq!(parse_pid(&lines), Some([18.4, 0.97, 87.5]));
        assert_eq!(parse_pid(&lines[..4]), Some([18.36, 0.96, 87.45]));
        assert_eq!(parse_pid(&["PID Autotune failed! timeout"]), None);
        assert_eq!(parse_pid(&["#define DEFAULT_bedKp 50", "#define DEFAULT_bedKi 1", "#define DEFAULT_bedKd 600"]), Some([50.0, 1.0, 600.0]));
    }

    #[test]
    fn extruder_steps() {
        // 100 mm asked, 95 mm went in: 93 → 97.89 steps/mm
        let s = e_steps(93.0, 100.0, 95.0).unwrap();
        assert!((s - 97.894).abs() < 0.01);
        assert_eq!(e_steps(93.0, 100.0, 0.0), None);
        assert_eq!(e_steps(93.0, 100.0, 250.0), None, "a typo, not a measurement");
    }

    #[test]
    fn z_offset_from_the_paper() {
        // The nozzle touched the paper at Z 0.3 instead of 0: the probe is 0.3 mm less below it
        assert!((probe_z_after_paper(-1.5, 0.3) - -1.2).abs() < 1e-9);
        assert!((probe_z_after_paper(-1.5, -0.2) - -1.7).abs() < 1e-9);
    }

    #[test]
    fn reads_the_probe_offset_and_the_probings() {
        // The replies of printhor (native simulator): M851 without words, the M851 of M503, G30
        assert_eq!(parse_probe_offset(&["echo:Probe Offset X0.00 Y0.00 Z-1.50", "ok"]), Some([Some(0.0), Some(0.0), Some(-1.5)]));
        assert_eq!(parse_probe_offset(&["echo:; Z-Probe Offset (mm):", "echo:  M851 X33.0 Y-4.0 Z-4.8"]), Some([Some(33.0), Some(-4.0), Some(-4.8)]));
        // Marlin: a comment after the words; a Z only
        assert_eq!(parse_probe_offset(&["echo:  M851 X-30.00 Y-10.00 Z-1.86 ; (mm)"]), Some([Some(-30.0), Some(-10.0), Some(-1.86)]));
        assert_eq!(parse_probe_offset(&["M851 Z-2.1"]), Some([None, None, Some(-2.1)]));
        assert_eq!(parse_laser_spindle_offset(&["echo:M218 T1 X20.00 Y-10.00 Z-2.00", "ok"]), Some([Some(20.0), Some(-10.0), Some(-2.0)]));
        assert_eq!(parse_laser_spindle_offset(&["echo:; Laser/spindle tool offset (mm):", "echo:  M218 T1 X0 Y0 Z0"]), Some([Some(0.0), Some(0.0), Some(0.0)]));
        assert_eq!(parse_laser_spindle_offset(&["ok"]), None);
        assert_eq!(parse_probe_offset(&["error; M851 (NotImplemented)", "ok"]), None);
        assert_eq!(parse_probe(&["Bed X: 170.00 Y: 30.00 Z: -0.30", "ok"]), Some([170.0, 30.0, -0.3]));
        assert_eq!(parse_probe(&["echo: G30: probing aborted", "ok"]), None);
    }

    #[test]
    fn the_mesh_is_interpolated_as_printhor_applies_it() {
        // A plane rising 0.1 mm per 100 mm along X and 0.2 along Y, probed on 3×3 points
        let plane = |x: f64, y: f64| 0.001 * (x - 10.0) + 0.002 * (y - 20.0);
        let (xs, ys) = ([10.0, 110.0, 210.0], [20.0, 110.0, 200.0]);
        let mesh = MeshReport {
            enabled: true,
            fade: Some(10.0),
            area: Some([[10.0, 210.0], [20.0, 200.0]]),
            grid: ys.iter().map(|y| xs.iter().map(|x| plane(*x, *y)).collect()).collect(),
        };
        for (x, y) in [(10.0, 20.0), (210.0, 200.0), (60.0, 155.0), (171.8, 30.0)] {
            assert!((mesh.height(x, y).unwrap() - plane(x, y)).abs() < 1e-9, "{x} {y}");
            assert!(mesh.covers(x, y));
        }
        // Outside the probed area: the height of the nearest edge (printhor does not extrapolate)
        assert!((mesh.height(0.0, 210.0).unwrap() - plane(10.0, 200.0)).abs() < 1e-9);
        assert!(!mesh.covers(0.0, 100.0) && !mesh.covers(100.0, 205.0));
        // A warp: bilinear within each cell
        let bowl = MeshReport { grid: vec![vec![0.2, 0.0, 0.2], vec![0.0, -0.1, 0.0], vec![0.2, 0.0, 0.2]], ..mesh.clone() };
        assert!((bowl.height(60.0, 20.0).unwrap() - 0.1).abs() < 1e-9);
        assert!((bowl.height(110.0, 110.0).unwrap() - -0.1).abs() < 1e-9);
        assert_eq!(MeshReport::default().height(0.0, 0.0), None);
        assert_eq!(MeshReport { area: None, ..mesh }.height(0.0, 0.0), None);
    }

    #[test]
    fn the_tramming_corners_are_probed_where_the_probe_reaches() {
        // P3Steel: a 220 mm bed, the end-stops at X -18.2 Y -21, the probe at X +33 Y -4: the probe
        // reaches every corner, measured where the nozzle trams
        let p3 = GeometryLayout { world_size: [220.0, 220.0, 220.0], homing_point: [-18.2, -21.0, 0.0], world_center: [110.0, 110.0, 110.0], ..Default::default() };
        assert_eq!(probe_corners(&p3, TRAMMING_INSET, [33.0, -4.0]), tramming_corners(&p3, TRAMMING_INSET));
        // A probe 40 mm left of the nozzle can not get to the right corners (the nozzle would pass
        // the end of the X travel, 235): 195 at most
        let sapphire = GeometryLayout { world_size: [235.0, 235.0, 235.0], world_center: [117.5, 117.5, 117.5], ..Default::default() };
        let corners = probe_corners(&sapphire, TRAMMING_INSET, [-40.0, -10.0]);
        assert_eq!(corners, [[30.0, 30.0], [195.0, 30.0], [195.0, 205.0], [30.0, 205.0]]);
        // What the nozzle finds at Z0: the bed, less the mesh with it applied
        let low = CornerReading { at: [171.8, 30.0], bed: -0.3, mesh: Some(-0.28) };
        assert_eq!(low.left(false), -0.3);
        assert!((low.left(true) - -0.02).abs() < 1e-9 && low.left(true).abs() <= TRAMMING_TOLERANCE);
        assert_eq!(CornerReading { mesh: None, ..low }.left(true), -0.3);
        // Screws off the reach of the probe (the corners of the bed): measured as near as it gets,
        // 10 mm inside the bed
        let screws = [[5.0, 5.0], [215.0, 5.0], [215.0, 215.0], [5.0, 215.0]];
        assert_eq!(probe_points(&p3, &screws, [33.0, -4.0]), [[14.8, 10.0], [210.0, 10.0], [210.0, 195.0], [14.8, 195.0]]);
    }

    fn readings(at: &[[f64; 2]], bed: impl Fn(f64, f64) -> f64) -> Vec<CornerReading> {
        at.iter().map(|p| CornerReading { at: *p, bed: bed(p[0], p[1]), mesh: None }).collect()
    }

    #[test]
    fn the_screws_say_which_way_and_how_much() {
        let square = [[0.0, 0.0], [100.0, 0.0], [100.0, 100.0], [0.0, 100.0]];
        // A flat tilted bed: 0.20 mm up along X, 0.12 mm down along Y from +0.12
        let flat = readings(&square, |x, y| 0.12 + 0.002 * x - 0.0012 * y);
        let m3 = BedScrews::default();
        let plan = tramming_plan(&flat, &m3, &square).unwrap();
        // The middle two (front left 0.12, back right 0.20) alike: the one nearer the homing plane
        assert_eq!(plan.reference, 0);
        let changes: Vec<f64> = plan.screws.iter().map(|s| s.change).collect();
        for (c, expected) in changes.iter().zip([0.0, -0.20, -0.08, 0.12]) {
            assert!((c - expected).abs() < 1e-9, "{changes:?}");
        }
        // M3, a turn clockwise raises 0.5 mm: the front right 0.4 turn counter-clockwise, the back
        // right 0.16, the back left 0.24 clockwise
        assert!((plan.screws[1].turns - -0.4).abs() < 1e-9 && (plan.screws[3].turns - 0.24).abs() < 1e-9);
        assert!(plan.screws[0].level() && !plan.screws[2].level() && !plan.level());
        assert!(plan.twist < 1e-9);
        // The knobs the other way, an M4
        let m4 = BedScrews { pitch: 0.7, clockwise_raises: false, at: None };
        assert!((tramming_plan(&flat, &m4, &square).unwrap().screws[3].turns - -0.12 / 0.7).abs() < 1e-9);
        // Screws farther out than the probed points: the bed there (the plane, the same surface)
        let corners = [[-10.0, -10.0], [110.0, -10.0], [110.0, 110.0], [-10.0, 110.0]];
        let out = tramming_plan(&flat, &m3, &corners).unwrap();
        for s in &out.screws {
            assert!((s.height - (0.12 + 0.002 * s.at[0] - 0.0012 * s.at[1])).abs() < 1e-9, "{s:?}");
        }
        // Twisted (the bed of a P3Steel, from its mesh): the fourth 0.225 mm off the plane of the
        // other three, exact at the probed points
        let p3 = [[30.0, 30.0], [171.8, 30.0], [171.8, 169.0], [30.0, 169.0]];
        let heights = [0.114, 0.279, 0.167, -0.223];
        let twisted: Vec<CornerReading> = p3.iter().zip(heights).map(|(p, h)| CornerReading { at: *p, bed: h, mesh: None }).collect();
        let plan = tramming_plan(&twisted, &m3, &p3).unwrap();
        assert!((plan.twist - 0.225).abs() < 1e-9, "{plan:?}");
        for (s, h) in plan.screws.iter().zip(heights) {
            assert!((s.height - h).abs() < 1e-9);
        }
        // The reference: the front left (0.114, the change of the others at most 0.337)
        assert_eq!(plan.reference, 0);
        assert!((plan.screws[3].change - 0.337).abs() < 1e-9 && (plan.screws[3].turns - 0.674).abs() < 1e-9);
        // Alike within the rounding: the first one is the reference
        let even = readings(&square, |x, _| if x > 50.0 { 1e-12 } else { 0.1 });
        assert_eq!(tramming_plan(&even, &m3, &square).unwrap().reference, 1);
        // Three points: the plane through them; fewer, nothing to tell
        let three = tramming_plan(&flat[..3], &m3, &square).unwrap();
        assert!((three.screws[3].height - flat[3].bed).abs() < 1e-9);
        assert_eq!(tramming_plan(&flat[..2], &m3, &square), None);
        assert_eq!(tramming_plan(&flat, &BedScrews { pitch: 0.0, ..m3.clone() }, &square), None);
        // Positions: the tramming corners unless given
        let layout = GeometryLayout { world_size: [220.0, 220.0, 220.0], ..Default::default() };
        assert_eq!(m3.positions(&layout), tramming_corners(&layout, TRAMMING_INSET).to_vec());
        let given = BedScrews { at: Some(corners.to_vec()), ..m3.clone() };
        assert_eq!(given.positions(&layout), corners.to_vec());
    }

    #[test]
    fn the_paper_checks_the_mesh_at_the_corners() {
        assert_eq!(mesh_check(&[]), None);
        assert_eq!(mesh_check(&[0.02, -0.03, 0.0, 0.05]), Some(MeshCheck::Matches));
        // Alike everywhere: the Z offset
        assert!(matches!(mesh_check(&[0.12, 0.10, 0.14, 0.11]), Some(MeshCheck::ZOffset(m)) if (m - 0.1175).abs() < 1e-9));
        // The right corners loose (a knob lowered there after G29, or the probe and the nozzle
        // disagree along X)
        assert_eq!(mesh_check(&[0.01, -0.28, -0.17, 0.02]), Some(MeshCheck::Corners(vec![1, 2])));
    }

    #[test]
    fn the_knobs_turned_the_other_way() {
        let square = [[0.0, 0.0], [100.0, 0.0], [100.0, 100.0], [0.0, 100.0]];
        let m3 = BedScrews::default();
        let plan = |h: [f64; 4]| {
            let r: Vec<CornerReading> = square.iter().zip(h).map(|(p, h)| CornerReading { at: *p, bed: h, mesh: None }).collect();
            tramming_plan(&r, &m3, &square).unwrap()
        };
        // Asked: the front right 0.20 down, the back left 0.12 up (the back right, 0.08, too
        // little to tell)
        let before = plan([0.12, 0.32, 0.20, 0.0]);
        assert_eq!(turned_the_other_way(&before, &plan([0.12, 0.12, 0.12, 0.12])), Some(false));
        assert_eq!(turned_the_other_way(&before, &plan([0.12, 0.52, 0.20, -0.12])), Some(true));
        // The whole bed lower (the reference too): only the differences count
        assert_eq!(turned_the_other_way(&before, &plan([0.02, 0.42, 0.10, -0.22])), Some(true));
        assert_eq!(turned_the_other_way(&before, &before), None);
    }

    #[test]
    fn the_origin_moves_with_the_measured_corner() {
        let layout = GeometryLayout { world_size: [237.3, 241.0, 220.0], homing_point: [-17.3, -21.0, 0.0], world_center: [101.35, 99.5, 110.0], ..Default::default() };
        // The true corner is at X 2.5: the end-stop is 2.5 mm farther
        let l = shift_origin(&layout, 0, 2.5);
        assert!((l.homing_point[0] - -19.8).abs() < 1e-9);
        assert_eq!((l.world_size, l.world_center), (layout.world_size, layout.world_center));
        // Z touches at -0.4: the travel minimum is 0.4 above Z0
        let l = shift_origin(&layout, 2, -0.4);
        assert!((l.homing_point[2] - 0.4).abs() < 1e-9);
    }

    #[test]
    fn moves_and_points() {
        assert_eq!(jog('X', 10.0, 600.0), ["G91", "G1 X10 F600", "G90"]);
        assert_eq!(jog('Z', -0.05, 300.0)[1], "G1 Z-0.05 F300");
        let layout = GeometryLayout { world_size: [220.0, 220.0, 250.0], ..Default::default() };
        let m = middle_of_travel(&layout);
        assert!((m[0] - 110.0).abs() < 1e-9 && (m[2] - 125.0).abs() < 1e-9);
        assert_eq!(speed_square(&layout, 50.0)[0], [60.0, 60.0]);
        assert_eq!(tramming_corners(&layout, 30.0)[2], [190.0, 190.0]);
        // The end-stops off the bed (left, front): the corners of the bed, within the travel
        let shifted = GeometryLayout { homing_point: [-17.3, -21.0, 0.0], ..layout };
        let corners = tramming_corners(&shifted, 30.0);
        assert_eq!(corners[0], [30.0, 30.0]);
        assert!((corners[2][0] - 172.7).abs() < 1e-9 && corners[2][1] == 169.0, "{corners:?}");
        assert!((spread(&[0.11, 0.12, 0.10]).unwrap() - 0.02).abs() < 1e-9);
        assert_eq!(parse_probe_z(&["Bed X: 110.00 Y: 110.00 Z: 0.12"]), Some(0.12));
    }

    #[test]
    fn speed_profiles() {
        assert!(SpeedProfile::ALL.iter().all(|p| SpeedProfile::from_id(p.id()) == Some(*p)));
        assert_eq!(SpeedProfile::from_id("fast"), None);
        // Faster profiles: more speed, acceleration and jerk, on every axis
        for axis in ['X', 'y', 'Z'] {
            let [low, medium, high] = [SpeedProfile::Low, SpeedProfile::Medium, SpeedProfile::High].map(|p| p.preset(axis).unwrap());
            for i in 0..3 {
                assert!(low.get(i) < medium.get(i) && medium.get(i) < high.get(i), "{axis} {i}");
            }
        }
        assert!(SpeedProfile::High.preset('Z').unwrap().speed < SpeedProfile::Low.preset('X').unwrap().speed);
        assert_eq!(SpeedProfile::Board.preset('X'), None);
        assert_eq!(SpeedProfile::Custom.preset('X'), None);
        assert_eq!(SpeedProfile::Medium.preset('E'), None);
        // Never above the maximum of the board; the acceleration and the jerk untouched
        let high = SpeedProfile::High.preset('X').unwrap();
        assert_eq!(high.capped(Some(150.0)), Dynamics::new(150.0, high.accel, high.jerk));
        assert_eq!(high.capped(Some(500.0)), high);
        assert_eq!(high.capped(None), high);
        assert_eq!(high.with(1, 3000.0).accel, 3000.0);
        assert!(high.is_valid() && !high.with(2, 0.0).is_valid() && !high.with(0, f64::NAN).is_valid());
        let axes = [('x', Dynamics::new(150.0, 3000.0, 40_000.0)), ('Z', Dynamics::new(10.5, 200.0, 2500.0))];
        assert_eq!(dynamics_command(0, &axes), "M203 X150 Z10.5");
        assert_eq!(dynamics_command(1, &axes), "M201 X3000 Z200");
        assert_eq!(dynamics_command(2, &axes), "M800 X40000 Z2500");
    }

    #[test]
    fn dynamics_and_retraction_of_the_report() {
        let report = crate::console::parse_report(&[
            "echo:  M203 X500.00 Y500.00 Z100.00 E300.00",
            "echo:  M201 X3000.00 Y3000.00 Z500.00 E3000.00",
            "echo:  M800 X40000.00 Y40000.00 Z20000.00 E200000.00",
            "echo:  M207 S0.80 F2100.00 Z0.00",
            "echo:  M208 S0.00 F1500.00",
        ]);
        assert_eq!(Dynamics::of_report(&report, 'z'), Some(Dynamics::new(100.0, 500.0, 20_000.0)));
        assert_eq!(Dynamics::of_report(&report, 'A'), None);
        let e = Extrusion::default().with_report(&report);
        assert_eq!((e.retract_length, e.retract_speed, e.recover_speed, e.filament), (0.8, 35.0, 25.0, 1.75));
        assert_eq!(Extrusion::default().with_report(&Default::default()), Extrusion::default());
    }

    #[test]
    fn ideal_extruder_limits() {
        let e = Extrusion::default();
        assert!((e.max_ratio() - 0.266).abs() < 1e-3);
        // Medium: the retraction sets the speed (45 mm/s) and the acceleration (45² / 3 = 675)
        let medium = extruder_dynamics(SpeedProfile::Medium.preset('X').unwrap(), &e);
        assert_eq!(medium, Dynamics::new(45.0, 680.0, 10_200.0));
        // High: the extrusion of X and Y (0.266 × 200 mm/s...)
        let high = extruder_dynamics(SpeedProfile::High.preset('X').unwrap(), &e);
        assert_eq!(high, Dynamics::new(54.0, 1340.0, 33_300.0));
        // The largest line of a 0.8 mm nozzle takes more filament than the path is long
        let big = extruder_dynamics(SpeedProfile::Medium.preset('X').unwrap(), &Extrusion { nozzle: 0.8, ..e });
        assert!(big.speed > 100.0 && big.accel > 2500.0 && big.jerk > 30_000.0);
        // Without firmware retraction, the extrusion alone (the recover speed still a floor)
        let none = extruder_dynamics(Dynamics::new(300.0, 3000.0, 40_000.0), &Extrusion { retract_length: 0.0, retract_speed: 0.0, recover_speed: 0.0, ..e });
        assert_eq!(none, Dynamics::new(80.0, 800.0, 10_700.0));
        // The extruder never limits X and Y: its limits cover the largest line along them
        for xy in [SpeedProfile::Low, SpeedProfile::Medium, SpeedProfile::High].map(|p| p.preset('X').unwrap()) {
            let limits = extruder_dynamics(xy, &e);
            for i in 0..3 {
                assert!(limits.get(i) >= e.max_ratio() * xy.get(i));
            }
        }
    }

    #[test]
    fn the_speed_test_moves() {
        let layout = GeometryLayout { world_size: [220.0, 220.0, 250.0], ..Default::default() };
        assert_eq!(speed_test_z_stroke(&layout), Some(20.0));
        assert_eq!(speed_test_z_stroke(&GeometryLayout { world_size: [220.0, 220.0, 20.0], ..layout }), Some(5.0));
        assert_eq!(speed_test_z_stroke(&GeometryLayout { world_size: [220.0, 220.0, 12.0], ..layout }), None);
        let m = speed_test_moves(&layout, 50.0, [100.0, 50.0], Some((10.0, 20.0)));
        assert_eq!(m[..3], ["G90", "G1 Z10 F300", "G1 X110 Y110 F3000"]);
        // To the first corner (the lower speed, as the diagonals), then the sides: X at 100 mm/s,
        // Y at 50 mm/s
        assert_eq!(m[3..10], ["G1 X60 Y60 F3000", "G1 X160 Y60 F6000", "G1 X160 Y160 F3000", "G1 X60 Y160 F6000", "G1 X60 Y60 F3000", "G1 X160 Y160 F3000", "G1 X60 Y60 F3000"]);
        assert_eq!(m.iter().filter(|l| *l == "G1 X160 Y60 F6000").count(), 3);
        assert_eq!(m.iter().filter(|l| *l == "G1 Z30 F600").count(), 3);
        assert_eq!(m.iter().filter(|l| *l == "G1 Z10 F600").count(), 3);
        assert_eq!(m[m.len() - 2..], ["G1 X110 Y110 F3000", "M400"]);
        assert!(!speed_test_moves(&layout, 50.0, [100.0, 100.0], None).iter().any(|l| l.contains('Z') && l != "G1 Z10 F300"));
        // The homing parks the head at a corner: the nozzle back over the center, where the test
        // starts and ends (and where the mark goes)
        assert_eq!(speed_test_home(&layout), ["G28", "G90", "G1 Z10 F300", "G1 X110 Y110 F3000", "M400"]);
    }
}
