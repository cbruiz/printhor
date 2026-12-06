//! Verify and calibrate (the last step of the studio): what the guided tests send to the running
//! printhor and how its replies are read, and the calculations of the calibrations. The page
//! (`studio-web`, `pages/verify.rs`) drives them; everything here runs and is tested natively.
//!
//! Safety, the rules every test follows:
//! - one STOP sends [STOP] (`M112`) past the queue of commands: printhor stops the motion, turns
//!   the heaters, the fans and the tool off and releases the motors; [RESUME] (`M999`) leaves the
//!   alarm, the position must be found again (homing);
//! - the moves are short, slow and relative ([jog]), and the direction test runs before any
//!   homing, from the middle of each axis (`G92`, [middle_of_travel]), so that a motor turning the
//!   wrong way cannot crash the head into an end;
//! - the temperatures are capped ([MAX_HOT_END], [MAX_BED]) and the heaters turned off when a test
//!   ends.

use crate::geometry::GeometryLayout;

/// The emergency stop: motion, heaters, fans and tool off, motors released
pub const STOP: &str = "M112";
/// Out of the emergency stop
pub const RESUME: &str = "M999";
/// The highest hot-end temperature a test sets (°C)
pub const MAX_HOT_END: f64 = 260.0;
/// The highest bed temperature a test sets (°C)
pub const MAX_BED: f64 = 100.0;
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

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Temps {
    pub hot_end: Option<HeaterTemp>,
    pub bed: Option<HeaterTemp>,
}

/// Reads `M105` (` T:25.1 /0.0 T@:0 B:24.8 /60.0 B@:127`, after `ok` or alone)
pub fn parse_m105<S: AsRef<str>>(lines: &[S]) -> Temps {
    let mut out = Temps::default();
    for line in lines.iter().map(|l| l.as_ref()) {
        let words: Vec<&str> = line.split_whitespace().collect();
        for (i, word) in words.iter().enumerate() {
            let target = |j: usize| words.get(j).and_then(|w| w.strip_prefix('/')).and_then(|v| v.parse::<f64>().ok());
            if let Some(v) = word.strip_prefix("T:").and_then(|v| v.parse::<f64>().ok()) {
                out.hot_end = Some(HeaterTemp { current: v, target: target(i + 1).unwrap_or(0.0) });
            }
            if let Some(v) = word.strip_prefix("B:").and_then(|v| v.parse::<f64>().ok()) {
                out.bed = Some(HeaterTemp { current: v, target: target(i + 1).unwrap_or(0.0) });
            }
        }
    }
    out
}

/// A temperature a thermistor reads at room temperature, with the heater off: below it, an open
/// thermistor (unplugged, broken wire); above, a short or the wrong thermistor type
pub fn plausible_room_temp(t: f64) -> bool {
    (5.0..=45.0).contains(&t)
}

/// A thermistor as `M802` reports it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thermistor {
    /// `T` (hot-end) or `B` (bed)
    pub heater: char,
    /// Measured resistance (Ohm)
    pub resistance: f64,
    /// The temperature it gives (°C)
    pub celsius: f64,
    /// The model: nominal resistance at 25 °C, beta, pull-up (Ohm)
    pub r25: f64,
    pub beta: f64,
    pub pull_up: f64,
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

/// Reads `M802` (`echo:M802 T R:98765.43 C:24.90 R25:100000.00 beta:3950.00 pullup:4700.00`)
pub fn parse_m802<S: AsRef<str>>(lines: &[S]) -> Vec<Thermistor> {
    lines
        .iter()
        .filter_map(|l| {
            let rest = l.as_ref().trim().strip_prefix("echo:M802 ")?;
            let mut words = rest.split_whitespace();
            let heater = words.next()?.chars().next()?;
            let value = |key: &str| -> f64 {
                rest.split_whitespace()
                    .find_map(|w| w.strip_prefix(key))
                    .and_then(|v| v.parse::<f64>().ok())
                    .unwrap_or(f64::NAN)
            };
            Some(Thermistor {
                heater,
                resistance: value("R:"),
                celsius: value("C:"),
                r25: value("R25:"),
                beta: value("beta:"),
                pull_up: value("pullup:"),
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

/// The corners for the bed tramming (leveling screws), `inset` mm inside the operating area
pub fn tramming_corners(layout: &GeometryLayout, inset: f64) -> [[f64; 2]; 4] {
    let (lo, hi) = (layout.travel_min(), layout.travel_max());
    [[lo[0] + inset, lo[1] + inset], [hi[0] - inset, lo[1] + inset], [hi[0] - inset, hi[1] - inset], [lo[0] + inset, hi[1] - inset]]
}

/// The spread (max - min) of repeated probe measurements: under 0.02 mm is a good probe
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

#[cfg(test)]
mod tests {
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
        assert!(plausible_room_temp(22.0) && !plausible_room_temp(-14.0) && !plausible_room_temp(310.0));
    }

    #[test]
    fn reads_the_thermistors() {
        let t = parse_m802(&["echo:M802 T R:98765.43 C:24.90 R25:100000.00 beta:3950.00 pullup:4700.00", "echo:M802 B R:nan C:nan R25:100000.00 beta:3950.00 pullup:4700.00", "ok"]);
        assert_eq!(t.len(), 2);
        assert_eq!((t[0].heater, t[0].resistance, t[0].r25), ('T', 98765.43, 100000.0));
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
        let shifted = GeometryLayout { homing_point: [-17.3, -21.0, 0.0], ..layout };
        assert_eq!(tramming_corners(&shifted, 30.0)[0], [12.7, 9.0]);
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
    }
}
