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

/// The probe Z offset after the paper test: the nozzle touched the paper at `touch_z` (it should
/// have been 0), as Marlin's `M851 Z` adjustment
pub fn probe_z_after_paper(offset_z: f64, touch_z: f64) -> f64 {
    offset_z + touch_z
}

/// The geometry after measuring where the true origin is: the head reports `measured` (G-code
/// coordinate) where `X0 Y0` (or `Z0`) should be. The travel minimum (the homing point) moves by
/// `-measured`: the margin before the area grows by it, and when it would be negative the rest goes
/// to the G-code origin
pub fn shift_origin(layout: &GeometryLayout, axis: usize, measured: f64) -> GeometryLayout {
    let mut out = *layout;
    out.margin_min[axis] += measured;
    if out.margin_min[axis] < 0.0 {
        out.origin[axis] += out.margin_min[axis];
        out.margin_min[axis] = 0.0;
    }
    out
}

/// A relative test move of one axis (`mm`, negative backwards) at a slow feed rate
pub fn jog(axis: char, mm: f64, feed: f64) -> Vec<String> {
    vec!["G91".into(), format!("G1 {axis}{} F{}", crate::settings::gcode_number(mm), crate::settings::gcode_number(feed)), "G90".into()]
}

/// The middle of the travel of each axis (G-code coordinates): where `G92` puts the head the user
/// placed in the middle by hand, before the direction test
pub fn middle_of_travel(layout: &GeometryLayout) -> [f64; 3] {
    let (size, home) = (layout.world_size(), layout.homing_point());
    std::array::from_fn(|i| home[i] + size[i] / 2.0)
}

/// The square of the speed test: around the center of the printable area, `half` mm each side, at
/// `z` (the corners of the path)
pub fn speed_square(layout: &GeometryLayout, half: f64) -> [[f64; 2]; 4] {
    let c = layout.world_center();
    [[c[0] - half, c[1] - half], [c[0] + half, c[1] - half], [c[0] + half, c[1] + half], [c[0] - half, c[1] + half]]
}

/// The corners for the bed tramming (leveling screws), `inset` mm inside the printable area
pub fn tramming_corners(layout: &GeometryLayout, inset: f64) -> [[f64; 2]; 4] {
    let lo = layout.printable_min();
    let hi = [lo[0] + layout.printable[0], lo[1] + layout.printable[1]];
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
        let layout = GeometryLayout { printable: [220.0; 3], margin_min: [17.3, 21.0, 0.0], margin_max: [0.0; 3], origin: [0.0; 3] };
        // The true corner is at X 2.5: the end-stop is 2.5 mm farther
        let l = shift_origin(&layout, 0, 2.5);
        assert!((l.margin_min[0] - 19.8).abs() < 1e-9);
        assert!((l.homing_point()[0] - (layout.homing_point()[0] - 2.5)).abs() < 1e-9);
        // Z touches at -0.4 with no margin below: the G-code origin moves instead
        let l = shift_origin(&layout, 2, -0.4);
        assert_eq!(l.margin_min[2], 0.0);
        assert!((l.origin[2] - -0.4).abs() < 1e-9);
        assert!((l.homing_point()[2] - 0.4).abs() < 1e-9);
    }

    #[test]
    fn moves_and_points() {
        assert_eq!(jog('X', 10.0, 600.0), ["G91", "G1 X10 F600", "G90"]);
        assert_eq!(jog('Z', -0.05, 300.0)[1], "G1 Z-0.05 F300");
        let layout = GeometryLayout { printable: [220.0, 220.0, 250.0], margin_min: [17.3, 21.0, 0.0], margin_max: [0.0; 3], origin: [0.0; 3] };
        let m = middle_of_travel(&layout);
        assert!((m[0] - 101.35).abs() < 1e-9 && (m[2] - 125.0).abs() < 1e-9);
        assert_eq!(speed_square(&layout, 50.0)[0], [60.0, 60.0]);
        assert_eq!(tramming_corners(&layout, 30.0)[2], [190.0, 190.0]);
        assert!((spread(&[0.11, 0.12, 0.10]).unwrap() - 0.02).abs() < 1e-9);
        assert_eq!(parse_probe_z(&["Bed X: 110.00 Y: 110.00 Z: 0.12"]), Some(0.12));
    }
}
