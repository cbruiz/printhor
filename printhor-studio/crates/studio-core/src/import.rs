//! Importing the configuration of another firmware: Klipper's `printer.cfg` (with its includes and
//! its `SAVE_CONFIG` block), or Marlin's `Configuration.h` and `Configuration_adv.h`.
//!
//! - [parse]: reads the files into a [Machine], what the other firmware says of the machine in
//!   printhor's terms: its board (when the files tell it), purpose and kinematics, the build-time
//!   parameters ([Setting]), the features it uses or does not use, and the pins it wires;
//! - [apply]: the configuration of the studio for a board, purpose and kinematics (the detected ones,
//!   or the ones picked), with what was carried over, what was not and why, and the check of the
//!   pins ([PinCheck]): the pin of each function and its mode (pull-up, pull-down, inverted) against
//!   the ones the printhor board uses.
//!
//! Only what the files write is imported (the defaults of the other firmware are not, except where
//! a value depends on them: the full steps per turn of a Klipper stepper, the damping of its input
//! shaper). The pins of a board are fixed by its printhor board crate: they are compared, never
//! imported.

use std::collections::{BTreeMap, BTreeSet};

use crate::catalog::{Catalog, FIRMWARE_CRATE, ParamKind, ParamValue, PeripheralUse, ResourceKind};
use crate::geometry::{HOMING_POINT, WORLD_SIZE};
use crate::machine::{Kinematics, Purpose, kinematics_support, profile_for, purpose_support};
use crate::spec::{BuildSpec, ResolvedSpec, check_value, parse_number};

/// The firmware the files are from
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Klipper,
    Marlin,
}

impl Source {
    pub fn label(&self) -> &'static str {
        match self {
            Source::Klipper => "Klipper",
            Source::Marlin => "Marlin",
        }
    }
}

/// A file to import: its name and its text
#[derive(Clone, Debug, PartialEq)]
pub struct SourceFile {
    pub name: String,
    pub text: String,
}

#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum ImportError {
    #[error("{0}")]
    Format(String),
    #[error("{0}")]
    Unsupported(String),
}

/// The internal resistor of an input pin
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pull {
    Up,
    Down,
    None,
}

impl Pull {
    fn from_code(code: &str) -> Option<Pull> {
        match code {
            "up" => Some(Pull::Up),
            "down" => Some(Pull::Down),
            "none" => Some(Pull::None),
            _ => None,
        }
    }

    pub fn label(&self) -> String {
        match self {
            Pull::Up => crate::t!("pull-up"),
            Pull::Down => crate::t!("pull-down"),
            Pull::None => crate::t!("no pull resistor"),
        }
    }
}

/// What a pin does on the machine
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PinFunction {
    Step(&'static str),
    Dir(&'static str),
    Enable(&'static str),
    Endstop(&'static str),
    /// The UART of the Trinamic driver of an axis
    DriverUart(&'static str),
    HotEndHeater,
    HotEndSensor,
    HotBedHeater,
    HotBedSensor,
    LayerFan,
    /// The fan of the hot-end heat sink, on while the hot-end is hot (Klipper's `heater_fan`,
    /// Marlin's `E0_AUTO_FAN`): printhor's extra fan, on above 50 °C
    HotEndFan,
    /// The servo signal of a BLTouch
    ProbeControl,
    /// The signal of the probe, that homes Z
    ProbeSensor,
}

impl PinFunction {
    pub fn label(&self) -> String {
        let up = |a: &str| a.to_uppercase();
        match self {
            PinFunction::Step(a) => crate::t!("{axis} motor STEP", axis = up(a)),
            PinFunction::Dir(a) => crate::t!("{axis} motor DIR", axis = up(a)),
            PinFunction::Enable(a) => crate::t!("{axis} motor ENABLE", axis = up(a)),
            PinFunction::Endstop(a) => crate::t!("{axis} end-stop", axis = up(a)),
            PinFunction::DriverUart(a) => crate::t!("{axis} driver UART", axis = up(a)),
            PinFunction::HotEndHeater => crate::t!("Hot-end heater"),
            PinFunction::HotEndSensor => crate::t!("Hot-end thermistor"),
            PinFunction::HotBedHeater => crate::t!("Bed heater"),
            PinFunction::HotBedSensor => crate::t!("Bed thermistor"),
            PinFunction::LayerFan => crate::t!("Layer fan"),
            PinFunction::HotEndFan => crate::t!("Hot-end fan (on above 50 °C)"),
            PinFunction::ProbeControl => crate::t!("Probe control (BLTouch servo)"),
            PinFunction::ProbeSensor => crate::t!("Probe signal (homes Z)"),
        }
    }

    /// Whether it is read (an input: its resistor matters)
    fn is_input(&self) -> bool {
        matches!(self, PinFunction::Endstop(_) | PinFunction::ProbeSensor)
    }

    /// The features printhor drives it with (all of them)
    fn features(&self) -> Vec<&'static str> {
        match self {
            PinFunction::Step(a) | PinFunction::Dir(a) | PinFunction::Enable(a) => vec!["with-motion", axis_feature(a)],
            PinFunction::Endstop(a) => vec!["with-endstops", axis_feature(a)],
            PinFunction::DriverUart(a) => vec!["with-trinamic", axis_feature(a)],
            PinFunction::HotEndHeater | PinFunction::HotEndSensor => vec!["with-hot-end"],
            PinFunction::HotBedHeater | PinFunction::HotBedSensor => vec!["with-hot-bed"],
            PinFunction::LayerFan => vec!["with-fan-layer"],
            PinFunction::HotEndFan => vec!["with-fan-extra-1", "with-hot-end"],
            PinFunction::ProbeControl | PinFunction::ProbeSensor => vec!["with-probe"],
        }
    }
}

fn axis_feature(axis: &str) -> &'static str {
    match axis {
        "x" => "with-x-axis",
        "y" => "with-y-axis",
        "z" => "with-z-axis",
        _ => "with-e-axis",
    }
}

/// A pin as the other firmware configures it
#[derive(Clone, Debug, PartialEq)]
pub struct PinUse {
    pub function: PinFunction,
    /// The pin (`PA15`, `PIN_4`): `None` when the files do not name it (Marlin: the pins of its
    /// board), only its mode
    pub pin: Option<String>,
    /// Another MCU of the machine (Klipper's `ebb:PA1`)
    pub mcu: Option<String>,
    /// `None`: not told
    pub pull: Option<Pull>,
    /// Active low
    pub inverted: bool,
    /// As written
    pub text: String,
    /// Where (`[stepper_x] endstop_pin`)
    pub from: String,
}

/// A pin of the other firmware for something printhor does not do (a static output, a LED)
#[derive(Clone, Debug, PartialEq)]
pub struct OtherPin {
    pub pin: String,
    pub mcu: Option<String>,
    pub text: String,
    pub from: String,
    /// The level it is held at (a static output: `true` high), if the files tell it
    pub level: Option<bool>,
}

/// A build-time parameter of printhor, as the files set it
#[derive(Clone, Debug, PartialEq)]
pub struct Setting {
    pub param: &'static str,
    /// The axis of a vector parameter (`x`, `e`)
    pub axis: Option<&'static str>,
    pub value: String,
    /// Where it comes from (`[stepper_x] microsteps: 128`)
    pub from: String,
}

/// A feature the files tell the machine uses (or not)
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureUse {
    pub feature: &'static str,
    pub on: bool,
    pub from: String,
}

/// What the files say of the machine, in printhor's terms
#[derive(Clone, Debug, PartialEq)]
pub struct Machine {
    pub source: Source,
    pub files: Vec<String>,
    /// The board of the catalog the files name, if any
    pub board: Option<String>,
    /// What the files say of the board (`BOARD_MKS_ROBIN_NANO`, a comment)
    pub board_hint: Option<String>,
    pub purpose: Purpose,
    pub kinematics: Kinematics,
    pub settings: Vec<Setting>,
    pub features: Vec<FeatureUse>,
    pub pins: Vec<PinUse>,
    pub other_pins: Vec<OtherPin>,
    /// The margin after the area of X, Y, Z (Marlin's travel beyond the bed)
    pub margin_max: [Option<f64>; 3],
    /// Z homes on the probe
    pub z_on_probe: bool,
    /// The baud rate of the link with the host (Klipper's `[mcu] baud`, Marlin's `BAUDRATE`), with
    /// where it comes from: the baud rate of printhor's console on the board (see `apply`)
    pub host_baud: Option<(u32, String)>,
    /// What is not imported, and why (translated)
    pub notes: Vec<String>,
    /// Settings printhor takes at runtime, not at build time (`M301 P… I… D…`)
    pub runtime: Vec<String>,
}

impl Machine {
    fn new(source: Source, files: Vec<String>) -> Self {
        Machine {
            source,
            files,
            board: None,
            board_hint: None,
            purpose: Purpose::Fdm,
            kinematics: Kinematics::Cartesian,
            settings: Vec::new(),
            features: Vec::new(),
            pins: Vec::new(),
            other_pins: Vec::new(),
            margin_max: [None; 3],
            z_on_probe: false,
            host_baud: None,
            notes: Vec::new(),
            runtime: Vec::new(),
        }
    }

    fn set(&mut self, param: &'static str, axis: Option<&'static str>, value: impl Into<String>, from: impl Into<String>) {
        self.settings.retain(|s| !(s.param == param && s.axis == axis));
        self.settings.push(Setting { param, axis, value: value.into(), from: from.into() });
    }

    fn set_num(&mut self, param: &'static str, axis: Option<&'static str>, value: f64, from: impl Into<String>) {
        self.set(param, axis, number(value), from);
    }

    fn feature(&mut self, feature: &'static str, on: bool, from: impl Into<String>) {
        self.features.retain(|f| f.feature != feature);
        self.features.push(FeatureUse { feature, on, from: from.into() });
    }

    fn note(&mut self, text: String) {
        if !self.notes.contains(&text) {
            self.notes.push(text);
        }
    }

    /// The max temperature (MAXTEMP) of a heater: the lowest one given (printhor has one for every
    /// hot-end)
    fn max_temp(&mut self, which: Heater, value: f64, from: String) {
        let param = which.max_temp();
        let lower = self.settings.iter().any(|s| s.param == param && s.value.parse::<f64>().is_ok_and(|v| v <= value));
        if value.is_finite() && !lower {
            self.set_num(param, None, value, from);
        }
    }
}

/// A value for a parameter: no exponent, at most 6 decimals, no trailing zeros
fn number(v: f64) -> String {
    let text = format!("{v:.6}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0".into() } else { text.into() }
}

fn bool_text(v: bool) -> &'static str {
    if v { "true" } else { "false" }
}

/// The firmware of a set of files: Klipper (`[section]` lines), Marlin (`#define` lines)
pub fn detect(files: &[SourceFile]) -> Option<Source> {
    let mut klipper = 0;
    let mut marlin = 0;
    for file in files {
        for line in file.text.lines() {
            let t = line.trim();
            if t.starts_with("#define") || t.starts_with("//#define") {
                marlin += 1;
            } else if t.starts_with('[') && t.ends_with(']') && t.len() > 2 {
                klipper += 1;
            }
        }
    }
    match (klipper, marlin) {
        (0, 0) => None,
        (k, m) if m > k => Some(Source::Marlin),
        _ => Some(Source::Klipper),
    }
}

/// Reads the configuration of another firmware
pub fn parse(catalog: &Catalog, files: &[SourceFile]) -> Result<Machine, ImportError> {
    if files.is_empty() {
        return Err(ImportError::Format(crate::t!("No file to import.")));
    }
    match detect(files) {
        Some(Source::Klipper) => Ok(klipper::machine(catalog, files)),
        Some(Source::Marlin) => Ok(marlin::machine(catalog, files)),
        None => Err(ImportError::Format(crate::t!(
            "Neither a Klipper configuration (printer.cfg) nor Marlin's Configuration.h: nothing to import."
        ))),
    }
}

// ---------------------------------------------------------------------------------------------
// Boards
// ---------------------------------------------------------------------------------------------

/// The names of the boards in the files (lower case, letters and digits only), most specific first:
/// Marlin's `MOTHERBOARD`, the comments of Klipper's sample configurations
const BOARD_NAMES: &[(&str, &[&str])] = &[
    ("skr_mini_e3_v3", &["skrminie3v3"]),
    ("skr_pico_v1", &["skrpico"]),
    // Not `robinnano3`: Robin_nano35.bin is the image of the V1.2 with a 3.5" display
    ("mks_robin_nano_v3_1", &["robinnanov3", "robinnano31", "robinnanos3"]),
    ("mks_robin_nano_v1_2", &["robinnanov12", "robinnano12", "robinnanov1", "robinnano"]),
    ("nucleo64_l476rg", &["l476rg", "nucleol476"]),
    ("nucleo64_f410rb", &["f410rb", "nucleof410"]),
    ("rpi_pico", &["raspberrypipico", "rpipico", "rp2040"]),
];

fn squash(text: &str) -> String {
    text.chars().filter(|c| c.is_ascii_alphanumeric()).map(|c| c.to_ascii_lowercase()).collect()
}

/// The board of the catalog a text names
fn board_in(catalog: &Catalog, text: &str) -> Option<String> {
    let text = squash(text);
    BOARD_NAMES
        .iter()
        .filter(|(id, _)| catalog.board(id).is_some())
        .find(|(_, names)| names.iter().any(|n| text.contains(n)))
        .map(|(id, _)| id.to_string())
}

// ---------------------------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------------------------

/// A pin as Klipper writes it: `^!PA15` (`^` pull-up, `~` pull-down, `!` inverted), `ebb:PA1` (on
/// another MCU), `gpio4` (RP2040)
fn klipper_pin(text: &str) -> (String, Option<String>, Pull, bool) {
    let mut s = text.trim();
    let mut pull = Pull::None;
    let mut inverted = false;
    loop {
        if let Some(r) = s.strip_prefix('^') {
            pull = Pull::Up;
            s = r.trim_start();
        } else if let Some(r) = s.strip_prefix('~') {
            pull = Pull::Down;
            s = r.trim_start();
        } else if let Some(r) = s.strip_prefix('!') {
            inverted = !inverted;
            s = r.trim_start();
        } else {
            break;
        }
    }
    let (mcu, pin) = match s.split_once(':') {
        Some((mcu, pin)) if mcu.trim() != "mcu" => (Some(mcu.trim().to_string()), pin),
        Some((_, pin)) => (None, pin),
        None => (None, s),
    };
    (normalize_pin(pin), mcu, pull, inverted)
}

/// `pa15` → `PA15`, `gpio4` → `PIN_4` (as the printhor boards name them)
fn normalize_pin(pin: &str) -> String {
    let pin = pin.trim();
    let lower = pin.to_ascii_lowercase();
    if let Some(n) = lower.strip_prefix("gpio")
        && n.chars().all(|c| c.is_ascii_digit())
    {
        return format!("PIN_{n}");
    }
    pin.to_ascii_uppercase()
}

// ---------------------------------------------------------------------------------------------
// Thermistors
// ---------------------------------------------------------------------------------------------

/// A thermistor: a beta from (t1, r1), or points (°C, Ω) to fit one
#[derive(Clone, Copy, Debug)]
enum Thermistor {
    Beta { t1: f64, r1: f64, beta: f64 },
    Points(&'static [(f64, f64)]),
}

/// Klipper's thermistors (`klippy/extras/thermistor.py`)
const KLIPPER_THERMISTORS: &[(&str, Thermistor)] = &[
    ("EPCOS 100K B57560G104F", Thermistor::Points(&[(25.0, 100000.0), (150.0, 1641.9), (250.0, 226.15)])),
    ("ATC Semitec 104GT-2", Thermistor::Points(&[(20.0, 126800.0), (150.0, 1360.0), (300.0, 80.65)])),
    ("ATC Semitec 104NT-4-R025H42G", Thermistor::Points(&[(25.0, 100000.0), (160.0, 1074.0), (300.0, 82.78)])),
    ("Generic 3950", Thermistor::Beta { t1: 25.0, r1: 100000.0, beta: 3950.0 }),
    ("Honeywell 100K 135-104LAG-J01", Thermistor::Beta { t1: 25.0, r1: 100000.0, beta: 3974.0 }),
    ("NTC 100K MGB18-104F39050L32", Thermistor::Beta { t1: 25.0, r1: 100000.0, beta: 4100.0 }),
    ("SliceEngineering 450", Thermistor::Points(&[(25.0, 500000.0), (200.0, 3734.0), (400.0, 240.5)])),
    ("TDK NTCG104LH104JT1", Thermistor::Points(&[(25.0, 100000.0), (50.0, 31230.0), (125.0, 2066.0)])),
];

/// Marlin's thermistor tables (`TEMP_SENSOR_0`), the NTC ones with a known beta or curve
fn marlin_thermistor(id: i64) -> Option<Thermistor> {
    match id {
        // EPCOS 100k (the same as Klipper's)
        1 => Some(KLIPPER_THERMISTORS[0].1),
        // ATC Semitec 104GT-2 / 104NT-4
        5 => Some(KLIPPER_THERMISTORS[1].1),
        // 100k 3950 thermistors
        11 | 13 => Some(Thermistor::Beta { t1: 25.0, r1: 100000.0, beta: 3950.0 }),
        // Honeywell 135-104LAG-J01 / LAF-J01
        7 | 71 => Some(Thermistor::Beta { t1: 25.0, r1: 100000.0, beta: 3974.0 }),
        _ => None,
    }
}

const KELVIN: f64 = 273.15;

/// The beta and the resistance at 25 °C of a thermistor, fit at the temperature it works at
/// (`work`, °C)
fn beta_r25(thermistor: Thermistor, work: f64) -> Option<(f64, f64)> {
    match thermistor {
        Thermistor::Beta { t1, r1, beta } => from_beta(t1, r1, beta),
        Thermistor::Points(points) => fit(points, work),
    }
}

/// The resistance at 25 °C of a beta thermistor given at `t1`
fn from_beta(t1: f64, r1: f64, beta: f64) -> Option<(f64, f64)> {
    let r25 = r1 * (beta * (1.0 / (25.0 + KELVIN) - 1.0 / (t1 + KELVIN))).exp();
    (beta.is_finite() && r25.is_finite() && beta > 0.0 && r25 > 0.0).then_some((beta, r25))
}

/// The beta of a thermistor given by points (°C, Ω): through 25 °C and `work` on its curve. Three
/// points: the Steinhart-Hart curve through them, as Klipper reads the thermistor; else the
/// points nearest to those temperatures
fn fit(points: &[(f64, f64)], work: f64) -> Option<(f64, f64)> {
    if let [p1, p2, p3] = points
        && let Some(curve) = SteinhartHart::through(*p1, *p2, *p3)
    {
        let (r25, rw) = (curve.resistance(25.0)?, curve.resistance(work)?);
        let beta = (r25 / rw).ln() / (1.0 / (25.0 + KELVIN) - 1.0 / (work + KELVIN));
        return from_beta(25.0, r25, beta);
    }
    fit_nearest(points, work)
}

/// `1/T = c1 + c2·ln R + c3·ln³ R` (T in K): Klipper's model of a thermistor given by three points
struct SteinhartHart {
    c1: f64,
    c2: f64,
    c3: f64,
}

impl SteinhartHart {
    /// The curve through three points (°C, Ω), as Klipper's `setup_coefficients`. `None` where it
    /// does not bend the right way (`c3 <= 0`: Klipper takes a beta then)
    fn through((t1, r1): (f64, f64), (t2, r2): (f64, f64), (t3, r3): (f64, f64)) -> Option<Self> {
        let inv = |t: f64| 1.0 / (t + KELVIN);
        let (l1, l2, l3) = (r1.ln(), r2.ln(), r3.ln());
        let (i12, i13) = (inv(t1) - inv(t2), inv(t1) - inv(t3));
        let (l12, l13) = (l1 - l2, l1 - l3);
        let (c12, c13) = (l1.powi(3) - l2.powi(3), l1.powi(3) - l3.powi(3));
        let c3 = (i12 - i13 * l12 / l13) / (c12 - c13 * l12 / l13);
        let c2 = (i12 - c3 * c12) / l12;
        let c1 = inv(t1) - c2 * l1 - c3 * l1.powi(3);
        (c3 > 0.0 && c1.is_finite() && c2.is_finite()).then_some(SteinhartHart { c1, c2, c3 })
    }

    /// The resistance at a temperature (°C): the root of the cubic in `ln R` (Cardano's formula,
    /// as Klipper's `calc_adc`)
    fn resistance(&self, t: f64) -> Option<f64> {
        let y = (self.c1 - 1.0 / (t + KELVIN)) / (2.0 * self.c3);
        let x = ((self.c2 / (3.0 * self.c3)).powi(3) + y * y).sqrt();
        let r = ((x - y).cbrt() - (x + y).cbrt()).exp();
        (r.is_finite() && r > 0.0).then_some(r)
    }
}

/// The beta through the point nearest to 25 °C and the one nearest to `work`
fn fit_nearest(points: &[(f64, f64)], work: f64) -> Option<(f64, f64)> {
    let near = |t: f64, skip: Option<usize>| {
        points
            .iter()
            .enumerate()
            .filter(|(i, _)| Some(*i) != skip)
            .min_by(|(_, a), (_, b)| (a.0 - t).abs().total_cmp(&(b.0 - t).abs()))
            .map(|(i, p)| (i, *p))
    };
    let (i, (t1, r1)) = near(25.0, None)?;
    let (_, (t2, r2)) = near(work, Some(i))?;
    let beta = (r1 / r2).ln() / (1.0 / (t1 + KELVIN) - 1.0 / (t2 + KELVIN));
    from_beta(t1, r1, beta)
}

/// The work temperature of each heater the beta is fit at
const HOT_END_WORK_C: f64 = 220.0;
const HOT_BED_WORK_C: f64 = 70.0;
const CHAMBER_WORK_C: f64 = 40.0;

/// A heater of the machine, for its thermistor parameters and its pins
#[derive(Clone, Copy, PartialEq)]
enum Heater {
    HotEnd,
    /// The hot-end of an extra extruder, T1 to [EXTRA_HOT_ENDS] (the next ones take the first's)
    ExtraHotEnd(usize),
    HotBed,
    Chamber,
}

/// The extra hot-ends with parameters of their own: T1 to T3 (`HOT_END_1_THERM_BETA`...)
const EXTRA_HOT_ENDS: usize = 3;

/// The thermistor (beta, nominal resistance, pull-up) and PID (Kp, Ki, Kd) parameters of T1 to T3
const EXTRA_HOT_END_PARAMS: [[&str; 6]; EXTRA_HOT_ENDS] = [
    [
        "HOT_END_1_THERM_BETA",
        "HOT_END_1_THERM_NOMINAL_RESISTANCE",
        "HOT_END_1_THERM_PULL_UP_RESISTANCE",
        "HOT_END_1_PID_KP",
        "HOT_END_1_PID_KI",
        "HOT_END_1_PID_KD",
    ],
    [
        "HOT_END_2_THERM_BETA",
        "HOT_END_2_THERM_NOMINAL_RESISTANCE",
        "HOT_END_2_THERM_PULL_UP_RESISTANCE",
        "HOT_END_2_PID_KP",
        "HOT_END_2_PID_KI",
        "HOT_END_2_PID_KD",
    ],
    [
        "HOT_END_3_THERM_BETA",
        "HOT_END_3_THERM_NOMINAL_RESISTANCE",
        "HOT_END_3_THERM_PULL_UP_RESISTANCE",
        "HOT_END_3_PID_KP",
        "HOT_END_3_PID_KI",
        "HOT_END_3_PID_KD",
    ],
];

impl Heater {
    /// Its thermistor parameters (beta, nominal resistance, pull-up) and the temperature it works at
    fn thermistor(self) -> (&'static str, &'static str, &'static str, f64) {
        match self {
            Heater::HotEnd => ("HOT_END_THERM_BETA", "HOT_END_THERM_NOMINAL_RESISTANCE", "HOT_END_THERM_PULL_UP_RESISTANCE", HOT_END_WORK_C),
            Heater::ExtraHotEnd(n) => {
                let [beta, r25, pull_up, ..] = EXTRA_HOT_END_PARAMS[n.clamp(1, EXTRA_HOT_ENDS) - 1];
                (beta, r25, pull_up, HOT_END_WORK_C)
            }
            Heater::HotBed => ("HOT_BED_THERM_BETA", "HOT_BED_THERM_NOMINAL_RESISTANCE", "HOT_BED_THERM_PULL_UP_RESISTANCE", HOT_BED_WORK_C),
            Heater::Chamber => ("CHAMBER_THERM_BETA", "CHAMBER_THERM_NOMINAL_RESISTANCE", "CHAMBER_THERM_PULL_UP_RESISTANCE", CHAMBER_WORK_C),
        }
    }

    /// Its max temperature (MAXTEMP): beyond it printhor shuts every heater down (one for every
    /// hot-end)
    fn max_temp(self) -> &'static str {
        match self {
            Heater::HotEnd | Heater::ExtraHotEnd(_) => "HOT_END_MAX_TEMP",
            Heater::HotBed => "HOT_BED_MAX_TEMP",
            Heater::Chamber => "CHAMBER_MAX_TEMP",
        }
    }

    /// Its PID (Kp, Ki, Kd): `M301`, `M301 E<n>`, `M304`, `M309` at runtime
    fn pid(self) -> [&'static str; 3] {
        match self {
            Heater::HotEnd => ["HOT_END_PID_KP", "HOT_END_PID_KI", "HOT_END_PID_KD"],
            Heater::ExtraHotEnd(n) => {
                let [.., kp, ki, kd] = EXTRA_HOT_END_PARAMS[n.clamp(1, EXTRA_HOT_ENDS) - 1];
                [kp, ki, kd]
            }
            Heater::HotBed => ["HOT_BED_PID_KP", "HOT_BED_PID_KI", "HOT_BED_PID_KD"],
            Heater::Chamber => ["CHAMBER_PID_KP", "CHAMBER_PID_KI", "CHAMBER_PID_KD"],
        }
    }

    /// Sets its PID
    fn set_pid(self, m: &mut Machine, [p, i, d]: [f64; 3], from: impl Fn(&str, f64) -> String) {
        let [kp, ki, kd] = self.pid();
        m.set_num(kp, None, p, from(kp, p));
        m.set_num(ki, None, i, from(ki, i));
        m.set_num(kd, None, d, from(kd, d));
    }

    /// Its heater and sensor pins, checked against the board (the chamber's are the board's own)
    fn pins(self) -> Option<(PinFunction, PinFunction)> {
        match self {
            Heater::HotEnd => Some((PinFunction::HotEndHeater, PinFunction::HotEndSensor)),
            Heater::HotBed => Some((PinFunction::HotBedHeater, PinFunction::HotBedSensor)),
            Heater::ExtraHotEnd(_) | Heater::Chamber => None,
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Klipper
// ---------------------------------------------------------------------------------------------

mod klipper {
    use super::*;

    /// A Klipper configuration: its sections in order, each with its options (the later
    /// definition of a section adds to and overrides the former)
    #[derive(Default, Debug)]
    pub(super) struct Ini {
        pub sections: Vec<(String, BTreeMap<String, String>)>,
    }

    impl Ini {
        /// Reads a file: the configuration, its includes and its `SAVE_CONFIG` block
        pub fn parse(text: &str) -> (Ini, Vec<String>, Ini) {
            let mut includes = Vec::new();
            let mut main = Ini::default();
            let mut saved_text = String::new();
            for line in text.lines() {
                if let Some(rest) = line.strip_prefix("#*#") {
                    saved_text.push_str(rest.strip_prefix(' ').unwrap_or(rest));
                    saved_text.push('\n');
                }
            }
            main.read(text, &mut includes);
            let mut saved = Ini::default();
            saved.read(&saved_text, &mut Vec::new());
            (main, includes, saved)
        }

        fn read(&mut self, text: &str, includes: &mut Vec<String>) {
            let mut section: Option<String> = None;
            let mut key: Option<String> = None;
            for raw in text.lines() {
                let line = strip_comment(raw);
                if line.trim().is_empty() {
                    continue;
                }
                // A continuation of the value above (a multi-line G-code, the points of a mesh)
                if raw.starts_with([' ', '\t'])
                    && let (Some(s), Some(k)) = (&section, &key)
                {
                    if let Some(value) = self.section_mut(s).get_mut(k) {
                        value.push('\n');
                        value.push_str(line.trim());
                    }
                    continue;
                }
                let t = line.trim();
                if t.starts_with('[') && t.ends_with(']') {
                    let name = t[1..t.len() - 1].trim().to_string();
                    key = None;
                    if let Some(file) = name.strip_prefix("include ") {
                        includes.push(file.trim().to_string());
                        section = None;
                    } else {
                        self.section_mut(&name);
                        section = Some(name);
                    }
                    continue;
                }
                let Some(s) = &section else { continue };
                let Some(pos) = t.find([':', '=']) else { continue };
                let k = t[..pos].trim().to_ascii_lowercase();
                let v = t[pos + 1..].trim().to_string();
                self.section_mut(s).insert(k.clone(), v);
                key = Some(k);
            }
        }

        fn section_mut(&mut self, name: &str) -> &mut BTreeMap<String, String> {
            let index = match self.sections.iter().position(|(n, _)| n == name) {
                Some(i) => i,
                None => {
                    self.sections.push((name.to_string(), BTreeMap::new()));
                    self.sections.len() - 1
                }
            };
            &mut self.sections[index].1
        }

        /// Adds the sections of another configuration, its options over these
        pub fn merge(&mut self, other: Ini) {
            for (name, options) in other.sections {
                self.section_mut(&name).extend(options);
            }
        }

        pub fn has(&self, section: &str) -> bool {
            self.sections.iter().any(|(n, _)| n == section)
        }

        pub fn get(&self, section: &str, key: &str) -> Option<&str> {
            self.sections.iter().find(|(n, _)| n == section).and_then(|(_, o)| o.get(key)).map(|v| v.as_str())
        }

        pub fn num(&self, section: &str, key: &str) -> Option<f64> {
            self.get(section, key).and_then(parse_number)
        }

        pub fn flag(&self, section: &str, key: &str) -> Option<bool> {
            match self.get(section, key)?.trim().to_ascii_lowercase().as_str() {
                "true" | "1" | "yes" | "on" => Some(true),
                "false" | "0" | "no" | "off" => Some(false),
                _ => None,
            }
        }
    }

    /// The text before a comment: `#` or `;` at the start of the line or after a blank
    fn strip_comment(line: &str) -> &str {
        let bytes = line.as_bytes();
        for (i, b) in bytes.iter().enumerate() {
            if (*b == b'#' || *b == b';') && (i == 0 || bytes[i - 1].is_ascii_whitespace() || line[..i].trim().is_empty()) {
                return &line[..i];
            }
        }
        line
    }

    /// `50:17` or `80:20, 16:48`: the product of the ratios
    fn gear_ratio(text: &str) -> Option<f64> {
        let mut ratio = 1.0;
        for pair in text.split(',') {
            let (a, b) = pair.split_once(':')?;
            ratio *= parse_number(a)? / parse_number(b)?;
        }
        (ratio.is_finite() && ratio > 0.0).then_some(ratio)
    }

    fn from(section: &str, key: &str, value: &str) -> String {
        format!("[{section}] {key}: {value}")
    }

    /// The axis a stepper section drives
    fn stepper_axis(name: &str) -> Option<&'static str> {
        match name {
            "stepper_x" => Some("x"),
            "stepper_y" => Some("y"),
            "stepper_z" => Some("z"),
            "extruder" => Some("e"),
            _ => None,
        }
    }

    fn invert_dir_param(axis: &str) -> &'static str {
        match axis {
            "x" => "INVERT_X_DIR",
            "y" => "INVERT_Y_DIR",
            "z" => "INVERT_Z_DIR",
            _ => "INVERT_E_DIR",
        }
    }

    pub(super) fn endstop_inverted_param(axis: &str) -> Option<&'static str> {
        match axis {
            "x" => Some("X_ENDSTOP_INVERTED"),
            "y" => Some("Y_ENDSTOP_INVERTED"),
            "z" => Some("Z_ENDSTOP_INVERTED"),
            _ => None,
        }
    }

    fn pin_use(m: &mut Machine, function: PinFunction, section: &str, key: &str, text: &str) -> bool {
        let (pin, mcu, pull, inverted) = klipper_pin(text);
        if pin.is_empty() {
            return false;
        }
        m.pins.push(PinUse {
            function,
            pin: Some(pin),
            mcu,
            pull: Some(pull),
            inverted,
            text: text.trim().to_string(),
            from: format!("[{section}] {key}"),
        });
        inverted
    }

    /// The sections the import reads (the others are listed as not used)
    const READ: &[&str] = &[
        "printer", "stepper_x", "stepper_y", "stepper_z", "extruder", "heater_bed", "fan", "bltouch", "probe", "safe_z_home",
        "input_shaper", "gcode_arcs", "mcu", "virtual_sdcard",
    ];

    pub(super) fn machine(catalog: &Catalog, files: &[SourceFile]) -> Machine {
        // The main file: the one with [printer], else the first one
        let main = files.iter().position(|f| f.text.lines().any(|l| l.trim() == "[printer]")).unwrap_or(0);
        let (mut ini, includes, mut saved) = Ini::parse(&files[main].text);
        let mut m = Machine::new(Source::Klipper, files.iter().map(|f| f.name.clone()).collect());
        // The included files given with it (by file name), under the main one
        let mut missing = Vec::new();
        let mut merged = Ini::default();
        for include in &includes {
            let name = include.rsplit('/').next().unwrap_or(include);
            match files.iter().enumerate().find(|(i, f)| *i != main && f.name == name) {
                Some((_, f)) => {
                    let (inc, _, inc_saved) = Ini::parse(&f.text);
                    merged.merge(inc);
                    saved.merge(inc_saved);
                }
                None => missing.push(include.clone()),
            }
        }
        merged.merge(ini);
        ini = merged;
        // SAVE_CONFIG: over everything (as Klipper)
        ini.merge(saved);
        if !missing.is_empty() {
            m.note(crate::t!(
                "Included files not given (their sections are not imported): {files}",
                files = missing.join(", ")
            ));
        }

        // The board: the comments of the configuration name it
        let all_text: String = files.iter().map(|f| f.text.as_str()).collect::<Vec<_>>().join("\n");
        m.board = board_in(catalog, &all_text);
        m.board_hint = all_text
            .lines()
            .filter(|l| l.trim_start().starts_with('#') && !l.starts_with("#*#"))
            .map(|l| l.trim_start_matches('#').trim())
            .find(|l| board_in(catalog, l).is_some())
            .map(String::from);

        // The machine
        let kinematics = ini.get("printer", "kinematics").unwrap_or("cartesian").trim().to_ascii_lowercase();
        m.kinematics = match kinematics.as_str() {
            "cartesian" => Kinematics::Cartesian,
            "corexy" => Kinematics::CoreXy,
            "delta" => Kinematics::Delta,
            other => {
                m.note(crate::t!(
                    "The kinematics `{name}` is not one of printhor's: Cartesian is proposed.",
                    name = other
                ));
                Kinematics::Cartesian
            }
        };
        // Without an extruder: a laser if a section names one, else a mill
        let laser = ini.sections.iter().any(|(n, _)| n.to_ascii_lowercase().contains("laser"));
        m.purpose = if ini.has("extruder") {
            Purpose::Fdm
        } else if laser {
            Purpose::Laser
        } else {
            Purpose::Cnc
        };

        // [printer]: the dynamics
        let p = "printer";
        if let Some(v) = ini.num(p, "max_velocity") {
            let f = from(p, "max_velocity", &number(v));
            m.set_num("DEFAULT_MAX_SPEED_PS", Some("x"), v, f.clone());
            m.set_num("DEFAULT_MAX_SPEED_PS", Some("y"), v, f);
        }
        if let Some(v) = ini.num(p, "max_accel") {
            let f = from(p, "max_accel", &number(v));
            m.set_num("DEFAULT_MAX_ACCEL_PS", Some("x"), v, f.clone());
            m.set_num("DEFAULT_MAX_ACCEL_PS", Some("y"), v, f);
        }
        if let Some(v) = ini.num(p, "max_z_velocity") {
            m.set_num("DEFAULT_MAX_SPEED_PS", Some("z"), v, from(p, "max_z_velocity", &number(v)));
        }
        if let Some(v) = ini.num(p, "max_z_accel") {
            m.set_num("DEFAULT_MAX_ACCEL_PS", Some("z"), v, from(p, "max_z_accel", &number(v)));
        }
        if let Some(v) = ini.num(p, "square_corner_velocity") {
            m.set_num("DEFAULT_CORNER_SPEED_CHANGE_PS", None, v, from(p, "square_corner_velocity", &number(v)));
        }

        // The probe first: Z may home on it, and the Z probe point depends on its offset
        let probe_section = ["bltouch", "probe"].into_iter().find(|s| ini.has(s));
        let mut probe_offset = [0.0f64; 2];
        if let Some(s) = probe_section {
            m.feature("with-probe", true, format!("[{s}]"));
            for (i, (key, axis)) in [("x_offset", "x"), ("y_offset", "y")].into_iter().enumerate() {
                if let Some(v) = ini.num(s, key) {
                    probe_offset[i] = v;
                    m.set_num("DEFAULT_PROBE_OFFSET_FU", Some(axis), v, from(s, key, &number(v)));
                }
            }
            // Klipper: the height of the nozzle when the probe triggers; printhor (as Marlin's
            // NOZZLE_TO_PROBE_OFFSET): where the probe triggers from the nozzle
            if let Some(v) = ini.num(s, "z_offset") {
                m.set_num("DEFAULT_PROBE_OFFSET_FU", Some("z"), -v, from(s, "z_offset", &number(v)));
            }
            if s == "bltouch" {
                if let Some(pin) = ini.get(s, "control_pin") {
                    pin_use(&mut m, PinFunction::ProbeControl, s, "control_pin", pin);
                }
                if let Some(pin) = ini.get(s, "sensor_pin") {
                    pin_use(&mut m, PinFunction::ProbeSensor, s, "sensor_pin", pin);
                }
            } else {
                if let Some(pin) = ini.get(s, "pin") {
                    pin_use(&mut m, PinFunction::ProbeSensor, s, "pin", pin);
                }
                m.note(crate::t!(
                    "[probe]: printhor's probe is a BLTouch (a servo deploys it); its offsets are imported."
                ));
            }
        } else {
            m.feature("with-probe", false, crate::t!("no [bltouch] nor [probe]"));
        }

        // The steppers
        for (section, axis) in [("stepper_x", "x"), ("stepper_y", "y"), ("stepper_z", "z"), ("extruder", "e")] {
            if !ini.has(section) {
                continue;
            }
            let s = section;
            if let Some(v) = ini.num(s, "microsteps") {
                m.set_num("DEFAULT_MICRO_STEPS_PER_AXIS", Some(axis), v, from(s, "microsteps", &number(v)));
            }
            if let Some(rd) = ini.num(s, "rotation_distance").filter(|v| *v > 0.0) {
                let steps = ini.num(s, "full_steps_per_rotation").unwrap_or(200.0);
                let gear = ini.get(s, "gear_ratio").and_then(gear_ratio).unwrap_or(1.0);
                let mut f = format!("[{s}] rotation_distance: {}", number(rd));
                if let Some(g) = ini.get(s, "gear_ratio") {
                    f.push_str(&format!(", gear_ratio: {g}"));
                }
                f.push_str(&format!(", full_steps_per_rotation: {}", number(steps)));
                m.set_num("DEFAULT_UNITS_PER_WU", Some(axis), steps * gear / rd, f);
            } else if let (Some(sd), Some(ms)) = (ini.num(s, "step_distance"), ini.num(s, "microsteps")) {
                m.set_num("DEFAULT_UNITS_PER_WU", Some(axis), 1.0 / (sd * ms), from(s, "step_distance", &number(sd)));
            }
            if let Some(pin) = ini.get(s, "step_pin") {
                pin_use(&mut m, PinFunction::Step(axis), s, "step_pin", pin);
            }
            if let Some(pin) = ini.get(s, "dir_pin") {
                let inverted = pin_use(&mut m, PinFunction::Dir(axis), s, "dir_pin", pin);
                m.set(invert_dir_param(axis), None, bool_text(inverted), from(s, "dir_pin", pin));
            }
            if let Some(pin) = ini.get(s, "enable_pin") {
                pin_use(&mut m, PinFunction::Enable(axis), s, "enable_pin", pin);
            }
            if axis == "e" {
                continue;
            }
            let i = ["x", "y", "z"].iter().position(|a| *a == axis).unwrap_or(0);
            // The end-stop
            let endstop = ini.get(s, "endstop_pin").unwrap_or_default().trim().to_string();
            if endstop.contains("virtual_endstop") {
                if endstop.starts_with("probe:") {
                    m.z_on_probe = true;
                } else {
                    m.note(crate::t!(
                        "[{section}] homes without an end-stop (sensorless, {pin}): printhor needs an end-stop switch.",
                        section = s,
                        pin = endstop.clone()
                    ));
                }
            } else if !endstop.is_empty() {
                let inverted = pin_use(&mut m, PinFunction::Endstop(axis), s, "endstop_pin", &endstop);
                if let Some(param) = endstop_inverted_param(axis) {
                    m.set(param, None, bool_text(inverted), from(s, "endstop_pin", &endstop));
                }
            }
            // The travel and the homing (Klipper's rule: an end-stop in the upper quarter of the
            // travel homes towards the maximum)
            let min = ini.num(s, "position_min").unwrap_or(0.0);
            let max = ini.num(s, "position_max");
            let at = ini.num(s, "position_endstop");
            let to_max = ini.flag(s, "homing_positive_dir").unwrap_or_else(|| match (at, max) {
                (Some(at), Some(max)) => at >= max - (max - min) / 4.0,
                _ => false,
            });
            match axis {
                "x" => m.set("X_HOME_TO_MAX", None, bool_text(to_max), from(s, "position_endstop", &at.map(number).unwrap_or_default())),
                "y" => m.set("Y_HOME_TO_MAX", None, bool_text(to_max), from(s, "position_endstop", &at.map(number).unwrap_or_default())),
                _ if to_max => m.note(crate::t!("Z homes towards its maximum: printhor homes Z towards the bed.")),
                _ => {}
            }
            // The world size from the G-code origin (the world origin, no home offset), the end-stop of
            // an axis homed towards its maximum at its end
            let size = if to_max { at.or(max) } else { max };
            if let Some(size) = size {
                let key = if to_max && at.is_some() { "position_endstop" } else { "position_max" };
                m.set_num(WORLD_SIZE, Some(["x", "y", "z"][i]), size, from(s, key, &number(size)));
            }
            // The homing point: where the end-stop at the minimum is (Klipper's position_endstop),
            // the minimum of the travel for an axis homed towards the maximum
            if axis == "z" && m.z_on_probe {
                m.note(crate::t!(
                    "Z homes on the probe: the offset to origin of Z keeps its value (the probe offset tells where the probe triggers)."
                ));
            } else {
                let (point, key) = if to_max { (min, "position_min") } else { at.map_or((min, "position_min"), |a| (a, "position_endstop")) };
                m.set_num(HOMING_POINT, Some(["x", "y", "z"][i]), point, from(s, key, &number(point)));
                if !to_max && min < point {
                    m.note(crate::t!(
                        "[{section}] travels {mm} mm below its end-stop (position_min): printhor's travel starts at the end-stop.",
                        section = s,
                        mm = number(point - min)
                    ));
                }
            }
            if let Some(v) = ini.num(s, "homing_speed") {
                m.set_num("HOMING_FEED_RATE_PS", Some(["x", "y", "z"][i]), v, from(s, "homing_speed", &number(v)));
            }
            if let Some(v) = ini.num(s, "homing_retract_dist") {
                let param = if axis == "z" { "HOMING_Z_BUMP_MM" } else { "HOMING_XY_BUMP_MM" };
                if axis != "y" || !m.settings.iter().any(|x| x.param == param) {
                    m.set_num(param, None, v, from(s, "homing_retract_dist", &number(v)));
                }
            }
        }
        // The Z probe signal homes Z: its polarity is the one of the Z end-stop
        if m.z_on_probe
            && let Some(sensor) = m.pins.iter().find(|p| p.function == PinFunction::ProbeSensor).cloned()
        {
            m.set("Z_ENDSTOP_INVERTED", None, bool_text(sensor.inverted), format!("{}: {}", sensor.from, sensor.text));
        }
        for extra in ["stepper_z1", "stepper_z2", "stepper_z3", "dual_carriage"] {
            if ini.has(extra) {
                m.note(crate::t!("[{section}]: printhor drives one motor per axis and one extruder.", section = extra));
            }
        }
        // More extruders: [extruder1], [extruder2]...
        let extruders = 1 + (1..8).take_while(|n| ini.has(&format!("extruder{n}"))).count();
        if extruders > 1 {
            m.set("NUM_EXTRUDERS", None, extruders.to_string(), format!("[extruder{}]", extruders - 1));
            m.note(crate::t!(
                "{n} extruders (Incubation in printhor): the extra ones take the settings of [extruder] (max temperature, current) but their thermistor and PID (T1 to T3), and only some boards drive them.",
                n = extruders
            ));
        }

        // The extruder and the hot-end
        let e = "extruder";
        if ini.has(e) {
            if let Some(v) = ini.num(e, "filament_diameter") {
                m.set_num("DEFAULT_FILAMENT_DIAMETER_MM", None, v, from(e, "filament_diameter", &number(v)));
            }
            // Klipper has no volumetric extrusion (M200): its G-code is in filament lengths
            m.feature("with-volumetric-extrusion", false, crate::t!("Klipper has no volumetric extrusion (M200)"));
            if let Some(v) = ini.num(e, "max_extrude_only_velocity") {
                m.set_num("DEFAULT_MAX_SPEED_PS", Some("e"), v, from(e, "max_extrude_only_velocity", &number(v)));
            }
            if let Some(v) = ini.num(e, "max_extrude_only_accel") {
                m.set_num("DEFAULT_MAX_ACCEL_PS", Some("e"), v, from(e, "max_extrude_only_accel", &number(v)));
            }
            match ini.num(e, "pressure_advance").filter(|v| *v > 0.0) {
                Some(v) => {
                    m.feature("with-pressure-advance", true, from(e, "pressure_advance", &number(v)));
                    m.set_num("DEFAULT_PRESSURE_ADVANCE_K", None, v, from(e, "pressure_advance", &number(v)));
                }
                None => m.feature("with-pressure-advance", false, crate::t!("no pressure_advance in [extruder]")),
            }
            heater(&mut m, &ini, e, Heater::HotEnd);
            // The hot-ends of the other extruders: their thermistor and PID (those of the first
            // one past T3), and one max temperature for every hot-end: the lowest
            for n in 1..extruders {
                let s = format!("extruder{n}");
                match n <= EXTRA_HOT_ENDS {
                    true => heater(&mut m, &ini, &s, Heater::ExtraHotEnd(n)),
                    false => {
                        if let Some(v) = ini.num(&s, "max_temp") {
                            m.max_temp(Heater::HotEnd, v, from(&s, "max_temp", &number(v)));
                        }
                    }
                }
            }
        }
        if ini.has("heater_bed") {
            m.feature("with-hot-bed", true, "[heater_bed]");
            heater(&mut m, &ini, "heater_bed", Heater::HotBed);
        } else if m.purpose == Purpose::Fdm {
            m.feature("with-hot-bed", false, crate::t!("no [heater_bed]"));
        }
        // The chamber: Klipper has none of its own, a [heater_generic] named after it
        let chamber = ini
            .sections
            .iter()
            .find(|(name, _)| name.starts_with("heater_generic ") && name.to_ascii_lowercase().contains("chamber"))
            .map(|(name, _)| name.clone());
        if let Some(name) = &chamber {
            m.feature("with-chamber", true, format!("[{name}]"));
            heater(&mut m, &ini, name, Heater::Chamber);
        }
        if let Some(pin) = ini.get("fan", "pin") {
            m.feature("with-fan-layer", true, "[fan]");
            pin_use(&mut m, PinFunction::LayerFan, "fan", "pin", pin);
        }
        // The fan of the hot-end heat sink: printhor's extra fan, on above 50 °C
        let hot_end_fan = ini.sections.iter().find(|(name, options)| {
            name.starts_with("heater_fan ") && options.get("heater").is_none_or(|h| h.trim() == "extruder")
        });
        if let Some((name, options)) = hot_end_fan {
            m.feature("with-fan-extra-1", true, format!("[{name}]"));
            if let Some(pin) = options.get("pin") {
                pin_use(&mut m, PinFunction::HotEndFan, name, "pin", pin);
            }
            if let Some(t) = options.get("heater_temp").and_then(|v| parse_number(v)) {
                m.set("HOT_END_FAN_TEMP", None, format!("{t:.1}"), format!("[{name}] heater_temp"));
            }
            if let Some(speed) = options.get("fan_speed").and_then(|v| parse_number(v)) {
                let percent = (speed * 100.0).round().clamp(1.0, 100.0);
                m.set("HOT_END_FAN_POWER", None, format!("{percent}"), format!("[{name}] fan_speed"));
            }
        }
        let hot_end_fan_name = hot_end_fan.map(|(name, _)| name.clone());

        // Homing Z in a safe place
        let sz = "safe_z_home";
        if let Some(xy) = ini.get(sz, "home_xy_position") {
            let values: Vec<f64> = xy.split(',').filter_map(parse_number).collect();
            if values.len() == 2 {
                // The nozzle goes there: the probe touches at the nozzle plus its offset
                for (i, axis) in ["x", "y"].into_iter().enumerate() {
                    let point = values[i] + if probe_section.is_some() { probe_offset[i] } else { 0.0 };
                    m.set_num("DEFAULT_Z_PROBE_POINT_FU", Some(axis), point, from(sz, "home_xy_position", xy));
                }
            }
            if let Some(v) = ini.num(sz, "z_hop") {
                m.set_num("HOMING_Z_RAISE_MM", None, v, from(sz, "z_hop", &number(v)));
            }
        }
        if ini.has("homing_override") {
            m.note(crate::t!("[homing_override]: the homing G-code of Klipper is not imported (printhor homes with G28)."));
        }

        // The drivers
        trinamic(&mut m, &ini);

        // Input shaping
        let is = "input_shaper";
        if ini.has(is) {
            m.feature("with-input-shaping", true, "[input_shaper]");
            for (axis, freq_param, damping_param) in
                [("x", "DEFAULT_INPUT_SHAPING_FREQ_X", "DEFAULT_INPUT_SHAPING_DAMPING_X"), ("y", "DEFAULT_INPUT_SHAPING_FREQ_Y", "DEFAULT_INPUT_SHAPING_DAMPING_Y")]
            {
                let key = format!("shaper_freq_{axis}");
                if let Some(v) = ini.num(is, &key) {
                    m.set_num(freq_param, None, v, from(is, &key, &number(v)));
                }
                let key = format!("damping_ratio_{axis}");
                match ini.num(is, &key) {
                    Some(v) => m.set_num(damping_param, None, v, from(is, &key, &number(v))),
                    // The damping the frequency was tuned with
                    None => m.set_num(damping_param, None, 0.1, crate::t!("[input_shaper] (Klipper's default damping, 0.1)")),
                }
            }
            let kind_x = ini.get(is, "shaper_type_x").or(ini.get(is, "shaper_type"));
            let kind_y = ini.get(is, "shaper_type_y").or(ini.get(is, "shaper_type"));
            let kind = kind_x.unwrap_or("mzv").trim().to_ascii_lowercase();
            let index = match kind.as_str() {
                "zv" => Some(0),
                "ei" | "2hump_ei" | "3hump_ei" => Some(1),
                "mzv" => Some(2),
                "zvd" => Some(3),
                _ => None,
            };
            match index {
                Some(index) => m.set("DEFAULT_INPUT_SHAPING_TYPE", None, index.to_string(), format!("[input_shaper] shaper_type: {kind}")),
                None => m.note(crate::t!("[input_shaper]: the shaper `{kind}` is not one of printhor's (ZV, EI, MZV, ZVD).", kind = kind.clone())),
            }
            if kind.contains("hump") {
                m.note(crate::t!("[input_shaper]: printhor has no multi-hump EI shaper: EI is used."));
            }
            if kind_y.is_some_and(|k| k.trim().to_ascii_lowercase() != kind) {
                m.note(crate::t!("[input_shaper]: printhor uses one shaper type for X and Y: the one of X."));
            }
        } else {
            m.feature("with-input-shaping", false, crate::t!("no [input_shaper]"));
        }
        // Klipper does not switch the power supply: printhor would wait for an M80 (that no sliced
        // file sends) to heat and to move
        m.feature("with-ps-on", false, crate::t!("Klipper has no power supply control (M80)"));

        if ini.has("gcode_arcs") {
            m.feature("with-arcs", true, "[gcode_arcs]");
        }

        // Pins of things printhor does not do: compared with the ones it uses
        for (name, options) in &ini.sections {
            if Some(name) == hot_end_fan_name.as_ref() {
                continue;
            }
            let kind = name.split_whitespace().next().unwrap_or_default();
            let keys: &[&str] = match kind {
                "heater_fan" | "controller_fan" | "fan_generic" | "output_pin" | "led" | "neopixel" | "servo" => &["pin"],
                "static_digital_output" => &["pins"],
                "filament_switch_sensor" => &["switch_pin"],
                _ => &[],
            };
            for key in keys {
                let Some(value) = options.get(*key) else { continue };
                for text in value.split(',').map(str::trim).filter(|t| !t.is_empty()) {
                    let (pin, mcu, _, inverted) = klipper_pin(text);
                    // A static output is held high (`!`: low), unless `value` says otherwise
                    let level = (kind == "static_digital_output").then_some(!inverted);
                    m.other_pins.push(OtherPin { pin, mcu, text: text.to_string(), from: format!("[{name}] {key}"), level });
                }
            }
        }

        // The link with the host: the baud rate of printhor's console. Klipper's default (250000)
        // where `serial` is a serial port: a native USB of Klipper (`usb-Klipper_…`) has none
        if let Some(baud) = ini.num("mcu", "baud") {
            m.host_baud = Some((baud.round() as u32, from("mcu", "baud", &number(baud))));
        } else if ini.get("mcu", "serial").is_some_and(|path| !path.contains("usb-Klipper")) {
            m.host_baud = Some((250000, crate::t!("[mcu] serial, at Klipper's default baud: 250000")));
        }

        // The bed mesh: Klipper's is bilinear, as printhor's (with-mesh-leveling)
        if ini.has("bed_mesh") {
            m.feature("with-mesh-leveling", true, "[bed_mesh]");
            if let Some(count) = ini.get("bed_mesh", "probe_count") {
                let n: Vec<f64> = count.split(',').filter_map(|v| parse_number(v.trim())).collect();
                if let Some(&x) = n.first() {
                    let y = n.get(1).copied().unwrap_or(x);
                    m.set_num("MESH_LEVELING_POINTS_X", None, x.round().clamp(2.0, 15.0), from("bed_mesh", "probe_count", count));
                    m.set_num("MESH_LEVELING_POINTS_Y", None, y.round().clamp(2.0, 15.0), from("bed_mesh", "probe_count", count));
                }
            }
            match ini.num("bed_mesh", "fade_end") {
                Some(v) => m.set_num("MESH_LEVELING_FADE_HEIGHT_MM", None, v.max(0.0), from("bed_mesh", "fade_end", &number(v))),
                None => m.set_num("MESH_LEVELING_FADE_HEIGHT_MM", None, 0.0, crate::t!("[bed_mesh] without fade_end: no fade (Klipper's default)")),
            }
            if ini.get("bed_mesh", "mesh_min").is_some() || ini.get("bed_mesh", "mesh_max").is_some() {
                m.note(crate::t!("[bed_mesh] mesh_min/mesh_max: not imported, printhor probes the bed within MESH_LEVELING_INSET_MM where the probe can go, centered on the world center."));
            }
        }
        // The firmware retraction (with-firmware-retraction): Klipper's defaults where not given
        if ini.has("firmware_retraction") {
            m.feature("with-firmware-retraction", true, "[firmware_retraction]");
            for (key, param, default) in [
                ("retract_length", "DEFAULT_RETRACT_LENGTH_MM", 0.0),
                ("retract_speed", "DEFAULT_RETRACT_SPEED_PS", 20.0),
                ("unretract_extra_length", "DEFAULT_RECOVER_EXTRA_MM", 0.0),
                ("unretract_speed", "DEFAULT_RECOVER_SPEED_PS", 10.0),
            ] {
                match ini.num("firmware_retraction", key) {
                    Some(v) => m.set_num(param, None, v, from("firmware_retraction", key, &number(v))),
                    None => m.set_num(param, None, default, crate::t!("[firmware_retraction] {key}: Klipper's default", key = key)),
                }
            }
            // Kalico's Z lift (Klipper has none)
            if let Some(v) = ini.num("firmware_retraction", "z_hop_height") {
                m.set_num("DEFAULT_RETRACT_Z_HOP_MM", None, v.abs(), from("firmware_retraction", "z_hop_height", &number(v)));
            }
        }

        let handled = |name: &str| {
            let kind = name.split_whitespace().next().unwrap_or_default();
            READ.contains(&name)
                || matches!(kind, "tmc2208" | "tmc2209" | "tmc2225" | "tmc2226" | "tmc2130" | "tmc2240" | "tmc2660" | "tmc5160" | "thermistor")
                || matches!(kind, "heater_fan" | "controller_fan" | "fan_generic" | "output_pin" | "static_digital_output")
                || matches!(kind, "homing_override" | "bed_mesh" | "firmware_retraction" | "stepper_z1" | "stepper_z2" | "stepper_z3" | "dual_carriage")
                || kind.strip_prefix("extruder").is_some_and(|n| n.parse::<u8>().is_ok())
        };
        let mut ignored: Vec<String> = Vec::new();
        let mut macros = 0;
        for (name, _) in &ini.sections {
            if handled(name) {
                continue;
            }
            if name.starts_with("gcode_macro ") || name.starts_with("delayed_gcode ") {
                macros += 1;
            } else {
                ignored.push(format!("[{name}]"));
            }
        }
        if macros > 0 {
            ignored.push(crate::t!("{n} G-code macro(s)", n = macros));
        }
        if !ignored.is_empty() {
            m.note(crate::t!("Not used by printhor: {sections}.", sections = ignored.join(", ")));
        }
        m
    }

    /// The heater, its thermistor and its pins
    fn heater(m: &mut Machine, ini: &Ini, s: &str, which: Heater) {
        let (beta_param, r25_param, pull_up_param, work) = which.thermistor();
        if let Some((heater_pin, sensor_pin)) = which.pins() {
            if let Some(pin) = ini.get(s, "heater_pin") {
                pin_use(m, heater_pin, s, "heater_pin", pin);
            }
            if let Some(pin) = ini.get(s, "sensor_pin") {
                pin_use(m, sensor_pin, s, "sensor_pin", pin);
            }
        }
        if let Some(v) = ini.num(s, "pullup_resistor") {
            m.set_num(pull_up_param, None, v, from(s, "pullup_resistor", &number(v)));
        }
        // Klipper shuts down beyond it, as printhor (which takes targets up to 15 °C below)
        if let Some(v) = ini.num(s, "max_temp") {
            m.max_temp(which, v, from(s, "max_temp", &number(v)));
        }
        // The PID, a parameter of each heater (Klipper's units are Marlin's)
        if ini.get(s, "control").is_some_and(|c| c.trim() == "pid")
            && let (Some(p), Some(i), Some(d)) = (ini.num(s, "pid_kp"), ini.num(s, "pid_ki"), ini.num(s, "pid_kd"))
        {
            let keys = |param: &str| match param.rsplit('_').next() {
                Some("KP") => "pid_kp",
                Some("KI") => "pid_ki",
                _ => "pid_kd",
            };
            which.set_pid(m, [p, i, d], |param, v| from(s, keys(param), &number(v)));
        }
        let Some(kind) = ini.get(s, "sensor_type").map(str::trim) else { return };
        let known = KLIPPER_THERMISTORS.iter().find(|(name, _)| name.eq_ignore_ascii_case(kind)).map(|(_, t)| *t);
        // A thermistor of the configuration: [thermistor <name>]
        let custom = || -> Option<(f64, f64)> {
            let section = format!("thermistor {kind}");
            let t1 = ini.num(&section, "temperature1")?;
            let r1 = ini.num(&section, "resistance1")?;
            if let Some(beta) = ini.num(&section, "beta") {
                return from_beta(t1, r1, beta);
            }
            let t2 = ini.num(&section, "temperature2")?;
            let r2 = ini.num(&section, "resistance2")?;
            let mut points = vec![(t1, r1), (t2, r2)];
            if let (Some(t3), Some(r3)) = (ini.num(&section, "temperature3"), ini.num(&section, "resistance3")) {
                points.push((t3, r3));
            }
            fit(&points, work)
        };
        match known.and_then(|t| beta_r25(t, work)).or_else(custom) {
            Some((beta, r25)) => {
                let f = from(s, "sensor_type", kind);
                m.set(beta_param, None, format!("{beta:.1}"), f.clone());
                m.set(r25_param, None, format!("{r25:.1}"), f);
            }
            None => m.note(crate::t!(
                "[{section}] sensor_type: {kind} is not a thermistor printhor reads (an NTC with a beta): its parameters keep their values.",
                section = s,
                kind = kind
            )),
        }
    }

    /// The Trinamic drivers: UART ones (TMC2208, TMC2209 and their variants) are printhor's
    fn trinamic(m: &mut Machine, ini: &Ini) {
        let mut uart = false;
        let mut holds: Vec<f64> = Vec::new();
        let mut senses: Vec<(f64, String)> = Vec::new();
        let mut interpolate: Vec<(bool, String)> = Vec::new();
        let mut stealth: Vec<String> = Vec::new();
        for (name, options) in &ini.sections {
            let mut words = name.split_whitespace();
            let (Some(driver), Some(stepper)) = (words.next(), words.next()) else { continue };
            let driver = driver.to_ascii_lowercase();
            let spi = matches!(driver.as_str(), "tmc2130" | "tmc2240" | "tmc2660" | "tmc5160");
            if !matches!(driver.as_str(), "tmc2208" | "tmc2209" | "tmc2225" | "tmc2226") && !spi {
                continue;
            }
            let Some(axis) = stepper_axis(stepper) else {
                // The drivers of the extra extruders take the settings of the first one
                if !stepper.starts_with("extruder") {
                    m.note(crate::t!("[{section}]: printhor drives one motor per axis and one extruder.", section = name.clone()));
                }
                continue;
            };
            if spi {
                m.note(crate::t!(
                    "[{section}]: printhor talks to the Trinamic drivers by UART (TMC2208, TMC2209), not by SPI.",
                    section = name.clone()
                ));
                continue;
            }
            uart = true;
            let model = driver.to_uppercase();
            if matches!(driver.as_str(), "tmc2208" | "tmc2225") {
                m.note(crate::t!(
                    "{axis}: {model}. printhor sets it up as a TMC2209 (the registers it writes and reads back are the same on both, one driver per UART wire at address 0); it has no StallGuard, which printhor does not use.",
                    axis = axis.to_uppercase(),
                    model = model.clone()
                ));
            }
            if let Some(pin) = options.get("uart_pin") {
                pin_use(m, PinFunction::DriverUart(axis), name, "uart_pin", pin);
            }
            if options.contains_key("tx_pin") {
                m.note(crate::t!("[{section}] tx_pin: printhor talks to each driver on a single wire (uart_pin).", section = name.clone()));
            }
            if options.get("uart_address").and_then(|v| parse_number(v)).is_some_and(|a| a != 0.0) {
                m.note(crate::t!(
                    "[{section}] uart_address: the address of the driver is fixed by the printhor board.",
                    section = name.clone()
                ));
            }
            let run = options.get("run_current").and_then(|v| parse_number(v));
            if let Some(a) = run {
                m.set("TRINAMIC_RUN_CURRENT_MA", Some(axis), format!("{:.0}", a * 1000.0), from(name, "run_current", &number(a)));
            }
            if let (Some(run), Some(hold)) = (run, options.get("hold_current").and_then(|v| parse_number(v)))
                && run > 0.0
            {
                holds.push(hold / run);
            }
            if let Some(v) = options.get("sense_resistor").and_then(|v| parse_number(v)) {
                senses.push((v, from(name, "sense_resistor", &number(v))));
            }
            let i = options.get("interpolate").map(|v| v.trim().eq_ignore_ascii_case("true")).unwrap_or(true);
            interpolate.push((i, format!("[{name}] interpolate: {i}")));
            if options.get("stealthchop_threshold").and_then(|v| parse_number(v)).is_some_and(|v| v > 0.0) {
                stealth.push(axis.to_uppercase());
            }
        }
        m.feature("with-trinamic", uart, if uart { "[tmc2209 …]".to_string() } else { crate::t!("no UART Trinamic driver") });
        if !uart {
            return;
        }
        if let Some(first) = holds.first().copied() {
            if holds.iter().all(|h| (h - first).abs() < 0.01) {
                m.set("TRINAMIC_HOLD_MULTIPLIER", None, format!("{first:.2}"), "hold_current / run_current".to_string());
            } else {
                m.note(crate::t!("The hold current is not the same fraction of the run current on every driver: printhor uses one for all."));
            }
        }
        if let Some((first, f)) = senses.first().cloned() {
            if senses.iter().all(|(s, _)| (s - first).abs() < 1e-6) {
                m.set_num("TRINAMIC_RSENSE_OHMS", None, first, f);
            } else {
                m.note(crate::t!("The drivers have different sense resistors: printhor uses one for all."));
            }
        }
        if let Some((first, f)) = interpolate.first().cloned() {
            if interpolate.iter().all(|(i, _)| *i == first) {
                m.set("TMC_INTERPOLATE_ALL_AXES", None, bool_text(first), f);
            } else {
                m.note(crate::t!("The interpolation is not the same on every driver: printhor sets it for all (TMC_INTERPOLATE_ALL_AXES)."));
            }
        }
        if !stealth.is_empty() {
            m.note(crate::t!(
                "StealthChop on {axes} (stealthchop_threshold): printhor drives the motors in SpreadCycle (more torque, more noise).",
                axes = stealth.join(", ")
            ));
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Marlin
// ---------------------------------------------------------------------------------------------

mod marlin {
    use super::*;

    /// The `#define`s of the configuration that apply: the ones not commented out, outside of the
    /// `#if` branches known to be off (an unknown condition, `HAS_TRINAMIC_CONFIG`, keeps both)
    #[derive(Default, Debug)]
    pub(super) struct Defines {
        pub map: BTreeMap<String, String>,
    }

    /// The text without comments (`//`, `/* */`), and the lines continued with `\` joined
    fn uncomment(text: &str) -> String {
        let chars: Vec<char> = text.chars().collect();
        let mut out = String::with_capacity(text.len());
        let mut i = 0;
        let mut string = false;
        while i < chars.len() {
            let c = chars[i];
            if string {
                out.push(c);
                if c == '\\' && i + 1 < chars.len() {
                    out.push(chars[i + 1]);
                    i += 2;
                    continue;
                }
                if c == '"' || c == '\n' {
                    string = false;
                }
                i += 1;
                continue;
            }
            match (c, chars.get(i + 1)) {
                ('"', _) => {
                    string = true;
                    out.push(c);
                    i += 1;
                }
                ('/', Some('/')) => {
                    while i < chars.len() && chars[i] != '\n' {
                        i += 1;
                    }
                }
                ('/', Some('*')) => {
                    i += 2;
                    while i + 1 < chars.len() && !(chars[i] == '*' && chars[i + 1] == '/') {
                        if chars[i] == '\n' {
                            out.push('\n');
                        }
                        i += 1;
                    }
                    i += 2;
                }
                _ => {
                    out.push(c);
                    i += 1;
                }
            }
        }
        out.replace("\\\r\n", " ").replace("\\\n", " ")
    }

    /// A frame of `#if`: whether its branch is taken (`None`: not known, kept)
    struct Frame {
        taken: Option<bool>,
        /// A branch before was taken
        done: Option<bool>,
    }

    impl Defines {
        pub fn read(&mut self, text: &str) {
            let mut stack: Vec<Frame> = Vec::new();
            for line in uncomment(text).lines() {
                let t = line.trim();
                let Some(directive) = t.strip_prefix('#') else { continue };
                let directive = directive.trim_start();
                let (word, rest) = directive.split_once(char::is_whitespace).unwrap_or((directive, ""));
                let rest = rest.trim();
                let active = stack.iter().all(|f| f.taken != Some(false));
                match word {
                    "if" => {
                        let taken = if active { self.condition(rest) } else { Some(false) };
                        stack.push(Frame { taken, done: taken });
                    }
                    "ifdef" | "ifndef" => {
                        let defined = self.map.contains_key(rest.split_whitespace().next().unwrap_or_default());
                        let taken = if active { Some(defined == (word == "ifdef")) } else { Some(false) };
                        stack.push(Frame { taken, done: taken });
                    }
                    "elif" => {
                        let outer = stack.len().saturating_sub(1);
                        let parent_active = stack[..outer].iter().all(|f| f.taken != Some(false));
                        let condition = self.condition(rest);
                        if let Some(frame) = stack.last_mut() {
                            frame.taken = match (parent_active, frame.done) {
                                (false, _) | (true, Some(true)) => Some(false),
                                (true, Some(false)) => condition,
                                (true, None) => condition.filter(|c| !c).or(None),
                            };
                            frame.done = match (frame.done, frame.taken) {
                                (Some(true), _) | (_, Some(true)) => Some(true),
                                (Some(false), Some(false)) => Some(false),
                                _ => None,
                            };
                        }
                    }
                    "else" => {
                        let outer = stack.len().saturating_sub(1);
                        let parent_active = stack[..outer].iter().all(|f| f.taken != Some(false));
                        if let Some(frame) = stack.last_mut() {
                            frame.taken = if parent_active { frame.done.map(|d| !d) } else { Some(false) };
                        }
                    }
                    "endif" => {
                        stack.pop();
                    }
                    "define" if active => {
                        let name: String = rest.chars().take_while(|c| c.is_ascii_alphanumeric() || *c == '_').collect();
                        if name.is_empty() || rest[name.len()..].starts_with('(') {
                            continue;
                        }
                        // The first definition: another one is in a branch not known to be off
                        self.map.entry(name.clone()).or_insert_with(|| rest[name.len()..].trim().to_string());
                    }
                    "undef" if active => {
                        self.map.remove(rest.split_whitespace().next().unwrap_or_default());
                    }
                    _ => {}
                }
            }
        }

        pub fn has(&self, name: &str) -> bool {
            self.map.contains_key(name)
        }

        /// Defined and not `0` / `false`, as Marlin's `ENABLED()`
        pub fn enabled(&self, name: &str) -> bool {
            match self.map.get(name) {
                Some(v) => !matches!(v.trim(), "0" | "false"),
                None => false,
            }
        }

        pub fn text(&self, name: &str) -> Option<&str> {
            self.map.get(name).map(|v| v.trim())
        }

        pub fn string(&self, name: &str) -> Option<String> {
            let v = self.text(name)?;
            v.strip_prefix('"').and_then(|v| v.strip_suffix('"')).map(String::from)
        }

        pub fn num(&self, name: &str) -> Option<f64> {
            self.eval(self.text(name)?, 0)
        }

        /// The values of an array `{ 80, 80, 400, 93 }`
        pub fn array(&self, name: &str) -> Option<Vec<Option<f64>>> {
            let v = self.text(name)?;
            let inner = v.strip_prefix('{')?.strip_suffix('}')?;
            Some(split_top(inner).into_iter().map(|item| self.eval(&item, 0)).collect())
        }

        pub fn eval(&self, text: &str, depth: u8) -> Option<f64> {
            if depth > 8 {
                return None;
            }
            let tokens = tokenize(text);
            let mut parser = Expr { tokens: &tokens, i: 0, defs: self, depth, condition: false };
            let v = parser.or()?;
            (parser.i == tokens.len()).then_some(v)
        }

        /// A condition of `#if`: `None` when it depends on what the files do not define
        fn condition(&self, text: &str) -> Option<bool> {
            let tokens = tokenize(text);
            let mut parser = Expr { tokens: &tokens, i: 0, defs: self, depth: 0, condition: true };
            let v = parser.or()?;
            (parser.i == tokens.len()).then_some(v != 0.0)
        }
    }

    /// Splits at the commas of the top level
    fn split_top(text: &str) -> Vec<String> {
        let mut out = vec![String::new()];
        let mut depth = 0i32;
        for c in text.chars() {
            match c {
                '(' | '{' => depth += 1,
                ')' | '}' => depth -= 1,
                ',' if depth == 0 => {
                    out.push(String::new());
                    continue;
                }
                _ => {}
            }
            if let Some(last) = out.last_mut() {
                last.push(c);
            }
        }
        out.into_iter().map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect()
    }

    #[derive(Clone, Debug, PartialEq)]
    enum Tok {
        Ident(String),
        Num(f64),
        Op(&'static str),
        Open,
        Close,
        Comma,
        Other,
    }

    fn tokenize(text: &str) -> Vec<Tok> {
        let chars: Vec<char> = text.chars().collect();
        let mut out = Vec::new();
        let mut i = 0;
        const OPS: [&str; 15] = ["&&", "||", "==", "!=", "<=", ">=", "<", ">", "+", "-", "*", "/", "%", "!", "?"];
        while i < chars.len() {
            let c = chars[i];
            if c.is_whitespace() {
                i += 1;
            } else if c.is_ascii_digit() || (c == '.' && chars.get(i + 1).is_some_and(|d| d.is_ascii_digit())) {
                let start = i;
                while i < chars.len() && (chars[i].is_ascii_alphanumeric() || chars[i] == '.') {
                    i += 1;
                }
                let raw: String = chars[start..i].iter().collect();
                let cleaned = raw.trim_end_matches(['f', 'F', 'u', 'U', 'l', 'L']);
                let value = if let Some(hex) = cleaned.strip_prefix("0x").or(cleaned.strip_prefix("0X")) {
                    i64::from_str_radix(hex, 16).ok().map(|v| v as f64)
                } else {
                    cleaned.parse::<f64>().ok()
                };
                out.push(value.map_or(Tok::Other, Tok::Num));
            } else if c.is_ascii_alphabetic() || c == '_' {
                let start = i;
                while i < chars.len() && (chars[i].is_ascii_alphanumeric() || chars[i] == '_') {
                    i += 1;
                }
                out.push(Tok::Ident(chars[start..i].iter().collect()));
            } else if c == '(' {
                out.push(Tok::Open);
                i += 1;
            } else if c == ')' {
                out.push(Tok::Close);
                i += 1;
            } else if c == ',' {
                out.push(Tok::Comma);
                i += 1;
            } else {
                let two: String = chars[i..(i + 2).min(chars.len())].iter().collect();
                if let Some(op) = OPS.iter().find(|op| op.len() == 2 && **op == two) {
                    out.push(Tok::Op(op));
                    i += 2;
                } else if let Some(op) = OPS.iter().find(|op| op.len() == 1 && op.starts_with(c)) {
                    out.push(Tok::Op(op));
                    i += 1;
                } else {
                    out.push(Tok::Other);
                    i += 1;
                }
            }
        }
        out
    }

    /// A C expression of the preprocessor (numbers; `#if` conditions with `ENABLED()`, `defined`...).
    /// `None`: not known (an undefined name, a macro of Marlin's own headers)
    struct Expr<'a> {
        tokens: &'a [Tok],
        i: usize,
        defs: &'a Defines,
        depth: u8,
        condition: bool,
    }

    fn truth(v: Option<f64>) -> Option<bool> {
        v.map(|v| v != 0.0)
    }

    fn num(b: bool) -> f64 {
        if b { 1.0 } else { 0.0 }
    }

    impl Expr<'_> {
        fn peek(&self) -> Option<&Tok> {
            self.tokens.get(self.i)
        }

        fn eat_op(&mut self, op: &str) -> bool {
            if matches!(self.peek(), Some(Tok::Op(o)) if *o == op) {
                self.i += 1;
                true
            } else {
                false
            }
        }

        fn or(&mut self) -> Option<f64> {
            let mut left = self.and();
            while self.eat_op("||") {
                let right = self.and();
                left = match (truth(left), truth(right)) {
                    (Some(true), _) | (_, Some(true)) => Some(1.0),
                    (Some(false), Some(false)) => Some(0.0),
                    _ => None,
                };
            }
            left
        }

        fn and(&mut self) -> Option<f64> {
            let mut left = self.compare();
            while self.eat_op("&&") {
                let right = self.compare();
                left = match (truth(left), truth(right)) {
                    (Some(false), _) | (_, Some(false)) => Some(0.0),
                    (Some(true), Some(true)) => Some(1.0),
                    _ => None,
                };
            }
            left
        }

        fn compare(&mut self) -> Option<f64> {
            let mut left = self.sum();
            loop {
                let op = match self.peek() {
                    Some(Tok::Op(o)) if ["==", "!=", "<", ">", "<=", ">="].contains(o) => *o,
                    _ => return left,
                };
                self.i += 1;
                let right = self.sum();
                left = left.zip(right).map(|(a, b)| {
                    num(match op {
                        "==" => a == b,
                        "!=" => a != b,
                        "<" => a < b,
                        ">" => a > b,
                        "<=" => a <= b,
                        _ => a >= b,
                    })
                });
            }
        }

        fn sum(&mut self) -> Option<f64> {
            let mut left = self.product();
            loop {
                if self.eat_op("+") {
                    let right = self.product();
                    left = left.zip(right).map(|(a, b)| a + b);
                } else if self.eat_op("-") {
                    let right = self.product();
                    left = left.zip(right).map(|(a, b)| a - b);
                } else {
                    return left;
                }
            }
        }

        fn product(&mut self) -> Option<f64> {
            let mut left = self.unary();
            loop {
                if self.eat_op("*") {
                    let right = self.unary();
                    left = left.zip(right).map(|(a, b)| a * b);
                } else if self.eat_op("/") {
                    let right = self.unary();
                    left = left.zip(right).and_then(|(a, b)| (b != 0.0).then(|| a / b));
                } else if self.eat_op("%") {
                    let right = self.unary();
                    left = left.zip(right).and_then(|(a, b)| (b != 0.0).then(|| a % b));
                } else {
                    return left;
                }
            }
        }

        fn unary(&mut self) -> Option<f64> {
            if self.eat_op("!") {
                return self.unary().map(|v| num(v == 0.0));
            }
            if self.eat_op("-") {
                return self.unary().map(|v| -v);
            }
            if self.eat_op("+") {
                return self.unary();
            }
            self.primary()
        }

        /// The arguments of a function-like macro (names)
        fn names(&mut self) -> Option<Vec<String>> {
            if self.peek() != Some(&Tok::Open) {
                return None;
            }
            self.i += 1;
            let mut names = Vec::new();
            let mut depth = 0;
            while let Some(t) = self.peek().cloned() {
                self.i += 1;
                match t {
                    Tok::Open => depth += 1,
                    Tok::Close if depth == 0 => return Some(names),
                    Tok::Close => depth -= 1,
                    Tok::Ident(n) if depth == 0 => names.push(n),
                    _ => {}
                }
            }
            None
        }

        fn primary(&mut self) -> Option<f64> {
            match self.peek().cloned()? {
                Tok::Num(v) => {
                    self.i += 1;
                    Some(v)
                }
                Tok::Open => {
                    self.i += 1;
                    let v = self.or();
                    if self.peek() == Some(&Tok::Close) {
                        self.i += 1;
                    }
                    v
                }
                Tok::Ident(name) => {
                    self.i += 1;
                    match name.as_str() {
                        "true" | "HIGH" => return Some(1.0),
                        "false" | "LOW" => return Some(0.0),
                        "defined" => {
                            let target = match self.peek().cloned() {
                                Some(Tok::Ident(n)) => {
                                    self.i += 1;
                                    Some(n)
                                }
                                _ => self.names().and_then(|n| n.into_iter().next()),
                            };
                            return target.map(|n| num(self.defs.has(&n)));
                        }
                        "ENABLED" | "DISABLED" | "ANY" | "ALL" | "BOTH" | "EITHER" | "NONE" => {
                            let names = self.names()?;
                            let on: Vec<bool> = names.iter().map(|n| self.defs.enabled(n)).collect();
                            return Some(num(match name.as_str() {
                                "ENABLED" | "ALL" | "BOTH" => on.iter().all(|b| *b),
                                "DISABLED" | "NONE" => !on.iter().any(|b| *b),
                                _ => on.iter().any(|b| *b),
                            }));
                        }
                        _ => {}
                    }
                    if self.peek() == Some(&Tok::Open) {
                        // A macro of Marlin's own headers (TERN, AXIS_IS_TMC...): not known
                        self.names();
                        return None;
                    }
                    let value = self.defs.text(&name)?;
                    if value.is_empty() {
                        return if self.condition { Some(1.0) } else { None };
                    }
                    self.defs.eval(value, self.depth + 1)
                }
                _ => {
                    self.i += 1;
                    None
                }
            }
        }
    }

    const AXES: [&str; 3] = ["x", "y", "z"];

    pub(super) fn machine(catalog: &Catalog, files: &[SourceFile]) -> Machine {
        let mut d = Defines::default();
        // Configuration.h first: Configuration_adv.h reads its options
        let mut ordered: Vec<&SourceFile> = files.iter().collect();
        ordered.sort_by_key(|f| (f.name.to_ascii_lowercase().contains("_adv"), f.name.clone()));
        for f in &ordered {
            d.read(&f.text);
        }
        let mut m = Machine::new(Source::Marlin, files.iter().map(|f| f.name.clone()).collect());
        if !files.iter().any(|f| f.name.to_ascii_lowercase().contains("_adv")) {
            m.note(crate::t!(
                "Without Configuration_adv.h: the driver currents, micro-steps, linear advance and input shaping are not imported."
            ));
        }
        // Marlin's center of the bed, when the files do not define it
        for (center, size) in [("X_CENTER", "X_BED_SIZE"), ("Y_CENTER", "Y_BED_SIZE")] {
            if !d.has(center) {
                let value = if d.enabled("BED_CENTER_AT_0_0") { "0".to_string() } else { format!("(({size}) / 2)") };
                d.map.insert(center.to_string(), value);
            }
        }
        let def = |name: &str, value: &str| format!("#define {name} {value}");
        let defv = |d: &Defines, name: &str| def(name, d.text(name).unwrap_or_default());

        if let Some(board) = d.text("MOTHERBOARD") {
            m.board = board_in(catalog, board);
            m.board_hint = Some(board.to_string());
        }
        if let Some(name) = d.string("CUSTOM_MACHINE_NAME").filter(|n| !n.trim().is_empty()) {
            m.set("MACHINE_TYPE", None, name, defv(&d, "CUSTOM_MACHINE_NAME"));
        }

        // The machine
        m.kinematics = if d.enabled("COREXY") {
            Kinematics::CoreXy
        } else if d.enabled("DELTA") {
            Kinematics::Delta
        } else {
            for other in ["COREXZ", "COREYZ", "MARKFORGED_XY", "MARKFORGED_YX", "MORGAN_SCARA", "MP_SCARA", "AXEL_TPARA", "POLAR"] {
                if d.enabled(other) {
                    m.note(crate::t!("The kinematics `{name}` is not one of printhor's: Cartesian is proposed.", name = other));
                }
            }
            Kinematics::Cartesian
        };
        let extruders = d.num("EXTRUDERS").unwrap_or(1.0);
        m.purpose = if d.enabled("LASER_FEATURE") {
            Purpose::Laser
        } else if d.enabled("SPINDLE_FEATURE") || extruders < 1.0 {
            Purpose::Cnc
        } else {
            Purpose::Fdm
        };
        if extruders > 1.0 {
            m.set_num("NUM_EXTRUDERS", None, extruders, defv(&d, "EXTRUDERS"));
            m.note(crate::t!(
                "{n} extruders (Incubation in printhor): the extra ones take the settings of the first one (temperatures, PID, current), and only some boards drive them.",
                n = extruders
            ));
        }

        // The index of E in the arrays: after the linear axes
        let extra_axes = ["I", "J", "K", "U", "V", "W"].iter().filter(|a| d.has(&format!("{a}_DRIVER_TYPE"))).count();
        let e_index = 3 + extra_axes;
        let axis_index = |axis: &str| match axis {
            "x" => 0,
            "y" => 1,
            "z" => 2,
            _ => e_index,
        };

        // Steps: Marlin's are micro-steps per mm; printhor's full steps per mm, times its micro-steps
        let micro = |d: &Defines, axis: &str| {
            let name = if axis == "e" { "E0_MICROSTEPS".to_string() } else { format!("{}_MICROSTEPS", axis.to_uppercase()) };
            d.num(&name).map(|v| (v, defv(d, &name)))
        };
        let mut assumed = false;
        if let Some(steps) = d.array("DEFAULT_AXIS_STEPS_PER_UNIT") {
            for axis in ["x", "y", "z", "e"] {
                let Some(Some(per_mm)) = steps.get(axis_index(axis)).copied() else { continue };
                let (ms, ms_from) = micro(&d, axis).unwrap_or_else(|| {
                    assumed = true;
                    (16.0, crate::t!("16 micro-steps (Marlin's default)"))
                });
                if ms > 0.0 {
                    m.set_num("DEFAULT_MICRO_STEPS_PER_AXIS", Some(axis_static(axis)), ms, ms_from.clone());
                    m.set_num(
                        "DEFAULT_UNITS_PER_WU",
                        Some(axis_static(axis)),
                        per_mm / ms,
                        format!("{} \u{f7} {}", defv(&d, "DEFAULT_AXIS_STEPS_PER_UNIT"), number(ms)),
                    );
                }
            }
        }
        if assumed {
            m.note(crate::t!("The micro-steps are not in the files (Configuration_adv.h): 16 assumed to convert the steps per mm."));
        }
        for (name, param) in [("DEFAULT_MAX_FEEDRATE", "DEFAULT_MAX_SPEED_PS"), ("DEFAULT_MAX_ACCELERATION", "DEFAULT_MAX_ACCEL_PS")] {
            if let Some(values) = d.array(name) {
                for axis in ["x", "y", "z", "e"] {
                    if let Some(Some(v)) = values.get(axis_index(axis)).copied() {
                        m.set_num(param, Some(axis_static(axis)), v, defv(&d, name));
                    }
                }
            }
        }
        // The corners: the classic jerk is the speed change of M205 X; the junction deviation, the
        // square corner velocity at the print acceleration
        if d.enabled("CLASSIC_JERK") {
            if let Some(v) = d.num("DEFAULT_XJERK") {
                m.set_num("DEFAULT_CORNER_SPEED_CHANGE_PS", None, v, defv(&d, "DEFAULT_XJERK"));
            }
        } else if let Some(jd) = d.num("JUNCTION_DEVIATION_MM") {
            let accel = d.num("DEFAULT_ACCELERATION").unwrap_or(3000.0);
            let v = (jd * accel / (std::f64::consts::SQRT_2 - 1.0)).sqrt();
            m.set_num(
                "DEFAULT_CORNER_SPEED_CHANGE_PS",
                None,
                (v * 100.0).round() / 100.0,
                format!("{}, DEFAULT_ACCELERATION {}", defv(&d, "JUNCTION_DEVIATION_MM"), number(accel)),
            );
        }

        // Directions
        for (name, param) in [("INVERT_X_DIR", "INVERT_X_DIR"), ("INVERT_Y_DIR", "INVERT_Y_DIR"), ("INVERT_Z_DIR", "INVERT_Z_DIR"), ("INVERT_E0_DIR", "INVERT_E_DIR")] {
            if d.has(name) {
                m.set(param, None, bool_text(d.enabled(name)), defv(&d, name));
            }
        }
        // The enable signal: printhor's is active low (Marlin's X_ENABLE_ON 0)
        for axis in ["x", "y", "z", "e"] {
            let name = if axis == "e" { "E_ENABLE_ON".to_string() } else { format!("{}_ENABLE_ON", axis.to_uppercase()) };
            if let Some(v) = d.num(&name) {
                m.pins.push(PinUse {
                    function: PinFunction::Enable(axis_static(axis)),
                    pin: None,
                    mcu: None,
                    pull: None,
                    inverted: v == 0.0,
                    text: defv(&d, &name),
                    from: defv(&d, &name),
                });
            }
        }

        // The probe
        let probes = ["BLTOUCH", "FIX_MOUNTED_PROBE", "NOZZLE_AS_PROBE", "TOUCH_MI_PROBE", "SOLENOID_PROBE", "BIQU_MICROPROBE_V1", "BIQU_MICROPROBE_V2", "MAG_MOUNTED_PROBE", "Z_PROBE_SLED", "RACK_AND_PINION_PROBE"];
        let probe = probes.iter().find(|p| d.enabled(p)).copied().or_else(|| d.has("Z_PROBE_SERVO_NR").then_some("Z_PROBE_SERVO_NR"));
        match probe {
            Some(kind) => {
                m.feature("with-probe", true, def(kind, ""));
                if kind != "BLTOUCH" {
                    m.note(crate::t!("{kind}: printhor's probe is a BLTouch (a servo deploys it); its offsets are imported.", kind = kind));
                }
                if let Some(offset) = d.array("NOZZLE_TO_PROBE_OFFSET") {
                    for (i, axis) in AXES.iter().enumerate() {
                        if let Some(Some(v)) = offset.get(i).copied() {
                            m.set_num("DEFAULT_PROBE_OFFSET_FU", Some(axis_static(axis)), v, defv(&d, "NOZZLE_TO_PROBE_OFFSET"));
                        }
                    }
                }
                m.z_on_probe = d.enabled("USE_PROBE_FOR_Z_HOMING") || d.enabled("Z_MIN_PROBE_USES_Z_MIN_ENDSTOP_PIN") || kind == "BLTOUCH";
            }
            None => m.feature("with-probe", false, crate::t!("no probe defined")),
        }
        if d.enabled("Z_SAFE_HOMING") {
            for (axis, name) in [("x", "Z_SAFE_HOMING_X_POINT"), ("y", "Z_SAFE_HOMING_Y_POINT")] {
                if let Some(v) = d.num(name) {
                    m.set_num("DEFAULT_Z_PROBE_POINT_FU", Some(axis_static(axis)), v, defv(&d, name));
                }
            }
        }

        // Homing and end-stops
        let pull_of = |axis: &str, side: &str| -> Option<Pull> {
            let a = axis.to_uppercase();
            if d.enabled("ENDSTOPPULLUPS") || d.enabled(&format!("ENDSTOPPULLUP_{a}{side}")) {
                Some(Pull::Up)
            } else if d.enabled("ENDSTOPPULLDOWNS") || d.enabled(&format!("ENDSTOPPULLDOWN_{a}{side}")) {
                Some(Pull::Down)
            } else {
                Some(Pull::None)
            }
        };
        for (i, axis) in AXES.iter().enumerate() {
            let a = axis.to_uppercase();
            let dir = d.num(&format!("{a}_HOME_DIR")).unwrap_or(-1.0);
            let to_max = dir > 0.0;
            let side = if to_max { "MAX" } else { "MIN" };
            match *axis {
                "x" => m.set("X_HOME_TO_MAX", None, bool_text(to_max), defv(&d, "X_HOME_DIR")),
                "y" => m.set("Y_HOME_TO_MAX", None, bool_text(to_max), defv(&d, "Y_HOME_DIR")),
                _ if to_max => m.note(crate::t!("Z homes towards its maximum: printhor homes Z towards the bed.")),
                _ => {}
            }
            // The level of a triggered end-stop: Marlin 2.1.2's HIT_STATE, the older INVERTING
            let probe_endstop = *axis == "z" && m.z_on_probe;
            let (hit, inverting) = if probe_endstop {
                ("Z_MIN_PROBE_ENDSTOP_HIT_STATE".to_string(), "Z_MIN_PROBE_ENDSTOP_INVERTING".to_string())
            } else {
                (format!("{a}_{side}_ENDSTOP_HIT_STATE"), format!("{a}_{side}_ENDSTOP_INVERTING"))
            };
            let inverted = if let Some(v) = d.num(&hit) {
                Some((v == 0.0, defv(&d, &hit)))
            } else {
                d.has(&inverting).then(|| (d.enabled(&inverting), defv(&d, &inverting)))
            };
            if let Some((inverted, f)) = inverted {
                if let Some(param) = klipper::endstop_inverted_param(axis) {
                    m.set(param, None, bool_text(inverted), f.clone());
                }
                m.pins.push(PinUse {
                    function: if probe_endstop { PinFunction::ProbeSensor } else { PinFunction::Endstop(axis_static(axis)) },
                    pin: None,
                    mcu: None,
                    pull: if probe_endstop { None } else { pull_of(axis, side) },
                    inverted,
                    text: f.clone(),
                    from: f,
                });
            }
            // The travel: the bed from the world origin, the travel beyond it as the margin after
            // the area; the homing point at the minimum position
            let size = match *axis {
                "z" => d.num("Z_MAX_POS").map(|v| (v, defv(&d, "Z_MAX_POS"))),
                _ if to_max => d.num(&format!("{a}_MAX_POS")).map(|v| (v, defv(&d, &format!("{a}_MAX_POS")))),
                _ => d.num(&format!("{a}_BED_SIZE")).map(|v| (v, defv(&d, &format!("{a}_BED_SIZE")))),
            };
            if let Some((size, f)) = size {
                m.set_num(WORLD_SIZE, Some(axis_static(axis)), size, f);
                if *axis != "z"
                    && !to_max
                    && let Some(max) = d.num(&format!("{a}_MAX_POS"))
                    && max > size
                {
                    m.margin_max[i] = Some(max - size);
                }
            }
            if let Some(min) = d.num(&format!("{a}_MIN_POS")) {
                m.set_num(HOMING_POINT, Some(axis_static(axis)), min, defv(&d, &format!("{a}_MIN_POS")));
            }
        }
        // Homing speeds (mm/min)
        if let Some(rates) = d.array("HOMING_FEEDRATE_MM_M") {
            for (i, axis) in AXES.iter().enumerate() {
                if let Some(Some(v)) = rates.get(i).copied() {
                    m.set_num("HOMING_FEED_RATE_PS", Some(axis_static(axis)), v / 60.0, defv(&d, "HOMING_FEEDRATE_MM_M"));
                }
            }
        } else {
            for (axes, name) in [(&["x", "y"][..], "HOMING_FEEDRATE_XY"), (&["z"][..], "HOMING_FEEDRATE_Z")] {
                if let Some(v) = d.num(name) {
                    for axis in axes {
                        m.set_num("HOMING_FEED_RATE_PS", Some(axis_static(axis)), v / 60.0, defv(&d, name));
                    }
                }
            }
        }
        if let Some(bump) = d.array("HOMING_BUMP_MM") {
            if let Some(Some(v)) = bump.first().copied() {
                m.set_num("HOMING_XY_BUMP_MM", None, v, defv(&d, "HOMING_BUMP_MM"));
            }
            if let Some(Some(v)) = bump.get(2).copied() {
                m.set_num("HOMING_Z_BUMP_MM", None, v, defv(&d, "HOMING_BUMP_MM"));
            }
        }
        if let Some(v) = d.num("Z_HOMING_HEIGHT").or(d.num("Z_CLEARANCE_FOR_HOMING")) {
            let name = if d.has("Z_HOMING_HEIGHT") { "Z_HOMING_HEIGHT" } else { "Z_CLEARANCE_FOR_HOMING" };
            m.set_num("HOMING_Z_RAISE_MM", None, v, defv(&d, name));
        }
        if let Some(v) = d.num("Z_AFTER_HOMING") {
            m.set_num("Z_AFTER_HOMING_MM", None, v, defv(&d, "Z_AFTER_HOMING"));
        }

        // Temperatures
        if let Some(v) = d.num("DEFAULT_NOMINAL_FILAMENT_DIA") {
            m.set_num("DEFAULT_FILAMENT_DIAMETER_MM", None, v, defv(&d, "DEFAULT_NOMINAL_FILAMENT_DIA"));
        }
        // The highest M200 L and the limit at boot (Marlin's has no M200 L without
        // VOLUMETRIC_EXTRUDER_LIMIT)
        if let Some(v) = d.num("VOLUMETRIC_EXTRUDER_LIMIT_MAX").filter(|_| d.enabled("VOLUMETRIC_EXTRUDER_LIMIT")) {
            m.set_num("VOLUMETRIC_EXTRUDER_LIMIT_MAX", None, v, defv(&d, "VOLUMETRIC_EXTRUDER_LIMIT_MAX"));
        }
        if let Some(v) = d.num("DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT").filter(|_| d.enabled("VOLUMETRIC_EXTRUDER_LIMIT")) {
            m.set_num("DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT", None, v, defv(&d, "DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT"));
        }
        // Volumetric extrusion from the boot: Marlin's is off unless VOLUMETRIC_DEFAULT_ON (and
        // NO_VOLUMETRICS leaves M200 out). Without it the G-code in filament lengths prints as there
        if m.purpose == Purpose::Fdm {
            match d.enabled("VOLUMETRIC_DEFAULT_ON") && !d.enabled("NO_VOLUMETRICS") {
                true => m.feature("with-volumetric-extrusion", true, def("VOLUMETRIC_DEFAULT_ON", "")),
                false => m.feature("with-volumetric-extrusion", false, crate::t!("VOLUMETRIC_DEFAULT_ON not enabled")),
            }
        }
        thermistor(&mut m, &d, "TEMP_SENSOR_0", "HOTEND0", Heater::HotEnd);
        match d.num("TEMP_SENSOR_BED") {
            Some(v) if v != 0.0 => {
                m.feature("with-hot-bed", true, defv(&d, "TEMP_SENSOR_BED"));
                thermistor(&mut m, &d, "TEMP_SENSOR_BED", "BED", Heater::HotBed);
            }
            Some(_) if m.purpose == Purpose::Fdm => m.feature("with-hot-bed", false, defv(&d, "TEMP_SENSOR_BED")),
            _ => {}
        }
        if d.num("TEMP_SENSOR_CHAMBER").is_some_and(|v| v != 0.0) {
            m.feature("with-chamber", true, defv(&d, "TEMP_SENSOR_CHAMBER"));
            thermistor(&mut m, &d, "TEMP_SENSOR_CHAMBER", "CHAMBER", Heater::Chamber);
        }
        // The PID of each heater: parameters (every hot-end takes DEFAULT_Kp...)
        for (enabled, names, which) in [
            ("PIDTEMP", ["DEFAULT_Kp", "DEFAULT_Ki", "DEFAULT_Kd"], Heater::HotEnd),
            ("PIDTEMPBED", ["DEFAULT_bedKp", "DEFAULT_bedKi", "DEFAULT_bedKd"], Heater::HotBed),
            ("PIDTEMPCHAMBER", ["DEFAULT_chamberKp", "DEFAULT_chamberKi", "DEFAULT_chamberKd"], Heater::Chamber),
        ] {
            if d.enabled(enabled)
                && let [Some(p), Some(i), Some(dd)] = names.map(|n| d.num(n))
            {
                let [kp, ki, _] = which.pid();
                which.set_pid(&mut m, [p, i, dd], |param, _| {
                    let name = if param == kp { names[0] } else if param == ki { names[1] } else { names[2] };
                    defv(&d, name)
                });
            }
        }
        // The max temperatures, as Marlin's (which also takes targets up to 15 °C below the
        // hot-end's): the hot-ends of the extruders, the bed and the chamber of the build
        let hot_ends = d.num("EXTRUDERS").filter(|n| n.is_finite() && *n >= 1.0).map_or(1, |n| n as usize).min(8);
        let maxtemps = (0..hot_ends)
            .map(|n| (format!("HEATER_{n}_MAXTEMP"), Heater::HotEnd))
            .chain(d.num("TEMP_SENSOR_BED").is_some_and(|v| v != 0.0).then(|| ("BED_MAXTEMP".to_string(), Heater::HotBed)))
            .chain(d.num("TEMP_SENSOR_CHAMBER").is_some_and(|v| v != 0.0).then(|| ("CHAMBER_MAXTEMP".to_string(), Heater::Chamber)));
        for (name, which) in maxtemps.collect::<Vec<_>>() {
            if let Some(v) = d.num(&name) {
                m.max_temp(which, v, defv(&d, &name));
            }
        }

        // The drivers
        let mut uart = Vec::new();
        let mut other = Vec::new();
        for axis in ["X", "Y", "Z", "E0"] {
            let Some(driver) = d.text(&format!("{axis}_DRIVER_TYPE")) else { continue };
            match driver {
                "TMC2208" | "TMC2209" | "TMC2225" | "TMC2226" => uart.push((axis, driver.to_string())),
                "TMC2130" | "TMC2160" | "TMC2240" | "TMC2660" | "TMC5130" | "TMC5160" => other.push(format!("{axis} {driver}")),
                _ => {}
            }
        }
        m.feature(
            "with-trinamic",
            !uart.is_empty(),
            if uart.is_empty() { crate::t!("no UART Trinamic driver") } else { uart.iter().map(|(a, t)| format!("{a}_DRIVER_TYPE {t}")).collect::<Vec<_>>().join(", ") },
        );
        if !other.is_empty() {
            m.note(crate::t!(
                "Drivers {list}: printhor talks to the Trinamic drivers by UART (TMC2208, TMC2209), not by SPI.",
                list = other.join(", ")
            ));
        }
        for (axis, driver) in &uart {
            if driver == "TMC2208" || driver == "TMC2225" {
                m.note(crate::t!(
                    "{axis}: {model}. printhor sets it up as a TMC2209 (the registers it writes and reads back are the same on both, one driver per UART wire at address 0); it has no StallGuard, which printhor does not use.",
                    axis = axis.trim_end_matches('0').to_string(),
                    model = driver.clone()
                ));
            }
            let a = if *axis == "E0" { "e" } else { axis_static(&axis.to_ascii_lowercase()) };
            if let Some(v) = d.num(&format!("{axis}_CURRENT")) {
                m.set("TRINAMIC_RUN_CURRENT_MA", Some(a), format!("{v:.0}"), defv(&d, &format!("{axis}_CURRENT")));
            }
        }
        if !uart.is_empty() {
            if let Some(v) = d.num("X_RSENSE") {
                m.set_num("TRINAMIC_RSENSE_OHMS", None, v, defv(&d, "X_RSENSE"));
            }
            if let Some(v) = d.num("X_HOLD_MULTIPLIER").or(d.num("HOLD_MULTIPLIER")) {
                let name = if d.has("X_HOLD_MULTIPLIER") { "X_HOLD_MULTIPLIER" } else { "HOLD_MULTIPLIER" };
                m.set_num("TRINAMIC_HOLD_MULTIPLIER", None, v, defv(&d, name));
            }
            if d.has("INTERPOLATE") {
                m.set("TMC_INTERPOLATE_ALL_AXES", None, bool_text(d.enabled("INTERPOLATE")), defv(&d, "INTERPOLATE"));
            }
            let stealth: Vec<&str> = [("STEALTHCHOP_XY", "XY"), ("STEALTHCHOP_Z", "Z"), ("STEALTHCHOP_E", "E")]
                .into_iter()
                .filter(|(n, _)| d.enabled(n))
                .map(|(_, a)| a)
                .collect();
            if !stealth.is_empty() {
                m.note(crate::t!(
                    "StealthChop on {axes} (stealthchop_threshold): printhor drives the motors in SpreadCycle (more torque, more noise).",
                    axes = stealth.join(", ")
                ));
            }
        }

        // Motion features
        if d.enabled("LIN_ADVANCE") {
            m.feature("with-pressure-advance", true, def("LIN_ADVANCE", ""));
            let k = d.num("ADVANCE_K").or_else(|| d.array("ADVANCE_K").and_then(|a| a.first().copied().flatten()));
            if let Some(k) = k {
                m.set_num("DEFAULT_PRESSURE_ADVANCE_K", None, k, defv(&d, "ADVANCE_K"));
            }
        } else if m.purpose == Purpose::Fdm {
            m.feature("with-pressure-advance", false, crate::t!("LIN_ADVANCE not enabled"));
        }
        if d.enabled("INPUT_SHAPING_X") || d.enabled("INPUT_SHAPING_Y") {
            let on = if d.enabled("INPUT_SHAPING_X") { "INPUT_SHAPING_X" } else { "INPUT_SHAPING_Y" };
            m.feature("with-input-shaping", true, def(on, ""));
            // Marlin's shaper is a ZV
            m.set("DEFAULT_INPUT_SHAPING_TYPE", None, "0", crate::t!("Marlin's shaper (ZV)"));
            for (axis, freq, zeta, freq_param, damping_param) in [
                ("X", "SHAPING_FREQ_X", "SHAPING_ZETA_X", "DEFAULT_INPUT_SHAPING_FREQ_X", "DEFAULT_INPUT_SHAPING_DAMPING_X"),
                ("Y", "SHAPING_FREQ_Y", "SHAPING_ZETA_Y", "DEFAULT_INPUT_SHAPING_FREQ_Y", "DEFAULT_INPUT_SHAPING_DAMPING_Y"),
            ] {
                if d.enabled(&format!("INPUT_SHAPING_{axis}")) {
                    if let Some(v) = d.num(freq) {
                        m.set_num(freq_param, None, v, defv(&d, freq));
                    }
                    if let Some(v) = d.num(zeta) {
                        m.set_num(damping_param, None, v, defv(&d, zeta));
                    }
                } else {
                    // A frequency of 0 disables the shaper of that axis
                    m.set(freq_param, None, "0", def(&format!("INPUT_SHAPING_{axis}"), "(off)"));
                }
            }
        } else if m.purpose == Purpose::Fdm {
            m.feature("with-input-shaping", false, crate::t!("INPUT_SHAPING_X/Y not enabled"));
        }
        if d.enabled("ARC_SUPPORT") {
            m.feature("with-arcs", true, def("ARC_SUPPORT", ""));
        }
        // The fan of the hot-end heat sink (a pin of the board, `-1` none): printhor's extra fan
        if d.text("E0_AUTO_FAN_PIN").is_some_and(|p| p != "-1") {
            m.feature("with-fan-extra-1", true, defv(&d, "E0_AUTO_FAN_PIN"));
            if let Some(t) = d.num("EXTRUDER_AUTO_FAN_TEMPERATURE") {
                m.set("HOT_END_FAN_TEMP", None, format!("{t:.1}"), defv(&d, "EXTRUDER_AUTO_FAN_TEMPERATURE"));
            }
            // 0..255
            if let Some(speed) = d.num("EXTRUDER_AUTO_FAN_SPEED") {
                let percent = (speed * 100.0 / 255.0).round().clamp(1.0, 100.0);
                m.set("HOT_END_FAN_POWER", None, format!("{percent}"), defv(&d, "EXTRUDER_AUTO_FAN_SPEED"));
            }
        }
        // Without it printhor would wait for an M80 to heat and to move
        m.feature("with-ps-on", d.enabled("PSU_CONTROL"), def("PSU_CONTROL", ""));
        // Marlin switches the power supply on at boot unless PSU_DEFAULT_OFF
        if d.enabled("PSU_CONTROL") {
            let off = d.enabled("PSU_DEFAULT_OFF");
            m.feature("with-ps-on-default-on", !off, if off { def("PSU_DEFAULT_OFF", "") } else { crate::t!("no PSU_DEFAULT_OFF") });
        }
        // The bed leveling with a probe: printhor's bilinear mesh (with-mesh-leveling), which also
        // levels a plane (the linear and 3-point leveling) and stands in for the unified one
        let leveling = ["AUTO_BED_LEVELING_BILINEAR", "AUTO_BED_LEVELING_UBL", "AUTO_BED_LEVELING_LINEAR", "AUTO_BED_LEVELING_3POINT"]
            .into_iter()
            .find(|name| d.enabled(name));
        if let Some(name) = leveling {
            m.feature("with-mesh-leveling", true, def(name, ""));
            if name != "AUTO_BED_LEVELING_BILINEAR" {
                m.note(crate::t!("{name}: imported as printhor's bilinear mesh (G29 probes the whole grid, M420 applies it).", name = name));
            }
            let x = d.num("GRID_MAX_POINTS_X");
            if let Some(x) = x {
                m.set_num("MESH_LEVELING_POINTS_X", None, x.round().clamp(2.0, 15.0), defv(&d, "GRID_MAX_POINTS_X"));
            }
            if let Some(y) = d.num("GRID_MAX_POINTS_Y").or(x) {
                m.set_num("MESH_LEVELING_POINTS_Y", None, y.round().clamp(2.0, 15.0), defv(&d, "GRID_MAX_POINTS_Y"));
            }
            if let Some(margin) = d.num("PROBING_MARGIN") {
                m.set_num("MESH_LEVELING_INSET_MM", None, margin.max(0.0), defv(&d, "PROBING_MARGIN"));
            }
            match d.enabled("ENABLE_LEVELING_FADE_HEIGHT") {
                true => {
                    if let Some(h) = d.num("DEFAULT_LEVELING_FADE_HEIGHT") {
                        m.set_num("MESH_LEVELING_FADE_HEIGHT_MM", None, h.max(0.0), defv(&d, "DEFAULT_LEVELING_FADE_HEIGHT"));
                    }
                }
                false => m.set_num("MESH_LEVELING_FADE_HEIGHT_MM", None, 0.0, crate::t!("ENABLE_LEVELING_FADE_HEIGHT not enabled: no fade")),
            }
        }
        if d.enabled("MESH_BED_LEVELING") {
            m.note(crate::t!("MESH_BED_LEVELING: not imported, printhor's mesh is probed (G29 with a probe, with-mesh-leveling), not measured by hand."));
        }
        // The firmware retraction (with-firmware-retraction, on by default on an FDM machine)
        if d.enabled("FWRETRACT") {
            m.feature("with-firmware-retraction", true, def("FWRETRACT", ""));
            for (name, param) in [
                ("RETRACT_LENGTH", "DEFAULT_RETRACT_LENGTH_MM"),
                ("RETRACT_FEEDRATE", "DEFAULT_RETRACT_SPEED_PS"),
                ("RETRACT_ZRAISE", "DEFAULT_RETRACT_Z_HOP_MM"),
                ("RETRACT_RECOVER_LENGTH", "DEFAULT_RECOVER_EXTRA_MM"),
                ("RETRACT_RECOVER_FEEDRATE", "DEFAULT_RECOVER_SPEED_PS"),
            ] {
                if let Some(v) = d.num(name) {
                    m.set_num(param, None, v, defv(&d, name));
                }
            }
        }
        // The link with the host: the baud rate of printhor's console
        if let Some(baud) = d.num("BAUDRATE") {
            m.host_baud = Some((baud.round() as u32, defv(&d, "BAUDRATE")));
        }
        m
    }

    fn thermistor(m: &mut Machine, d: &Defines, sensor: &str, custom: &str, which: Heater) {
        let (beta_param, r25_param, pull_up_param, work) = which.thermistor();
        let Some(id) = d.num(sensor) else { return };
        let f = format!("#define {sensor} {}", d.text(sensor).unwrap_or_default());
        if id == 1000.0 {
            let get = |key: &str| d.num(&format!("{custom}_{key}"));
            if let (Some(beta), Some(r25)) = (get("BETA"), get("RESISTANCE_25C_OHMS")) {
                m.set(beta_param, None, format!("{beta:.1}"), f.clone());
                m.set(r25_param, None, format!("{r25:.1}"), f.clone());
            }
            if let Some(pull_up) = get("PULLUP_RESISTOR_OHMS") {
                m.set_num(pull_up_param, None, pull_up, f);
            }
            return;
        }
        match marlin_thermistor(id as i64).and_then(|t| beta_r25(t, work)) {
            Some((beta, r25)) => {
                m.set(beta_param, None, format!("{beta:.1}"), f.clone());
                m.set(r25_param, None, format!("{r25:.1}"), f);
            }
            None if id != 0.0 => m.note(crate::t!(
                "{sensor} {id}: a sensor whose beta the studio does not know: its parameters keep their values.",
                sensor = sensor,
                id = id
            )),
            None => {}
        }
    }

    fn axis_static(axis: &str) -> &'static str {
        match axis {
            "x" => "x",
            "y" => "y",
            "z" => "z",
            _ => "e",
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Applying
// ---------------------------------------------------------------------------------------------

/// A parameter set by the import
#[derive(Clone, Debug, PartialEq)]
pub struct AppliedSetting {
    pub param: String,
    /// The label of the parameter (translated)
    pub label: String,
    pub axis: Option<String>,
    pub value: String,
    pub unit: Option<String>,
    /// The value the board has without the import
    pub was: Option<String>,
    pub from: String,
}

/// A value of the files not carried over
#[derive(Clone, Debug, PartialEq)]
pub struct SkippedSetting {
    pub param: String,
    pub axis: Option<String>,
    pub value: String,
    pub from: String,
    pub reason: String,
}

/// A feature the import switches on or off
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureChange {
    pub feature: String,
    pub on: bool,
    /// `false`: it could not (see `reason`)
    pub applied: bool,
    pub reason: Option<String>,
    pub from: String,
}

/// How a pin of the files compares with the board
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum PinStatus {
    /// The same pin and mode
    Matches,
    /// The same, with something to know (an inversion carried by a parameter)
    Info,
    /// The same pin, another mode (the resistor): it may not read right
    Warning,
    /// Another pin, or a mode printhor does not have: it will not work as wired
    Mismatch,
}

/// The check of a pin of the files against the printhor board
#[derive(Clone, Debug, PartialEq)]
pub struct PinCheck {
    /// What it does (translated)
    pub what: String,
    /// As the files write it (`^!PA11`)
    pub theirs: String,
    /// The pin printhor uses for it, with its resistor (`PA11, pull-down`); empty: none
    pub ours: String,
    pub status: PinStatus,
    pub message: String,
    pub from: String,
}

/// The configuration of an import, and its report
#[derive(Clone, Debug, PartialEq)]
pub struct Applied {
    pub spec: BuildSpec,
    pub settings: Vec<AppliedSetting>,
    pub skipped: Vec<SkippedSetting>,
    pub features: Vec<FeatureChange>,
    pub pins: Vec<PinCheck>,
    pub notes: Vec<String>,
    /// G-code for the settings taken at runtime (then `M500` where the board stores them)
    pub runtime: Vec<String>,
}

/// Why a feature cannot be switched on a board, if it cannot
fn feature_blocked(catalog: &Catalog, spec: &BuildSpec, feature: &str, on: bool) -> Option<String> {
    let board = catalog.board(&spec.board)?;
    if catalog.feature(feature).is_none() {
        return Some(crate::t!("this studio does not know it"));
    }
    if !on {
        let purpose = spec.purpose?;
        return purpose.required().contains(&feature).then(|| crate::t!("the purpose requires it"));
    }
    if let Some(reason) = board.broken_features.get(feature) {
        return Some(crate::i18n::tr(reason));
    }
    if !crate::machine::board_implements(catalog, board, feature) {
        return Some(crate::t!("the board does not implement it"));
    }
    let resolved = spec.resolve(catalog).ok()?;
    if let Some((other, reason)) = board.conflict_of(feature).find(|(other, _)| resolved.features.has(FIRMWARE_CRATE, other)) {
        let _ = other;
        return Some(crate::i18n::tr(reason));
    }
    None
}

/// The configuration of the studio for an import on a board, with a purpose and a kinematics
pub fn apply(catalog: &Catalog, machine: &Machine, board: &str, purpose: Purpose, kinematics: Kinematics) -> Result<Applied, ImportError> {
    let board_def = catalog
        .board(board)
        .ok_or_else(|| ImportError::Unsupported(crate::t!("The board `{board}` is not in the catalog of this studio.", board = board)))?;
    if !purpose_support(catalog, board_def, purpose).is_supported() {
        return Err(ImportError::Unsupported(crate::t!(
            "{board} cannot be built as a {purpose}.",
            board = board_def.label.clone(),
            purpose = purpose.label()
        )));
    }
    let mut notes = machine.notes.clone();
    let mut spec = BuildSpec::new(board, &profile_for(catalog, board_def, purpose).id);
    spec.set_purpose(catalog, purpose);
    if kinematics_support(catalog, &spec, kinematics).is_supported() {
        spec.set_kinematics(catalog, kinematics);
    } else {
        notes.push(crate::t!(
            "{kinematics} does not build on this board: the kinematics of the purpose is kept.",
            kinematics = kinematics.label()
        ));
    }

    // The features
    let mut features = Vec::new();
    for change in &machine.features {
        let Ok(resolved) = spec.resolve(catalog) else { break };
        let has = resolved.features.has(FIRMWARE_CRATE, change.feature);
        if has == change.on {
            continue;
        }
        let mut applied = false;
        let mut reason = feature_blocked(catalog, &spec, change.feature, change.on);
        if reason.is_none() {
            let before = spec.clone();
            spec.set_feature(catalog, change.feature, change.on);
            let now = spec.resolve(catalog).ok().map(|r| r.features.has(FIRMWARE_CRATE, change.feature));
            if now == Some(change.on) {
                applied = true;
            } else {
                spec = before;
                reason = Some(match now {
                    None => crate::t!("it does not build with the other features"),
                    Some(_) => crate::t!("another feature requires it"),
                });
            }
        }
        features.push(FeatureChange { feature: change.feature.to_string(), on: change.on, applied, reason, from: change.from.clone() });
    }

    // The parameters
    let mut settings = Vec::new();
    let mut skipped = Vec::new();
    // The run currents of the drivers to set at runtime (`M907 X700`)
    let mut currents: Vec<String> = Vec::new();
    {
        let snapshot = spec.clone();
        let resolved = snapshot.resolve(catalog).map_err(|e| ImportError::Unsupported(e.to_string()))?;
        let compiled: BTreeSet<&str> = resolved.params().iter().map(|p| p.name.as_str()).collect();
        let mut machine_settings = machine.settings.clone();
        // The baud rate of the link with the host: printhor's console (`HOST_CHANNEL`), where it
        // is a serial port (a USB to serial converter too: the CH340 of the MKS Robin Nano V1.2)
        if let Some((baud, from)) = &machine.host_baud {
            let channel = match catalog.param("HOST_CHANNEL").and_then(|p| resolved.effective_value(p)) {
                Some(ParamValue::Scalar(channel)) => channel,
                _ => String::new(),
            };
            let param = match channel.as_str() {
                "serial-port-1" => Some("SERIAL_PORT1_BAUD_RATE"),
                "serial-port-2" => Some("SERIAL_PORT2_BAUD_RATE"),
                "serial-usb" => Some("SERIAL_USB_BAUD_RATE"),
                _ => None,
            };
            match param.filter(|p| compiled.contains(p)) {
                Some(param) => machine_settings.push(Setting { param, axis: None, value: baud.to_string(), from: from.clone() }),
                None if channel == "serial-usb" => notes.push(crate::t!(
                    "{from}: not needed: the host talks to printhor over the native USB of the board, which has no baud rate.",
                    from = from.clone()
                )),
                None => notes.push(crate::t!(
                    "{from}: not carried over: printhor's console (HOST_CHANNEL) is not a serial port on this build.",
                    from = from.clone()
                )),
            }
        }
        for s in &machine_settings {
            let skip = |reason: String| SkippedSetting {
                param: s.param.to_string(),
                axis: s.axis.map(String::from),
                value: s.value.clone(),
                from: s.from.clone(),
                reason,
            };
            let Some(param) = catalog.param(s.param) else {
                skipped.push(skip(crate::t!("this studio does not know the parameter")));
                continue;
            };
            if !compiled.contains(s.param) {
                // Defined for other boards only: fixed by this board crate
                let ours = param.definitions.iter().any(|d| d.krate == board_def.crate_name || !d.krate.starts_with("printhor-hwi_"));
                // The run current: set at runtime (M907) where the board does not fix it at build time
                if s.param == "TRINAMIC_RUN_CURRENT_MA"
                    && let Some(axis) = s.axis
                    && resolved.features.has(FIRMWARE_CRATE, "with-trinamic")
                {
                    let value = parse_number(&s.value).map(|v| format!("{}", v.round() as i64)).unwrap_or_else(|| s.value.clone());
                    currents.push(format!("{}{value}", axis.to_uppercase()));
                    skipped.push(skip(crate::t!("this board takes it at runtime (M907): see At runtime")));
                    continue;
                }
                skipped.push(skip(if ours {
                    crate::t!("not used by this build (a feature it needs is off)")
                } else {
                    crate::t!("this board does not have it (its board crate fixes it)")
                }));
                continue;
            }
            let (ty, vector) = match &param.kind {
                ParamKind::Scalar { ty } => (ty.as_str(), false),
                ParamKind::Vector { ty } => (ty.as_str(), true),
            };
            if vector != s.axis.is_some() {
                skipped.push(skip(crate::t!("the parameter has another shape")));
                continue;
            }
            // Integers rounded (micro-steps, currents)
            let integer = ty.starts_with('u') || ty.starts_with('i');
            let value = match (integer, parse_number(&s.value)) {
                (true, Some(v)) => format!("{}", v.round() as i64),
                _ => s.value.clone(),
            };
            if let Err(e) = check_value(ty, s.param, &value) {
                skipped.push(skip(e.to_string()));
                continue;
            }
            if let Some(axis) = s.axis {
                if !resolved.axes().contains(&axis) {
                    skipped.push(skip(crate::t!("the build has no {axis} axis", axis = axis.to_uppercase())));
                    continue;
                }
                match spec.overrides.entry(s.param.to_string()).or_insert_with(|| ParamValue::Vector(BTreeMap::new())) {
                    ParamValue::Vector(values) => {
                        values.insert(axis.to_string(), value.clone());
                    }
                    other => *other = ParamValue::Vector(BTreeMap::from([(axis.to_string(), value.clone())])),
                }
            } else {
                spec.overrides.insert(s.param.to_string(), ParamValue::Scalar(value.clone()));
            }
            let was = resolved.default_value(param).and_then(|v| match (v, s.axis) {
                (ParamValue::Scalar(v), None) => Some(v),
                (ParamValue::Vector(v), Some(axis)) => v.get(axis).or(v.get("all")).cloned(),
                _ => None,
            });
            settings.push(AppliedSetting {
                param: s.param.to_string(),
                label: crate::i18n::tr(&param.label),
                axis: s.axis.map(|a| a.to_uppercase()),
                value,
                unit: param.unit.clone(),
                was,
                from: s.from.clone(),
            });
        }
    }

    // The micro-steps the drivers take over the UART (`with-trinamic`): within what the step clock
    // delivers at the top speed. Klipper times every step on its own, so its micro-steps (128) can
    // be more than printhor's step ticker gives (its steps fall on the ticks): the largest power of
    // two with two ticks per step at least, interpolated to 256 by the drivers
    fit_micro_steps(catalog, &mut spec, &mut settings, &mut notes);

    // The geometry: the world center follows the world size and the offsets (see
    // `BuildSpec::set_geometry`), the margin after the area
    {
        let snapshot = spec.clone();
        if let Ok(resolved) = snapshot.resolve(catalog)
            && resolved.has_geometry()
        {
            let mut layout = resolved.geometry_layout();
            for (i, margin) in machine.margin_max.iter().enumerate() {
                if let Some(margin) = margin {
                    layout.margin_max[i] = *margin;
                }
            }
            spec.set_geometry(&resolved, layout);
        }
    }
    spec.drop_default_overrides(catalog);
    spec.name = match machine.files.first() {
        Some(file) => format!("{} ({})", machine.source.label(), file),
        None => machine.source.label().to_string(),
    };

    let resolved = spec.resolve(catalog).map_err(|e| ImportError::Unsupported(e.to_string()))?;
    let pins = check_pins(catalog, &resolved, machine);
    let mut runtime = machine.runtime.clone();
    if !currents.is_empty() {
        runtime.push(format!("M907 {}", currents.join(" ")));
    }
    if !runtime.is_empty() && resolved.features.has(FIRMWARE_CRATE, "with-eeprom") {
        runtime.push("M500".to_string());
    }
    Ok(Applied { spec, settings, skipped, features, pins, notes, runtime })
}

// ---------------------------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------------------------

/// The pins of a board printhor uses for a function
fn board_pins<'a>(catalog: &'a Catalog, board: &str, function: PinFunction) -> Vec<&'a PeripheralUse> {
    let pins: Vec<&PeripheralUse> = catalog.peripherals_of(board).into_iter().filter(|p| ResourceKind::of(&p.resource) == ResourceKind::Pin).collect();
    let role = |p: &PeripheralUse, r: &str| p.roles.iter().any(|x| x == r);
    let feature = |p: &PeripheralUse, f: &str| p.features.iter().any(|x| x == f);
    let adc = |p: &PeripheralUse| p.roles.iter().any(|r| r.contains("adc"));
    let pick = |f: &dyn Fn(&PeripheralUse) -> bool| pins.iter().copied().filter(|p| f(p)).collect::<Vec<_>>();
    match function {
        PinFunction::Step(a) => pick(&|p| role(p, &format!("{a}_step_pin"))),
        PinFunction::Dir(a) => pick(&|p| role(p, &format!("{a}_dir_pin"))),
        PinFunction::Enable(a) => {
            let own = pick(&|p| role(p, &format!("{a}_enable_pin")));
            if own.is_empty() { pick(&|p| role(p, "all_enable_pin")) } else { own }
        }
        PinFunction::Endstop(a) => pick(&|p| role(p, &format!("{a}_endstop_pin")) || role(p, &format!("{a}_endstop"))),
        PinFunction::DriverUart(a) => {
            let own = pick(&|p| role(p, "trinamic_uart") && p.signals.iter().any(|s| s.starts_with(&format!("{a}_stepper"))));
            if own.is_empty() { pick(&|p| role(p, "trinamic_uart")) } else { own }
        }
        PinFunction::HotEndHeater => pick(&|p| feature(p, "with-hot-end") && !adc(p)),
        PinFunction::HotEndSensor => pick(&|p| role(p, "hot_end_adc_pin")),
        PinFunction::HotBedHeater => pick(&|p| feature(p, "with-hot-bed") && !adc(p) && !feature(p, "with-hot-end")),
        PinFunction::HotBedSensor => pick(&|p| role(p, "hot_bed_adc_pin")),
        PinFunction::LayerFan => pick(&|p| feature(p, "with-fan-layer")),
        PinFunction::HotEndFan => pick(&|p| feature(p, "with-fan-extra-1")),
        PinFunction::ProbeControl => pick(&|p| feature(p, "with-probe") && p.roles.iter().any(|r| r.contains("probe") || r.contains("servo"))),
        PinFunction::ProbeSensor => {
            let own = pick(&|p| feature(p, "with-probe") && p.roles.iter().any(|r| r.contains("probe")) && p.signals.iter().any(|s| s.contains("input")));
            if own.is_empty() { board_pins(catalog, board, PinFunction::Endstop("z")) } else { own }
        }
    }
}

fn describe(usage: &PeripheralUse) -> String {
    match usage.pull.as_deref().and_then(Pull::from_code) {
        Some(pull) => format!("{}, {}", usage.resource, pull.label()),
        None => usage.resource.clone(),
    }
}

/// Whether printhor uses a resource with the features of a build
fn in_use(resolved: &ResolvedSpec, usage: &PeripheralUse) -> bool {
    usage.features.is_empty() || usage.features.iter().any(|f| resolved.features.has(FIRMWARE_CRATE, f))
}

/// Lowers the micro-steps imported for the drivers on the UART to what the step clock delivers at
/// the top speed of each axis (see `apply`), and turns the interpolation of the drivers on then
fn fit_micro_steps(catalog: &Catalog, spec: &mut BuildSpec, settings: &mut [AppliedSetting], notes: &mut Vec<String>) {
    const PARAM: &str = "DEFAULT_MICRO_STEPS_PER_AXIS";
    let snapshot = spec.clone();
    let Ok(r) = snapshot.resolve(catalog) else { return };
    let Some(clock) = r.scalar("STEP_PLANNER_CLOCK_FREQUENCY").filter(|c| *c > 0.0) else { return };
    if !r.features.has(FIRMWARE_CRATE, "with-trinamic") {
        // Standalone drivers: their micro-steps are the pins of the board (the validation warns)
        return;
    }
    let units = r.vector("DEFAULT_UNITS_PER_WU");
    let speeds = r.vector("DEFAULT_MAX_SPEED_PS");
    let core_xy = r.has_feature("with-motion-core-xy-kinematics");
    let mut lowered = false;
    for (axis, micro) in r.vector(PARAM) {
        let upper = axis.to_uppercase();
        let Some(setting) = settings.iter_mut().find(|s| s.param == PARAM && s.axis.as_deref() == Some(upper.as_str())) else {
            continue;
        };
        let (Some(units), Some(speed)) = (units.get(&axis), speeds.get(&axis)) else { continue };
        // Core-XY: a diagonal move drives one motor at √2 times the speed
        let factor = if core_xy && (axis == "x" || axis == "y") { std::f64::consts::SQRT_2 } else { 1.0 };
        let rate = |micro: f64| speed * units * micro * factor;
        let mut fit = micro;
        // Two ticks per step at least: one or two ticks apart, the step intervals jump by half, and
        // the interpolation of the drivers (which times the micro-steps by the last interval) stutters
        let limit = clock / 2.0;
        while fit > 1.0 && rate(fit) > limit {
            fit /= 2.0;
        }
        if fit == micro || rate(fit) > limit {
            continue;
        }
        let value = format!("{}", fit as u32);
        if let Some(ParamValue::Vector(values)) = spec.overrides.get_mut(PARAM) {
            values.insert(axis.clone(), value.clone());
        }
        notes.push(crate::t!(
            "{axis}: {micro} micro-steps at {speed} mm/s need {rate} steps/s, more than half the {clock} Hz step clock (its steps fall on the ticks: two ticks apart at least, to step evenly): imported as {fit}, which the drivers interpolate to 256.",
            axis = upper.clone(),
            micro = micro,
            speed = speed,
            rate = format!("{:.0}", rate(micro)),
            clock = clock,
            fit = value.clone()
        ));
        setting.value = value;
        lowered = true;
    }
    // Fewer micro-steps: interpolated by the drivers, or the motors are louder and rougher
    if lowered && matches!(spec.overrides.get("TMC_INTERPOLATE_ALL_AXES"), Some(ParamValue::Scalar(v)) if v == "false") {
        spec.overrides.insert("TMC_INTERPOLATE_ALL_AXES".to_string(), ParamValue::Scalar("true".to_string()));
        if let Some(s) = settings.iter_mut().find(|s| s.param == "TMC_INTERPOLATE_ALL_AXES") {
            s.value = "true".to_string();
        }
        notes.push(crate::t!("TMC_INTERPOLATE_ALL_AXES: on, for the micro-steps lowered (Klipper's interpolate: False is for 128 or more)."));
    }
}

/// How printhor uses a pin of the files (in this build), if it does
fn board_use<'a>(catalog: &'a Catalog, resolved: &ResolvedSpec, pin: &str) -> Option<&'a PeripheralUse> {
    catalog.peripherals_of(&resolved.spec.board).into_iter().find(|p| p.resource == pin && in_use(resolved, p))
}

/// What printhor does with a resource of the board
fn function_of(catalog: &Catalog, resolved: &ResolvedSpec, usage: &PeripheralUse) -> String {
    let what = catalog.resource_function(&resolved.spec.board, usage);
    if what.is_empty() { usage.features.join(", ") } else { what }
}

/// What printhor does with a pin of the files (in this build), if anything
fn used_for(catalog: &Catalog, resolved: &ResolvedSpec, pin: &str) -> Option<String> {
    board_use(catalog, resolved, pin).map(|u| function_of(catalog, resolved, u))
}

/// The pins of the files against the ones the printhor board uses for the same functions: the pin,
/// its resistor and its polarity
pub fn check_pins(catalog: &Catalog, resolved: &ResolvedSpec, machine: &Machine) -> Vec<PinCheck> {
    let board = resolved.spec.board.clone();
    let mut out = Vec::new();
    for usage in &machine.pins {
        let f = usage.function;
        let what = f.label();
        let ours = board_pins(catalog, &board, f);
        let ours_text = ours.iter().map(|p| describe(p)).collect::<Vec<_>>().join(" / ");
        let check = |status: PinStatus, message: String| PinCheck {
            what: what.clone(),
            theirs: usage.text.clone(),
            ours: ours_text.clone(),
            status,
            message,
            from: usage.from.clone(),
        };
        let active = f.features().iter().all(|feature| resolved.features.has(FIRMWARE_CRATE, feature));
        if !active {
            out.push(check(PinStatus::Info, crate::t!("printhor does not use it in this configuration (a feature it needs is off).")));
            continue;
        }
        if let Some(mcu) = &usage.mcu {
            out.push(check(
                PinStatus::Mismatch,
                crate::t!("On another MCU ({mcu}): printhor drives only the board.", mcu = mcu.clone()),
            ));
            continue;
        }
        if ours.is_empty() {
            out.push(check(PinStatus::Mismatch, crate::t!("The printhor board has no pin for it.")));
            continue;
        }
        let mut messages: Vec<String> = Vec::new();
        let mut status = PinStatus::Matches;
        let mut raise = |s: PinStatus, text: String, messages: &mut Vec<String>| {
            status = status.max(s);
            messages.push(text);
        };
        // The pin
        let ours_pin = match &usage.pin {
            Some(pin) => match ours.iter().find(|p| p.resource == *pin) {
                Some(p) => Some(*p),
                None => {
                    let mut text = crate::t!(
                        "printhor uses {ours}, the configuration {theirs}: rewire it to {ours}, or it will not work.",
                        ours = ours.iter().map(|p| p.resource.clone()).collect::<Vec<_>>().join(" / "),
                        theirs = pin.clone()
                    );
                    if let Some(other) = used_for(catalog, resolved, pin) {
                        text.push(' ');
                        text.push_str(&crate::t!("printhor uses {pin} for: {what}.", pin = pin.clone(), what = other));
                    }
                    raise(PinStatus::Mismatch, text, &mut messages);
                    None
                }
            },
            // Marlin: the pin of its board; the mode is compared with printhor's pin
            None => ours.first().copied(),
        };
        // The resistor of an input
        if f.is_input()
            && let (Some(theirs), Some(ours)) = (usage.pull, ours_pin.and_then(|p| p.pull.as_deref()).and_then(Pull::from_code))
            && theirs != ours
        {
            let pin = ours_pin.map(|p| p.resource.clone()).unwrap_or_default();
            // The level the line rests at (not triggered): high for a signal triggered on a low level
            let agrees = matches!((ours, usage.inverted), (Pull::Up, true) | (Pull::Down, false));
            let (s, text) = if theirs == Pull::None && agrees {
                (
                    PinStatus::Info,
                    crate::t!(
                        "{pin}: the configuration has no pull resistor (the board or the sensor holds the line), printhor a {ours} towards the level it rests at: the same reading.",
                        pin = pin.clone(),
                        ours = ours.label()
                    ),
                )
            } else if theirs == Pull::None {
                (
                    PinStatus::Warning,
                    crate::t!(
                        "{pin}: the configuration has no pull resistor (the board or the sensor drives the line), printhor a {ours}: it works if that drives the line both ways or overcomes the internal resistor.",
                        pin = pin.clone(),
                        ours = ours.label()
                    ),
                )
            } else if ours == Pull::None {
                (
                    PinStatus::Warning,
                    crate::t!(
                        "{pin}: the configuration has a {theirs}, printhor none: the line floats unless the board has its own resistor.",
                        pin = pin.clone(),
                        theirs = theirs.label()
                    ),
                )
            } else {
                (
                    PinStatus::Mismatch,
                    crate::t!(
                        "{pin}: the configuration has a {theirs}, printhor a {ours}. The level at rest is the opposite one: a sensor that only pulls the line one way (an open-drain output, a switch) reads always the same. Change the resistor in the board crate, or add an external {theirs}.",
                        pin = pin.clone(),
                        theirs = theirs.label(),
                        ours = ours.label()
                    ),
                )
            };
            raise(s, text, &mut messages);
        }
        // The polarity
        match f {
            PinFunction::Endstop(a) if usage.inverted => {
                let param = klipper::endstop_inverted_param(a).unwrap_or_default();
                raise(PinStatus::Info, crate::t!("Triggered on a low level: imported as {param}.", param = param), &mut messages);
            }
            PinFunction::ProbeSensor if usage.inverted && machine.z_on_probe => {
                raise(PinStatus::Info, crate::t!("Triggered on a low level: imported as {param}.", param = "Z_ENDSTOP_INVERTED"), &mut messages);
            }
            PinFunction::ProbeSensor if usage.inverted => raise(
                PinStatus::Warning,
                crate::t!("Triggered on a low level: printhor reads the probe as the Z end-stop, set Z_ENDSTOP_INVERTED."),
                &mut messages,
            ),
            PinFunction::Dir(a) if usage.inverted => {
                raise(PinStatus::Info, crate::t!("Inverted: imported as INVERT_{axis}_DIR.", axis = a.to_uppercase()), &mut messages);
            }
            PinFunction::Enable(_) if !usage.inverted => raise(
                PinStatus::Mismatch,
                crate::t!("Enabled with a high level: printhor enables the drivers with a low one (as every step stick)."),
                &mut messages,
            ),
            PinFunction::Step(_) if usage.inverted => raise(
                PinStatus::Info,
                crate::t!("Inverted STEP: printhor does not invert it (the TMC drivers step on both edges)."),
                &mut messages,
            ),
            PinFunction::HotEndHeater | PinFunction::HotBedHeater if usage.inverted => raise(
                PinStatus::Mismatch,
                crate::t!("Inverted heater: printhor drives it active high, so it would heat while off. Check the wiring before powering it."),
                &mut messages,
            ),
            PinFunction::LayerFan | PinFunction::HotEndFan if usage.inverted => {
                raise(PinStatus::Warning, crate::t!("Inverted fan: printhor drives it active high."), &mut messages)
            }
            _ => {}
        }
        if messages.is_empty() {
            messages.push(crate::t!("Same pin and mode."));
        }
        out.push(check(status, messages.join(" ")));
    }

    // The pins of the files for what printhor does not do
    for other in &machine.other_pins {
        let usage = board_use(catalog, resolved, &other.pin);
        let ours_level = usage.and_then(|u| u.level.as_deref()).map(|l| l == "high");
        let (status, message) = match (&other.mcu, usage) {
            (Some(mcu), _) => (PinStatus::Info, crate::t!("On another MCU ({mcu}): printhor drives only the board.", mcu = mcu.clone())),
            // A static output that printhor holds at the same level
            (None, Some(u)) if u.features.is_empty() && other.level.is_some() && other.level == ours_level => (
                PinStatus::Matches,
                crate::t!(
                    "printhor holds it {level} too: {what}.",
                    level = if ours_level == Some(true) { crate::t!("high") } else { crate::t!("low") },
                    what = function_of(catalog, resolved, u)
                ),
            ),
            (None, Some(u)) => (
                PinStatus::Warning,
                crate::t!(
                    "printhor uses {pin} for: {what}. It is not driven as the configuration does.",
                    pin = other.pin.clone(),
                    what = function_of(catalog, resolved, u)
                ),
            ),
            (None, None) => (
                PinStatus::Info,
                crate::t!("printhor does not drive {pin}: it stays as the MCU leaves it after a reset (an input).", pin = other.pin.clone()),
            ),
        };
        out.push(PinCheck { what: other.from.clone(), theirs: other.text.clone(), ours: String::new(), status, message, from: other.from.clone() });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn real_catalog() -> Catalog {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog")
    }

    /// A Klipper configuration of a Two Trees Sapphire Pro on its MKS Robin Nano 1.2 (Core-XY,
    /// BLTouch on the Z end-stop, TMC2209 X Y E and a TMC2208 Z wired to free pins)
    const SAPPHIRE_PRO: &str = "\
# This file contains common pin mappings for the Two Trees Sapphire
# Pro (SP-3) printer (Robin Nano 1.2, 2208 drivers for X,Y and A4988 for Z,E).
# select the 28KiB bootloader, serial (on USART3 PB11/PB10) to use USB communication
#   ./scripts/update_mks_robin.py out/klipper.bin out/Robin_nano35.bin

[stepper_x]
step_pin: PE3
dir_pin: !PE2
enable_pin: !PE4
microsteps: 128
rotation_distance: 40
endstop_pin: !PA15
position_endstop: 0
position_max: 235
position_min: 0
homing_speed: 75

[stepper_y]
step_pin: PE0
dir_pin: !PB9
enable_pin: !PE1
microsteps: 128
rotation_distance: 40
endstop_pin: !PA12
position_endstop: 235
position_max: 235
position_min: 0
homing_speed: 75

[stepper_z]
endstop_pin: probe:z_virtual_endstop
step_pin: PB5
dir_pin: !PB4
enable_pin: !PB8
microsteps: 32
rotation_distance: 2
position_max: 235
position_min = -2
homing_speed: 5

[tmc2209 stepper_x]
uart_pin: PA10
interpolate: False
run_current: 0.7
stealthchop_threshold: 999999

[tmc2209 stepper_y]
uart_pin: PA9
interpolate: False
run_current: 0.7
stealthchop_threshold: 999999

[tmc2208 stepper_z]
uart_pin: PC7
interpolate: False
run_current: 0.7
stealthchop_threshold: 999999

[tmc2209 extruder]
uart_pin: PC13
interpolate: False
run_current: 0.4
stealthchop_threshold: 999999

[safe_z_home]
home_xy_position: 112, 122
speed: 100
z_hop: 10
z_hop_speed: 2.5

[bltouch]
sensor_pin: ^PA11
control_pin: PA8
pin_up_touch_mode_reports_triggered: false
x_offset: -30
y_offset: -10
pin_move_time: 1
samples: 2

[bed_mesh]
speed: 150
mesh_min: 5, 10
mesh_max: 190, 205
probe_count: 3, 3

[extruder]
step_pin: PD6
dir_pin: PD3
enable_pin: !PB3
microsteps: 16
gear_ratio: 50:17
rotation_distance: 23.52
nozzle_diameter: 0.400
filament_diameter: 1.750
heater_pin: PC3
sensor_type: Generic 3950
pullup_resistor: 2000
sensor_pin: PC1
min_temp: 0
max_temp: 310

[heater_bed]
heater_pin: PA0
sensor_type: EPCOS 100K B57560G104F
sensor_pin: PC0

min_temp: 0
max_temp: 130

[heater_fan extruder]
pin: PB0

[fan]
pin: PB1

[mcu]
serial: /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
baud: 250000
restart_method: command

[force_move]
enable_force_move: true

[printer]
kinematics: corexy
max_velocity: 130
max_accel: 2500
square_corner_velocity: 8.0
max_z_velocity: 10
max_z_accel: 80

[gcode_arcs]
resolution: 1.0

[static_digital_output reset_display]
pins: !PC6, !PD13

[firmware_retraction]
retract_length: 1

[delayed_gcode load_mesh_at_startup]
initial_duration: 0.1
gcode:
  BED_MESH_PROFILE LOAD=default

[include macros.cfg]
[include mainsail.cfg]

#*# <---------------------- SAVE_CONFIG ---------------------->
#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.
#*#
#*# [bltouch]
#*# z_offset = 1.864
#*#
#*# [extruder]
#*# control = pid
#*# pid_kp = 13.284
#*# pid_ki = 0.447
#*# pid_kd = 98.636
#*#
#*# [heater_bed]
#*# control = pid
#*# pid_kp = 69.370
#*# pid_ki = 1.253
#*# pid_kd = 959.913
#*#
#*# [bed_mesh default]
#*# version = 1
#*# points =
#*# 	0.099062, 0.150000, 0.377500
#*# 	0.046875, -0.019063, 0.090000
";

    fn file(name: &str, text: &str) -> SourceFile {
        SourceFile { name: name.to_string(), text: text.to_string() }
    }

    fn value<'a>(m: &'a Machine, param: &str, axis: Option<&str>) -> Option<&'a str> {
        m.settings.iter().find(|s| s.param == param && s.axis == axis).map(|s| s.value.as_str())
    }

    #[test]
    fn reads_a_klipper_configuration() {
        let catalog = real_catalog();
        let m = parse(&catalog, &[file("printer.cfg", SAPPHIRE_PRO)]).unwrap();
        assert_eq!(m.source, Source::Klipper);
        assert_eq!(m.board.as_deref(), Some("mks_robin_nano_v1_2"), "Robin Nano 1.2 in the comments (not the Robin_nano35.bin)");
        assert_eq!(m.kinematics, Kinematics::CoreXy);
        assert_eq!(m.purpose, Purpose::Fdm);
        // Full steps per mm: 200 / 40; the extruder through its gear
        assert_eq!(value(&m, "DEFAULT_UNITS_PER_WU", Some("x")), Some("5"));
        assert_eq!(value(&m, "DEFAULT_UNITS_PER_WU", Some("z")), Some("100"));
        assert_eq!(value(&m, "DEFAULT_UNITS_PER_WU", Some("e")), Some("25.010004"));
        assert_eq!(value(&m, "DEFAULT_MICRO_STEPS_PER_AXIS", Some("x")), Some("128"));
        // Y homes towards its maximum (position_endstop = position_max)
        assert_eq!(value(&m, "X_HOME_TO_MAX", None), Some("false"));
        assert_eq!(value(&m, "Y_HOME_TO_MAX", None), Some("true"));
        assert_eq!(value(&m, "DEFAULT_WORLD_SIZE_FU", Some("y")), Some("235"));
        assert_eq!(value(&m, "X_ENDSTOP_INVERTED", None), Some("true"));
        assert_eq!(value(&m, "INVERT_X_DIR", None), Some("true"));
        assert_eq!(value(&m, "INVERT_E_DIR", None), Some("false"));
        // Z on the BLTouch: its signal is not inverted; the offset of SAVE_CONFIG, as Marlin's
        assert!(m.z_on_probe);
        assert_eq!(value(&m, "Z_ENDSTOP_INVERTED", None), Some("false"));
        assert_eq!(value(&m, "DEFAULT_PROBE_OFFSET_FU", Some("z")), Some("-1.864"));
        assert_eq!(value(&m, "DEFAULT_PROBE_OFFSET_FU", Some("x")), Some("-30"));
        // The probe touches at the nozzle position of safe_z_home plus the offset
        assert_eq!(value(&m, "DEFAULT_Z_PROBE_POINT_FU", Some("x")), Some("82"));
        assert_eq!(value(&m, "DEFAULT_Z_PROBE_POINT_FU", Some("y")), Some("112"));
        assert_eq!(value(&m, "TRINAMIC_RUN_CURRENT_MA", Some("e")), Some("400"));
        assert_eq!(value(&m, "TMC_INTERPOLATE_ALL_AXES", None), Some("false"));
        assert_eq!(value(&m, "HOT_END_THERM_BETA", None), Some("3950.0"));
        assert_eq!(value(&m, "HOT_END_THERM_PULL_UP_RESISTANCE", None), Some("2000"));
        assert_eq!(value(&m, "DEFAULT_CORNER_SPEED_CHANGE_PS", None), Some("8"));
        assert!(m.features.iter().any(|f| f.feature == "with-trinamic" && f.on));
        assert!(m.features.iter().any(|f| f.feature == "with-input-shaping" && !f.on));
        // The PIDs: parameters, nothing left to send
        assert_eq!(value(&m, "HOT_END_PID_KP", None), Some("13.284"));
        assert_eq!(value(&m, "HOT_END_PID_KD", None), Some("98.636"));
        assert_eq!(value(&m, "HOT_BED_PID_KI", None), Some("1.253"));
        assert!(m.runtime.is_empty(), "{:?}", m.runtime);
        assert!(m.notes.iter().any(|n| n.contains("macros.cfg")), "{:?}", m.notes);
        // The fan of the hot-end heat sink: the extra fan
        assert!(m.features.iter().any(|f| f.feature == "with-fan-extra-1" && f.on));
        // No power supply control: no M80 to wait for
        assert!(m.features.iter().any(|f| f.feature == "with-ps-on" && !f.on));
        assert!(m.pins.iter().any(|p| p.function == PinFunction::HotEndFan && p.pin.as_deref() == Some("PB0")));
    }

    #[test]
    fn checks_the_pins_against_the_board() {
        let catalog = real_catalog();
        let m = parse(&catalog, &[file("printer.cfg", SAPPHIRE_PRO)]).unwrap();
        let applied = apply(&catalog, &m, "mks_robin_nano_v1_2", m.purpose, m.kinematics).unwrap();
        let check = |what: &str| applied.pins.iter().find(|p| p.from == what).unwrap_or_else(|| panic!("{what}: {:#?}", applied.pins));
        assert_eq!(check("[stepper_x] step_pin").status, PinStatus::Matches);
        assert_eq!(check("[stepper_x] dir_pin").status, PinStatus::Info, "carried by INVERT_X_DIR");
        // The end-stops: no pull in the files, printhor pulls them up, to the level they rest at
        // (triggered low)
        assert_eq!(check("[stepper_x] endstop_pin").status, PinStatus::Info);
        // The BLTouch with its pull-up
        assert_eq!(check("[bltouch] sensor_pin").status, PinStatus::Matches);
        // The UART of the drivers on the WiFi header, as the board crate
        let x_uart = check("[tmc2209 stepper_x] uart_pin");
        assert_eq!(x_uart.status, PinStatus::Matches, "{:?}", x_uart);
        assert!(x_uart.ours.starts_with("PA10"), "{}", x_uart.ours);
        assert_eq!(check("[tmc2208 stepper_z] uart_pin").status, PinStatus::Matches);
        assert_eq!(check("[tmc2209 extruder] uart_pin").status, PinStatus::Matches);
        assert_eq!(check("[extruder] heater_pin").status, PinStatus::Matches);
        assert_eq!(check("[heater_bed] sensor_pin").status, PinStatus::Matches);
        assert_eq!(check("[fan] pin").status, PinStatus::Matches);
        assert_eq!(check("[bltouch] control_pin").status, PinStatus::Matches);
        assert_eq!(check("[heater_fan extruder] pin").status, PinStatus::Matches, "PB0, the extra fan");
        // The display held off: printhor holds PC6 and PD13 low too
        assert!(applied.pins.iter().filter(|p| p.from == "[static_digital_output reset_display] pins").all(|p| p.status == PinStatus::Matches));
        // The configuration builds, with the values over the board defaults
        let r = applied.spec.resolve(&catalog).unwrap();
        assert_eq!(r.kinematics(), Kinematics::CoreXy);
        assert!(r.features.has(FIRMWARE_CRATE, "with-probe"));
        assert_eq!(r.vector("DEFAULT_WORLD_SIZE_FU").get("x"), Some(&235.0));
        assert!(applied.settings.iter().any(|s| s.param == "Y_HOME_TO_MAX" && s.value == "true"));
        assert!(crate::validate::validate(&catalog, &applied.spec).iter().all(|i| i.severity != crate::validate::Severity::Error));
        // The run currents are the defaults of the board crate: no M907
        assert!(!applied.runtime.iter().any(|c| c.starts_with("M907")), "{:?}", applied.runtime);
        // Klipper's 128 (X, Y) and 32 (Z) micro-steps step faster than half the 40 kHz step clock at
        // 130 and 10 mm/s: 16, interpolated (the defaults of the board, so no override is left)
        let micro = |axis: &str| applied.settings.iter().find(|s| s.param == "DEFAULT_MICRO_STEPS_PER_AXIS" && s.axis.as_deref() == Some(axis)).map(|s| s.value.clone());
        assert_eq!(micro("X").as_deref(), Some("16"));
        assert_eq!(micro("Z").as_deref(), Some("16"), "Z: 10 mm/s at 100 steps/mm and 32 is 32 kHz");
        assert_eq!(r.vector("DEFAULT_MICRO_STEPS_PER_AXIS").get("y"), Some(&16.0));
        let interpolate = r.effective_value(catalog.param("TMC_INTERPOLATE_ALL_AXES").unwrap());
        assert_eq!(interpolate, Some(ParamValue::Scalar("true".into())));
        assert!(crate::validate::validate(&catalog, &applied.spec).iter().all(|i| i.code != "step-rate"));
    }

    /// The published firmware of the Sapphire Pro (`firmwares/SapphirePro-mks_robin_nano_v1_2.conf`,
    /// built by `tools/cicd_build_firmware.sh`) is the import of its printer.cfg on the MKS Robin
    /// Nano V1.2, as the studio builds it: the same cargo arguments, every parameter with the same
    /// value, no other
    #[test]
    fn the_sapphire_pro_firmware_is_the_import_of_its_printer_cfg() {
        const CONF: &str = include_str!("../../../../firmwares/SapphirePro-mks_robin_nano_v1_2.conf");
        let catalog = real_catalog();
        let m = parse(&catalog, &[file("printer.cfg", SAPPHIRE_PRO)]).unwrap();
        let applied = apply(&catalog, &m, "mks_robin_nano_v1_2", m.purpose, m.kinematics).unwrap();
        let r = applied.spec.resolve(&catalog).unwrap();
        let mut conf: BTreeMap<&str, &str> = CONF
            .lines()
            .map(str::trim)
            .filter(|l| !l.is_empty() && !l.starts_with('#'))
            .filter_map(|l| l.split_once('='))
            .collect();
        let mut meta = |key: &str| conf.remove(key).unwrap_or_else(|| panic!("{key} not in the conf"));
        let args = format!(
            "build --profile {} --no-default-features --features {} --target {} --bin printhor",
            meta("PROFILE"),
            meta("FEATURES"),
            meta("TARGET")
        );
        assert_eq!(r.cargo_args().join(" "), args);
        assert_eq!(meta("BOARD"), "mks_robin_nano_v1_2");
        assert_eq!(meta("PURPOSE"), "fdm");
        meta("FRAME");
        let env = r.env().unwrap();
        let env: BTreeMap<&str, &str> = env.iter().map(|(k, v)| (k.as_str(), v.as_str())).collect();
        let keys: BTreeSet<&str> = conf.keys().chain(env.keys()).copied().collect();
        let differ: Vec<String> = keys
            .into_iter()
            .filter(|k| conf.get(k) != env.get(k))
            .map(|k| format!("{k}: the conf {:?}, the import {:?}", conf.get(k), env.get(k)))
            .collect();
        assert!(differ.is_empty(), "the conf is not the import of the printer.cfg: {differ:#?}");
    }

    const MARLIN: &str = r#"
#pragma once
#define CONFIGURATION_H_VERSION 02010300
#ifndef MOTHERBOARD
  #define MOTHERBOARD BOARD_BTT_SKR_MINI_E3_V3_0
#endif
#define CUSTOM_MACHINE_NAME "Ender-3 V2"
#define EXTRUDERS 1
#define TEMP_SENSOR_0 1
#define TEMP_SENSOR_BED 1
#define PIDTEMP
#if ENABLED(PIDTEMP)
  #define DEFAULT_Kp  28.72
  #define DEFAULT_Ki   2.62
  #define DEFAULT_Kd  78.81
#endif
#define X_DRIVER_TYPE  TMC2209
#define Y_DRIVER_TYPE  TMC2209
#define Z_DRIVER_TYPE  TMC2209
#define E0_DRIVER_TYPE TMC2209
#define ENDSTOPPULLUPS
#define X_MIN_ENDSTOP_HIT_STATE HIGH
#define Y_MIN_ENDSTOP_HIT_STATE HIGH
#define Z_MIN_ENDSTOP_HIT_STATE HIGH
#define DEFAULT_AXIS_STEPS_PER_UNIT   { 80, 80, 400, 93 }
#define DEFAULT_MAX_FEEDRATE          { 500, 500, 5, 25 }
#define DEFAULT_MAX_ACCELERATION      { 500, 500, 100, 5000 }
#define DEFAULT_ACCELERATION          500
//#define CLASSIC_JERK
#if ENABLED(CLASSIC_JERK)
  #define DEFAULT_XJERK 10.0
#endif
#if DISABLED(CLASSIC_JERK)
  #define JUNCTION_DEVIATION_MM 0.08 // (mm) Distance from real junction edge
#endif
//#define BLTOUCH
#define NOZZLE_TO_PROBE_OFFSET { -42, -10, 0 }
#define INVERT_X_DIR true
#define INVERT_Y_DIR true
#define INVERT_Z_DIR false
#define INVERT_E0_DIR true
#define X_HOME_DIR -1
#define Y_HOME_DIR -1
#define Z_HOME_DIR -1
#define X_BED_SIZE 230
#define Y_BED_SIZE 230
#define X_MIN_POS 0
#define Y_MIN_POS 0
#define Z_MIN_POS 0
#define X_MAX_POS X_BED_SIZE + 18
#define Y_MAX_POS Y_BED_SIZE
#define Z_MAX_POS 250
#define HOMING_FEEDRATE_MM_M { (50*60), (50*60), (4*60) }
/*
#define DEFAULT_MAX_FEEDRATE { 1, 1, 1, 1 }
*/
"#;

    const MARLIN_ADV: &str = r#"
#if HAS_TRINAMIC_CONFIG
  #define HOLD_MULTIPLIER    0.5
  #define INTERPOLATE       true
  #if AXIS_IS_TMC_CONFIG(X)
    #define X_CURRENT       580
    #define X_MICROSTEPS     16
    #define X_RSENSE          0.11
  #endif
  #if AXIS_IS_TMC_CONFIG(Z)
    #define Z_CURRENT       580
    #define Z_MICROSTEPS     16
  #endif
  #if AXIS_IS_TMC_CONFIG(E0)
    #define E0_CURRENT      650
    #define E0_MICROSTEPS    16
  #endif
#endif
#define LIN_ADVANCE
#if ENABLED(LIN_ADVANCE)
  #if ENABLED(DISTINCT_E_FACTORS)
    #define ADVANCE_K { 0.22 }
  #else
    #define ADVANCE_K 0.05
  #endif
#endif
"#;

    /// Marlin's power supply control: on at boot unless PSU_DEFAULT_OFF (printhor's
    /// with-ps-on-default-on), down to the configuration applied
    #[test]
    fn marlin_power_supply_control() {
        let catalog = real_catalog();
        let feature = |text: &str, name: &str| {
            let m = parse(&catalog, &[file("Configuration.h", text)]).unwrap();
            let applied = apply(&catalog, &m, "skr_mini_e3_v3", m.purpose, m.kinematics).unwrap();
            let r = applied.spec.resolve(&catalog).unwrap();
            (m.features.iter().find(|f| f.feature == name).map(|f| f.on), r.has_feature(name))
        };
        assert_eq!(feature(MARLIN, "with-ps-on"), (Some(false), false));
        let psu = format!("{MARLIN}\n#define PSU_CONTROL\n");
        assert_eq!(feature(&psu, "with-ps-on"), (Some(true), true));
        assert_eq!(feature(&psu, "with-ps-on-default-on"), (Some(true), true));
        let off = format!("{MARLIN}\n#define PSU_CONTROL\n#define PSU_DEFAULT_OFF\n");
        assert_eq!(feature(&off, "with-ps-on"), (Some(true), true));
        assert_eq!(feature(&off, "with-ps-on-default-on"), (Some(false), false));
    }

    /// The highest flow limit of `M200 L`: Marlin's `VOLUMETRIC_EXTRUDER_LIMIT_MAX`, with
    /// `VOLUMETRIC_EXTRUDER_LIMIT` (without it Marlin has no `M200 L`)
    #[test]
    fn marlin_volumetric_extruder_limit_max() {
        let catalog = real_catalog();
        let marlin = |text: &str| parse(&catalog, &[file("Configuration.h", text)]).unwrap();
        let limit = "#define VOLUMETRIC_EXTRUDER_LIMIT_MAX 35";
        assert_eq!(value(&marlin(MARLIN), "VOLUMETRIC_EXTRUDER_LIMIT_MAX", None), None);
        assert_eq!(value(&marlin(&format!("{MARLIN}\n{limit}\n")), "VOLUMETRIC_EXTRUDER_LIMIT_MAX", None), None);
        let on = marlin(&format!("{MARLIN}\n#define VOLUMETRIC_EXTRUDER_LIMIT\n{limit}\n"));
        assert_eq!(value(&on, "VOLUMETRIC_EXTRUDER_LIMIT_MAX", None), Some("35"));
        // The limit at boot (Configuration_adv.h), with VOLUMETRIC_EXTRUDER_LIMIT too
        let default = "#define DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT 12.50 // (mm^3/sec)";
        assert_eq!(value(&marlin(&format!("{MARLIN}\n{default}\n")), "DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT", None), None);
        let on = marlin(&format!("{MARLIN}\n#define VOLUMETRIC_EXTRUDER_LIMIT\n{default}\n"));
        assert_eq!(value(&on, "DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT", None), Some("12.5"));
    }

    /// The extruders: Marlin's `EXTRUDERS`, Klipper's `[extruder1]`...: `NUM_EXTRUDERS`
    #[test]
    fn extruders() {
        let catalog = real_catalog();
        let marlin = |text: &str| parse(&catalog, &[file("Configuration.h", text)]).unwrap();
        assert_eq!(value(&marlin(MARLIN), "NUM_EXTRUDERS", None), None);
        let two = marlin(&format!("{MARLIN}\n#undef EXTRUDERS\n#define EXTRUDERS 2\n"));
        assert_eq!(value(&two, "NUM_EXTRUDERS", None), Some("2"));
        let klipper = |text: &str| parse(&catalog, &[file("printer.cfg", text)]).unwrap();
        assert_eq!(value(&klipper(SAPPHIRE_PRO), "NUM_EXTRUDERS", None), None);
        let two = klipper(&format!("{SAPPHIRE_PRO}\n[extruder1]\nstep_pin: PB0\n\n[tmc2209 extruder1]\nuart_pin: PC11\n"));
        assert_eq!(value(&two, "NUM_EXTRUDERS", None), Some("2"));
        assert!(!two.notes.iter().any(|n| n.contains("one motor per axis")), "{:?}", two.notes);
    }

    /// The max temperatures: Klipper's `max_temp` of each heater, Marlin's `HEATER_<n>_MAXTEMP` of
    /// the extruders (the lowest one), `BED_MAXTEMP` and `CHAMBER_MAXTEMP` of the heaters it has
    #[test]
    fn max_temperatures() {
        let catalog = real_catalog();
        let klipper = |text: &str| parse(&catalog, &[file("printer.cfg", text)]).unwrap();
        let sapphire = klipper(SAPPHIRE_PRO);
        assert_eq!(value(&sapphire, "HOT_END_MAX_TEMP", None), Some("310"));
        assert_eq!(value(&sapphire, "HOT_BED_MAX_TEMP", None), Some("130"));
        assert!(!sapphire.notes.iter().any(|n| n.contains("max_temp")), "{:?}", sapphire.notes);
        let two = klipper(&format!("{SAPPHIRE_PRO}\n[extruder1]\nstep_pin: PB0\nmax_temp: 280\n"));
        assert_eq!(value(&two, "HOT_END_MAX_TEMP", None), Some("280"));
        let marlin = |text: &str| parse(&catalog, &[file("Configuration.h", text)]).unwrap();
        let maxtemps = "#define HEATER_0_MAXTEMP 275\n#define HEATER_1_MAXTEMP 260\n#define BED_MAXTEMP 125\n#define CHAMBER_MAXTEMP 60\n";
        let one = marlin(&format!("{MARLIN}\n{maxtemps}"));
        assert_eq!(value(&one, "HOT_END_MAX_TEMP", None), Some("275"));
        assert_eq!(value(&one, "HOT_BED_MAX_TEMP", None), Some("125"));
        assert_eq!(value(&one, "CHAMBER_MAX_TEMP", None), None);
        let two = marlin(&format!("{MARLIN}\n#undef EXTRUDERS\n#define EXTRUDERS 2\n#define TEMP_SENSOR_CHAMBER 1\n{maxtemps}"));
        assert_eq!(value(&two, "HOT_END_MAX_TEMP", None), Some("260"));
        assert_eq!(value(&two, "CHAMBER_MAX_TEMP", None), Some("60"));
        assert_eq!(value(&marlin(MARLIN), "HOT_END_MAX_TEMP", None), None);
    }

    /// The PID of each extruder (`M301 E<n>`) and the chamber: Marlin's `TEMP_SENSOR_CHAMBER` and
    /// `PIDTEMPCHAMBER`, Klipper's `[heater_generic chamber]`
    #[test]
    fn extruder_pids_and_the_chamber() {
        let catalog = real_catalog();
        let on = |m: &Machine, f: &str| m.features.iter().find(|u| u.feature == f).map(|u| u.on);
        let marlin = |text: &str| parse(&catalog, &[file("Configuration.h", text)]).unwrap();
        assert_eq!(on(&marlin(MARLIN), "with-chamber"), None);
        let heated = marlin(&format!(
            "{MARLIN}\n#define TEMP_SENSOR_CHAMBER 1\n#define PIDTEMPCHAMBER\n#define DEFAULT_chamberKp 37.04\n\
             #define DEFAULT_chamberKi 1.40\n#define DEFAULT_chamberKd 655.17\n"
        ));
        assert_eq!(on(&heated, "with-chamber"), Some(true));
        assert!(value(&heated, "CHAMBER_THERM_BETA", None).is_some());
        assert_eq!(value(&heated, "CHAMBER_PID_KD", None), Some("655.17"));
        let klipper = |text: &str| parse(&catalog, &[file("printer.cfg", text)]).unwrap();
        let m = klipper(&format!(
            "{SAPPHIRE_PRO}\n[extruder1]\nstep_pin: PB0\ncontrol: pid\npid_kp: 21.73\npid_ki: 1.54\npid_kd: 76.55\n\n\
             [heater_generic chamber]\nsensor_type: EPCOS 100K B57560G104F\npullup_resistor: 2200\ncontrol: pid\n\
             pid_kp: 37.04\npid_ki: 1.4\npid_kd: 655.17\n"
        ));
        assert_eq!(on(&m, "with-chamber"), Some(true));
        assert_eq!(value(&m, "CHAMBER_THERM_PULL_UP_RESISTANCE", None), Some("2200"));
        assert!(value(&m, "CHAMBER_THERM_BETA", None).is_some());
        assert_eq!(value(&m, "HOT_END_1_PID_KP", None), Some("21.73"));
        assert_eq!(value(&m, "HOT_END_1_PID_KD", None), Some("76.55"));
        assert_eq!(value(&m, "CHAMBER_PID_KI", None), Some("1.4"));
        assert!(m.runtime.is_empty(), "{:?}", m.runtime);
        // The thermistor of T1 its own; T0's kept
        let other = klipper(&format!("{SAPPHIRE_PRO}\n[extruder1]\nstep_pin: PB0\nsensor_type: ATC Semitec 104GT-2\npullup_resistor: 2200\n"));
        assert_eq!(value(&other, "HOT_END_1_THERM_PULL_UP_RESISTANCE", None), Some("2200"));
        assert!(value(&other, "HOT_END_1_THERM_BETA", None).is_some_and(|b| b != "3950.0"));
        assert_eq!(value(&other, "HOT_END_THERM_PULL_UP_RESISTANCE", None), Some("2000"));
    }

    /// The baud rate of the link with the host (Klipper's `[mcu] baud`, Marlin's `BAUDRATE`): the
    /// baud rate of printhor's console, where it is a serial port
    #[test]
    fn the_baud_rate_of_the_host() {
        let catalog = real_catalog();
        let baud_of = |applied: &Applied, param: &str| {
            let r = applied.spec.resolve(&catalog).unwrap();
            match r.effective_value(catalog.param(param).unwrap()) {
                Some(ParamValue::Scalar(v)) => Some(v),
                _ => None,
            }
        };
        // The Sapphire Pro: the CH340 of the USB port at 250000, the serial port 1 of printhor
        let m = parse(&catalog, &[file("printer.cfg", SAPPHIRE_PRO)]).unwrap();
        assert_eq!(m.host_baud, Some((250000, "[mcu] baud: 250000".to_string())));
        let applied = apply(&catalog, &m, "mks_robin_nano_v1_2", m.purpose, m.kinematics).unwrap();
        let setting = applied.settings.iter().find(|s| s.param == "SERIAL_PORT1_BAUD_RATE").expect("the baud rate");
        assert_eq!((setting.value.as_str(), setting.was.as_deref()), ("250000", Some("115200")));
        assert_eq!(baud_of(&applied, "SERIAL_PORT1_BAUD_RATE").as_deref(), Some("250000"));
        assert!(!applied.notes.iter().any(|n| n.contains("baud")), "{:?}", applied.notes);
        // The same port as the serial USB
        let mut usb = m.clone();
        usb.features.push(FeatureUse { feature: "with-serial-port-1", on: false, from: String::new() });
        usb.features.push(FeatureUse { feature: "with-serial-usb", on: true, from: String::new() });
        let applied = apply(&catalog, &usb, "mks_robin_nano_v1_2", usb.purpose, usb.kinematics).unwrap();
        assert!(applied.features.iter().all(|f| f.applied), "{:?}", applied.features);
        assert_eq!(baud_of(&applied, "SERIAL_USB_BAUD_RATE").as_deref(), Some("250000"));
        // No baud: Klipper's default on a serial port, none on its native USB
        let default = SAPPHIRE_PRO.replace("baud: 250000\n", "");
        let m = parse(&catalog, &[file("printer.cfg", &default)]).unwrap();
        assert_eq!(m.host_baud.map(|(baud, _)| baud), Some(250000));
        let native = default.replace("usb-1a86_USB_Serial-if00-port0", "usb-Klipper_stm32f103xe_123-if00");
        assert_eq!(parse(&catalog, &[file("printer.cfg", &native)]).unwrap().host_baud, None);
        // Marlin: its BAUDRATE, on the serial port 1 of the V1.2; a native USB has no baud rate
        let m = parse(&catalog, &[file("Configuration.h", &format!("{MARLIN}\n#define BAUDRATE 250000\n"))]).unwrap();
        assert_eq!(m.host_baud, Some((250000, "#define BAUDRATE 250000".to_string())));
        let applied = apply(&catalog, &m, "mks_robin_nano_v1_2", m.purpose, m.kinematics).unwrap();
        assert_eq!(baud_of(&applied, "SERIAL_PORT1_BAUD_RATE").as_deref(), Some("250000"));
        let applied = apply(&catalog, &m, "skr_mini_e3_v3", m.purpose, m.kinematics).unwrap();
        assert!(applied.notes.iter().any(|n| n.contains("BAUDRATE") && n.contains("native USB")), "{:?}", applied.notes);
        assert!(!applied.settings.iter().any(|s| s.param.contains("BAUD")), "{:?}", applied.settings);
    }

    #[test]
    fn reads_a_marlin_configuration() {
        let catalog = real_catalog();
        let m = parse(&catalog, &[file("Configuration_adv.h", MARLIN_ADV), file("Configuration.h", MARLIN)]).unwrap();
        assert_eq!(m.source, Source::Marlin);
        assert_eq!(m.board.as_deref(), Some("skr_mini_e3_v3"));
        assert_eq!(m.kinematics, Kinematics::Cartesian);
        assert_eq!(value(&m, "MACHINE_TYPE", None), Some("Ender-3 V2"));
        // 80 micro-steps per mm at 16 micro-steps: 5 full steps per mm
        assert_eq!(value(&m, "DEFAULT_UNITS_PER_WU", Some("x")), Some("5"));
        assert_eq!(value(&m, "DEFAULT_UNITS_PER_WU", Some("e")), Some("5.8125"));
        // The commented block is not read
        assert_eq!(value(&m, "DEFAULT_MAX_SPEED_PS", Some("x")), Some("500"));
        assert_eq!(value(&m, "HOMING_FEED_RATE_PS", Some("z")), Some("4"));
        // The travel beyond the bed: the margin after the area
        assert_eq!(value(&m, "DEFAULT_WORLD_SIZE_FU", Some("x")), Some("230"));
        assert_eq!(m.margin_max[0], Some(18.0));
        // Junction deviation 0.08 at 500 mm/s²: ~9.83 mm/s
        assert_eq!(value(&m, "DEFAULT_CORNER_SPEED_CHANGE_PS", None), Some("9.83"));
        assert_eq!(value(&m, "INVERT_E_DIR", None), Some("true"));
        assert_eq!(value(&m, "X_ENDSTOP_INVERTED", None), Some("false"));
        assert_eq!(value(&m, "TRINAMIC_RUN_CURRENT_MA", Some("e")), Some("650"));
        assert_eq!(value(&m, "DEFAULT_PRESSURE_ADVANCE_K", None), Some("0.05"), "the #else branch");
        assert!(m.features.iter().any(|f| f.feature == "with-probe" && !f.on), "BLTOUCH is commented out");
        assert_eq!(value(&m, "HOT_END_PID_KP", None), Some("28.72"));
        assert_eq!(value(&m, "HOT_END_PID_KD", None), Some("78.81"));
        assert!(m.runtime.is_empty(), "{:?}", m.runtime);
        let applied = apply(&catalog, &m, "skr_mini_e3_v3", m.purpose, m.kinematics).unwrap();
        // The SKR pulls its end-stops up, as ENDSTOPPULLUPS
        assert!(applied.pins.iter().filter(|p| p.from.contains("HIT_STATE")).all(|p| p.status == PinStatus::Matches), "{:#?}", applied.pins);
        assert_eq!(applied.spec.geometry.map(|g| g.margin_max[0]), Some(18.0));
    }

    #[test]
    fn klipper_pins() {
        assert_eq!(klipper_pin("^!PA11"), ("PA11".into(), None, Pull::Up, true));
        assert_eq!(klipper_pin("~gpio4"), ("PIN_4".into(), None, Pull::Down, false));
        assert_eq!(klipper_pin("ebb: PB3"), ("PB3".into(), Some("ebb".into()), Pull::None, false));
        assert_eq!(klipper_pin("mcu:pc13"), ("PC13".into(), None, Pull::None, false));
    }

    #[test]
    fn thermistor_betas() {
        // A beta thermistor is itself
        let (beta, r25) = beta_r25(Thermistor::Beta { t1: 25.0, r1: 100000.0, beta: 3950.0 }, 200.0).unwrap();
        assert_eq!((beta, r25.round()), (3950.0, 100000.0));
        // The 104GT-2 is given at 20 °C: its resistance at 25 °C
        let (beta, r25) = beta_r25(KLIPPER_THERMISTORS[1].1, HOT_END_WORK_C).unwrap();
        assert!((4200.0..4400.0).contains(&beta), "{beta}");
        assert!((95000.0..105000.0).contains(&r25), "{r25}");
    }

    #[test]
    fn marlin_expressions() {
        let mut d = marlin::Defines::default();
        d.read("#define A 10\n#define B (A * 2 + 1)\n#define C { (50*60), B, -A/4 }\n#if A > 5 && ENABLED(B)\n#define D 1\n#else\n#define D 2\n#endif\n#if UNKNOWN_MACRO(X)\n#define E 3\n#endif\n");
        assert_eq!(d.num("B"), Some(21.0));
        assert_eq!(d.array("C"), Some(vec![Some(3000.0), Some(21.0), Some(-2.5)]));
        assert_eq!(d.num("D"), Some(1.0));
        assert_eq!(d.num("E"), Some(3.0), "an unknown condition keeps the branch");
    }
}
