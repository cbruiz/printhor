//! Calibration tests: short calibration prints (about five minutes of printing each, a few millimeters
//! tall) generated for the machine of the configuration, to stream to it over the console (or to
//! save as a `.gcode` file). Each one prints a row of results, each with a value of what it
//! calibrates (counted from the front left one, marked with a tab in front of it), and what the best
//! one says can be applied at once (`M900`, `M207`... then `M500`), to the configuration (the next
//! build) or to the slicer.
//!
//! In the order a new machine needs them:
//! - [TestKind::FirstLayer]: single-layer patches at Z offsets (the probe offset `M851 Z`, or the
//!   home offset `M206 Z` without a probe);
//! - [TestKind::Temperature]: a low tower, a segment per temperature (`M109 R`), with a bridged lid;
//! - [TestKind::Flow]: solid patches at flow percentages (`M221`, the slicer's extrusion multiplier);
//! - [TestKind::PressureAdvance]: chevrons at pressure advance factors (`M900 K`, synchronized with
//!   the motion: each line takes the factor in effect when it is planned), the head stopping at the
//!   tip of each (`G4 P0`);
//! - [TestKind::Retraction]: pairs of pillars, a firmware retraction (`M207`, `G10`/`G11`) per pair:
//!   the stringing between them;
//! - [TestKind::MaxFlow]: strips at increasing volumetric flows (mm³/s), the flow limit (`M200 L`)
//!   off;
//! - [TestKind::Bridging]: bridges between two supports at bridge flows, speeds or fans.
//!
//! Each test also prints a single result, its validation ([validation_plan]): the current value of
//! what it calibrates, the board's (`M503`) or the configuration's ([Source]), or the one of the
//! test settings when it is not a setting of the firmware ([current]).
//!
//! The test profile ([Profile]) says which features of the firmware the tests take into account:
//! the pressure advance, the volumetric extrusion, the firmware retraction and the input shaping.
//! On, a feature applies as the board has it (the volumetric E words with the filament of the
//! tests, `M200 S1 D`); off, the test turns it off for the print (`M900 K0`, `M593 F0`, `M200 S0`:
//! E words as filament lengths) or does without it (the retractions as E moves, as a slicer's).
//! The E words are relative (`M83`). What a test changes in the machine (`M900`, `M593`, `M207`,
//! `M221`, `M200`) is restored at the end, to the values the board reported (`M503`) before the
//! print or to the build defaults. Before a print the board's settings say whether its firmware has
//! the features the test needs or the profile takes ([check_board]): a test that would have no
//! effect is not printed.

use crate::console::Report;
use crate::settings::gcode_number;
use crate::spec::ResolvedSpec;
use crate::verify::Limits;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// The margin of the results to the edges of the printable area (mm)
const MARGIN: f64 = 10.0;
/// The purge (PrusaSlicer's intro line): its distance to the front edge of the printable area
/// (mm), its two strokes (mm) and the filament each one extrudes (mm of 1.75 mm filament: E9 then
/// E12.5, as its MK3 start G-code), at its height (mm) and speed (mm/s, F1000)
const PRIME_Y: f64 = 4.0;
const PRIME_STROKES: [f64; 2] = [60.0, 40.0];
const PRIME_FILAMENT: [f64; 2] = [9.0, 12.5];
const PRIME_HEIGHT: f64 = 0.2;
const PRIME_SPEED: f64 = 1000.0 / 60.0;
/// Where the results start, from the front edge of the printable area (mm): the purge and the tab
/// of the first result in front of them
const RESULTS_Y: f64 = 14.0;
/// The tab that marks the first result (mm, a single layer in front of it)
const TAB: f64 = 3.0;
/// The retraction (and the travel lift) for a travel longer than this (mm)
const RETRACT_MIN_TRAVEL: f64 = 2.0;
/// The highest flow limit `M200 L` takes without `VOLUMETRIC_EXTRUDER_LIMIT_MAX` in the catalog
/// (the firmware's default, Marlin's)
const FLOW_LIMIT_MAX: f64 = 20.0;
/// The default flow limit of a build (mm³/s, at boot and `M502`; Marlin's
/// `DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT`)
pub const FLOW_LIMIT_DEFAULT: &str = "DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT";
/// The heating rates assumed for the time estimate (°C/s): the bed, the hot-end, and the hot-end
/// between the segments of the temperature tower (cooling, with the fan)
pub(crate) const BED_RATE: f64 = 0.4;
pub(crate) const HOT_END_RATE: f64 = 2.0;
/// The air of an enclosure (°C/s): slow
pub(crate) const CHAMBER_RATE: f64 = 0.05;
const SEGMENT_RATE: f64 = 0.5;

/// A calibration test
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum TestKind {
    FirstLayer,
    Temperature,
    Flow,
    PressureAdvance,
    Retraction,
    MaxFlow,
    Bridging,
}

impl TestKind {
    pub const ALL: [TestKind; 7] = [
        TestKind::FirstLayer,
        TestKind::Temperature,
        TestKind::Flow,
        TestKind::PressureAdvance,
        TestKind::Retraction,
        TestKind::MaxFlow,
        TestKind::Bridging,
    ];

    /// The route segment and element id
    pub fn id(&self) -> &'static str {
        match self {
            TestKind::FirstLayer => "first-layer",
            TestKind::Temperature => "temperature",
            TestKind::Flow => "flow",
            TestKind::PressureAdvance => "pressure-advance",
            TestKind::Retraction => "retraction",
            TestKind::MaxFlow => "max-flow",
            TestKind::Bridging => "bridging",
        }
    }

    pub fn from_id(id: &str) -> Option<TestKind> {
        TestKind::ALL.into_iter().find(|k| k.id() == id)
    }

    pub fn label(&self) -> String {
        match self {
            TestKind::FirstLayer => crate::t!("First layer"),
            TestKind::Temperature => crate::t!("Temperature"),
            TestKind::Flow => crate::t!("Flow"),
            TestKind::PressureAdvance => crate::t!("Pressure advance"),
            TestKind::Retraction => crate::t!("Retraction"),
            TestKind::MaxFlow => crate::t!("Maximum volumetric flow"),
            TestKind::Bridging => crate::t!("Bridging"),
        }
    }

    /// What it prints and what to look at
    pub fn description(&self) -> String {
        match self {
            TestKind::FirstLayer => crate::t!("Single-layer squares, each at a Z offset from the nominal first layer. The best one has flat, fused lines without gaps or ridges, and peels off in one piece: its offset corrects the Z of the bed (the probe offset M851 Z, or the home offset M206 Z without a probe)."),
            TestKind::Temperature => crate::t!("A low tower: a segment per temperature, from the bottom, each with a bridged lid. The best segment has a smooth glossy wall, a flat lid without sagging and no strings or blobs: its temperature is the one of the material in the slicer."),
            TestKind::Flow => crate::t!("Solid squares, each at a flow percentage (M221). Look at the top layer: the best one is smooth and closed, without gaps between the lines (too little) or ridges and a rough surface (too much). Its percentage is the extrusion multiplier of the slicer."),
            TestKind::PressureAdvance => crate::t!("Chevrons, each printed at a pressure advance factor (M900 K), the head stopping at the tip of each V (G4): a whole deceleration and acceleration, where the factor shows. Look at the tip and its sides: too low a factor bulges the tip and thins the line after it, too high a factor thins the line before the tip and leaves a gap at it. The sharpest, even chevron has the factor of the machine."),
            TestKind::Retraction => crate::t!("Pairs of pillars, each pair with a retraction: the firmware's (M207, G10/G11) or E moves as a slicer's, as the test profile says. The travel between them strings when the retraction is short. The first pair without strings (and without gaps where the pillar starts again) has the length (or speed) of the machine."),
            TestKind::MaxFlow => crate::t!("Strips extruded at increasing volumetric flows (mm³/s), with the flow limit (M200 L) off. Where the hot-end cannot melt the plastic fast enough the strip turns thin, rough or broken: the last good strip is the maximum flow, the limit for the firmware (M200 L) and the slicer's maximum volumetric speed."),
            TestKind::Bridging => crate::t!("Bridges between two supports, each with a bridge flow, speed or fan. The best one is straight and flat underneath, with the lines touching each other and not sagging: its value goes to the bridge settings of the slicer."),
        }
    }

    /// The feature of the firmware its calibration needs (the retraction test does without the
    /// firmware's: E moves)
    pub fn needs(&self) -> Option<Feature> {
        match self {
            TestKind::PressureAdvance => Some(Feature::PressureAdvance),
            _ => None,
        }
    }

    /// The feature of the firmware its validation needs: the maximum flow validates the flow limit
    /// (`M200 L`, applied in both extrusion modes)
    pub fn validation_needs(&self) -> Option<Feature> {
        match self {
            TestKind::MaxFlow => Some(Feature::Volumetric),
            kind => kind.needs(),
        }
    }

    /// What it can vary (the first one by default)
    pub fn variables(&self) -> &'static [Variable] {
        match self {
            TestKind::FirstLayer => &[Variable::ZOffset],
            TestKind::Temperature => &[Variable::Temperature],
            TestKind::Flow => &[Variable::FlowPercent],
            TestKind::PressureAdvance => &[Variable::PaK],
            TestKind::Retraction => &[Variable::RetractLength, Variable::RetractSpeed],
            TestKind::MaxFlow => &[Variable::VolumetricFlow],
            TestKind::Bridging => &[Variable::BridgeFlow, Variable::BridgeSpeed, Variable::BridgeFan],
        }
    }

    /// Whether [TestSetup::layers] applies: its height (or the support's, or each segment's)
    pub fn has_layers(&self) -> bool {
        !matches!(self, TestKind::FirstLayer)
    }

    /// What [TestSetup::speed] is, when it applies
    pub fn speed_label(&self) -> Option<String> {
        match self {
            TestKind::PressureAdvance => Some(crate::t!("Speed of the chevrons")),
            TestKind::Bridging => Some(crate::t!("Bridge speed")),
            _ => None,
        }
    }

    /// What [TestSetup::layers] counts
    pub fn layers_label(&self) -> String {
        match self {
            TestKind::Temperature => crate::t!("Layers per segment"),
            TestKind::Bridging => crate::t!("Layers of the supports"),
            TestKind::MaxFlow => crate::t!("Layers at the flow (over a base layer)"),
            _ => crate::t!("Layers"),
        }
    }

    /// Its default setup for the common settings (the material, the extruder)
    pub fn default_setup(&self, common: &Common) -> TestSetup {
        let variable = self.variables()[0];
        let (layers, speed) = match self {
            TestKind::FirstLayer => (1, common.first_layer_speed),
            TestKind::Temperature => (7, common.speed),
            TestKind::Flow => (4, common.speed),
            TestKind::PressureAdvance => (6, 80.0),
            TestKind::Retraction => (20, common.speed),
            TestKind::MaxFlow => (4, common.speed),
            TestKind::Bridging => (8, 25.0),
        };
        TestSetup { kind: *self, variable, series: variable.default_series(common), layers, speed, held: None }
    }
}

/// What a test varies from one result to the next
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Variable {
    /// mm from the nominal first layer
    ZOffset,
    /// °C of the hot-end
    Temperature,
    /// % of flow (`M221`)
    FlowPercent,
    /// Pressure advance factor (s, `M900 K`)
    PaK,
    /// mm of filament (`M207 S`)
    RetractLength,
    /// mm/s of filament (`M207 F`)
    RetractSpeed,
    /// mm³/s
    VolumetricFlow,
    /// % of the bridge flow
    BridgeFlow,
    /// mm/s of the bridge lines
    BridgeSpeed,
    /// % of the layer fan over the bridge
    BridgeFan,
}

impl Variable {
    pub fn id(&self) -> &'static str {
        match self {
            Variable::ZOffset => "z-offset",
            Variable::Temperature => "temperature",
            Variable::FlowPercent => "flow",
            Variable::PaK => "k",
            Variable::RetractLength => "length",
            Variable::RetractSpeed => "speed",
            Variable::VolumetricFlow => "volumetric-flow",
            Variable::BridgeFlow => "bridge-flow",
            Variable::BridgeSpeed => "bridge-speed",
            Variable::BridgeFan => "bridge-fan",
        }
    }

    pub fn label(&self) -> String {
        match self {
            Variable::ZOffset => crate::t!("Z offset"),
            Variable::Temperature => crate::t!("Hot-end temperature"),
            Variable::FlowPercent => crate::t!("Flow"),
            Variable::PaK => crate::t!("Pressure advance factor (K)"),
            Variable::RetractLength => crate::t!("Retraction length"),
            Variable::RetractSpeed => crate::t!("Retraction speed"),
            Variable::VolumetricFlow => crate::t!("Volumetric flow"),
            Variable::BridgeFlow => crate::t!("Bridge flow"),
            Variable::BridgeSpeed => crate::t!("Bridge speed"),
            Variable::BridgeFan => crate::t!("Bridge fan"),
        }
    }

    pub fn unit(&self) -> &'static str {
        match self {
            Variable::ZOffset | Variable::RetractLength => "mm",
            Variable::Temperature => "\u{b0}C",
            Variable::FlowPercent | Variable::BridgeFlow | Variable::BridgeFan => "%",
            Variable::PaK => "s",
            Variable::RetractSpeed | Variable::BridgeSpeed => "mm/s",
            Variable::VolumetricFlow => "mm\u{b3}/s",
        }
    }

    /// The valid values: the temperature up to what printhor accepts on the hot-end
    pub fn range(&self, limits: &Limits) -> (f64, f64) {
        match self {
            Variable::ZOffset => (-0.5, 0.5),
            Variable::Temperature => (150.0, limits.hot_end),
            Variable::FlowPercent => (50.0, 150.0),
            Variable::PaK => (0.0, 2.0),
            Variable::RetractLength => (0.0, 10.0),
            Variable::RetractSpeed => (5.0, 150.0),
            Variable::VolumetricFlow => (1.0, 60.0),
            Variable::BridgeFlow => (50.0, 150.0),
            Variable::BridgeSpeed => (5.0, 100.0),
            Variable::BridgeFan => (0.0, 100.0),
        }
    }

    /// The default series for the common settings
    pub fn default_series(&self, common: &Common) -> Series {
        let (start, step, count) = match self {
            Variable::ZOffset => (-0.1, 0.05, 5),
            Variable::Temperature => (common.material.temperature_tower_start(), -5.0, 5),
            Variable::FlowPercent => (90.0, 5.0, 5),
            Variable::PaK => match common.bowden {
                true => (0.0, 0.1, 11),
                false => (0.0, 0.01, 11),
            },
            Variable::RetractLength => match common.bowden {
                true => (2.0, 0.8, 6),
                false => (0.4, 0.4, 6),
            },
            Variable::RetractSpeed => (20.0, 10.0, 6),
            Variable::VolumetricFlow => (6.0, 2.0, 9),
            Variable::BridgeFlow => (70.0, 10.0, 5),
            Variable::BridgeSpeed => (10.0, 10.0, 5),
            Variable::BridgeFan => (20.0, 20.0, 5),
        };
        Series { start, step, count }
    }
}

/// The values of a test: `start`, `start + step`... (`count` of them)
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Series {
    pub start: f64,
    pub step: f64,
    pub count: usize,
}

impl Series {
    pub fn value(&self, i: usize) -> f64 {
        // No -0.0 nor 0.30000000000000004
        let v = self.start + self.step * i as f64;
        (v * 1e6).round() / 1e6 + 0.0
    }

    pub fn values(&self) -> Vec<f64> {
        (0..self.count).map(|i| self.value(i)).collect()
    }
}

/// The material, for its temperatures and fan
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Material {
    Pla,
    Petg,
    Abs,
}

impl Material {
    pub const ALL: [Material; 3] = [Material::Pla, Material::Petg, Material::Abs];

    pub fn label(&self) -> &'static str {
        match self {
            Material::Pla => "PLA",
            Material::Petg => "PETG",
            Material::Abs => "ABS",
        }
    }

    pub fn id(&self) -> &'static str {
        match self {
            Material::Pla => "pla",
            Material::Petg => "petg",
            Material::Abs => "abs",
        }
    }

    pub fn from_id(id: &str) -> Option<Material> {
        Material::ALL.into_iter().find(|m| m.id() == id)
    }

    /// Hot-end, bed (°C) and layer fan (%)
    fn settings(&self) -> (f64, f64, f64) {
        match self {
            Material::Pla => (210.0, 60.0, 100.0),
            Material::Petg => (240.0, 80.0, 40.0),
            Material::Abs => (250.0, 100.0, 0.0),
        }
    }

    /// The chamber (°C, 0: not heated), on a machine that has one
    fn chamber(&self) -> f64 {
        match self {
            Material::Pla | Material::Petg => 0.0,
            Material::Abs => 40.0,
        }
    }

    /// The hottest segment of the temperature tower (it goes down 5 °C per segment)
    fn temperature_tower_start(&self) -> f64 {
        match self {
            Material::Pla => 220.0,
            Material::Petg => 250.0,
            Material::Abs => 260.0,
        }
    }
}

/// A feature of the firmware the tests take into account or leave out ([Profile])
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Feature {
    PressureAdvance,
    Volumetric,
    FirmwareRetraction,
    InputShaping,
}

impl Feature {
    pub const ALL: [Feature; 4] = [Feature::PressureAdvance, Feature::Volumetric, Feature::FirmwareRetraction, Feature::InputShaping];

    /// The element id
    pub fn id(&self) -> &'static str {
        match self {
            Feature::PressureAdvance => "pressure-advance",
            Feature::Volumetric => "volumetric",
            Feature::FirmwareRetraction => "firmware-retraction",
            Feature::InputShaping => "input-shaping",
        }
    }

    /// The cargo feature of the firmware
    pub fn cargo(&self) -> &'static str {
        match self {
            Feature::PressureAdvance => "with-pressure-advance",
            Feature::Volumetric => "with-volumetric-extrusion",
            Feature::FirmwareRetraction => "with-firmware-retraction",
            Feature::InputShaping => "with-input-shaping",
        }
    }

    pub fn label(&self) -> String {
        match self {
            Feature::PressureAdvance => crate::t!("Pressure advance"),
            Feature::Volumetric => crate::t!("Volumetric extrusion"),
            Feature::FirmwareRetraction => crate::t!("Firmware retraction"),
            Feature::InputShaping => crate::t!("Input shaping"),
        }
    }

    /// What the tests do with it, on and off
    pub fn help(&self) -> String {
        match self {
            Feature::PressureAdvance => crate::t!("On: the board's factor (M900 K) applies. Off: K0 for the print, restored after it."),
            Feature::Volumetric => crate::t!("On: the E words are volumes (mm³), as a slicer's volumetric E, with the filament of the tests (M200 S1 D). Off: filament lengths (M200 S0). The board's mode is restored after the print."),
            Feature::FirmwareRetraction => crate::t!("On: the retractions are the firmware's (G10/G11, the board's M207). Off: E moves with the retraction of the test settings, as a slicer's."),
            Feature::InputShaping => crate::t!("On: the board's shapers (M593) apply. Off: no shaping for the print (M593 F0), restored after it."),
        }
    }

    /// The command its settings are reported with (`M503`): a firmware without the feature does
    /// not report it
    pub fn code(&self) -> &'static str {
        match self {
            Feature::PressureAdvance => "M900",
            Feature::Volumetric => "M200",
            Feature::FirmwareRetraction => "M207",
            Feature::InputShaping => "M593",
        }
    }
}

/// The test profile: which features of the firmware the tests take into account, and the layer
/// fan. On, a feature applies as the board has it; off, the test turns it off for the print and
/// restores it after it, or does without it (the retractions as E moves, the E words as filament
/// lengths). Only the features of the build count ([Machine::uses], [Machine::uses_fan])
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(default)]
pub struct Profile {
    pub pressure_advance: bool,
    pub volumetric: bool,
    pub firmware_retraction: bool,
    pub input_shaping: bool,
    /// The layer fan (`with-fan-layer`): on, the fan of the test settings from the second layer and
    /// at full speed over the bridges, as a slicer's; off, the tests print without it (`M107`)
    pub layer_fan: bool,
}

/// Everything the build has
impl Default for Profile {
    fn default() -> Self {
        Profile { pressure_advance: true, volumetric: true, firmware_retraction: true, input_shaping: true, layer_fan: true }
    }
}

impl Profile {
    /// Nothing: the plain extrusion of a slicer, without the firmware's help, nor the layer fan
    pub const NONE: Profile =
        Profile { pressure_advance: false, volumetric: false, firmware_retraction: false, input_shaping: false, layer_fan: false };

    pub fn get(&self, f: Feature) -> bool {
        match f {
            Feature::PressureAdvance => self.pressure_advance,
            Feature::Volumetric => self.volumetric,
            Feature::FirmwareRetraction => self.firmware_retraction,
            Feature::InputShaping => self.input_shaping,
        }
    }

    pub fn set(&mut self, f: Feature, on: bool) {
        match f {
            Feature::PressureAdvance => self.pressure_advance = on,
            Feature::Volumetric => self.volumetric = on,
            Feature::FirmwareRetraction => self.firmware_retraction = on,
            Feature::InputShaping => self.input_shaping = on,
        }
    }
}

/// How the print starts with the bed leveling (`with-mesh-leveling`)
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MeshStart {
    /// The bed as it is
    Off,
    /// The stored mesh (`M420 S1`): it fails without one
    Stored,
    /// A new mesh (`G29`)
    Probe,
}

/// The settings every test shares: the material, the extruder, the line and the speeds
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Common {
    pub material: Material,
    /// Nozzle diameter (mm)
    pub nozzle: f64,
    /// Filament diameter (mm)
    pub filament: f64,
    /// A Bowden extruder (the defaults of the pressure advance and the retraction)
    pub bowden: bool,
    /// Hot-end and bed temperatures (°C)
    pub hot_end: f64,
    pub bed: f64,
    /// Layer height and line width (mm)
    pub layer: f64,
    pub width: f64,
    /// Print, first layer and travel speeds (mm/s)
    pub speed: f64,
    pub first_layer_speed: f64,
    pub travel: f64,
    /// Layer fan (%) from the second layer
    pub fan: f64,
    /// The retraction without the firmware's (mm, mm/s)
    pub retract: f64,
    pub retract_speed: f64,
    pub mesh: MeshStart,
    /// The extruder that prints (`T<n>`), on a build with more than one
    #[serde(default)]
    pub extruder: usize,
    /// The chamber temperature (°C, 0: not heated), on a build with a chamber
    #[serde(default)]
    pub chamber: f64,
    /// The features of the firmware the tests take into account
    #[serde(default)]
    pub profile: Profile,
}

impl Default for Common {
    fn default() -> Self {
        Common::for_material(Material::Pla)
    }
}

impl Common {
    /// A 0.4 mm nozzle, 1.75 mm filament, direct drive, 0.2 mm layers
    pub fn for_material(material: Material) -> Common {
        let (hot_end, bed, fan) = material.settings();
        Common {
            material,
            nozzle: 0.4,
            filament: 1.75,
            bowden: false,
            hot_end,
            bed,
            layer: 0.2,
            width: 0.45,
            speed: 40.0,
            first_layer_speed: 20.0,
            travel: 120.0,
            fan,
            retract: 1.0,
            retract_speed: 35.0,
            mesh: MeshStart::Off,
            extruder: 0,
            chamber: material.chamber(),
            profile: Profile::default(),
        }
    }

    /// The temperatures and the fan of another material (the rest kept)
    pub fn set_material(&mut self, material: Material) {
        let (hot_end, bed, fan) = material.settings();
        self.material = material;
        self.hot_end = hot_end;
        self.bed = bed;
        self.fan = fan;
        self.chamber = material.chamber();
    }

    /// What does not make sense, if anything: the temperatures up to what printhor accepts
    pub fn check(&self, limits: &Limits) -> Result<(), String> {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        self.check_lines()?;
        if !ok(self.hot_end, 150.0, limits.hot_end) || !ok(self.bed, 0.0, limits.bed) {
            return Err(crate::t!(
                "The temperatures are out of range (hot-end 150-{hot_end} °C, bed up to {bed} °C): printhor refuses targets above the max temperature of each heater (Heaters and thermistors) less 15 °C.",
                hot_end = gcode_number(limits.hot_end),
                bed = gcode_number(limits.bed)
            ));
        }
        if !ok(self.chamber, 0.0, limits.chamber) {
            return Err(crate::t!(
                "The chamber temperature is out of range (up to {chamber} °C): printhor refuses targets above its max temperature (Heaters and thermistors) less 15 °C.",
                chamber = gcode_number(limits.chamber)
            ));
        }
        if !ok(self.speed, 5.0, 500.0) || !ok(self.first_layer_speed, 5.0, 200.0) || !ok(self.travel, 10.0, 1000.0) {
            return Err(crate::t!("A speed is out of range."));
        }
        if !ok(self.fan, 0.0, 100.0) || !ok(self.retract, 0.0, 10.0) || !ok(self.retract_speed, 5.0, 150.0) {
            return Err(crate::t!("The fan (0-100%) or the retraction (0-10 mm, 5-150 mm/s) is out of range."));
        }
        Ok(())
    }
}

impl Common {
    /// What does not make sense in the lines (the shape of what is printed), if anything
    pub(crate) fn check_lines(&self) -> Result<(), String> {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        if !ok(self.nozzle, 0.1, 2.0) || !ok(self.filament, 1.0, 3.5) {
            return Err(crate::t!("The nozzle (0.1-2 mm) or the filament (1-3.5 mm) is out of range."));
        }
        if !ok(self.layer, 0.04, self.nozzle * 0.8) || !ok(self.width, self.nozzle * 0.8, self.nozzle * 2.0) {
            return Err(crate::t!("The layer height (up to 80% of the nozzle) or the line width (80-200% of the nozzle) is out of range."));
        }
        Ok(())
    }
}

/// The settings of a test
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TestSetup {
    pub kind: TestKind,
    pub variable: Variable,
    pub series: Series,
    /// Its height in layers (see [TestKind::layers_label])
    pub layers: usize,
    /// See [TestKind::speed_label] (mm/s)
    pub speed: f64,
    /// The value held of the other variable of the retraction test: its speed (mm/s) while the
    /// length varies, its length (mm) while the speed varies. `None`: the machine's (the board's
    /// `M207`, or the retraction of the test settings)
    #[serde(default)]
    pub held: Option<f64>,
}

impl TestSetup {
    /// What does not make sense, if anything
    pub fn check(&self, limits: &Limits) -> Result<(), String> {
        if self.series.count < 2 || self.series.count > 15 {
            return Err(crate::t!("From 2 to 15 results."));
        }
        self.check_values(limits)
    }

    /// [Self::check] but the number of results
    fn check_values(&self, limits: &Limits) -> Result<(), String> {
        let (lo, hi) = self.variable.range(limits);
        if self.series.count < 1 {
            return Err(crate::t!("From 2 to 15 results."));
        }
        let out = self.series.values().iter().any(|v| !v.is_finite() || *v < lo - 1e-9 || *v > hi + 1e-9);
        // The temperature: up to what printhor accepts, from the max temperature of the build
        if out && self.variable == Variable::Temperature {
            return Err(crate::t!(
                "Every value must be between {lo} and {hi} °C: printhor refuses targets above the max temperature of the hot-end ({max} °C, Heaters and thermistors) less 15 °C.",
                lo = gcode_number(lo),
                hi = gcode_number(hi),
                max = gcode_number(limits.hot_end + crate::verify::TARGET_MARGIN)
            ));
        }
        if out {
            return Err(crate::t!(
                "Every value must be between {lo} and {hi} {unit}.",
                lo = gcode_number(lo),
                hi = gcode_number(hi),
                unit = self.variable.unit()
            ));
        }
        if self.kind.has_layers() && (self.layers < 1 || self.layers > 60) {
            return Err(crate::t!("From 1 to 60 layers."));
        }
        if self.kind.speed_label().is_some() && !(5.0..=500.0).contains(&self.speed) {
            return Err(crate::t!("A speed is out of range."));
        }
        let held = match self.variable {
            Variable::RetractLength => Some(Variable::RetractSpeed),
            Variable::RetractSpeed => Some(Variable::RetractLength),
            _ => None,
        };
        if let (Some(other), Some(v)) = (held, self.held) {
            let (lo, hi) = other.range(limits);
            if !v.is_finite() || v < lo - 1e-9 || v > hi + 1e-9 {
                return Err(crate::t!("The fan (0-100%) or the retraction (0-10 mm, 5-150 mm/s) is out of range."));
            }
        }
        Ok(())
    }
}

/// The machine of the configuration, as the tests need it
#[derive(Clone, Debug, PartialEq)]
pub struct Machine {
    /// The printable area the nozzle reaches (G-code coordinates): the bed within the travel, not
    /// the travel itself, which starts at the end-stops (often off the bed)
    pub min: [f64; 3],
    pub max: [f64; 3],
    /// The acceleration of X and Y (mm/s², the time estimate)
    pub accel: f64,
    pub hot_bed: bool,
    pub fan: bool,
    /// `with-chamber`: `M141`/`M191`
    pub chamber: bool,
    /// The extruders (`NUM_EXTRUDERS`): `T<n>` selects one when more than one
    pub extruders: usize,
    /// `with-volumetric-extrusion`: the E words are volumes unless `M200 S0`
    pub volumetric: bool,
    /// The highest flow limit `M200 L` takes (mm³/s, `VOLUMETRIC_EXTRUDER_LIMIT_MAX`)
    pub flow_limit_max: f64,
    /// The build has a default flow limit (`DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT`, at boot and `M502`)
    pub flow_limit_default: bool,
    /// `with-firmware-retraction`: `G10`/`G11`, `M207`
    pub firmware_retraction: bool,
    /// `with-pressure-advance`: `M900`
    pub pressure_advance: bool,
    /// `with-input-shaping`: `M593`
    pub input_shaping: bool,
    /// `with-mesh-leveling`: `G29`, `M420`
    pub mesh: bool,
    /// `with-probe`: the first layer test corrects `M851 Z`
    pub probe: bool,
    /// The highest temperatures the tests set: what printhor accepts
    pub limits: Limits,
}

impl Machine {
    pub fn of(r: &ResolvedSpec) -> Machine {
        let layout = r.geometry_layout();
        let accel = r.vector("DEFAULT_MAX_ACCEL_PS");
        let xy_accel = ["x", "y"].iter().filter_map(|a| accel.get(*a).copied()).fold(f64::INFINITY, f64::min);
        Machine {
            min: layout.reachable_min(),
            max: layout.reachable_max(),
            accel: if xy_accel.is_finite() && xy_accel > 0.0 { xy_accel } else { 1000.0 },
            hot_bed: r.has_feature("with-hot-bed"),
            fan: r.has_feature("with-fan-layer"),
            chamber: r.has_feature("with-chamber"),
            extruders: r.extruders(),
            volumetric: r.has_feature("with-volumetric-extrusion"),
            flow_limit_max: r.scalar("VOLUMETRIC_EXTRUDER_LIMIT_MAX").unwrap_or(FLOW_LIMIT_MAX),
            flow_limit_default: r.params().iter().any(|p| p.name == FLOW_LIMIT_DEFAULT),
            firmware_retraction: r.has_feature("with-firmware-retraction"),
            pressure_advance: r.has_feature("with-pressure-advance"),
            input_shaping: r.has_feature("with-input-shaping"),
            mesh: r.has_feature("with-mesh-leveling"),
            probe: r.has_feature("with-probe"),
            limits: Limits::of(r),
        }
    }

    /// Whether the build has a feature
    pub fn has(&self, f: Feature) -> bool {
        match f {
            Feature::PressureAdvance => self.pressure_advance,
            Feature::Volumetric => self.volumetric,
            Feature::FirmwareRetraction => self.firmware_retraction,
            Feature::InputShaping => self.input_shaping,
        }
    }

    /// Whether the tests use a feature: the build has it and the profile takes it
    pub fn uses(&self, f: Feature, profile: &Profile) -> bool {
        self.has(f) && profile.get(f)
    }

    /// Whether the tests use the layer fan: the build has it and the profile takes it
    pub fn uses_fan(&self, profile: &Profile) -> bool {
        self.fan && profile.layer_fan
    }


    /// Why the calibration (the row of results) of a test cannot be printed, if it cannot: the
    /// build lacks the feature it calibrates, or the profile leaves it out
    pub fn unavailable(&self, kind: TestKind, profile: &Profile) -> Option<String> {
        self.lacks(kind.needs(), profile)
    }

    /// Why the validation (a single result) of a test cannot be printed, if it cannot
    pub fn validation_unavailable(&self, kind: TestKind, profile: &Profile) -> Option<String> {
        match kind.validation_needs() {
            // The flow limit applies in both extrusion modes: whatever the profile says
            Some(Feature::Volumetric) => (!self.volumetric).then(|| lacks_message(Feature::Volumetric)),
            needs => self.lacks(needs, profile),
        }
    }

    fn lacks(&self, needs: Option<Feature>, profile: &Profile) -> Option<String> {
        let f = needs?;
        match (self.has(f), profile.get(f)) {
            (false, _) => Some(lacks_message(f)),
            (true, false) => Some(crate::t!("The test profile leaves {feature} out: take it in (Test profile) to print this test.", feature = f.label())),
            (true, true) => None,
        }
    }
}

fn lacks_message(f: Feature) -> String {
    crate::t!("This build lacks {feature}: add it in Tools & features, then build and flash again.", feature = f.cargo())
}

/// The input shaper of an axis (`M593 X F<Hz> D<damping> T<type>`): a frequency of 0 is off
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shaper {
    pub frequency: f64,
    pub damping: f64,
    /// `T`: 0 ZV, 1 EI, 2 MZV, 3 ZVD
    pub kind: u8,
}

impl Shaper {
    pub fn is_on(&self) -> bool {
        self.frequency > 0.0
    }

    pub fn kind_label(&self) -> &'static str {
        match self.kind {
            0 => "ZV",
            1 => "EI",
            2 => "MZV",
            _ => "ZVD",
        }
    }
}

/// The settings a test changes in the machine, as they are (restored at the end), and the ones its
/// outcome and its validation are computed from: the board's, the configuration's (the build
/// defaults), or both (the board's where it reports them)
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Restore {
    /// `M900 K`
    pub pa_k: Option<f64>,
    /// `M207 S F Z` (mm, mm/s, mm)
    pub retract: Option<[f64; 3]>,
    /// `M200 S`
    pub volumetric: Option<bool>,
    /// `M200 D` (mm)
    pub filament: Option<f64>,
    /// `M200 L` (mm³/s, 0: none)
    pub flow_limit: Option<f64>,
    /// `M593 X` and `M593 Y`
    pub shapers: Option<[Shaper; 2]>,
    /// `M221 S` (%)
    pub flow: Option<f64>,
    /// `M851 Z`
    pub probe_z: Option<f64>,
    /// `M206 Z`
    pub home_z: Option<f64>,
}

impl Restore {
    /// The build defaults
    pub fn of(r: &ResolvedSpec) -> Restore {
        let retract = [
            r.scalar("DEFAULT_RETRACT_LENGTH_MM").unwrap_or(3.0),
            r.scalar("DEFAULT_RETRACT_SPEED_PS").unwrap_or(45.0),
            r.scalar("DEFAULT_RETRACT_Z_HOP_MM").unwrap_or(0.0),
        ];
        let volumetric = r.has_feature("with-volumetric-extrusion");
        let shaper = |axis: &str| Shaper {
            frequency: r.scalar(&format!("DEFAULT_INPUT_SHAPING_FREQ_{axis}")).unwrap_or(40.01),
            damping: r.scalar(&format!("DEFAULT_INPUT_SHAPING_DAMPING_{axis}")).unwrap_or(0.15),
            kind: r.scalar("DEFAULT_INPUT_SHAPING_TYPE").filter(|t| (0.0..=3.0).contains(t)).map_or(3, |t| t.round() as u8),
        };
        Restore {
            pa_k: r.has_feature("with-pressure-advance").then(|| r.scalar("DEFAULT_PRESSURE_ADVANCE_K").unwrap_or(0.5)),
            retract: r.has_feature("with-firmware-retraction").then_some(retract),
            volumetric: volumetric.then_some(true),
            filament: volumetric.then(|| r.scalar("DEFAULT_FILAMENT_DIAMETER_MM").unwrap_or(1.75)),
            flow_limit: volumetric.then_some(0.0),
            shapers: r.has_feature("with-input-shaping").then(|| [shaper("X"), shaper("Y")]),
            flow: Some(100.0),
            probe_z: r.has_feature("with-probe").then(|| r.vector("DEFAULT_PROBE_OFFSET_FU").get("z").copied().unwrap_or(0.0)),
            home_z: Some(r.vector("DEFAULT_HOME_OFFSET_FU").get("z").copied().unwrap_or(0.0)),
        }
    }

    /// The board's own settings, from its report of `M503`: `None` where it reports nothing (its
    /// firmware lacks the feature)
    pub fn board(report: &Report) -> Restore {
        Restore::default().with_report(report)
    }

    /// With the values a report of `M503` has
    pub fn with_report(self, report: &Report) -> Restore {
        let word = |code: &str, w: char| report.get(code).and_then(|words| words.get(&w).copied()).filter(|v| v.is_finite());
        let retract = match (word("M207", 'S'), word("M207", 'F')) {
            (Some(s), Some(f)) => Some([s, f / 60.0, word("M207", 'Z').unwrap_or(0.0)]),
            _ => self.retract,
        };
        let shaper = |axis: &str| {
            let code = format!("M593 {axis}");
            Some(Shaper {
                frequency: word(&code, 'F')?,
                damping: word(&code, 'D').unwrap_or(0.0),
                kind: word(&code, 'T').filter(|t| (0.0..=3.0).contains(t)).map_or(0, |t| t.round() as u8),
            })
        };
        let shapers = match (shaper("X"), shaper("Y")) {
            (Some(x), Some(y)) => Some([x, y]),
            _ => self.shapers,
        };
        Restore {
            pa_k: word("M900", 'K').or(self.pa_k),
            retract,
            volumetric: word("M200", 'S').map(|s| s != 0.0).or(self.volumetric),
            filament: word("M200", 'D').or(self.filament),
            flow_limit: word("M200", 'L').or(self.flow_limit),
            shapers,
            flow: word("M221", 'S').or(self.flow),
            probe_z: word("M851", 'Z').or(self.probe_z),
            home_z: word("M206", 'Z').or(self.home_z),
        }
    }

    /// Whether the settings have a feature (a board reports it when its firmware has it)
    pub fn has(&self, f: Feature) -> bool {
        match f {
            Feature::PressureAdvance => self.pa_k.is_some(),
            Feature::Volumetric => self.volumetric.is_some(),
            Feature::FirmwareRetraction => self.retract.is_some(),
            Feature::InputShaping => self.shapers.is_some(),
        }
    }

    /// The settings of a feature, as the command that sets them (`M900 K0.05`), `None` without
    /// them
    pub fn describe(&self, f: Feature) -> Option<String> {
        let n = |v: f64| gcode_number(v);
        match f {
            Feature::PressureAdvance => self.pa_k.map(|k| format!("M900 K{}", n(k))),
            Feature::Volumetric => self.volumetric.map(|on| {
                let mut text = format!("M200 S{}", on as u8);
                if let Some(d) = self.filament {
                    text.push_str(&format!(" D{}", n(d)));
                }
                if let Some(l) = self.flow_limit {
                    text.push_str(&format!(" L{}", n(l)));
                }
                text
            }),
            Feature::FirmwareRetraction => self.retract.map(|[s, f, z]| format!("M207 S{} F{} Z{}", n(s), n(f * 60.0), n(z))),
            Feature::InputShaping => self.shapers.map(|shapers| {
                ["X", "Y"]
                    .into_iter()
                    .zip(shapers)
                    .map(|(axis, s)| format!("M593 {axis} F{} D{} T{} ({})", n(s.frequency), n(s.damping), s.kind, s.kind_label()))
                    .collect::<Vec<_>>()
                    .join(" · ")
            }),
        }
    }
}

/// A result: its value and where it is (from the front left one)
#[derive(Clone, Debug, PartialEq)]
pub struct TestResult {
    pub index: usize,
    pub value: f64,
    pub min: [f64; 2],
    pub max: [f64; 2],
    /// The heights of a segment of a tower (from the bottom), `None`: the whole result
    pub z: Option<[f64; 2]>,
}

/// An object a test makes, to draw it (the 3D schematic): what it prints and what the laser burns,
/// in G-code coordinates (mm). `result`: the result it belongs to (from the front left one), `None`
/// for the purge, the marks and the sheet under the cuts
#[derive(Clone, Debug, PartialEq)]
pub enum Part {
    /// A printed block: from, to (X, Y, Z)
    Block { min: [f64; 3], max: [f64; 3], result: Option<usize> },
    /// A printed wall along the points (X, Y), from Z to Z
    Wall { points: Vec<[f64; 2]>, z: [f64; 2], result: Option<usize> },
    /// A line the laser burns through the points (X, Y, Z: on the surface it burns)
    Cut { points: Vec<[f64; 3]>, result: Option<usize> },
    /// The sheet of material the laser burns on, laid on the bed: from, to (X, Y, Z)
    Sheet { min: [f64; 3], max: [f64; 3] },
}

impl Part {
    /// The result it belongs to
    pub fn result(&self) -> Option<usize> {
        match self {
            Part::Block { result, .. } | Part::Wall { result, .. } | Part::Cut { result, .. } => *result,
            Part::Sheet { .. } => None,
        }
    }
}

/// A printed block of a result, from the bed up to `top`
fn block(lo: [f64; 2], hi: [f64; 2], z: [f64; 2], result: Option<usize>) -> Part {
    Part::Block { min: [lo[0], lo[1], z[0]], max: [hi[0], hi[1], z[1]], result }
}

/// A generated calibration test
#[derive(Clone, Debug, PartialEq)]
pub struct Plan {
    pub gcode: String,
    /// The commands (lines that are not comments)
    pub commands: usize,
    /// The printing time (s, the heating apart), estimated
    pub print_s: f64,
    /// The heating before the print and between the segments (s), estimated
    pub heat_s: f64,
    /// Filament used (mm)
    pub filament_mm: f64,
    /// The height of the print (mm)
    pub height: f64,
    pub results: Vec<TestResult>,
    /// The purge, the intro line (its bounding box: from, to)
    pub prime: [[f64; 2]; 2],
    /// What turns the heaters and the fan off: what the machine has (`off_commands`)
    pub off: Vec<String>,
    /// What a cancel does after the quick stop, before turning everything off: the probe stowed,
    /// Z raised and the bed presented (`park_commands`)
    pub park: Vec<String>,
    /// What it makes, to draw it
    pub parts: Vec<Part>,
}

impl Plan {
    /// The lines to send: no comments, no blank lines
    pub fn commands(&self) -> Vec<String> {
        command_lines(&self.gcode)
    }

    /// What a cancelled print sends: the motion stopped (`M410`: the queued moves dropped, the
    /// ongoing one cut), the probe stowed, Z raised and the head at X min, Y max (the bed
    /// presented), the heaters and the fan off, and what the test changed restored. Each command
    /// on its own: one refused (a move without homing, a cancel during the `G28`) stops none of
    /// the next ones
    pub fn cancel_commands(&self) -> Vec<String> {
        let restore = self.gcode.split_once("; restore\n").map(|(_, rest)| command_lines(rest)).unwrap_or_default();
        std::iter::once("M410".to_string()).chain(self.park.iter().cloned()).chain(self.off.iter().cloned()).chain(restore).collect()
    }
}

/// The cancel of a print after the quick stop: the probe stowed (a probing cut short leaves it
/// deployed), Z raised 10 mm (relative: where the cancel caught it; less near the top of the
/// travel, above the highest point of the print) and the head at X min, Y max, as at the end: the
/// bed presented
pub(crate) fn park_commands(m: &Machine, c: &Common, top: f64) -> Vec<String> {
    let mut park = Vec::new();
    if m.probe {
        park.push("M402".to_string());
    }
    let lift = (m.max[2] - m.min[2] - top).clamp(0.0, 10.0);
    if lift > 0.0 {
        park.extend(["G91".to_string(), format!("G0 Z{} F600", gcode_number(lift)), "G90".to_string()]);
    }
    park.push(format!(
        "G0 X{} Y{} F{}",
        gcode_number(m.min[0] + MARGIN),
        gcode_number(m.max[1] - MARGIN),
        gcode_number(c.travel * 60.0)
    ));
    park
}

/// What turns the heaters and the fan of the test off, only what the build has (a command it
/// does not know would stop the stream): the hot-end that printed, the bed, the chamber when the
/// test heated it, the layer fan
pub(crate) fn off_commands(m: &Machine, c: &Common) -> Vec<String> {
    let mut off = vec![match m.extruders > 1 {
        true => format!("M104 T{} S0", c.extruder),
        false => "M104 S0".to_string(),
    }];
    if m.hot_bed {
        off.push("M140 S0".into());
    }
    if m.chamber && c.chamber > 0.0 {
        off.push("M141 S0".into());
    }
    if m.fan {
        off.push("M107".into());
    }
    off
}

/// The commands of a G-code text: no comments, no blank lines
pub fn command_lines(gcode: &str) -> Vec<String> {
    gcode
        .lines()
        .map(|l| l.split(';').next().unwrap_or_default().trim())
        .filter(|l| !l.is_empty())
        .map(str::to_string)
        .collect()
}

/// The file name of the G-code of a test
pub fn file_name(setup: &TestSetup) -> String {
    format!("printhor-test-{}-{}.gcode", setup.kind.id(), setup.variable.id())
}

/// The file name of the G-code of the validation of a test
pub fn validation_file_name(kind: TestKind) -> String {
    format!("printhor-validation-{}.gcode", kind.id())
}

/// The cross-section of a line (mm², Slic3r's: a rectangle with round sides)
fn line_area(width: f64, height: f64) -> f64 {
    if width > height { (width - height) * height + PI * height * height / 4.0 } else { PI * width * width / 4.0 }
}

/// Writes the G-code, keeping the position, the time and the filament, and what it makes
pub(crate) struct Writer<'a> {
    pub(crate) m: &'a Machine,
    pub(crate) c: &'a Common,
    pub(crate) gcode: String,
    pub(crate) commands: usize,
    pub(crate) pos: [f64; 3],
    pub(crate) feed: f64,
    retracted: bool,
    /// The retraction (mm of filament, mm/s): of the E moves without the firmware's, of the time
    /// estimate with it
    retraction: [f64; 2],
    /// The E word a recover gives back (the E moves)
    retracted_e: f64,
    pub(crate) time_s: f64,
    pub(crate) heat_s: f64,
    pub(crate) filament: f64,
    pub(crate) top: f64,
    /// What it makes, to draw it
    pub(crate) parts: Vec<Part>,
}

impl<'a> Writer<'a> {
    pub(crate) fn new(m: &'a Machine, c: &'a Common, retraction: [f64; 2]) -> Self {
        Writer {
            m,
            c,
            gcode: String::new(),
            commands: 0,
            pos: [m.min[0], m.min[1], 10.0],
            feed: 0.0,
            retracted: false,
            retraction,
            retracted_e: 0.0,
            time_s: 0.0,
            heat_s: 0.0,
            filament: 0.0,
            top: 0.0,
            parts: Vec::new(),
        }
    }

    /// Whether the print uses a feature ([Profile])
    pub(crate) fn uses(&self, f: Feature) -> bool {
        self.m.uses(f, &self.c.profile)
    }

    /// The E word of `filament` mm of filament: a volume (mm³) with the volumetric extrusion
    pub(crate) fn e_word(&self, filament: f64) -> f64 {
        match self.uses(Feature::Volumetric) {
            true => filament * PI * self.c.filament * self.c.filament / 4.0,
            false => filament,
        }
    }

    pub(crate) fn cmd(&mut self, text: impl AsRef<str>) {
        self.gcode.push_str(text.as_ref());
        self.gcode.push('\n');
        self.commands += 1;
    }

    pub(crate) fn comment(&mut self, text: impl AsRef<str>) {
        self.gcode.push_str("; ");
        self.gcode.push_str(text.as_ref());
        self.gcode.push('\n');
    }

    /// The time of a move of `d` mm at `v` mm/s, from and to a stop (a trapezoid)
    pub(crate) fn move_time(&self, d: f64, v: f64) -> f64 {
        let a = self.m.accel;
        if d * a >= v * v { d / v + v / a } else { 2.0 * (d / a).sqrt() }
    }

    pub(crate) fn f(&mut self, speed: f64) -> String {
        if (speed - self.feed).abs() < 1e-9 {
            return String::new();
        }
        self.feed = speed;
        format!(" F{}", gcode_number(speed * 60.0))
    }

    pub(crate) fn retract(&mut self) {
        if self.retracted {
            return;
        }
        let [r, v] = self.retraction;
        match self.uses(Feature::FirmwareRetraction) {
            true => self.cmd("G10"),
            false => {
                // As a slicer's: an E move (a volume with the volumetric extrusion), given back as
                // it was by the recover
                let e = (self.e_word(r) * 1e4).round() / 1e4;
                self.retracted_e = e;
                if e > 0.0 {
                    self.cmd(format!("G1 E-{} F{}", gcode_number(e), gcode_number(v * 60.0)));
                    self.feed = v;
                }
            }
        }
        self.time_s += r / v.max(1.0);
        self.retracted = true;
    }

    pub(crate) fn unretract(&mut self) {
        if !self.retracted {
            return;
        }
        let [r, v] = self.retraction;
        match self.uses(Feature::FirmwareRetraction) {
            true => self.cmd("G11"),
            false => {
                if self.retracted_e > 0.0 {
                    self.cmd(format!("G1 E{} F{}", gcode_number(self.retracted_e), gcode_number(v * 60.0)));
                    self.feed = v;
                }
                self.retracted_e = 0.0;
            }
        }
        self.time_s += r / v.max(1.0);
        self.retracted = false;
    }

    /// To Z (mm), at the travel speed of Z
    pub(crate) fn z(&mut self, z: f64) {
        let z = z.clamp(0.0, self.m.max[2] - self.m.min[2]);
        if (z - self.pos[2]).abs() < 1e-9 {
            return;
        }
        let speed = 10.0;
        let f = self.f(speed);
        self.cmd(format!("G0 Z{}{f}", gcode_number(z)));
        self.time_s += (z - self.pos[2]).abs() / speed;
        self.pos[2] = z;
    }

    /// A travel to X, Y: retracted when it is long
    pub(crate) fn travel(&mut self, x: f64, y: f64) {
        let d = (x - self.pos[0]).hypot(y - self.pos[1]);
        if d < 1e-6 {
            return;
        }
        if d > RETRACT_MIN_TRAVEL {
            self.retract();
        }
        let f = self.f(self.c.travel);
        self.cmd(format!("G0 X{} Y{}{f}", gcode_number(x), gcode_number(y)));
        self.time_s += self.move_time(d, self.c.travel);
        self.pos[0] = x;
        self.pos[1] = y;
    }

    /// An extruded line to X, Y: `width` × `height` mm, at `speed` mm/s, `flow` times the
    /// nominal filament
    pub(crate) fn line(&mut self, x: f64, y: f64, width: f64, height: f64, speed: f64, flow: f64) {
        let d = (x - self.pos[0]).hypot(y - self.pos[1]);
        if d < 1e-6 {
            return;
        }
        self.unretract();
        let filament_area = PI * self.c.filament * self.c.filament / 4.0;
        let filament = d * line_area(width, height) * flow / filament_area;
        let e = self.e_word(filament);
        let f = self.f(speed);
        self.cmd(format!("G1 X{} Y{} E{}{f}", gcode_number(x), gcode_number(y), gcode_number(e)));
        self.time_s += self.move_time(d, speed);
        self.filament += filament;
        self.pos[0] = x;
        self.pos[1] = y;
        self.top = self.top.max(self.pos[2]);
    }

    /// The layer fan (%), when the machine has it. Left out of the test profile, it is only turned
    /// off (`M107`)
    pub(crate) fn fan(&mut self, percent: f64) {
        if !self.m.fan || (percent > 0.0 && !self.m.uses_fan(&self.c.profile)) {
            return;
        }
        match percent > 0.0 {
            true => self.cmd(format!("M106 S{}", (percent.clamp(0.0, 100.0) * 2.55).round())),
            false => self.cmd("M107"),
        }
    }

    /// A closed rectangle, from its first corner
    pub(crate) fn rect(&mut self, lo: [f64; 2], hi: [f64; 2], width: f64, height: f64, speed: f64, flow: f64) {
        self.travel(lo[0], lo[1]);
        for [x, y] in [[hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]], [lo[0], lo[1]]] {
            self.line(x, y, width, height, speed, flow);
        }
    }

    /// Concentric rectangles (the outline of the area: the line centers half a width inside),
    /// inwards until the area is full
    pub(crate) fn concentric(&mut self, lo: [f64; 2], hi: [f64; 2], width: f64, height: f64, speed: f64, flow: f64) {
        let mut k = 0.5;
        loop {
            let (a, b) = ([lo[0] + k * width, lo[1] + k * width], [hi[0] - k * width, hi[1] - k * width]);
            if b[0] - a[0] < width * 0.5 || b[1] - a[1] < width * 0.5 {
                // The middle: a last line along the longer side
                if b[0] - a[0] > -width * 0.5 && b[1] - a[1] > -width * 0.5 {
                    let (cx, cy) = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0);
                    match b[0] - a[0] >= b[1] - a[1] {
                        true => {
                            self.travel(a[0].min(cx), cy);
                            self.line(b[0].max(cx), cy, width, height, speed, flow);
                        }
                        false => {
                            self.travel(cx, a[1].min(cy));
                            self.line(cx, b[1].max(cy), width, height, speed, flow);
                        }
                    }
                }
                break;
            }
            self.rect(a, b, width, height, speed, flow);
            k += 1.0;
        }
    }

    /// A solid area: its outline, then zig-zag lines (along X, or Y) inside it
    pub(crate) fn solid(&mut self, lo: [f64; 2], hi: [f64; 2], along_x: bool, width: f64, height: f64, speed: f64) {
        let flow = 1.0;
        self.rect([lo[0] + width / 2.0, lo[1] + width / 2.0], [hi[0] - width / 2.0, hi[1] - width / 2.0], width, height, speed, flow);
        let (a, b) = ([lo[0] + width * 1.5, lo[1] + width * 1.5], [hi[0] - width * 1.5, hi[1] - width * 1.5]);
        if b[0] < a[0] || b[1] < a[1] {
            return;
        }
        let (across, along) = if along_x { (1, 0) } else { (0, 1) };
        let n = ((b[across] - a[across]) / width).floor() as usize + 1;
        for i in 0..n {
            let t = a[across] + i as f64 * width;
            let (from, to) = if i % 2 == 0 { (a[along], b[along]) } else { (b[along], a[along]) };
            let mut p0 = [0.0; 2];
            let mut p1 = [0.0; 2];
            p0[across] = t;
            p1[across] = t;
            p0[along] = from;
            p1[along] = to;
            match i == 0 {
                true => self.travel(p0[0], p0[1]),
                false => self.line(p0[0], p0[1], width, height, speed, flow),
            }
            self.line(p1[0], p1[1], width, height, speed, flow);
        }
    }

    /// Up to the layer `i` (0: the first one) at Z `z`: the fan from the second one
    pub(crate) fn layer(&mut self, i: usize, z: f64) {
        self.comment(format!("layer {} Z{}", i + 1, gcode_number(z)));
        self.retract();
        self.z(z);
        if i == 1 {
            self.fan(self.c.fan);
        }
    }
}

/// Where the results go (their front left corners), centered on the printable area, in rows from the
/// front, left to right
pub(crate) fn grid(m: &Machine, n: usize, size: [f64; 2], gap: [f64; 2]) -> Result<Vec<[f64; 2]>, String> {
    let lo = [m.min[0] + MARGIN, m.min[1] + RESULTS_Y];
    let hi = [m.max[0] - MARGIN, m.max[1] - MARGIN];
    let (w, h) = (hi[0] - lo[0], hi[1] - lo[1]);
    let columns = (((w + gap[0]) / (size[0] + gap[0])).floor() as usize).min(n);
    if columns == 0 {
        return Err(crate::t!("The results do not fit on the bed: fewer, or smaller values."));
    }
    let rows = n.div_ceil(columns);
    let block = [columns as f64 * size[0] + (columns - 1) as f64 * gap[0], rows as f64 * size[1] + (rows - 1) as f64 * gap[1]];
    if block[1] > h + 1e-9 {
        return Err(crate::t!("The results do not fit on the bed: fewer, or smaller values."));
    }
    // Centered across, from the front along Y (close to the prime line)
    let x0 = lo[0] + (w - block[0]) / 2.0;
    let y0 = lo[1];
    Ok((0..n)
        .map(|i| {
            let (row, column) = (i / columns, i % columns);
            [x0 + column as f64 * (size[0] + gap[0]), y0 + row as f64 * (size[1] + gap[1])]
        })
        .collect())
}

/// Generates a calibration test for the machine: its row of results
pub fn plan(m: &Machine, c: &Common, setup: &TestSetup, restore: &Restore) -> Result<Plan, String> {
    setup.check(&m.limits)?;
    if let Some(why) = m.unavailable(setup.kind, &c.profile) {
        return Err(why);
    }
    generate(m, c, setup, restore, false, true)
}

/// What a calibration test makes, to draw it, even when it cannot be printed (the build lacks a
/// feature, a temperature out of range...): an error only when it cannot be laid out (settings
/// that make no sense, results that do not fit on the bed)
pub fn preview(m: &Machine, c: &Common, setup: &TestSetup, restore: &Restore) -> Result<Plan, String> {
    setup.check(&m.limits)?;
    generate(m, c, setup, restore, false, false)
}

/// Generates the validation of a test: a single result at the current value of what it
/// calibrates ([current])
pub fn validation_plan(m: &Machine, c: &Common, setup: &TestSetup, current: &Current, restore: &Restore) -> Result<Plan, String> {
    if let Some(why) = m.validation_unavailable(setup.kind, &c.profile) {
        return Err(why);
    }
    let setup = validation_setup(setup, current);
    setup.check_values(&m.limits)?;
    generate(m, c, &setup, restore, true, true)
}

/// What the validation of a test makes, to draw it, even when it cannot be printed (see [preview])
pub fn validation_preview(m: &Machine, c: &Common, setup: &TestSetup, current: &Current, restore: &Restore) -> Result<Plan, String> {
    let setup = validation_setup(setup, current);
    setup.check_values(&m.limits)?;
    generate(m, c, &setup, restore, true, false)
}

/// The setup of a validation: the test with a single result, the current value
pub fn validation_setup(setup: &TestSetup, current: &Current) -> TestSetup {
    TestSetup { series: Series { start: current.value, step: 0.0, count: 1 }, held: current.held, ..setup.clone() }
}

/// Generates a test (`checked`: to print it; else only to draw it, whatever the machine and the
/// temperatures say)
fn generate(m: &Machine, c: &Common, setup: &TestSetup, restore: &Restore, validation: bool, checked: bool) -> Result<Plan, String> {
    match checked {
        true => c.check(&m.limits)?,
        false => c.check_lines()?,
    }
    if checked && c.extruder >= m.extruders.max(1) {
        return Err(crate::t!("This build has no extruder T{n}.", n = c.extruder));
    }
    // The bridges at different fan speeds: all alike without the fan
    if checked && setup.variable == Variable::BridgeFan {
        match (m.fan, c.profile.layer_fan) {
            (false, _) => return Err(crate::t!("This build has no layer fan (with-fan-layer): vary the bridge flow or speed instead.")),
            (true, false) => return Err(crate::t!("The test profile leaves the layer fan out: take it in (Test profile) to vary the bridge fan.")),
            (true, true) => {}
        }
    }
    // The retraction of the E moves (the test settings), or the firmware's (the time estimate)
    let retracts = match m.uses(Feature::FirmwareRetraction, &c.profile) {
        true => restore.retract.map_or([c.retract, c.retract_speed], |[s, f, _]| [s, f]),
        false => [c.retract, c.retract_speed],
    };
    // Drawn only: a retraction of 0 mm/s would take forever in the time estimate
    let retracts = [retracts[0], retracts[1].max(1.0)];
    let mut w = Writer::new(m, c, retracts);
    let values = setup.series.values();
    let kind = setup.kind;
    let first_temp = match kind {
        TestKind::Temperature => values[0],
        _ => c.hot_end,
    };
    match validation {
        true => w.comment(format!("Printhor Studio validation: {} ({})", kind.label(), setup.variable.label())),
        false => w.comment(format!("Printhor Studio calibration test: {} ({})", kind.label(), setup.variable.label())),
    }
    let (mut taken, mut left): (Vec<String>, Vec<String>) = (Vec::new(), Vec::new());
    for f in Feature::ALL.into_iter().filter(|f| m.has(*f)) {
        match c.profile.get(f) {
            true => taken.push(f.label()),
            false => left.push(f.label()),
        }
    }
    if m.fan {
        match c.profile.layer_fan {
            true => taken.push(crate::t!("Layer fan")),
            false => left.push(crate::t!("Layer fan")),
        }
    }
    let labels = |labels: Vec<String>| match labels.is_empty() {
        true => "-".to_string(),
        false => labels.join(", "),
    };
    w.comment(format!("{}: {}; {}: {}", crate::t!("Taken into account"), labels(taken), crate::t!("Left out"), labels(left)));
    w.comment(format!(
        "{}: {} {}",
        setup.variable.label(),
        values.iter().map(|v| gcode_number(*v)).collect::<Vec<_>>().join(", "),
        setup.variable.unit()
    ));
    w.comment(format!(
        "{} {}/{} \u{b0}C, nozzle {} mm, layer {} mm, line {} mm",
        c.material.label(),
        gcode_number(first_temp),
        gcode_number(c.bed),
        gcode_number(c.nozzle),
        gcode_number(c.layer),
        gcode_number(c.width)
    ));
    let prime = start(&mut w, first_temp, kind == TestKind::MaxFlow);
    let results = match kind {
        TestKind::FirstLayer => first_layer(&mut w, &values)?,
        TestKind::Temperature => temperature(&mut w, setup, &values)?,
        TestKind::Flow => flow(&mut w, setup, &values)?,
        TestKind::PressureAdvance => pressure_advance(&mut w, setup, &values)?,
        TestKind::Retraction => retraction(&mut w, setup, &values, restore)?,
        TestKind::MaxFlow => max_flow(&mut w, setup, &values)?,
        TestKind::Bridging => bridging(&mut w, setup, &values)?,
    };
    let height = w.top;
    let off = off_commands(m, c);
    let park = park_commands(m, c, height);
    end(&mut w, Some(kind), restore, &off);
    // The bed and the chamber heat together
    let bed = if m.hot_bed { (c.bed - 25.0).max(0.0) / BED_RATE } else { 0.0 };
    let chamber = if m.chamber { (c.chamber - 25.0).max(0.0) / CHAMBER_RATE } else { 0.0 };
    let heat_s = w.heat_s + bed.max(chamber) + (first_temp - 150.0).max(0.0) / HOT_END_RATE;
    Ok(Plan { gcode: w.gcode, commands: w.commands, print_s: w.time_s, heat_s, filament_mm: w.filament, height, results, prime, off, park, parts: w.parts })
}

/// Heats, homes (and levels), and purges the nozzle along the front edge (PrusaSlicer's intro line)
pub(crate) fn start(w: &mut Writer, hot_end: f64, max_flow: bool) -> [[f64; 2]; 2] {
    let (m, c) = (w.m, w.c);
    let heat_bed = m.hot_bed && c.bed > 0.0;
    let heat_chamber = m.chamber && c.chamber > 0.0;
    if heat_bed {
        w.cmd(format!("M140 S{}", gcode_number(c.bed)));
    }
    if heat_chamber {
        w.cmd(format!("M141 S{}", gcode_number(c.chamber)));
    }
    // The extruder that prints: the hot-end the temperatures go to
    if m.extruders > 1 {
        w.cmd(format!("T{}", c.extruder));
    }
    // Warm, below oozing, while homing and probing
    w.cmd(format!("M104 S{}", gcode_number(hot_end.min(150.0))));
    w.cmd("G90");
    w.cmd("M83");
    if m.volumetric {
        match w.uses(Feature::Volumetric) {
            // The E words are volumes: the filament of the tests turns them into lengths
            true => w.cmd(format!("M200 S1 D{}", gcode_number(c.filament))),
            // The E words are filament lengths
            false => w.cmd("M200 S0"),
        }
        if max_flow {
            // No flow limit: the test finds it
            w.cmd("M200 L0");
        }
    }
    // What the profile leaves out, off for the print
    if m.pressure_advance && !w.uses(Feature::PressureAdvance) {
        w.cmd("M900 K0");
    }
    if m.input_shaping && !w.uses(Feature::InputShaping) {
        w.cmd("M593 F0");
    }
    w.cmd("M221 S100");
    w.cmd("G28");
    if heat_bed {
        w.cmd(format!("M190 S{}", gcode_number(c.bed)));
    }
    if heat_chamber {
        w.cmd(format!("M191 S{}", gcode_number(c.chamber)));
    }
    if m.mesh {
        match c.mesh {
            MeshStart::Probe => w.cmd("G29"),
            MeshStart::Stored => w.cmd("M420 S1"),
            MeshStart::Off => {}
        }
    }
    w.cmd(format!("M109 S{}", gcode_number(hot_end)));
    w.fan(0.0);
    // A retraction left by the last print given back
    if m.firmware_retraction {
        w.cmd("G11");
    }
    w.pos = [m.min[0], m.min[1], 10.0];
    w.feed = 0.0;
    // The purge, as PrusaSlicer's intro line: two strokes along the front edge, the same amount of
    // plastic whatever the filament, thick lines (the second one thicker) that bring the flow to a
    // steady pressure. Shorter on a narrow bed (the same amount: thicker, up to a limit)
    w.comment("purge (intro line)");
    let scale = ((m.max[0] - m.min[0] - 2.0 * MARGIN) / (PRIME_STROKES[0] + PRIME_STROKES[1])).min(1.0);
    let (x0, y) = (m.min[0] + MARGIN, m.min[1] + PRIME_Y);
    let mut x = x0;
    let mut widest: f64 = 0.0;
    w.z(2.0);
    w.travel(x0, y);
    w.z(PRIME_HEIGHT);
    for (stroke, filament) in PRIME_STROKES.into_iter().zip(PRIME_FILAMENT) {
        let length = stroke * scale;
        let volume = filament * PI * 1.75 * 1.75 / 4.0;
        let width = line_width(volume / length, PRIME_HEIGHT).min(c.nozzle * 10.0);
        widest = widest.max(width);
        x += length;
        w.line(x, y, width, PRIME_HEIGHT, PRIME_SPEED, 1.0);
    }
    w.top = 0.0;
    let prime = [[x0, y - widest / 2.0], [x, y + widest / 2.0]];
    w.parts.push(block(prime[0], prime[1], [0.0, PRIME_HEIGHT], None));
    prime
}

/// The width of a line of `height` whose cross-section is `area` (the inverse of [line_area])
fn line_width(area: f64, height: f64) -> f64 {
    let round = PI * height * height / 4.0;
    match area > round {
        true => (area - round) / height + height,
        false => (4.0 * area / PI).sqrt(),
    }
}

/// Lifts, presents the bed, turns everything off (`off`) and restores what the test (`kind`: one
/// of the calibration tests, `None` for another print) changed
pub(crate) fn end(w: &mut Writer, kind: Option<TestKind>, restore: &Restore, off: &[String]) {
    let (m, c) = (w.m, w.c);
    w.comment("end");
    w.retract();
    w.z((w.top + 10.0).min(m.max[2] - m.min[2]));
    let f = w.f(c.travel);
    w.cmd(format!("G0 X{} Y{}{f}", gcode_number(m.min[0] + MARGIN), gcode_number(m.max[1] - MARGIN)));
    for command in off {
        w.cmd(command);
    }
    w.cmd("M84");
    w.comment("restore");
    if m.pressure_advance
        && (kind == Some(TestKind::PressureAdvance) || !w.uses(Feature::PressureAdvance))
        && let Some(k) = restore.pa_k
    {
        w.cmd(format!("M900 K{}", gcode_number(k)));
    }
    if m.input_shaping
        && !w.uses(Feature::InputShaping)
        && let Some(shapers) = restore.shapers
    {
        for (axis, s) in ["X", "Y"].into_iter().zip(shapers) {
            w.cmd(format!("M593 {axis} F{} D{} T{}", gcode_number(s.frequency), gcode_number(s.damping), s.kind));
        }
    }
    if kind == Some(TestKind::Retraction)
        && w.uses(Feature::FirmwareRetraction)
        && let Some([s, f, z]) = restore.retract
    {
        w.cmd(format!("M207 S{} F{} Z{}", gcode_number(s), gcode_number(f * 60.0), gcode_number(z)));
    }
    w.cmd(format!("M221 S{}", gcode_number(restore.flow.unwrap_or(100.0).round())));
    if m.volumetric {
        let mut command = format!("M200 S{}", restore.volumetric.unwrap_or(true) as u8);
        if w.uses(Feature::Volumetric)
            && let Some(d) = restore.filament.filter(|d| *d > 0.0)
        {
            command.push_str(&format!(" D{}", gcode_number(d)));
        }
        if kind == Some(TestKind::MaxFlow) {
            command.push_str(&format!(" L{}", gcode_number(restore.flow_limit.unwrap_or(0.0))));
        }
        w.cmd(command);
    }
}

/// The tab that marks the first result: a small square in front of it, on the first layer
pub(crate) fn tab(w: &mut Writer, result: [f64; 2]) {
    let c = w.c;
    let lo = [result[0], result[1] - TAB - 2.0];
    let hi = [lo[0] + TAB, lo[1] + TAB];
    w.concentric(lo, hi, c.width, c.layer, c.first_layer_speed, 1.0);
    w.parts.push(block(lo, hi, [0.0, c.layer], None));
}

pub(crate) fn results(values: &[f64], corners: &[[f64; 2]], size: [f64; 2]) -> Vec<TestResult> {
    values
        .iter()
        .zip(corners)
        .enumerate()
        .map(|(index, (value, lo))| TestResult { index, value: *value, min: *lo, max: [lo[0] + size[0], lo[1] + size[1]], z: None })
        .collect()
}

fn first_layer(w: &mut Writer, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let size = [20.0, 20.0];
    let corners = grid(w.m, values.len(), size, [6.0, 6.0])?;
    w.layer(0, c.layer);
    tab(w, corners[0]);
    for (i, (lo, dz)) in corners.iter().zip(values).enumerate() {
        let z = (c.layer + dz).max(0.05);
        w.comment(format!("result {}: Z offset {}", i + 1, gcode_number(*dz)));
        w.retract();
        w.z(c.layer.max(z) + 0.4);
        w.travel(lo[0] + c.width / 2.0, lo[1] + c.width / 2.0);
        w.z(z);
        let hi = [lo[0] + size[0], lo[1] + size[1]];
        w.concentric(*lo, hi, c.width, z, c.first_layer_speed, 1.0);
        w.parts.push(block(*lo, hi, [0.0, z], Some(i)));
    }
    Ok(results(values, &corners, size))
}

fn temperature(w: &mut Writer, setup: &TestSetup, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let size = [30.0, 12.0];
    let corners = grid(w.m, 1, size, [0.0, 0.0])?;
    let lo = corners[0];
    let hi = [lo[0] + size[0], lo[1] + size[1]];
    let segment = setup.layers;
    let mut layer = 0;
    let mut previous = values[0];
    for (s, t) in values.iter().enumerate() {
        if s > 0 {
            w.comment(format!("segment {}: {} \u{b0}C", s + 1, gcode_number(*t)));
            // Waits beside the tower, not over it
            w.retract();
            w.travel(hi[0] + 5.0, lo[1]);
            w.cmd(format!("M109 R{}", gcode_number(*t)));
            w.heat_s += (t - previous).abs() / SEGMENT_RATE;
            previous = *t;
        } else {
            w.comment(format!("segment 1: {} \u{b0}C", gcode_number(*t)));
        }
        for k in 0..segment {
            let z = c.layer * (layer + 1) as f64;
            w.layer(layer, z);
            if layer == 0 {
                tab(w, lo);
            }
            let speed = if layer == 0 { c.first_layer_speed } else { c.speed };
            match layer == 0 {
                // The floor
                true => w.solid(lo, hi, true, c.width, c.layer, speed),
                false if k + 1 < segment => {
                    // Two walls
                    for p in 0..2 {
                        let inset = c.width * (0.5 + p as f64);
                        w.rect([lo[0] + inset, lo[1] + inset], [hi[0] - inset, hi[1] - inset], c.width, c.layer, speed, 1.0);
                    }
                }
                // The lid: bridged across the box, between its walls
                false => {
                    let inset = c.width * 0.5;
                    w.rect([lo[0] + inset, lo[1] + inset], [hi[0] - inset, hi[1] - inset], c.width, c.layer, speed, 1.0);
                    w.solid(lo, hi, false, c.width, c.layer, speed.min(25.0));
                }
            }
            layer += 1;
        }
    }
    // A result per segment, from the bottom
    let height = c.layer * segment as f64;
    for i in 0..values.len() {
        w.parts.push(block(lo, hi, [height * i as f64, height * (i + 1) as f64], Some(i)));
    }
    Ok(values
        .iter()
        .enumerate()
        .map(|(index, value)| TestResult { index, value: *value, min: lo, max: hi, z: Some([height * index as f64, height * (index + 1) as f64]) })
        .collect())
}

fn flow(w: &mut Writer, setup: &TestSetup, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let size = [15.0, 15.0];
    let corners = grid(w.m, values.len(), size, [5.0, 5.0])?;
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(w, corners[0]);
        }
        let speed = if layer == 0 { c.first_layer_speed } else { c.speed };
        for (i, (lo, percent)) in corners.iter().zip(values).enumerate() {
            w.comment(format!("result {}: flow {}%", i + 1, gcode_number(*percent)));
            // Applied from the moves planned after it (printhor), whatever is queued
            w.cmd(format!("M221 S{}", gcode_number(percent.round())));
            w.solid(*lo, [lo[0] + size[0], lo[1] + size[1]], layer % 2 == 0, c.width, c.layer, speed);
        }
    }
    let top = c.layer * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        w.parts.push(block(*lo, [lo[0] + size[0], lo[1] + size[1]], [0.0, top], Some(i)));
    }
    Ok(results(values, &corners, size))
}

/// The stop at the tip of each chevron of the pressure advance test
pub const PA_TIP_STOP: &str = "G4 P0";

fn pressure_advance(w: &mut Writer, setup: &TestSetup, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    // A V of legs `a` mm (a right angle), three nested lines
    let a = 15.0;
    let lines = 3;
    let size = [a + (lines as f64 + 0.5) * c.width, 2.0 * a];
    let corners = grid(w.m, values.len(), size, [3.0, 4.0])?;
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(w, corners[0]);
        }
        let speed = if layer == 0 { c.first_layer_speed } else { setup.speed };
        for (i, (lo, k)) in corners.iter().zip(values).enumerate() {
            w.comment(format!("result {}: K {}", i + 1, gcode_number(*k)));
            // Synchronized with the motion: the lines planned after it take it
            w.cmd(format!("M900 K{}", gcode_number(*k)));
            for n in 0..lines {
                let x = lo[0] + c.width * (0.5 + n as f64);
                w.travel(x, lo[1]);
                w.line(x + a, lo[1] + a, c.width, c.layer, speed, 1.0);
                // A stop at the tip, where the speed changes: a dwell is a chain boundary (the
                // moves around it are not chained), of no time (no ooze). The head decelerates to
                // a stop and accelerates from it: the whole change of pressure, where the factor
                // shows (a corner slows it only to its junction speed)
                w.cmd(PA_TIP_STOP);
                w.line(x, lo[1] + 2.0 * a, c.width, c.layer, speed, 1.0);
            }
        }
    }
    let top = c.layer * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        let x = lo[0] + c.width * (0.5 + (lines / 2) as f64);
        w.parts.push(Part::Wall { points: vec![[x, lo[1]], [x + a, lo[1] + a], [x, lo[1] + 2.0 * a]], z: [0.0, top], result: Some(i) });
    }
    Ok(results(values, &corners, size))
}

fn retraction(w: &mut Writer, setup: &TestSetup, values: &[f64], restore: &Restore) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let pillar = 4.0;
    let span = 20.0;
    let size = [2.0 * pillar + span, pillar];
    let corners = grid(w.m, values.len(), size, [8.0, 8.0])?;
    let firmware = w.uses(Feature::FirmwareRetraction);
    // The one of the result held: the firmware's (the board's M207) or the test settings'
    let [length, speed] = match firmware {
        true => restore.retract.map_or([c.retract, c.retract_speed], |[s, f, _]| [s, f]),
        false => [c.retract, c.retract_speed],
    };
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(w, corners[0]);
        }
        let print = if layer == 0 { c.first_layer_speed } else { c.speed };
        for (i, (lo, v)) in corners.iter().zip(values).enumerate() {
            let (s, f) = match setup.variable {
                Variable::RetractSpeed => (setup.held.unwrap_or(length), *v),
                _ => (*v, setup.held.unwrap_or(speed)),
            };
            w.comment(format!("result {}: {} {}", i + 1, setup.variable.label(), gcode_number(*v)));
            // The retraction of the travel between its pillars (the strings to look at): the
            // firmware's, whose recover gives back what its retraction took, whatever M207 says by
            // then; or the E moves, as a slicer's
            if firmware {
                w.cmd(format!("M207 S{} F{}", gcode_number(s), gcode_number(f * 60.0)));
            }
            w.retraction = [s, f];
            for x in [lo[0], lo[0] + pillar + span] {
                // Two walls: a pillar
                for p in 0..2 {
                    let inset = c.width * (0.5 + p as f64);
                    w.rect([x + inset, lo[1] + inset], [x + pillar - inset, lo[1] + pillar - inset], c.width, c.layer, print, 1.0);
                }
            }
        }
    }
    let top = c.layer * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        for x in [lo[0], lo[0] + pillar + span] {
            w.parts.push(block([x, lo[1]], [x + pillar, lo[1] + pillar], [0.0, top], Some(i)));
        }
    }
    Ok(results(values, &corners, size))
}

fn max_flow(w: &mut Writer, setup: &TestSetup, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let width = c.nozzle * 1.5;
    let height = (c.nozzle * 0.75).min(0.3).max(c.layer);
    let lines = 3;
    let size = [50.0, width * lines as f64];
    let corners = grid(w.m, values.len(), size, [6.0, 5.0])?;
    // A base layer, then the layers at the flow
    for layer in 0..=setup.layers {
        let z = if layer == 0 { c.layer } else { c.layer + height * layer as f64 };
        w.layer(layer, z);
        if layer == 0 {
            tab(w, corners[0]);
        }
        for (i, (lo, q)) in corners.iter().zip(values).enumerate() {
            let (h, speed) = match layer {
                0 => (c.layer, c.first_layer_speed),
                _ => (height, q / line_area(width, height)),
            };
            if layer > 0 {
                w.comment(format!("result {}: {} mm3/s, {} mm/s", i + 1, gcode_number(*q), gcode_number(speed)));
            }
            w.travel(lo[0], lo[1] + width / 2.0);
            for n in 0..lines {
                let y = lo[1] + width * (0.5 + n as f64);
                if n > 0 {
                    w.line(w.pos[0], y, width, h, speed, 1.0);
                }
                let x = if n % 2 == 0 { lo[0] + size[0] } else { lo[0] };
                w.line(x, y, width, h, speed, 1.0);
            }
        }
    }
    let top = c.layer + height * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        w.parts.push(block(*lo, [lo[0] + size[0], lo[1] + size[1]], [0.0, top], Some(i)));
    }
    Ok(results(values, &corners, size))
}

fn bridging(w: &mut Writer, setup: &TestSetup, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let support = [4.0, 6.0];
    let span = 25.0;
    let size = [2.0 * support[0] + span, support[1]];
    let corners = grid(w.m, values.len(), size, [6.0, 8.0])?;
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(w, corners[0]);
        }
        let speed = if layer == 0 { c.first_layer_speed } else { c.speed };
        for lo in &corners {
            for x in [lo[0], lo[0] + support[0] + span] {
                w.solid([x, lo[1]], [x + support[0], lo[1] + support[1]], layer % 2 == 0, c.width, c.layer, speed);
            }
        }
    }
    // The bridges: lines along X from one support to the other
    let z = c.layer * (setup.layers + 1) as f64;
    w.layer(setup.layers, z);
    for (i, (lo, v)) in corners.iter().zip(values).enumerate() {
        let (flow, speed, fan) = match setup.variable {
            Variable::BridgeSpeed => (1.0, *v, 100.0),
            Variable::BridgeFan => (1.0, setup.speed, *v),
            _ => (v / 100.0, setup.speed, 100.0),
        };
        w.comment(format!("result {}: {} {}", i + 1, setup.variable.label(), gcode_number(*v)));
        w.fan(fan);
        let (x0, x1) = (lo[0] + 1.0, lo[0] + size[0] - 1.0);
        let n = ((support[1] - c.width) / c.width).floor() as usize + 1;
        for k in 0..n {
            let y = lo[1] + c.width * (0.5 + k as f64);
            let (from, to) = if k % 2 == 0 { (x0, x1) } else { (x1, x0) };
            match k == 0 {
                true => w.travel(from, y),
                false => w.line(from, y, c.width, c.layer, speed, flow),
            }
            w.line(to, y, c.width, c.layer, speed, flow);
        }
    }
    w.fan(c.fan);
    let top = c.layer * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        for x in [lo[0], lo[0] + support[0] + span] {
            w.parts.push(block([x, lo[1]], [x + support[0], lo[1] + support[1]], [0.0, top], Some(i)));
        }
        w.parts.push(block([lo[0] + 1.0, lo[1]], [lo[0] + size[0] - 1.0, lo[1] + support[1]], [top, z], Some(i)));
    }
    Ok(results(values, &corners, size))
}

/// Where a validation takes the value it prints from, when it is a setting of the firmware
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Source {
    /// The board's settings (`M503`)
    Board,
    /// The configuration: the build defaults, the firmware of the next build
    Configuration,
}

impl Source {
    pub fn id(&self) -> &'static str {
        match self {
            Source::Board => "board",
            Source::Configuration => "configuration",
        }
    }

    pub fn from_id(id: &str) -> Option<Source> {
        [Source::Board, Source::Configuration].into_iter().find(|s| s.id() == id)
    }

    pub fn label(&self) -> String {
        match self {
            Source::Board => crate::t!("The board's (M503)"),
            Source::Configuration => crate::t!("The configuration's"),
        }
    }
}

/// The value a validation prints, and where it comes from
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Current {
    pub value: f64,
    /// The other variable of the retraction ([TestSetup::held])
    pub held: Option<f64>,
    /// `None`: the test settings (not a setting of the firmware)
    pub source: Option<Source>,
}

/// Where the value of the validation of a test can come from: the board, the configuration, both
/// (the first one by default), or neither (the test settings: the temperature of the material, the
/// retraction without the firmware's, the bridges)
pub fn sources(m: &Machine, c: &Common, setup: &TestSetup) -> &'static [Source] {
    const BOTH: &[Source] = &[Source::Board, Source::Configuration];
    match setup.variable {
        Variable::ZOffset | Variable::FlowPercent | Variable::PaK => BOTH,
        Variable::RetractLength | Variable::RetractSpeed if m.uses(Feature::FirmwareRetraction, &c.profile) => BOTH,
        // Not in the configuration: set on the board (`M200 L`, applied from the test's outcome)
        Variable::VolumetricFlow => &[Source::Board],
        _ => &[],
    }
}

/// The current value of what a test calibrates, the one its validation prints: from `source` when
/// it is a setting of the firmware ([sources]), the board's (`board`: [Restore::board], `None` when
/// not read) or the configuration's (`config`: [Restore::of]); else from the test settings. An
/// error when there is nothing to see in a single result (a factor or a length of 0) or the
/// setting is not known
pub fn current(m: &Machine, c: &Common, setup: &TestSetup, source: Source, config: &Restore, board: Option<&Restore>) -> Result<Current, String> {
    let sources = sources(m, c, setup);
    let source = match sources.contains(&source) {
        true => Some(source),
        false => sources.first().copied(),
    };
    let read_first = || crate::t!("Read the board's settings first (Test profile), or take the configuration's.");
    let board_or_read = || board.ok_or_else(read_first);
    // The settings of the source, `None`: the test settings
    let settings = || -> Result<Option<&Restore>, String> {
        match source {
            Some(Source::Board) => board_or_read().map(Some),
            Some(Source::Configuration) => Ok(Some(config)),
            None => Ok(None),
        }
    };
    let unknown = || crate::t!("The board does not report this setting: its firmware lacks the feature. Build and flash this configuration.");
    let (value, held) = match setup.variable {
        // The patch prints at the Z offset of the source over the board's: 0 for the board's own
        Variable::ZOffset => match source {
            Some(Source::Configuration) => {
                let board = board_or_read()?;
                let value = match m.probe {
                    // `outcome`: the probe offset becomes the board's plus the value
                    true => config.probe_z.ok_or_else(unknown)? - board.probe_z.ok_or_else(unknown)?,
                    // `outcome`: the home offset becomes the board's minus the value
                    false => board.home_z.ok_or_else(unknown)? - config.home_z.ok_or_else(unknown)?,
                };
                ((value * 1e4).round() / 1e4 + 0.0, None)
            }
            _ => (0.0, None),
        },
        Variable::Temperature => (c.hot_end, None),
        Variable::FlowPercent => (settings()?.and_then(|s| s.flow).unwrap_or(100.0), None),
        Variable::PaK => (settings()?.and_then(|s| s.pa_k).ok_or_else(unknown)?, None),
        Variable::RetractLength | Variable::RetractSpeed => {
            let [s, f] = match settings()? {
                Some(r) => r.retract.map(|[s, f, _]| [s, f]).ok_or_else(unknown)?,
                None => [c.retract, c.retract_speed],
            };
            match setup.variable {
                Variable::RetractSpeed => (f, Some(s)),
                _ => (s, Some(f)),
            }
        }
        Variable::VolumetricFlow => (settings()?.and_then(|s| s.flow_limit).ok_or_else(unknown)?, None),
        Variable::BridgeFlow | Variable::BridgeFan => (100.0, None),
        Variable::BridgeSpeed => (setup.speed, None),
    };
    // Something to see in a single result
    let length = match setup.variable {
        Variable::RetractLength => Some(value),
        Variable::RetractSpeed => held,
        _ => None,
    };
    match setup.variable {
        Variable::PaK if value <= 0.0 => Err(crate::t!("Pressure advance is off (K0): a single result would show nothing. Calibrate it (Print the calibration), or take the other source.")),
        Variable::VolumetricFlow if value <= 0.0 => Err(crate::t!("The board has no flow limit (M200 L0): calibrate the maximum flow, apply the best result, then validate it.")),
        _ if length.is_some_and(|l| l <= 0.0) => Err(crate::t!("No retraction (0 mm): a single result would show nothing. Set a retraction length first.")),
        _ => Ok(Current { value, held, source }),
    }
}

/// The machine and the test settings of a print on the board, from its settings (`board`:
/// [Restore::board]): the features of the configuration the firmware of the board lacks are not
/// used (no command of theirs is sent: the board would refuse it, and the print would stop there);
/// the ones only the board has are left out, as the configuration lacks them: turned off for the
/// print and restored after it (its volumetric E words would be read as filament lengths)
pub fn on_board(m: &Machine, c: &Common, board: &Restore) -> (Machine, Common) {
    let (mut m, mut c) = (m.clone(), c.clone());
    for f in Feature::ALL {
        let (configured, on_board) = (m.has(f), board.has(f));
        if !configured && on_board {
            c.profile.set(f, false);
        }
        match f {
            Feature::PressureAdvance => m.pressure_advance = on_board,
            Feature::Volumetric => m.volumetric = on_board,
            Feature::FirmwareRetraction => m.firmware_retraction = on_board,
            Feature::InputShaping => m.input_shaping = on_board,
        }
    }
    (m, c)
}

/// What the board's firmware says about a print of a test (see [check_board])
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BoardCheck {
    /// Why it is not printed: the firmware lacks a feature the test needs or the profile takes
    pub errors: Vec<String>,
    /// What does not print as the profile says (a feature off on the board), or differs from the
    /// configuration
    pub warnings: Vec<String>,
}

/// Checks the firmware of the board for a print of a test (its calibration, or its validation),
/// from its settings (`board`: [Restore::board]): it must have the features the test needs and
/// the profile takes, as the configuration (`m`) has them. What the profile takes but the board has
/// off (a factor of 0...), or the board has but the configuration lacks, is a warning
pub fn check_board(m: &Machine, c: &Common, kind: TestKind, validation: bool, board: &Restore) -> BoardCheck {
    let mut check = BoardCheck::default();
    let needs = match validation {
        true => kind.validation_needs(),
        false => kind.needs(),
    };
    for f in Feature::ALL {
        let taken = m.uses(f, &c.profile) || needs == Some(f);
        match (m.has(f), board.has(f)) {
            (true, false) if taken => check.errors.push(crate::t!(
                "The firmware of the board lacks {feature} (its M503 does not report {code}): build and flash this configuration, or leave it out of the test profile.",
                feature = f.label(),
                code = f.code()
            )),
            (false, true) => check.warnings.push(crate::t!(
                "The board has {feature} ({setting}), the configuration does not: the tests leave it out, as the configuration.",
                feature = f.label(),
                setting = board.describe(f).unwrap_or_default()
            )),
            _ => {}
        }
    }
    // Taken by the profile, but off on the board: the print goes without it
    let taken = |f: Feature| m.uses(f, &c.profile) && board.has(f) && needs != Some(f);
    if taken(Feature::PressureAdvance) && board.pa_k.is_some_and(|k| k <= 0.0) {
        check.warnings.push(crate::t!("Pressure advance is taken in the test profile, but the board has K0: the tests print without it."));
    }
    if taken(Feature::InputShaping) && board.shapers.is_some_and(|s| !s.iter().any(Shaper::is_on)) {
        check.warnings.push(crate::t!("Input shaping is taken in the test profile, but the board has it off (M593 F0): the tests print without it."));
    }
    if taken(Feature::FirmwareRetraction) && kind != TestKind::Retraction && board.retract.is_some_and(|[s, ..]| s <= 0.0) {
        check.warnings.push(crate::t!("Firmware retraction is taken in the test profile, but the board retracts 0 mm (M207 S0): the tests print without retractions."));
    }
    if taken(Feature::Volumetric)
        && let Some(d) = board.filament.filter(|d| (d - c.filament).abs() > 1e-3)
    {
        check.warnings.push(crate::t!(
            "The board has a filament of {board} mm (M200 D): the print sets the one of the tests, {tests} mm, and restores it after.",
            board = gcode_number(d),
            tests = gcode_number(c.filament)
        ));
    }
    check
}

/// What the best result of a test changes in the configuration
#[derive(Clone, Debug, PartialEq)]
pub enum ConfigChange {
    /// A scalar parameter
    Scalar(&'static str, f64),
    /// One axis of a vector parameter
    Axis(&'static str, &'static str, f64),
    /// Several scalar parameters
    Scalars(Vec<(&'static str, f64)>),
}

/// What the best result says: the commands that apply it to the machine, the change of the
/// configuration (the next build), and what goes to the slicer
#[derive(Clone, Debug, PartialEq)]
pub struct Outcome {
    pub commands: Vec<String>,
    pub config: Option<ConfigChange>,
    pub slicer: String,
}

/// The outcome of the test for the value of its best result
pub fn outcome(m: &Machine, c: &Common, setup: &TestSetup, value: f64, restore: &Restore) -> Outcome {
    let v = gcode_number(value);
    let save = |mut commands: Vec<String>| {
        commands.push("M500".to_string());
        commands
    };
    match (setup.kind, setup.variable) {
        (TestKind::FirstLayer, _) => match m.probe {
            // The nozzle was `value` above where it should have been: the bed is there
            true => {
                let z = crate::verify::probe_z_after_paper(restore.probe_z.unwrap_or(0.0), value);
                Outcome {
                    commands: save(vec![format!("M851 Z{}", gcode_number(z))]),
                    config: Some(ConfigChange::Axis("DEFAULT_PROBE_OFFSET_FU", "z", z)),
                    slicer: crate::t!("Nothing in the slicer: the first layer height stays {layer} mm.", layer = gcode_number(c.layer)),
                }
            }
            // logical = native + offset: the bed at Z `value` goes to Z0
            false => {
                let z = restore.home_z.unwrap_or(0.0) - value;
                Outcome {
                    commands: save(vec![format!("M206 Z{}", gcode_number(z))]),
                    config: Some(ConfigChange::Axis("DEFAULT_HOME_OFFSET_FU", "z", z)),
                    slicer: crate::t!("Nothing in the slicer: the first layer height stays {layer} mm.", layer = gcode_number(c.layer)),
                }
            }
        },
        (TestKind::Temperature, _) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Print {material} at {value} \u{b0}C: the nozzle temperature of the filament settings.", material = c.material.label(), value = v),
        },
        (TestKind::Flow, _) => Outcome {
            commands: vec![format!("M221 S{}", gcode_number(value.round()))],
            config: None,
            slicer: crate::t!("Extrusion multiplier {value} in the slicer (the M221 applied now lasts until the reset).", value = gcode_number(value / 100.0)),
        },
        (TestKind::PressureAdvance, _) => Outcome {
            commands: save(vec![format!("M900 K{v}")]),
            config: Some(ConfigChange::Scalar("DEFAULT_PRESSURE_ADVANCE_K", value)),
            slicer: crate::t!("Nothing in the slicer: printhor applies it (no M900 in the start G-code)."),
        },
        // Without the firmware retraction: the slicer's
        (TestKind::Retraction, Variable::RetractSpeed) if !m.uses(Feature::FirmwareRetraction, &c.profile) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Retraction speed {value} mm/s in the slicer (its printer settings, without firmware retraction).", value = v),
        },
        (TestKind::Retraction, _) if !m.uses(Feature::FirmwareRetraction, &c.profile) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Retraction length {value} mm in the slicer (its printer settings, without firmware retraction).", value = v),
        },
        (TestKind::Retraction, Variable::RetractSpeed) => Outcome {
            commands: save(vec![format!("M207 F{}", gcode_number(value * 60.0))]),
            config: Some(ConfigChange::Scalar("DEFAULT_RETRACT_SPEED_PS", value)),
            slicer: crate::t!("In the slicer: use firmware retraction (G10/G11), the retraction is printhor's."),
        },
        (TestKind::Retraction, _) => Outcome {
            commands: save(vec![format!("M207 S{v}")]),
            config: Some(ConfigChange::Scalar("DEFAULT_RETRACT_LENGTH_MM", value)),
            slicer: crate::t!("In the slicer: use firmware retraction (G10/G11), the retraction is printhor's."),
        },
        // The limit on the board (M200 L, stored) and in the configuration: the default of the
        // next builds (at boot and M502), which the settings script stores too
        (TestKind::MaxFlow, _) => {
            let slicer = crate::t!("Maximum volumetric speed {value} mm\u{b3}/s in the filament settings of the slicer.", value = gcode_number((value * 0.9 * 10.0).round() / 10.0));
            let default = m.flow_limit_default.then_some((FLOW_LIMIT_DEFAULT, value));
            match (m.volumetric, value <= m.flow_limit_max) {
                (false, _) => Outcome { commands: Vec::new(), config: None, slicer },
                (true, true) => Outcome {
                    commands: save(vec![format!("M200 L{v}")]),
                    config: default.map(|(name, value)| ConfigChange::Scalar(name, value)),
                    slicer,
                },
                // The firmware refuses an L above its maximum: the maximum raised in the
                // configuration (with the limit), the limit applied once the board runs that build
                (true, false) => Outcome {
                    commands: Vec::new(),
                    config: Some(ConfigChange::Scalars(
                        [("VOLUMETRIC_EXTRUDER_LIMIT_MAX", value.ceil())].into_iter().chain(default).collect(),
                    )),
                    slicer: format!(
                        "{slicer} {}",
                        crate::t!(
                            "The firmware takes M200 L up to {max} mm\u{b3}/s: raise that maximum in the configuration, build and flash, and apply the limit then.",
                            max = gcode_number(m.flow_limit_max)
                        )
                    ),
                },
            }
        }
        (TestKind::Bridging, Variable::BridgeSpeed) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Bridges speed {value} mm/s in the slicer.", value = v),
        },
        (TestKind::Bridging, Variable::BridgeFan) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Bridges fan speed {value}% in the filament cooling settings of the slicer.", value = v),
        },
        (TestKind::Bridging, _) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Bridge flow ratio {value} in the slicer.", value = gcode_number(value / 100.0)),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn machine() -> Machine {
        Machine {
            min: [0.0, 0.0, 0.0],
            max: [220.0, 220.0, 220.0],
            accel: 1500.0,
            hot_bed: true,
            fan: true,
            chamber: false,
            extruders: 1,
            volumetric: true,
            flow_limit_max: 20.0,
            flow_limit_default: true,
            firmware_retraction: true,
            pressure_advance: true,
            input_shaping: true,
            mesh: false,
            probe: true,
            limits: Limits::DEFAULT,
        }
    }

    fn restore() -> Restore {
        Restore {
            pa_k: Some(0.05),
            retract: Some([0.8, 35.0, 0.0]),
            volumetric: Some(true),
            filament: Some(1.75),
            flow_limit: Some(12.0),
            shapers: Some([Shaper { frequency: 40.01, damping: 0.15, kind: 3 }, Shaper { frequency: 55.5, damping: 0.1, kind: 2 }]),
            flow: Some(100.0),
            probe_z: Some(-1.5),
            home_z: Some(0.0),
        }
    }

    /// The moves of a G-code: (X, Y, Z) after each command that moves
    fn positions(gcode: &str) -> Vec<[f64; 3]> {
        let mut p = [0.0, 0.0, 10.0];
        let mut out = Vec::new();
        for line in command_lines(gcode) {
            if !(line.starts_with("G0 ") || line.starts_with("G1 ")) {
                continue;
            }
            for word in line.split_whitespace().skip(1) {
                let (axis, v) = word.split_at(1);
                let v: f64 = v.parse().unwrap();
                match axis {
                    "X" => p[0] = v,
                    "Y" => p[1] = v,
                    "Z" => p[2] = v,
                    _ => {}
                }
            }
            out.push(p);
        }
        out
    }

    /// Every test, with its defaults: within the travel, about five minutes of printing, a few
    /// millimeters tall, its values in the G-code and what it changed restored
    #[test]
    fn every_test_fits_and_takes_about_five_minutes() {
        let m = machine();
        for material in Material::ALL {
            for bowden in [false, true] {
                let mut c = Common::for_material(material);
                c.bowden = bowden;
                for kind in TestKind::ALL {
                    for variable in kind.variables() {
                        let mut setup = kind.default_setup(&c);
                        setup.variable = *variable;
                        setup.series = variable.default_series(&c);
                        let p = plan(&m, &c, &setup, &restore()).unwrap_or_else(|e| panic!("{kind:?} {variable:?}: {e}"));
                        let minutes = p.print_s / 60.0;
                        assert!((1.5..=8.0).contains(&minutes), "{kind:?} {variable:?} {material:?}: {minutes:.1} min");
                        assert!(p.height <= 12.0, "{kind:?}: {} mm tall", p.height);
                        assert_eq!(p.results.len(), setup.series.count);
                        for [x, y, z] in positions(&p.gcode) {
                            assert!((0.0..=220.0).contains(&x) && (0.0..=220.0).contains(&y) && (0.0..=220.0).contains(&z), "{kind:?}: X{x} Y{y} Z{z}");
                        }
                        assert!(p.gcode.contains("G28") && p.gcode.contains("M104 S0") && p.gcode.contains("M140 S0"), "{kind:?}");
                        // E in volumes with the filament of the tests (the default profile), the
                        // volumetric extrusion back as it was
                        assert!(p.gcode.contains("M200 S1 D1.75\n") && (p.gcode.ends_with("M200 S1 D1.75\n") || p.gcode.ends_with("M200 S1 D1.75 L12\n")), "{kind:?}");
                        assert!(p.filament_mm > 0.0 && p.commands > 50);
                    }
                }
            }
        }
    }

    /// The end-stops off the bed (a P3Steel: 18.2 mm left of it, 21 mm in front): every test on the
    /// bed, not from the end-stops (it printed in front of the bed)
    #[test]
    fn the_tests_print_on_the_bed_with_the_end_stops_off_it() {
        let layout = crate::geometry::GeometryLayout { world_size: [220.0; 3], homing_point: [-18.2, -21.0, 0.0], ..Default::default() };
        let m = Machine { min: layout.reachable_min(), max: layout.reachable_max(), ..machine() };
        let c = Common::default();
        for kind in TestKind::ALL {
            let p = plan(&m, &c, &kind.default_setup(&c), &restore()).unwrap_or_else(|e| panic!("{kind:?}: {e}"));
            for [x, y, _] in positions(&p.gcode) {
                assert!((0.0..=201.8).contains(&x) && (0.0..=199.0).contains(&y), "{kind:?}: X{x} Y{y}");
            }
            for r in &p.results {
                assert!(r.min[1] >= RESULTS_Y && r.max[0] <= 201.8 - MARGIN + 1e-9, "{kind:?}: {r:?}");
            }
        }
    }

    /// Every test purges as PrusaSlicer's intro line: at Z0.2, along the front edge, 60 mm with 9 mm
    /// of 1.75 mm filament then 40 mm with 12.5 mm (the same plastic with another filament, the
    /// same volume in the E words of the volumetric extrusion)
    #[test]
    fn every_test_purges_as_prusaslicer() {
        let m = machine();
        for volumetric in [false, true] {
            for filament in [1.75, 2.85] {
                let mut c = Common { filament, ..Common::default() };
                c.profile.volumetric = volumetric;
                for kind in TestKind::ALL {
                    let p = plan(&m, &c, &kind.default_setup(&c), &restore()).unwrap();
                    let purge: Vec<&str> = p.gcode.lines().skip_while(|l| !l.contains("purge (intro line)")).filter(|l| l.starts_with("G1 X")).take(2).collect();
                    assert!(p.gcode.contains("G0 Z0.2"), "{kind:?}");
                    let words = |l: &str, k: char| l.split_whitespace().find_map(|w| w.strip_prefix(k)).and_then(|v| v.parse::<f64>().ok()).unwrap();
                    let scale = match volumetric {
                        true => PI * 1.75 * 1.75 / 4.0,
                        false => (1.75 / filament) * (1.75 / filament),
                    };
                    for (line, (x, e)) in purge.iter().zip([(70.0, 9.0), (110.0, 12.5)]) {
                        assert!((words(line, 'X') - x).abs() < 1e-6 && words(line, 'Y') == 4.0, "{kind:?}: {line}");
                        assert!((words(line, 'E') - e * scale).abs() < 0.01, "{kind:?} {filament} {volumetric}: {line}");
                    }
                    assert_eq!(p.prime[0][0], 10.0);
                    // The filament used, in mm whatever the E words
                    let lengths = (1.75 / filament) * (1.75 / filament);
                    assert!(p.filament_mm > (9.0 + 12.5) * lengths, "{kind:?} {filament} {volumetric}: {}", p.filament_mm);
                }
            }
        }
    }

    /// What a test makes, to draw it: the parts of each result where it is printed
    #[test]
    fn every_result_is_drawn() {
        let (m, c) = (machine(), Common::default());
        for kind in TestKind::ALL {
            let setup = kind.default_setup(&c);
            let Ok(p) = plan(&m, &c, &setup, &restore()) else { continue };
            // Each result has its parts, within its place on the bed and under the top of the print
            for r in &p.results {
                let parts: Vec<&Part> = p.parts.iter().filter(|q| q.result() == Some(r.index)).collect();
                assert!(!parts.is_empty(), "{kind:?}: result {}", r.index);
                for part in parts {
                    let (lo, hi) = match part {
                        Part::Block { min, max, .. } => ([min[0], min[1], min[2]], [max[0], max[1], max[2]]),
                        Part::Wall { points, z, .. } => (
                            [points.iter().map(|q| q[0]).fold(f64::INFINITY, f64::min), points.iter().map(|q| q[1]).fold(f64::INFINITY, f64::min), z[0]],
                            [points.iter().map(|q| q[0]).fold(f64::NEG_INFINITY, f64::max), points.iter().map(|q| q[1]).fold(f64::NEG_INFINITY, f64::max), z[1]],
                        ),
                        other => panic!("{kind:?}: {other:?}"),
                    };
                    assert!(lo[0] >= r.min[0] - 1e-9 && lo[1] >= r.min[1] - 1e-9 && hi[0] <= r.max[0] + 1e-9 && hi[1] <= r.max[1] + 1e-9, "{kind:?}: {part:?} {r:?}");
                    assert!(lo[2] >= -1e-9 && hi[2] <= p.height + 1e-9 && hi[2] > lo[2], "{kind:?}: {part:?} up to {}", p.height);
                }
            }
            // The purge and the tab of the first result
            assert_eq!(p.parts.iter().filter(|q| q.result().is_none()).count(), 2, "{kind:?}");
        }
        // The validation: its single result
        let setup = TestKind::Flow.default_setup(&c);
        let current = Current { value: 100.0, held: None, source: None };
        let p = validation_plan(&m, &c, &setup, &current, &restore()).unwrap();
        assert_eq!(p.parts.iter().filter(|q| q.result() == Some(0)).count(), 1);
        assert!(p.parts.iter().all(|q| q.result() != Some(1)));
    }

    #[test]
    fn each_result_gets_its_value() {
        let (m, c) = (machine(), Common::default());
        let setup = TestKind::PressureAdvance.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        for k in setup.series.values() {
            assert!(p.gcode.contains(&format!("M900 K{}\n", gcode_number(k))), "K{k}");
        }
        // A stop at the tip of every chevron (three lines each), between its two legs
        let lines: Vec<&str> = p.gcode.lines().collect();
        let stops: Vec<usize> = (0..lines.len()).filter(|i| lines[*i] == PA_TIP_STOP).collect();
        assert_eq!(stops.len(), 3 * setup.series.values().len() * setup.layers);
        assert!(stops.iter().all(|i| lines[i - 1].starts_with("G1 X") && lines[i + 1].starts_with("G1 X")), "{stops:?}");
        assert!(p.gcode.ends_with("M221 S100\nM200 S1 D1.75\n") && p.gcode.contains("M900 K0.05\nM221"), "{}", &p.gcode[p.gcode.len() - 200..]);
        // The cancel: the motion stopped, the probe stowed, Z raised, the bed presented (X min,
        // Y max), everything off and restored
        assert_eq!(p.cancel_commands(), ["M410", "M402", "G91", "G0 Z10 F600", "G90", "G0 X10 Y210 F7200", "M104 S0", "M140 S0", "M107", "M900 K0.05", "M221 S100", "M200 S1 D1.75"]);
        // The retraction test: a firmware retraction per result, restored after
        let setup = TestKind::Retraction.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        assert!(p.gcode.contains("M207 S0.4 F2100\n") && p.gcode.contains("M207 S2.4 F2100\n"));
        assert!(p.gcode.contains("M207 S0.8 F2100 Z0\n"));
        // Every retraction recovered (the one at the start gives back what the last print left,
        // the one at the end is left)
        let commands = p.commands();
        assert_eq!(commands.iter().filter(|l| *l == "G10").count(), commands.iter().filter(|l| *l == "G11").count());
        // The flow limit off for the maximum flow, restored after
        let setup = TestKind::MaxFlow.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        assert!(p.gcode.contains("M200 L0\n") && p.gcode.ends_with("M200 S1 D1.75 L12\n"));
        // The temperature tower waits for each segment, heating or cooling
        let setup = TestKind::Temperature.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        assert!(p.gcode.contains("M109 S220\n") && p.gcode.contains("M109 R215\n") && p.gcode.contains("M109 R200\n"));
    }

    /// The cancel without a probe: no M402; near the top of the travel, Z raised what is left
    #[test]
    fn the_cancel_raises_z_within_the_travel() {
        let c = Common::default();
        let m = Machine { probe: false, ..machine() };
        let setup = TestKind::Flow.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        assert_eq!(&p.cancel_commands()[..5], ["M410", "G91", "G0 Z10 F600", "G90", "G0 X10 Y210 F7200"]);
        let low = Machine { max: [220.0, 220.0, p.height + 4.0], ..m.clone() };
        let p = plan(&low, &c, &setup, &restore()).unwrap();
        let lift: f64 = p.cancel_commands()[2].strip_prefix("G0 Z").and_then(|r| r.split(' ').next()).unwrap().parse().unwrap();
        assert!((lift - 4.0).abs() < 1e-9, "{:?}", p.cancel_commands());
    }

    #[test]
    fn what_the_build_lacks_is_not_printed() {
        let c = Common::default();
        let mut m = machine();
        m.firmware_retraction = false;
        m.pressure_advance = false;
        // The retraction test does without the firmware's (E moves), not the pressure advance's
        assert!(plan(&m, &c, &TestKind::Retraction.default_setup(&c), &restore()).is_ok());
        assert!(plan(&m, &c, &TestKind::PressureAdvance.default_setup(&c), &restore()).is_err());
        // Without the firmware retraction, the retractions are E moves; without the volumetric
        // extrusion, no M200
        m.volumetric = false;
        let p = plan(&m, &c, &TestKind::Flow.default_setup(&c), &restore()).unwrap();
        assert!(!p.gcode.contains("G10") && p.gcode.contains("G1 E-1 F2100") && !p.gcode.contains("M200"));
        // Without a hot bed, a layer fan: nothing to turn off there (a command the build does not
        // know would stop the stream)
        m.hot_bed = false;
        m.fan = false;
        let p = plan(&m, &c, &TestKind::Flow.default_setup(&c), &restore()).unwrap();
        let commands = p.commands();
        assert!(!commands.iter().any(|l| l.starts_with("M140") || l.starts_with("M190") || l.starts_with("M106") || l.starts_with("M107")), "{commands:?}");
        assert!(commands.contains(&"M104 S0".to_string()));
        assert_eq!(p.cancel_commands(), ["M410", "M402", "G91", "G0 Z10 F600", "G90", "G0 X10 Y210 F7200", "M104 S0", "M221 S100"]);
        // Too many results for a small bed
        m.max = [100.0, 60.0, 100.0];
        let mut setup = TestKind::Flow.default_setup(&c);
        setup.series.count = 15;
        assert!(plan(&m, &c, &setup, &restore()).is_err());
    }

    /// The second extruder and the chamber: selected and heated (ABS), turned off at the end and
    /// on a cancel
    #[test]
    fn the_extruder_and_the_chamber() {
        let mut m = machine();
        m.extruders = 2;
        m.chamber = true;
        let mut c = Common::for_material(Material::Abs);
        c.extruder = 1;
        assert_eq!(c.chamber, 40.0);
        let setup = TestKind::Flow.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        let commands = p.commands();
        let at = |command: &str| commands.iter().position(|l| l == command).unwrap_or_else(|| panic!("{command}: {commands:?}"));
        assert!(at("M141 S40") < at("T1") && at("T1") < at("M104 S150") && at("M190 S100") < at("M191 S40") && at("M191 S40") < at("M109 S250"));
        assert!(at("M104 T1 S0") > at("M109 S250") && at("M141 S0") > at("M191 S40"));
        assert_eq!(&p.cancel_commands()[6..10], ["M104 T1 S0", "M140 S0", "M141 S0", "M107"]);
        // The air takes longer than the bed
        let without = plan(&machine(), &Common { extruder: 0, ..c.clone() }, &setup, &restore()).unwrap();
        assert!(p.heat_s > without.heat_s + 60.0, "{} {}", p.heat_s, without.heat_s);
        // An extruder the build does not have, a chamber too hot
        c.extruder = 2;
        assert!(plan(&m, &c, &setup, &restore()).is_err());
        c.extruder = 0;
        c.chamber = 90.0;
        assert!(plan(&m, &c, &setup, &restore()).is_err());
        // PLA: the chamber not heated, nor turned off; one extruder: no T
        let c = Common::for_material(Material::Pla);
        let p = plan(&machine(), &c, &setup, &restore()).unwrap();
        assert!(!p.commands().iter().any(|l| l.starts_with("M141") || l.starts_with("M191") || l.starts_with('T')));
    }

    #[test]
    fn the_layer_fan_can_be_left_out() {
        let m = machine();
        let fan_lines = |p: &Plan| p.commands().iter().filter(|l| l.starts_with("M106") || l.starts_with("M107")).cloned().collect::<Vec<_>>();
        // Taken: the fan of the test settings from the second layer, full over the bridges
        let c = Common::default();
        let setup = TestKind::Bridging.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        let lines = fan_lines(&p);
        assert!(lines.contains(&"M106 S255".to_string()) && lines.contains(&format!("M106 S{}", (c.fan * 2.55).round())), "{lines:?}");
        assert!(p.gcode.contains("Layer fan") && !p.gcode.contains("Left out: Layer fan"), "{}", &p.gcode[..400]);
        // Left out: only turned off, in every test and its validation
        let off = Common { profile: Profile { layer_fan: false, ..Profile::default() }, ..c.clone() };
        for kind in TestKind::ALL {
            let setup = kind.default_setup(&off);
            let p = plan(&m, &off, &setup, &restore()).unwrap();
            assert!(fan_lines(&p).iter().all(|l| l == "M107"), "{kind:?}: {:?}", fan_lines(&p));
            assert!(p.gcode.lines().any(|l| l.contains("Left out:") && l.contains("Layer fan")), "{kind:?}");
        }
        let current = Current { value: 100.0, held: None, source: None };
        let v = validation_plan(&m, &off, &TestKind::Bridging.default_setup(&off), &current, &restore()).unwrap();
        assert!(fan_lines(&v).iter().all(|l| l == "M107"), "{:?}", fan_lines(&v));
        // The bridges at different fan speeds need the fan: in the profile, and in the build
        let mut fan_setup = TestKind::Bridging.default_setup(&c);
        fan_setup.variable = Variable::BridgeFan;
        fan_setup.series = Variable::BridgeFan.default_series(&c);
        assert!(plan(&m, &c, &fan_setup, &restore()).is_ok());
        let e = plan(&m, &off, &fan_setup, &restore()).unwrap_err();
        assert!(e.contains("leaves the layer fan out"), "{e}");
        let e = plan(&Machine { fan: false, ..m.clone() }, &c, &fan_setup, &restore()).unwrap_err();
        assert!(e.contains("with-fan-layer"), "{e}");
        // Without a fan in the build: no fan command at all, whatever the profile says
        let p = plan(&Machine { fan: false, ..m }, &c, &setup, &restore()).unwrap();
        assert!(fan_lines(&p).is_empty(), "{:?}", fan_lines(&p));
    }

    #[test]
    fn the_max_flow_limit_stays_within_what_the_firmware_takes() {
        let (m, c) = (machine(), Common::default());
        let setup = TestKind::MaxFlow.default_setup(&c);
        // Up to the maximum (20 mm³/s by default): applied and stored
        assert_eq!(outcome(&m, &c, &setup, 20.0, &restore()).commands, ["M200 L20", "M500"]);
        // ... and the default of the configuration (the next builds, the settings script)
        let o = outcome(&m, &c, &setup, 14.0, &restore());
        assert_eq!(
            (o.commands, o.config),
            (vec!["M200 L14".to_string(), "M500".to_string()], Some(ConfigChange::Scalar(FLOW_LIMIT_DEFAULT, 14.0)))
        );
        // A build without that default: the board only
        let o = outcome(&Machine { flow_limit_default: false, ..m.clone() }, &c, &setup, 14.0, &restore());
        assert_eq!(o.config, None);
        // Above it the firmware refuses the L (`?L value out of range`): nothing sent, the maximum
        // raised in the configuration instead, with the limit
        let o = outcome(&m, &c, &setup, 22.5, &restore());
        assert!(o.commands.is_empty(), "{:?}", o.commands);
        assert_eq!(
            o.config,
            Some(ConfigChange::Scalars(vec![("VOLUMETRIC_EXTRUDER_LIMIT_MAX", 23.0), (FLOW_LIMIT_DEFAULT, 22.5)]))
        );
        assert!(o.slicer.contains("20 mm\u{b3}/s"), "{}", o.slicer);
        // A build with that maximum takes it
        let raised = Machine { flow_limit_max: 23.0, ..m.clone() };
        assert_eq!(outcome(&raised, &c, &setup, 22.5, &restore()).commands, ["M200 L22.5", "M500"]);
        // Without volumetric extrusion, no M200 at all
        let o = outcome(&Machine { volumetric: false, ..m }, &c, &setup, 22.5, &restore());
        assert_eq!((o.commands.is_empty(), o.config), (true, None));
    }

    #[test]
    fn the_machine_reads_the_flow_limit_maximum_of_the_build() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        let catalog = crate::Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog");
        let mut spec = crate::spec::BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        let max = |spec: &crate::spec::BuildSpec| Machine::of(&spec.resolve(&catalog).expect("resolves")).flow_limit_max;
        assert_eq!(max(&spec), 20.0);
        spec.overrides.insert("VOLUMETRIC_EXTRUDER_LIMIT_MAX".into(), crate::catalog::ParamValue::Scalar("35".into()));
        assert_eq!(max(&spec), 35.0);
    }

    /// The tests set no temperature printhor would refuse: the max temperature of each heater in
    /// the build (a build-time parameter, the board's default) less 15 °C
    #[test]
    fn the_temperatures_follow_the_max_temperatures_of_the_build() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        let catalog = crate::Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog");
        let mut spec = crate::spec::BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        let machine = |spec: &crate::spec::BuildSpec| Machine::of(&spec.resolve(&catalog).expect("resolves"));
        assert_eq!(machine(&spec).limits, Limits { hot_end: 295.0, bed: 135.0, chamber: 65.0 });
        // The bed of the Sapphire Pro (MKS Robin Nano V1.2): 130 °C
        let mks = crate::spec::BuildSpec::new("mks_robin_nano_v1_2", "mks_robin_nano_v1_2_fdm");
        assert_eq!(machine(&mks).limits.bed, 115.0);
        // A temperature tower up to 290 °C: accepted up to 305 °C, refused below
        let c = Common::default();
        let mut setup = TestKind::Temperature.default_setup(&c);
        setup.series = Series { start: 290.0, step: -10.0, count: 5 };
        assert!(plan(&machine(&spec), &c, &setup, &restore()).is_ok());
        spec.overrides.insert("HOT_END_MAX_TEMP".into(), crate::catalog::ParamValue::Scalar("300".into()));
        let m = machine(&spec);
        assert_eq!(m.limits.hot_end, 285.0);
        let error = plan(&m, &c, &setup, &restore()).unwrap_err();
        assert!(error.contains("285") && error.contains("300"), "{error}");
        spec.overrides.insert("HOT_END_MAX_TEMP".into(), crate::catalog::ParamValue::Scalar("305".into()));
        assert!(plan(&machine(&spec), &c, &setup, &restore()).is_ok());
        // The settings of every test too: a hot-end of 260 °C on a hot-end of 265 °C (PTFE)
        spec.overrides.insert("HOT_END_MAX_TEMP".into(), crate::catalog::ParamValue::Scalar("265".into()));
        let hot = Common { hot_end: 260.0, ..Common::default() };
        let m = machine(&spec);
        assert!(plan(&m, &hot, &TestKind::Flow.default_setup(&hot), &restore()).is_err());
        assert!(plan(&m, &Common { hot_end: 250.0, ..hot.clone() }, &TestKind::Flow.default_setup(&hot), &restore()).is_ok());
        // The bed up to its own
        spec.overrides.insert("HOT_BED_MAX_TEMP".into(), crate::catalog::ParamValue::Scalar("100".into()));
        let m = machine(&spec);
        assert!(plan(&m, &Common { bed: 90.0, ..Common::default() }, &TestKind::Flow.default_setup(&c), &restore()).is_err());
        assert!(plan(&m, &Common { bed: 85.0, ..Common::default() }, &TestKind::Flow.default_setup(&c), &restore()).is_ok());
    }

    #[test]
    fn the_first_layer_corrects_the_bed_height() {
        let (mut m, c) = (machine(), Common::default());
        let setup = TestKind::FirstLayer.default_setup(&c);
        // Best 0.05 mm higher: the bed is 0.05 mm higher than the probe says
        let o = outcome(&m, &c, &setup, 0.05, &restore());
        assert_eq!(o.commands, vec!["M851 Z-1.45".to_string(), "M500".to_string()]);
        assert_eq!(o.config, Some(ConfigChange::Axis("DEFAULT_PROBE_OFFSET_FU", "z", -1.45)));
        // Without a probe, the home offset takes it
        m.probe = false;
        let o = outcome(&m, &c, &setup, 0.05, &restore());
        assert_eq!(o.commands, vec!["M206 Z-0.05".to_string(), "M500".to_string()]);
        // The patches are printed at their Z
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        let at = |z: &str| p.gcode.lines().any(|l| l.strip_prefix("G0 Z").and_then(|r| r.split_whitespace().next()) == Some(z));
        assert!(at("0.1") && at("0.15") && at("0.3"), "{}", p.gcode);
    }

    #[test]
    fn restore_reads_the_report() {
        let report = crate::console::parse_report(&[
            "echo:  M207 S2.5 F1800.0 Z0.2",
            "echo:  M900 K0.04",
            "echo:  M200 S0 D1.75 L15.00",
            "echo:  M851 X0.0 Y0.0 Z-1.2",
        ]);
        let r = Restore::default().with_report(&report);
        assert_eq!(r.retract, Some([2.5, 30.0, 0.2]));
        assert_eq!((r.pa_k, r.volumetric, r.flow_limit, r.probe_z), (Some(0.04), Some(false), Some(15.0), Some(-1.2)));
        // The shaper of each axis (a line each), the filament, the flow; what is not reported is
        // not there
        let report = crate::console::parse_report(&[
            "echo:; Filament settings (Disabled):",
            "echo:  M200 S0 D2.85 L0.00",
            "echo:  M220 S100 ; M221 S95",
            "echo:; Input Shaping:",
            "echo:  M593 X F40.01 D0.15 T3",
            "echo:  M593 Y F55.50 D0.100 T2",
        ]);
        let r = Restore::board(&report);
        assert_eq!(r.shapers, Some([Shaper { frequency: 40.01, damping: 0.15, kind: 3 }, Shaper { frequency: 55.5, damping: 0.1, kind: 2 }]));
        assert_eq!((r.filament, r.flow, r.pa_k, r.retract), (Some(2.85), Some(95.0), None, None));
        assert!(r.has(Feature::Volumetric) && r.has(Feature::InputShaping) && !r.has(Feature::PressureAdvance) && !r.has(Feature::FirmwareRetraction));
        assert_eq!(r.describe(Feature::Volumetric).as_deref(), Some("M200 S0 D2.85 L0"));
        assert_eq!(r.describe(Feature::InputShaping).as_deref(), Some("M593 X F40.01 D0.15 T3 (ZVD) · M593 Y F55.5 D0.1 T2 (MZV)"));
        assert_eq!(r.describe(Feature::PressureAdvance), None);
    }

    /// The commands of a G-code before its `; restore` comment, and after it
    fn split_restore(p: &Plan) -> (Vec<String>, Vec<String>) {
        let (print, restore) = p.gcode.split_once("; restore\n").unwrap();
        (command_lines(print), command_lines(restore))
    }

    /// Checks the retractions of a print made of E moves: each one given back as it was before the
    /// next extruded line (the last one, at the end, left)
    fn e_move_retractions(commands: &[String]) -> Vec<(f64, f64)> {
        let mut pending: Option<String> = None;
        let mut out = Vec::new();
        for line in commands {
            let words: Vec<&str> = line.split_whitespace().collect();
            if words[0] != "G1" {
                continue;
            }
            let e = words.iter().find_map(|w| w.strip_prefix('E'));
            let xy = words.iter().any(|w| w.starts_with('X') || w.starts_with('Y'));
            match (e, xy) {
                (Some(e), false) if e.starts_with('-') => {
                    assert!(pending.is_none(), "retracted twice: {line}");
                    let f: f64 = words.iter().find_map(|w| w.strip_prefix('F')).unwrap().parse().unwrap();
                    out.push((e[1..].parse().unwrap(), f / 60.0));
                    pending = Some(e[1..].to_string());
                }
                (Some(e), false) => assert_eq!(pending.take().as_deref(), Some(e), "recovered what was not retracted: {line}"),
                (Some(_), true) => assert!(pending.is_none(), "extruded while retracted: {line}"),
                _ => {}
            }
        }
        out
    }

    /// Every profile (the 16 of them), every test and variable: printed within the bed, what the
    /// profile leaves out off for the print and restored after it, what it takes as the board has it
    #[test]
    fn every_profile_prints_every_test() {
        let m = machine();
        let r = restore();
        for bits in 0..32u8 {
            let profile = Profile {
                pressure_advance: bits & 1 != 0,
                volumetric: bits & 2 != 0,
                firmware_retraction: bits & 4 != 0,
                input_shaping: bits & 8 != 0,
                layer_fan: bits & 16 != 0,
            };
            let c = Common { profile, ..Common::default() };
            for kind in TestKind::ALL {
                for variable in kind.variables() {
                    let mut setup = kind.default_setup(&c);
                    setup.variable = *variable;
                    setup.series = variable.default_series(&c);
                    let p = match plan(&m, &c, &setup, &r) {
                        Ok(p) => p,
                        Err(e) => {
                            // Only the pressure advance test needs its feature in the profile, and
                            // the bridges at different fan speeds the fan
                            assert!(
                                (kind == TestKind::PressureAdvance && !profile.pressure_advance)
                                    || (*variable == Variable::BridgeFan && !profile.layer_fan),
                                "{profile:?} {kind:?} {variable:?}: {e}"
                            );
                            continue;
                        }
                    };
                    let what = format!("{profile:?} {kind:?} {variable:?}");
                    let minutes = p.print_s / 60.0;
                    assert!((1.5..=8.0).contains(&minutes), "{what}: {minutes:.1} min");
                    for [x, y, z] in positions(&p.gcode) {
                        assert!((0.0..=220.0).contains(&x) && (0.0..=220.0).contains(&y) && (0.0..=220.0).contains(&z), "{what}: X{x} Y{y} Z{z}");
                    }
                    let (print, back) = split_restore(&p);
                    let has = |lines: &[String], l: &str| lines.iter().any(|x| x == l);
                    let before_homing: Vec<String> = print.iter().take_while(|l| *l != "G28").cloned().collect();
                    // Pressure advance: K0 for the print when left out, the board's after it
                    assert_eq!(has(&before_homing, "M900 K0"), !profile.pressure_advance, "{what}");
                    assert_eq!(has(&back, "M900 K0.05"), !profile.pressure_advance || kind == TestKind::PressureAdvance, "{what}");
                    // Input shaping: off for the print when left out, each axis back after it
                    assert_eq!(has(&print, "M593 F0"), !profile.input_shaping, "{what}");
                    assert_eq!(has(&back, "M593 X F40.01 D0.15 T3") && has(&back, "M593 Y F55.5 D0.1 T2"), !profile.input_shaping, "{what}");
                    // Volumetric E words with the filament of the tests, or filament lengths
                    let mode = if profile.volumetric { "M200 S1 D1.75" } else { "M200 S0" };
                    assert!(has(&print, mode), "{what}");
                    assert!(back.last().is_some_and(|l| l.starts_with("M200 S1")), "{what}: {back:?}");
                    // Retractions: the firmware's, or E moves recovered as they were
                    let retractions = e_move_retractions(&print);
                    match profile.firmware_retraction {
                        true => assert!(has(&print, "G10") && retractions.is_empty(), "{what}"),
                        false => assert!(!has(&print, "G10") && !retractions.is_empty() && !print.iter().any(|l| l.starts_with("M207")), "{what}"),
                    }
                    // The layer fan: never on when left out (only turned off); on over the bridges
                    let fan_on = print.iter().any(|l| l.starts_with("M106"));
                    assert!(has(&print, "M107"), "{what}");
                    match profile.layer_fan {
                        false => assert!(!fan_on, "{what}"),
                        true => assert_eq!(fan_on, kind != TestKind::FirstLayer, "{what}"),
                    }
                    // A cancel restores the same
                    assert!(back.iter().all(|l| p.cancel_commands().contains(l)), "{what}");
                }
            }
        }
    }

    /// The retraction test without the firmware retraction: each pair of pillars retracts with E
    /// moves of its length (a volume with the volumetric extrusion) or speed, and its outcome goes
    /// to the slicer
    #[test]
    fn the_retraction_test_without_firmware_retraction() {
        let m = machine();
        for (volumetric, firmware_built) in [(false, true), (true, true), (false, false)] {
            let mut m = m.clone();
            m.firmware_retraction = firmware_built;
            let mut c = Common::default();
            c.profile.firmware_retraction = false;
            c.profile.volumetric = volumetric;
            let area = if volumetric { PI * 1.75 * 1.75 / 4.0 } else { 1.0 };
            let setup = TestKind::Retraction.default_setup(&c);
            let p = plan(&m, &c, &setup, &restore()).unwrap();
            let retractions = e_move_retractions(&p.commands());
            for length in setup.series.values() {
                let e = (length * area * 1e4).round() / 1e4;
                assert!(retractions.iter().any(|(r, f)| (r - e).abs() < 1e-9 && (f - c.retract_speed).abs() < 1e-9), "{volumetric} {length}: {retractions:?}");
            }
            assert!(!p.gcode.contains("M207") && !p.gcode.contains("G10"));
            let o = outcome(&m, &c, &setup, 1.2, &restore());
            assert!(o.commands.is_empty() && o.config.is_none() && o.slicer.contains("1.2 mm"), "{o:?}");
            // Its speed: the length held, the one of the test settings
            let mut setup = setup.clone();
            setup.variable = Variable::RetractSpeed;
            setup.series = Variable::RetractSpeed.default_series(&c);
            let p = plan(&m, &c, &setup, &restore()).unwrap();
            let retractions = e_move_retractions(&p.commands());
            for speed in setup.series.values() {
                assert!(retractions.iter().any(|(r, f)| (r - c.retract * area).abs() < 1e-3 && (f - speed).abs() < 1e-9), "{volumetric} {speed}: {retractions:?}");
            }
        }
        // With the firmware's: M207 per pair, its outcome to the board
        let c = Common::default();
        let setup = TestKind::Retraction.default_setup(&c);
        assert_eq!(outcome(&m, &c, &setup, 1.2, &restore()).commands, ["M207 S1.2", "M500"]);
    }

    /// A validation prints a single result at the current value: the board's, the configuration's
    /// or the test settings'; it restores the board's after it
    /// What a test prints is drawn even when it cannot be printed: a feature the build lacks, a
    /// temperature of the material out of what the build accepts
    #[test]
    fn the_preview_draws_what_cannot_be_printed() {
        let lacking = Machine { pressure_advance: false, volumetric: false, ..machine() };
        let c = Common::default();
        let current = Current { value: 0.05, held: None, source: None };
        for kind in TestKind::ALL {
            let setup = kind.default_setup(&c);
            let p = preview(&lacking, &c, &setup, &restore()).unwrap_or_else(|e| panic!("{kind:?}: {e}"));
            assert_eq!(p.results.len(), setup.series.count, "{kind:?}");
            let current = Current { value: setup.series.start, ..current };
            assert_eq!(validation_preview(&lacking, &c, &setup, &current, &restore()).unwrap().results.len(), 1, "{kind:?}");
        }
        let pa = TestKind::PressureAdvance.default_setup(&c);
        assert!(plan(&lacking, &c, &pa, &restore()).is_err());
        // Where it can be printed, the preview is the plan
        let flow = TestKind::Flow.default_setup(&c);
        assert_eq!(preview(&machine(), &c, &flow, &restore()).unwrap().parts, plan(&machine(), &c, &flow, &restore()).unwrap().parts);
        // A hot-end hotter than the build accepts: not printed, drawn
        let hot = Common { hot_end: 400.0, ..Common::default() };
        assert!(plan(&machine(), &hot, &flow, &restore()).is_err());
        assert!(preview(&machine(), &hot, &flow, &restore()).is_ok());
    }

    #[test]
    fn validations_print_one_result_at_the_current_value() {
        let m = machine();
        let c = Common::default();
        let board = Restore { pa_k: Some(0.04), retract: Some([0.6, 40.0, 0.0]), ..restore() };
        let config = restore();
        let validate = |kind: TestKind, source: Source, board: &Restore| -> Result<(Current, Plan), String> {
            let setup = kind.default_setup(&c);
            let current = current(&m, &c, &setup, source, &config, Some(board))?;
            let p = validation_plan(&m, &c, &setup, &current, board)?;
            assert_eq!(p.results.len(), 1, "{kind:?}");
            assert!(p.gcode.starts_with("; Printhor Studio validation"), "{kind:?}");
            Ok((current, p))
        };
        // Pressure advance: the board's K, or the configuration's for the print; the board's after
        let (cur, p) = validate(TestKind::PressureAdvance, Source::Board, &board).unwrap();
        assert_eq!((cur.value, cur.source), (0.04, Some(Source::Board)));
        assert!(p.gcode.contains("M900 K0.04\n") && p.gcode.ends_with("M900 K0.04\nM221 S100\nM200 S1 D1.75\n"), "{}", p.gcode);
        let (cur, p) = validate(TestKind::PressureAdvance, Source::Configuration, &board).unwrap();
        assert_eq!(cur.value, 0.05);
        assert!(p.gcode.contains("M900 K0.05\n") && split_restore(&p).1.contains(&"M900 K0.04".to_string()));
        // K0: nothing to see
        assert!(validate(TestKind::PressureAdvance, Source::Board, &Restore { pa_k: Some(0.0), ..board.clone() }).is_err());
        // The firmware retraction: the length and the speed of the source
        let (cur, p) = validate(TestKind::Retraction, Source::Board, &board).unwrap();
        assert_eq!((cur.value, cur.held), (0.6, Some(40.0)));
        assert!(p.gcode.contains("M207 S0.6 F2400\n") && p.gcode.contains("M207 S0.6 F2400 Z0\n"));
        let (_, p) = validate(TestKind::Retraction, Source::Configuration, &board).unwrap();
        assert!(p.gcode.contains("M207 S0.8 F2100\n") && p.gcode.contains("M207 S0.6 F2400 Z0\n"));
        // Without it: the test settings' E moves, whatever the source asked
        let c2 = Common { profile: Profile { firmware_retraction: false, ..Profile::default() }, ..c.clone() };
        let setup = TestKind::Retraction.default_setup(&c2);
        assert!(sources(&m, &c2, &setup).is_empty());
        let cur = current(&m, &c2, &setup, Source::Board, &config, None).unwrap();
        assert_eq!((cur.value, cur.held, cur.source), (1.0, Some(35.0), None));
        let p = validation_plan(&m, &c2, &setup, &cur, &board).unwrap();
        assert!(e_move_retractions(&p.commands()).iter().all(|(r, f)| (r - 2.4053).abs() < 1e-3 && *f == 35.0));
        // The maximum flow: the board's limit (not in the configuration), none is nothing to see
        let (cur, p) = validate(TestKind::MaxFlow, Source::Configuration, &board).unwrap();
        assert_eq!((cur.value, cur.source), (12.0, Some(Source::Board)));
        assert!(p.gcode.contains("result 1: 12 mm3/s") && p.gcode.ends_with("M200 S1 D1.75 L12\n"));
        assert!(validate(TestKind::MaxFlow, Source::Board, &Restore { flow_limit: Some(0.0), ..board.clone() }).is_err());
        // The first layer: the board's offset (0), or the configuration's over it
        let (cur, _) = validate(TestKind::FirstLayer, Source::Board, &board).unwrap();
        assert_eq!(cur.value, 0.0);
        let (cur, p) = validate(TestKind::FirstLayer, Source::Configuration, &Restore { probe_z: Some(-1.55), ..board.clone() }).unwrap();
        assert_eq!(cur.value, 0.05);
        assert!(p.gcode.contains("G0 Z0.25"), "{}", p.gcode);
        // The test settings: the temperature of the material, the bridges
        let (cur, p) = validate(TestKind::Temperature, Source::Board, &board).unwrap();
        assert_eq!((cur.value, cur.source), (210.0, None));
        assert!(p.gcode.contains("M109 S210\n") && !p.gcode.contains("M109 R"));
        let (cur, _) = validate(TestKind::Bridging, Source::Board, &board).unwrap();
        assert_eq!(cur.value, 100.0);
        // The board's flow (M221), 100% in the configuration
        let (cur, p) = validate(TestKind::Flow, Source::Board, &Restore { flow: Some(95.0), ..board.clone() }).unwrap();
        assert_eq!(cur.value, 95.0);
        assert!(p.gcode.contains("M221 S95\n") && p.gcode.contains("M221 S95\nM200"));
        // The board not read: its values are not known (but its own Z offset)
        let setup = TestKind::PressureAdvance.default_setup(&c);
        assert!(current(&m, &c, &setup, Source::Board, &config, None).is_err());
        assert!(current(&m, &c, &setup, Source::Configuration, &config, None).is_ok());
        assert!(current(&m, &c, &TestKind::FirstLayer.default_setup(&c), Source::Board, &config, None).is_ok());
        // What the build or the profile lacks
        let c3 = Common { profile: Profile { pressure_advance: false, ..Profile::default() }, ..c.clone() };
        let cur = Current { value: 0.05, held: None, source: Some(Source::Board) };
        assert!(validation_plan(&m, &c3, &TestKind::PressureAdvance.default_setup(&c3), &cur, &board).is_err());
        let m2 = Machine { volumetric: false, ..m.clone() };
        assert!(validation_plan(&m2, &c, &TestKind::MaxFlow.default_setup(&c), &Current { value: 12.0, ..cur }, &board).is_err());
    }

    /// The board must have what the test needs and the profile takes; what it lacks and the
    /// profile leaves out is not sent
    #[test]
    fn the_board_must_have_what_the_test_takes() {
        let m = machine();
        let c = Common::default();
        let mut board = restore();
        assert_eq!(check_board(&m, &c, TestKind::Flow, false, &board), BoardCheck::default());
        // A firmware without pressure advance: the profile takes it
        board.pa_k = None;
        let check = check_board(&m, &c, TestKind::Flow, false, &board);
        assert!(check.errors.len() == 1 && check.errors[0].contains("M900"), "{check:?}");
        // Left out: no M900 at all (the board would refuse it)
        let c2 = Common { profile: Profile { pressure_advance: false, ..Profile::default() }, ..c.clone() };
        assert!(check_board(&m, &c2, TestKind::Flow, false, &board).errors.is_empty());
        let (m2, c2) = on_board(&m, &c2, &board);
        let p = plan(&m2, &c2, &TestKind::Flow.default_setup(&c2), &board).unwrap();
        assert!(!p.gcode.contains("M900"));
        // The maximum flow validates M200 L: a firmware without volumetric extrusion cannot, its
        // calibration can (E words as filament lengths)
        let board = Restore { volumetric: None, filament: None, flow_limit: None, ..restore() };
        let c3 = Common { profile: Profile { volumetric: false, ..Profile::default() }, ..c.clone() };
        assert!(check_board(&m, &c3, TestKind::MaxFlow, false, &board).errors.is_empty());
        assert!(!check_board(&m, &c3, TestKind::MaxFlow, true, &board).errors.is_empty());
        // Off on the board: warnings
        let board = Restore { pa_k: Some(0.0), shapers: Some([Shaper { frequency: 0.0, damping: 0.1, kind: 0 }; 2]), filament: Some(2.85), ..restore() };
        let check = check_board(&m, &c, TestKind::Flow, false, &board);
        assert!(check.errors.is_empty() && check.warnings.len() == 3, "{check:?}");
        assert!(check_board(&m, &c, TestKind::PressureAdvance, false, &board).warnings.len() == 2);
        // On the board, not in the configuration: a warning, left out of the print as the
        // configuration lacks it (turned off and restored)
        let m4 = Machine { input_shaping: false, volumetric: false, ..m.clone() };
        let check = check_board(&m4, &c, TestKind::Flow, false, &restore());
        assert!(check.errors.is_empty() && check.warnings.len() == 2 && check.warnings[1].contains("M593 X F40.01"), "{check:?}");
        let (m5, c5) = on_board(&m4, &c, &restore());
        assert!(m5.input_shaping && m5.volumetric && !c5.profile.input_shaping && !c5.profile.volumetric && c5.profile.pressure_advance);
        let p = plan(&m5, &c5, &TestKind::MaxFlow.default_setup(&c5), &restore()).unwrap();
        let (print, back) = split_restore(&p);
        // The board's volumetric E words off (the E words are filament lengths), its flow limit off
        assert!(["M200 S0", "M200 L0", "M593 F0"].iter().all(|l| print.contains(&l.to_string())), "{print:?}");
        assert!(back.contains(&"M200 S1 L12".to_string()) && back.contains(&"M593 Y F55.5 D0.1 T2".to_string()), "{back:?}");
    }
}
