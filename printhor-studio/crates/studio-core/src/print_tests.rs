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
//!   the motion: each line takes the factor in effect when it is planned);
//! - [TestKind::Retraction]: pairs of pillars, a firmware retraction (`M207`, `G10`/`G11`) per pair:
//!   the stringing between them;
//! - [TestKind::MaxFlow]: strips at increasing volumetric flows (mm³/s), the flow limit (`M200 L`)
//!   off;
//! - [TestKind::Bridging]: bridges between two supports at bridge flows, speeds or fans.
//!
//! The E words are filament lengths (relative, `M83`): with the volumetric extrusion it is turned
//! off for the print (`M200 S0`) and restored after it. The retractions are the firmware's (`G10`/
//! `G11`) when the build has it. What a test changes in the machine (`M900`, `M207`, `M221`, the
//! `M200` limit) is restored at the end, to the values the board reported (`M503`) before the print
//! or to the build defaults.

use crate::console::Report;
use crate::settings::gcode_number;
use crate::spec::ResolvedSpec;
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
/// The heating rates assumed for the time estimate (°C/s): the bed, the hot-end, and the hot-end
/// between the segments of the temperature tower (cooling, with the fan)
const BED_RATE: f64 = 0.4;
const HOT_END_RATE: f64 = 2.0;
/// The air of an enclosure (°C/s): slow
const CHAMBER_RATE: f64 = 0.05;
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
            TestKind::PressureAdvance => crate::t!("Chevrons, each printed at a pressure advance factor (M900 K). Look at the tip of each V and its ends: too low a factor bulges the tip and leaves blobs at the ends, too high a factor rounds the tip with a gap. The sharpest, even chevron has the factor of the machine."),
            TestKind::Retraction => crate::t!("Pairs of pillars, each pair with a firmware retraction (M207, G10/G11): the travel between them strings when the retraction is short. The first pair without strings (and without gaps where the pillar starts again) has the length (or speed) of the machine."),
            TestKind::MaxFlow => crate::t!("Strips extruded at increasing volumetric flows (mm³/s), with the flow limit (M200 L) off. Where the hot-end cannot melt the plastic fast enough the strip turns thin, rough or broken: the last good strip is the maximum flow, the limit for the firmware (M200 L) and the slicer's maximum volumetric speed."),
            TestKind::Bridging => crate::t!("Bridges between two supports, each with a bridge flow, speed or fan. The best one is straight and flat underneath, with the lines touching each other and not sagging: its value goes to the bridge settings of the slicer."),
        }
    }

    /// The feature of the firmware it needs
    pub fn needs(&self) -> Option<&'static str> {
        match self {
            TestKind::PressureAdvance => Some("with-pressure-advance"),
            TestKind::Retraction => Some("with-firmware-retraction"),
            _ => None,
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
        TestSetup { kind: *self, variable, series: variable.default_series(common), layers, speed }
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

    /// The valid values
    pub fn range(&self) -> (f64, f64) {
        match self {
            Variable::ZOffset => (-0.5, 0.5),
            Variable::Temperature => (150.0, crate::verify::MAX_HOT_END),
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

    /// What does not make sense, if anything
    pub fn check(&self) -> Result<(), String> {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        if !ok(self.nozzle, 0.1, 2.0) || !ok(self.filament, 1.0, 3.5) {
            return Err(crate::t!("The nozzle (0.1-2 mm) or the filament (1-3.5 mm) is out of range."));
        }
        if !ok(self.layer, 0.04, self.nozzle * 0.8) || !ok(self.width, self.nozzle * 0.8, self.nozzle * 2.0) {
            return Err(crate::t!("The layer height (up to 80% of the nozzle) or the line width (80-200% of the nozzle) is out of range."));
        }
        if !ok(self.hot_end, 150.0, crate::verify::MAX_HOT_END) || !ok(self.bed, 0.0, crate::verify::MAX_BED) {
            return Err(crate::t!("The temperatures are out of range (hot-end 150-{hot_end} °C, bed up to {bed} °C).", hot_end = crate::verify::MAX_HOT_END, bed = crate::verify::MAX_BED));
        }
        if !ok(self.chamber, 0.0, crate::verify::MAX_CHAMBER) {
            return Err(crate::t!("The chamber temperature is out of range (up to {chamber} °C).", chamber = crate::verify::MAX_CHAMBER));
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
}

impl TestSetup {
    /// What does not make sense, if anything
    pub fn check(&self) -> Result<(), String> {
        let (lo, hi) = self.variable.range();
        if self.series.count < 2 || self.series.count > 15 {
            return Err(crate::t!("From 2 to 15 results."));
        }
        if self.series.values().iter().any(|v| !v.is_finite() || *v < lo - 1e-9 || *v > hi + 1e-9) {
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
    /// `with-firmware-retraction`: `G10`/`G11`, `M207`
    pub firmware_retraction: bool,
    /// `with-pressure-advance`: `M900`
    pub pressure_advance: bool,
    /// `with-mesh-leveling`: `G29`, `M420`
    pub mesh: bool,
    /// `with-probe`: the first layer test corrects `M851 Z`
    pub probe: bool,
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
            firmware_retraction: r.has_feature("with-firmware-retraction"),
            pressure_advance: r.has_feature("with-pressure-advance"),
            mesh: r.has_feature("with-mesh-leveling"),
            probe: r.has_feature("with-probe"),
        }
    }

    /// Whether the build can print the test
    pub fn supports(&self, kind: TestKind) -> bool {
        match kind {
            TestKind::PressureAdvance => self.pressure_advance,
            TestKind::Retraction => self.firmware_retraction,
            _ => true,
        }
    }
}

/// The settings a test changes in the machine, as they are (restored at the end), and the ones its
/// outcome is computed from
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Restore {
    /// `M900 K`
    pub pa_k: Option<f64>,
    /// `M207 S F Z` (mm, mm/s, mm)
    pub retract: Option<[f64; 3]>,
    /// `M200 S`
    pub volumetric: Option<bool>,
    /// `M200 L` (mm³/s, 0: none)
    pub flow_limit: Option<f64>,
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
        Restore {
            pa_k: r.has_feature("with-pressure-advance").then(|| r.scalar("DEFAULT_PRESSURE_ADVANCE_K").unwrap_or(0.5)),
            retract: r.has_feature("with-firmware-retraction").then_some(retract),
            volumetric: r.has_feature("with-volumetric-extrusion").then_some(true),
            flow_limit: r.has_feature("with-volumetric-extrusion").then_some(0.0),
            probe_z: r.has_feature("with-probe").then(|| r.vector("DEFAULT_PROBE_OFFSET_FU").get("z").copied().unwrap_or(0.0)),
            home_z: Some(r.vector("DEFAULT_HOME_OFFSET_FU").get("z").copied().unwrap_or(0.0)),
        }
    }

    /// With the values a report of `M503` has
    pub fn with_report(self, report: &Report) -> Restore {
        let word = |code: &str, w: char| report.get(code).and_then(|words| words.get(&w).copied()).filter(|v| v.is_finite());
        let retract = match (word("M207", 'S'), word("M207", 'F')) {
            (Some(s), Some(f)) => Some([s, f / 60.0, word("M207", 'Z').unwrap_or(0.0)]),
            _ => self.retract,
        };
        Restore {
            pa_k: word("M900", 'K').or(self.pa_k),
            retract,
            volumetric: word("M200", 'S').map(|s| s != 0.0).or(self.volumetric),
            flow_limit: word("M200", 'L').or(self.flow_limit),
            probe_z: word("M851", 'Z').or(self.probe_z),
            home_z: word("M206", 'Z').or(self.home_z),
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
    /// What turns the heaters and the fan off: what the machine has ([off_commands])
    pub off: Vec<String>,
}

impl Plan {
    /// The lines to send: no comments, no blank lines
    pub fn commands(&self) -> Vec<String> {
        command_lines(&self.gcode)
    }

    /// What a cancelled print sends: the motion stopped (`M410`: the queued moves dropped), the
    /// heaters and the fan off, and what the test changed restored
    pub fn cancel_commands(&self) -> Vec<String> {
        let restore = self.gcode.split_once("; restore\n").map(|(_, rest)| command_lines(rest)).unwrap_or_default();
        std::iter::once("M410".to_string()).chain(self.off.iter().cloned()).chain(restore).collect()
    }
}

/// What turns the heaters and the fan of the test off, only what the build has (a command it
/// does not know would stop the stream): the hot-end that printed, the bed, the chamber when the
/// test heated it, the layer fan
fn off_commands(m: &Machine, c: &Common) -> Vec<String> {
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

/// The cross-section of a line (mm², Slic3r's: a rectangle with round sides)
fn line_area(width: f64, height: f64) -> f64 {
    if width > height { (width - height) * height + PI * height * height / 4.0 } else { PI * width * width / 4.0 }
}

/// Writes the G-code, keeping the position, the time and the filament
struct Writer<'a> {
    m: &'a Machine,
    c: &'a Common,
    gcode: String,
    commands: usize,
    pos: [f64; 3],
    feed: f64,
    retracted: bool,
    time_s: f64,
    heat_s: f64,
    filament: f64,
    top: f64,
}

impl<'a> Writer<'a> {
    fn new(m: &'a Machine, c: &'a Common) -> Self {
        Writer { m, c, gcode: String::new(), commands: 0, pos: [m.min[0], m.min[1], 10.0], feed: 0.0, retracted: false, time_s: 0.0, heat_s: 0.0, filament: 0.0, top: 0.0 }
    }

    fn cmd(&mut self, text: impl AsRef<str>) {
        self.gcode.push_str(text.as_ref());
        self.gcode.push('\n');
        self.commands += 1;
    }

    fn comment(&mut self, text: impl AsRef<str>) {
        self.gcode.push_str("; ");
        self.gcode.push_str(text.as_ref());
        self.gcode.push('\n');
    }

    /// The time of a move of `d` mm at `v` mm/s, from and to a stop (a trapezoid)
    fn move_time(&self, d: f64, v: f64) -> f64 {
        let a = self.m.accel;
        if d * a >= v * v { d / v + v / a } else { 2.0 * (d / a).sqrt() }
    }

    fn f(&mut self, speed: f64) -> String {
        if (speed - self.feed).abs() < 1e-9 {
            return String::new();
        }
        self.feed = speed;
        format!(" F{}", gcode_number(speed * 60.0))
    }

    fn retract(&mut self) {
        if self.retracted {
            return;
        }
        match self.m.firmware_retraction {
            true => self.cmd("G10"),
            false => {
                let (r, v) = (self.c.retract, self.c.retract_speed);
                self.cmd(format!("G1 E-{} F{}", gcode_number(r), gcode_number(v * 60.0)));
                self.feed = v;
            }
        }
        self.time_s += self.c.retract / self.c.retract_speed.max(1.0);
        self.retracted = true;
    }

    fn unretract(&mut self) {
        if !self.retracted {
            return;
        }
        match self.m.firmware_retraction {
            true => self.cmd("G11"),
            false => {
                let (r, v) = (self.c.retract, self.c.retract_speed);
                self.cmd(format!("G1 E{} F{}", gcode_number(r), gcode_number(v * 60.0)));
                self.feed = v;
            }
        }
        self.time_s += self.c.retract / self.c.retract_speed.max(1.0);
        self.retracted = false;
    }

    /// To Z (mm), at the travel speed of Z
    fn z(&mut self, z: f64) {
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
    fn travel(&mut self, x: f64, y: f64) {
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
    fn line(&mut self, x: f64, y: f64, width: f64, height: f64, speed: f64, flow: f64) {
        let d = (x - self.pos[0]).hypot(y - self.pos[1]);
        if d < 1e-6 {
            return;
        }
        self.unretract();
        let filament_area = PI * self.c.filament * self.c.filament / 4.0;
        let e = d * line_area(width, height) * flow / filament_area;
        let f = self.f(speed);
        self.cmd(format!("G1 X{} Y{} E{}{f}", gcode_number(x), gcode_number(y), gcode_number(e)));
        self.time_s += self.move_time(d, speed);
        self.filament += e;
        self.pos[0] = x;
        self.pos[1] = y;
        self.top = self.top.max(self.pos[2]);
    }

    /// The layer fan (%), when the machine has it
    fn fan(&mut self, percent: f64) {
        if !self.m.fan {
            return;
        }
        match percent > 0.0 {
            true => self.cmd(format!("M106 S{}", (percent.clamp(0.0, 100.0) * 2.55).round())),
            false => self.cmd("M107"),
        }
    }

    /// A closed rectangle, from its first corner
    fn rect(&mut self, lo: [f64; 2], hi: [f64; 2], width: f64, height: f64, speed: f64, flow: f64) {
        self.travel(lo[0], lo[1]);
        for [x, y] in [[hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]], [lo[0], lo[1]]] {
            self.line(x, y, width, height, speed, flow);
        }
    }

    /// Concentric rectangles (the outline of the area: the line centers half a width inside),
    /// inwards until the area is full
    fn concentric(&mut self, lo: [f64; 2], hi: [f64; 2], width: f64, height: f64, speed: f64, flow: f64) {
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
    fn solid(&mut self, lo: [f64; 2], hi: [f64; 2], along_x: bool, width: f64, height: f64, speed: f64) {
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
    fn layer(&mut self, i: usize, z: f64) {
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
fn grid(m: &Machine, n: usize, size: [f64; 2], gap: [f64; 2]) -> Result<Vec<[f64; 2]>, String> {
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

/// Generates a calibration test for the machine
pub fn plan(m: &Machine, c: &Common, setup: &TestSetup, restore: &Restore) -> Result<Plan, String> {
    c.check()?;
    setup.check()?;
    if !m.supports(setup.kind) {
        return Err(crate::t!("This build lacks {feature}.", feature = setup.kind.needs().unwrap_or_default()));
    }
    if c.extruder >= m.extruders.max(1) {
        return Err(crate::t!("This build has no extruder T{n}.", n = c.extruder));
    }
    let mut w = Writer::new(m, c);
    let values = setup.series.values();
    let kind = setup.kind;
    let first_temp = match kind {
        TestKind::Temperature => values[0],
        _ => c.hot_end,
    };
    w.comment(format!("Printhor Studio calibration test: {} ({})", kind.label(), setup.variable.label()));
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
    end(&mut w, setup, restore, &off);
    // The bed and the chamber heat together
    let bed = if m.hot_bed { (c.bed - 25.0).max(0.0) / BED_RATE } else { 0.0 };
    let chamber = if m.chamber { (c.chamber - 25.0).max(0.0) / CHAMBER_RATE } else { 0.0 };
    let heat_s = w.heat_s + bed.max(chamber) + (first_temp - 150.0).max(0.0) / HOT_END_RATE;
    Ok(Plan { gcode: w.gcode, commands: w.commands, print_s: w.time_s, heat_s, filament_mm: w.filament, height, results, prime, off })
}

/// Heats, homes (and levels), and purges the nozzle along the front edge (PrusaSlicer's intro line)
fn start(w: &mut Writer, hot_end: f64, max_flow: bool) -> [[f64; 2]; 2] {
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
        // The E words are filament lengths
        w.cmd("M200 S0");
        if max_flow {
            // No flow limit: the test finds it
            w.cmd("M200 L0");
        }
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
    [[x0, y - widest / 2.0], [x, y + widest / 2.0]]
}

/// The width of a line of `height` whose cross-section is `area` (the inverse of [line_area])
fn line_width(area: f64, height: f64) -> f64 {
    let round = PI * height * height / 4.0;
    match area > round {
        true => (area - round) / height + height,
        false => (4.0 * area / PI).sqrt(),
    }
}

/// Lifts, presents the bed, turns everything off (`off`) and restores what the test changed
fn end(w: &mut Writer, setup: &TestSetup, restore: &Restore, off: &[String]) {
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
    match setup.kind {
        TestKind::PressureAdvance => {
            if let Some(k) = restore.pa_k {
                w.cmd(format!("M900 K{}", gcode_number(k)));
            }
        }
        TestKind::Retraction => {
            if let Some([s, f, z]) = restore.retract {
                w.cmd(format!("M207 S{} F{} Z{}", gcode_number(s), gcode_number(f * 60.0), gcode_number(z)));
            }
        }
        _ => {}
    }
    w.cmd("M221 S100");
    if m.volumetric {
        let on = restore.volumetric.unwrap_or(true);
        match setup.kind {
            TestKind::MaxFlow => w.cmd(format!("M200 S{} L{}", on as u8, gcode_number(restore.flow_limit.unwrap_or(0.0)))),
            _ => w.cmd(format!("M200 S{}", on as u8)),
        }
    }
}

/// The tab that marks the first result: a small square in front of it, on the first layer
fn tab(w: &mut Writer, result: [f64; 2]) {
    let c = w.c;
    let lo = [result[0], result[1] - TAB - 2.0];
    w.concentric(lo, [lo[0] + TAB, lo[1] + TAB], c.width, c.layer, c.first_layer_speed, 1.0);
}

fn results(values: &[f64], corners: &[[f64; 2]], size: [f64; 2]) -> Vec<TestResult> {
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
        w.concentric(*lo, [lo[0] + size[0], lo[1] + size[1]], c.width, z, c.first_layer_speed, 1.0);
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
    Ok(results(values, &corners, size))
}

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
                w.line(x, lo[1] + 2.0 * a, c.width, c.layer, speed, 1.0);
            }
        }
    }
    Ok(results(values, &corners, size))
}

fn retraction(w: &mut Writer, setup: &TestSetup, values: &[f64], restore: &Restore) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let pillar = 4.0;
    let span = 20.0;
    let size = [2.0 * pillar + span, pillar];
    let corners = grid(w.m, values.len(), size, [8.0, 8.0])?;
    let [length, speed, _] = restore.retract.unwrap_or([c.retract, c.retract_speed, 0.0]);
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(w, corners[0]);
        }
        let print = if layer == 0 { c.first_layer_speed } else { c.speed };
        for (i, (lo, v)) in corners.iter().zip(values).enumerate() {
            let (s, f) = match setup.variable {
                Variable::RetractSpeed => (length, *v),
                _ => (*v, speed),
            };
            w.comment(format!("result {}: {} {}", i + 1, setup.variable.label(), gcode_number(*v)));
            // The retraction of the travel between its pillars (the strings to look at). A
            // recover gives back what its retraction took, whatever M207 says by then
            w.cmd(format!("M207 S{} F{}", gcode_number(s), gcode_number(f * 60.0)));
            w.time_s += s / f.max(1.0);
            for x in [lo[0], lo[0] + pillar + span] {
                // Two walls: a pillar
                for p in 0..2 {
                    let inset = c.width * (0.5 + p as f64);
                    w.rect([x + inset, lo[1] + inset], [x + pillar - inset, lo[1] + pillar - inset], c.width, c.layer, print, 1.0);
                }
            }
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
    Ok(results(values, &corners, size))
}

/// What the best result of a test changes in the configuration
#[derive(Clone, Debug, PartialEq)]
pub enum ConfigChange {
    /// A scalar parameter
    Scalar(&'static str, f64),
    /// One axis of a vector parameter
    Axis(&'static str, &'static str, f64),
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
        (TestKind::MaxFlow, _) => Outcome {
            commands: match m.volumetric {
                true => save(vec![format!("M200 L{v}")]),
                false => Vec::new(),
            },
            config: None,
            slicer: crate::t!("Maximum volumetric speed {value} mm\u{b3}/s in the filament settings of the slicer.", value = gcode_number((value * 0.9 * 10.0).round() / 10.0)),
        },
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
            firmware_retraction: true,
            pressure_advance: true,
            mesh: false,
            probe: true,
        }
    }

    fn restore() -> Restore {
        Restore { pa_k: Some(0.05), retract: Some([0.8, 35.0, 0.0]), volumetric: Some(true), flow_limit: Some(12.0), probe_z: Some(-1.5), home_z: Some(0.0) }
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
                        // E in filament lengths, the volumetric extrusion back as it was
                        assert!(p.gcode.contains("M200 S0\n") && p.gcode.ends_with("M200 S1\n") || p.gcode.ends_with("M200 S1 L12\n"), "{kind:?}");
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
    /// of 1.75 mm filament then 40 mm with 12.5 mm (the same plastic with another filament)
    #[test]
    fn every_test_purges_as_prusaslicer() {
        let m = machine();
        for filament in [1.75, 2.85] {
            let c = Common { filament, ..Common::default() };
            for kind in TestKind::ALL {
                let p = plan(&m, &c, &kind.default_setup(&c), &restore()).unwrap();
                let purge: Vec<&str> = p.gcode.lines().skip_while(|l| !l.contains("purge (intro line)")).filter(|l| l.starts_with("G1 X")).take(2).collect();
                assert!(p.gcode.contains("G0 Z0.2"), "{kind:?}");
                let words = |l: &str, k: char| l.split_whitespace().find_map(|w| w.strip_prefix(k)).and_then(|v| v.parse::<f64>().ok()).unwrap();
                let scale = (1.75 / filament) * (1.75 / filament);
                for (line, (x, e)) in purge.iter().zip([(70.0, 9.0), (110.0, 12.5)]) {
                    assert!((words(line, 'X') - x).abs() < 1e-6 && words(line, 'Y') == 4.0, "{kind:?}: {line}");
                    assert!((words(line, 'E') - e * scale).abs() < 0.01, "{kind:?} {filament}: {line}");
                }
                assert_eq!(p.prime[0][0], 10.0);
            }
        }
    }

    #[test]
    fn each_result_gets_its_value() {
        let (m, c) = (machine(), Common::default());
        let setup = TestKind::PressureAdvance.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        for k in setup.series.values() {
            assert!(p.gcode.contains(&format!("M900 K{}\n", gcode_number(k))), "K{k}");
        }
        assert!(p.gcode.ends_with("M221 S100\nM200 S1\n") && p.gcode.contains("M900 K0.05\nM221"), "{}", &p.gcode[p.gcode.len() - 200..]);
        assert_eq!(p.cancel_commands(), ["M410", "M104 S0", "M140 S0", "M107", "M900 K0.05", "M221 S100", "M200 S1"]);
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
        assert!(p.gcode.contains("M200 L0\n") && p.gcode.ends_with("M200 S1 L12\n"));
        // The temperature tower waits for each segment, heating or cooling
        let setup = TestKind::Temperature.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        assert!(p.gcode.contains("M109 S220\n") && p.gcode.contains("M109 R215\n") && p.gcode.contains("M109 R200\n"));
    }

    #[test]
    fn what_the_build_lacks_is_not_printed() {
        let c = Common::default();
        let mut m = machine();
        m.firmware_retraction = false;
        m.pressure_advance = false;
        assert!(plan(&m, &c, &TestKind::Retraction.default_setup(&c), &restore()).is_err());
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
        assert_eq!(p.cancel_commands(), ["M410", "M104 S0", "M221 S100"]);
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
        assert_eq!(&p.cancel_commands()[..5], ["M410", "M104 T1 S0", "M140 S0", "M141 S0", "M107"]);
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
    }
}
