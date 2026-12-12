//! The laser focus test (`with-laser-or-spindle`): a row of short cuts (lines burned at the same
//! power and speed, one pass each), each with the focus at a Z offset from the surface of the
//! material. The thinnest, sharpest, darkest cut is the one with the focus on the surface: its
//! offset corrects the height of the tool ([HeightOffset]), so that the G-code Z is the height of
//! the focus (the surface of a sheet of `thickness` mm at Z`thickness`):
//! - the laser of an FDM machine (the tool after the extruders, `T1` with one): its tool offset
//!   `M218 Z` (from the probe, or from the nozzle without one);
//! - a laser engraver with a probe: the probe offset `M851 Z` (from the tip of the tool: the focus);
//! - a laser engraver without one: the home offset `M206 Z`.
//!
//! The cuts go at the origin (X0 Y0: a sheet in the corner of the bed) or at the center of the bed
//! ([LaserZone]), in the frame of the laser (its tip, the focus). Nothing heats: the machine homes,
//! goes up, and cuts with the dynamic power (`M4`: the power follows the speed, the same energy per
//! millimeter while the head accelerates), off between the cuts (`M5`; the rapids never fire). The
//! first cut is marked with a square in front of it, the one at the current height (offset 0) with
//! a dash beyond it.
//!
//! The laser power test: a row of small squares burned at the same speed with the focus on the
//! surface, each at a power. The first one that falls out cuts through the material; the darkness
//! of the others is the one each power engraves at that speed (no setting of the firmware: the
//! power of the CAM).

use crate::console::Report;
use crate::print_tests::{ConfigChange, Outcome, Part, Series, TestResult, command_lines};
use crate::settings::gcode_number;
use crate::spec::ResolvedSpec;
use serde::{Deserialize, Serialize};

/// The id of the test (its section, its mark of done) and the tag of its print on the console
pub const LASER_FOCUS_ID: &str = "laser-focus";
/// The id of the laser power test
pub const LASER_POWER_ID: &str = "laser-power";

/// The square that marks the first cut (mm), in front of it at this distance (mm)
const MARK: f64 = 3.0;
const MARK_GAP: f64 = 2.0;
/// The dash beyond the cut at the current height (offset 0): its distance and its length (mm)
const DASH_GAP: f64 = 2.0;
const DASH: f64 = 2.0;
/// From the origin to the cuts, when they go at the origin (mm)
const ORIGIN_MARGIN: f64 = 5.0;
/// Where the head ends (and goes on a cancel), from the left and back edges of the reach (mm): the
/// bed presented
const PARK_MARGIN: f64 = 10.0;
/// Up to above the highest cut before going over the first one (mm)
pub(crate) const APPROACH: f64 = 5.0;
/// Up from the highest cut at the end, and on a cancel (mm)
pub(crate) const LIFT: f64 = 10.0;
/// The speed of Z (mm/s)
pub(crate) const Z_SPEED: f64 = 10.0;
/// The nozzle of an FDM machine stays this much above the surface of the material (mm)
pub(crate) const NOZZLE_CLEARANCE: f64 = 1.0;
/// The sheet of material drawn under the cuts: this much around them (mm)
const SHEET_MARGIN: f64 = 5.0;
/// The Z offsets the test takes (mm)
const OFFSET_RANGE: (f64, f64) = (-10.0, 10.0);

/// Where the cuts go
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum LaserZone {
    /// From the origin (X0 Y0), a few millimeters in: a sheet in the corner of the bed
    Origin,
    /// Centered on the bed
    Center,
}

impl LaserZone {
    pub const ALL: [LaserZone; 2] = [LaserZone::Origin, LaserZone::Center];

    pub fn id(&self) -> &'static str {
        match self {
            LaserZone::Origin => "origin",
            LaserZone::Center => "center",
        }
    }

    pub fn from_id(id: &str) -> Option<LaserZone> {
        LaserZone::ALL.into_iter().find(|z| z.id() == id)
    }

    pub fn label(&self) -> String {
        match self {
            LaserZone::Origin => crate::t!("At the origin (X0 Y0)"),
            LaserZone::Center => crate::t!("At the center of the bed"),
        }
    }
}

/// The settings of the test
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LaserSetup {
    pub zone: LaserZone,
    /// The offsets of the focus from the surface of the material (mm), a cut each
    pub series: Series,
    /// The thickness of the material (mm): its surface at that G-code Z
    pub thickness: f64,
    /// The power of the cuts (%, the `S` of `M4` over 255)
    pub power: f64,
    /// The speed of the cuts (mm/s)
    pub speed: f64,
    /// The length of each cut and the distance between them (mm)
    pub length: f64,
    pub spacing: f64,
    /// The travel speed (mm/s)
    pub travel: f64,
}

/// From 2 mm below the surface to 2 mm above it, every 0.5 mm, on a sheet of 3 mm (plywood)
impl Default for LaserSetup {
    fn default() -> Self {
        LaserSetup {
            zone: LaserZone::Origin,
            series: Series { start: -2.0, step: 0.5, count: 9 },
            thickness: 3.0,
            power: 60.0,
            speed: 20.0,
            length: 20.0,
            spacing: 5.0,
            travel: 100.0,
        }
    }
}

/// The `S` word of a power (%: 0-255; 90 % is S230, not S229: 2.55 is not exact in binary)
pub(crate) fn s_word(power: f64) -> f64 {
    (power.clamp(0.0, 100.0) * 255.0 / 100.0).round()
}

impl LaserSetup {
    /// The `S` word of the power (0-255)
    pub fn s_word(&self) -> f64 {
        s_word(self.power)
    }

    /// What does not make sense, if anything
    pub fn check(&self) -> Result<(), String> {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        if self.series.count < 2 || self.series.count > 15 {
            return Err(crate::t!("From 2 to 15 results."));
        }
        let (lo, hi) = OFFSET_RANGE;
        if self.series.values().iter().any(|v| !ok(*v, lo - 1e-9, hi + 1e-9)) {
            return Err(crate::t!("Every value must be between {lo} and {hi} {unit}.", lo = gcode_number(lo), hi = gcode_number(hi), unit = "mm"));
        }
        if !ok(self.thickness, 0.0, 100.0) {
            return Err(crate::t!("The thickness of the material is out of range (0-100 mm)."));
        }
        if !ok(self.power, 1.0, 100.0) {
            return Err(crate::t!("The power of the laser is out of range (1-100%)."));
        }
        if !ok(self.speed, 1.0, 300.0) || !ok(self.travel, 5.0, 500.0) {
            return Err(crate::t!("A speed is out of range."));
        }
        if !ok(self.length, 5.0, 100.0) || !ok(self.spacing, 1.0, 30.0) {
            return Err(crate::t!("The length of the cuts (5-100 mm) or the distance between them (1-30 mm) is out of range."));
        }
        Ok(())
    }
}

/// The settings of the laser power test
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LaserPowerSetup {
    pub zone: LaserZone,
    /// The powers of the squares (%), a square each
    pub series: Series,
    /// The thickness of the material (mm): its surface, where the focus goes, at that G-code Z
    pub thickness: f64,
    /// The speed of the squares (mm/s)
    pub speed: f64,
    /// The side of each square and the distance between them (mm)
    pub size: f64,
    pub spacing: f64,
    /// The travel speed (mm/s)
    pub travel: f64,
}

/// From 10 to 90 %, every 10 %, on a sheet of 3 mm (plywood)
impl Default for LaserPowerSetup {
    fn default() -> Self {
        LaserPowerSetup {
            zone: LaserZone::Origin,
            series: Series { start: 10.0, step: 10.0, count: 9 },
            thickness: 3.0,
            speed: 20.0,
            size: 10.0,
            spacing: 4.0,
            travel: 100.0,
        }
    }
}

impl LaserPowerSetup {
    /// What does not make sense, if anything
    pub fn check(&self) -> Result<(), String> {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        if self.series.count < 2 || self.series.count > 15 {
            return Err(crate::t!("From 2 to 15 results."));
        }
        if self.series.values().iter().any(|v| !ok(*v, 1.0 - 1e-9, 100.0 + 1e-9)) {
            return Err(crate::t!("Every value must be between {lo} and {hi} {unit}.", lo = 1, hi = 100, unit = "%"));
        }
        if !ok(self.thickness, 0.0, 100.0) {
            return Err(crate::t!("The thickness of the material is out of range (0-100 mm)."));
        }
        if !ok(self.speed, 1.0, 300.0) || !ok(self.travel, 5.0, 500.0) {
            return Err(crate::t!("A speed is out of range."));
        }
        if !ok(self.size, 3.0, 30.0) || !ok(self.spacing, 1.0, 30.0) {
            return Err(crate::t!("The side of the squares (3-30 mm) or the distance between them (1-30 mm) is out of range."));
        }
        Ok(())
    }
}

/// The offset the test corrects: the one that puts the focus at the G-code Z
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum HeightOffset {
    /// `M218 Z`: the laser of an FDM machine, from the probe (from the nozzle without one)
    Tool,
    /// `M851 Z`: the probe of a laser engraver, from the tip of the tool (the focus)
    Probe,
    /// `M206 Z`: the home offset of a laser engraver without a probe
    Home,
}

impl HeightOffset {
    /// The command that sets it (and reports it, `M503`)
    pub fn code(&self) -> &'static str {
        match self {
            HeightOffset::Tool => "M218",
            HeightOffset::Probe => "M851",
            HeightOffset::Home => "M206",
        }
    }

    pub fn label(&self) -> String {
        match self {
            HeightOffset::Tool => crate::t!("The tool offset of the laser (M218 Z)"),
            HeightOffset::Probe => crate::t!("The probe offset (M851 Z)"),
            HeightOffset::Home => crate::t!("The home offset (M206 Z)"),
        }
    }

    /// The build-time parameter that holds it (its Z)
    pub fn param(&self) -> &'static str {
        match self {
            HeightOffset::Tool => "DEFAULT_LASER_SPINDLE_OFFSET_FU",
            HeightOffset::Probe => "DEFAULT_PROBE_OFFSET_FU",
            HeightOffset::Home => "DEFAULT_HOME_OFFSET_FU",
        }
    }
}

/// The machine of the configuration, as the test needs it
#[derive(Clone, Debug, PartialEq)]
pub struct LaserMachine {
    /// The bed: the world size box (G-code coordinates)
    pub bed_min: [f64; 3],
    pub bed_max: [f64; 3],
    /// The travel (G-code coordinates of the nozzle on an FDM machine, of the laser otherwise)
    pub travel_min: [f64; 3],
    pub travel_max: [f64; 3],
    /// The acceleration of X and Y (mm/s², the time estimate)
    pub accel: f64,
    /// The laser is a tool of an FDM machine: its index (`T<n>`, after the extruders)
    pub tool: Option<usize>,
    /// `with-probe`
    pub probe: bool,
}

impl LaserMachine {
    /// `None` without a laser (`with-laser-or-spindle`)
    pub fn of(r: &ResolvedSpec) -> Option<LaserMachine> {
        if !r.has_feature("with-laser-or-spindle") {
            return None;
        }
        let layout = r.geometry_layout();
        let accel = r.vector("DEFAULT_MAX_ACCEL_PS");
        let xy_accel = ["x", "y"].iter().filter_map(|a| accel.get(*a).copied()).fold(f64::INFINITY, f64::min);
        let extruders = r.extruders();
        Some(LaserMachine {
            bed_min: layout.box_min(),
            bed_max: layout.box_max(),
            travel_min: layout.travel_min(),
            travel_max: layout.travel_max(),
            accel: if xy_accel.is_finite() && xy_accel > 0.0 { xy_accel } else { 1000.0 },
            tool: (extruders > 0).then(|| crate::verify::laser_spindle_tool(extruders)),
            probe: r.has_feature("with-probe"),
        })
    }

    /// The offset the test corrects
    pub fn height_offset(&self) -> HeightOffset {
        match (self.tool, self.probe) {
            (Some(_), _) => HeightOffset::Tool,
            (None, true) => HeightOffset::Probe,
            (None, false) => HeightOffset::Home,
        }
    }

    /// The G-code coordinates of the tip of the laser minus those of the nozzle: its offset plus
    /// the probe's (it is from the probe) on an FDM machine; none when the laser is the tool of the
    /// machine
    pub(crate) fn frame_shift(&self, offsets: &LaserOffsets) -> [f64; 3] {
        if self.tool.is_none() {
            return [0.0; 3];
        }
        let tool = offsets.tool.unwrap_or([0.0; 3]);
        let probe = offsets.probe.filter(|_| self.probe).unwrap_or([0.0; 3]);
        std::array::from_fn(|i| tool[i] + probe[i])
    }

    /// The bed within the travel (X, Y, Z: from, to): where the nozzle reaches on an FDM machine
    pub(crate) fn reachable(&self) -> ([f64; 3], [f64; 3]) {
        (std::array::from_fn(|i| self.bed_min[i].max(self.travel_min[i])), std::array::from_fn(|i| self.bed_max[i].min(self.travel_max[i])))
    }

    /// Where the tip of the laser reaches (G-code coordinates in its frame: from, to): over the bed
    /// with the machine within its travel (X, Y), where the nozzle reaches shifted by the frame of
    /// the laser (Z)
    pub fn reach(&self, offsets: &LaserOffsets) -> ([f64; 3], [f64; 3]) {
        let s = self.frame_shift(offsets);
        let (lo, hi) = self.reachable();
        let from = std::array::from_fn(|i| match i {
            2 => lo[2] + s[2],
            _ => self.bed_min[i].max(self.travel_min[i] + s[i]),
        });
        let to = std::array::from_fn(|i| match i {
            2 => hi[2] + s[2],
            _ => self.bed_max[i].min(self.travel_max[i] + s[i]),
        });
        (from, to)
    }
}

/// The offsets the test takes into account: the board's (`M503`), or the build defaults
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LaserOffsets {
    /// `M218 X Y Z`: the laser of an FDM machine
    pub tool: Option<[f64; 3]>,
    /// `M851 X Y Z`
    pub probe: Option<[f64; 3]>,
    /// `M206 Z`
    pub home_z: Option<f64>,
}

impl LaserOffsets {
    /// The build defaults
    pub fn of(r: &ResolvedSpec) -> LaserOffsets {
        let vector = |name: &str| {
            let v = r.vector(name);
            ["x", "y", "z"].map(|a| v.get(a).copied().unwrap_or(0.0))
        };
        LaserOffsets {
            tool: (r.has_feature("with-laser-or-spindle") && r.extruders() > 0).then(|| vector("DEFAULT_LASER_SPINDLE_OFFSET_FU")),
            probe: r.has_feature("with-probe").then(|| vector("DEFAULT_PROBE_OFFSET_FU")),
            home_z: Some(vector("DEFAULT_HOME_OFFSET_FU")[2]),
        }
    }

    /// The board's own offsets, from its report of `M503`: `None` where it reports nothing
    pub fn board(report: &Report) -> LaserOffsets {
        LaserOffsets::default().with_report(report)
    }

    /// With the values a report of `M503` has (`M218 T1 X Y Z`, `M851 X Y Z`, `M206 X Y Z`)
    pub fn with_report(self, report: &Report) -> LaserOffsets {
        let words = |code: &str| report.get(code).map(|w| ['X', 'Y', 'Z'].map(|k| w.get(&k).copied().filter(|v| v.is_finite())));
        let merge = |current: Option<[f64; 3]>, code: &str| match words(code) {
            Some(w) => {
                let base = current.unwrap_or([0.0; 3]);
                Some(std::array::from_fn(|i| w[i].unwrap_or(base[i])))
            }
            None => current,
        };
        LaserOffsets {
            tool: merge(self.tool, "M218"),
            probe: merge(self.probe, "M851"),
            home_z: words("M206").and_then(|w| w[2]).or(self.home_z),
        }
    }

    /// The Z of an offset, `None` when not known
    pub fn height(&self, offset: HeightOffset) -> Option<f64> {
        match offset {
            HeightOffset::Tool => self.tool.map(|o| o[2]),
            HeightOffset::Probe => self.probe.map(|o| o[2]),
            HeightOffset::Home => self.home_z,
        }
    }
}

/// The firmware of the board must have what the test sets: the laser tool of an FDM machine
/// (`M218`), the probe (`M851`). From its report of `M503`
pub fn check_board(m: &LaserMachine, report: &Report) -> Result<(), String> {
    let lacks = |feature: &str, code: &str| {
        crate::t!(
            "The firmware of the board lacks {feature} (its M503 does not report {code}): build and flash this configuration.",
            feature = feature,
            code = code
        )
    };
    if m.tool.is_some() && !report.contains_key("M218") {
        return Err(lacks("with-laser-or-spindle", "M218"));
    }
    if m.probe && !report.contains_key("M851") {
        return Err(lacks("with-probe", "M851"));
    }
    Ok(())
}

/// A generated laser focus test
#[derive(Clone, Debug, PartialEq)]
pub struct LaserPlan {
    pub gcode: String,
    /// The commands (lines that are not comments)
    pub commands: usize,
    /// The time of the cuts and the moves (s, the homing apart), estimated
    pub time_s: f64,
    /// The cuts, from the front left one: each a line along Y, from `min` to `max`
    pub results: Vec<TestResult>,
    /// The square in front of the first cut (from, to)
    pub marker: [[f64; 2]; 2],
    /// The dash beyond the cut at the current height (offset 0), when there is one (from, to)
    pub dash: Option<[[f64; 2]; 2]>,
    /// Where the laser reaches over the bed (X, Y: from, to)
    pub reach: [[f64; 2]; 2],
    /// The heights of the focus (G-code Z): the lowest and the highest cut
    pub z: [f64; 2],
    /// What turns the laser off
    pub off: Vec<String>,
    /// What a cancel does after the quick stop and the laser off: Z raised, the bed presented and,
    /// on an FDM machine, the nozzle selected again
    pub park: Vec<String>,
    /// What it burns (on the surface of the material) and the sheet under it, to draw it
    pub parts: Vec<Part>,
}

impl LaserPlan {
    /// The lines to send: no comments, no blank lines
    pub fn commands(&self) -> Vec<String> {
        command_lines(&self.gcode)
    }

    /// What a cancelled test sends: the motion stopped and the laser off at once (`M410`), the
    /// laser off (`M5`), Z raised, the head away and the nozzle selected again. Each command on its
    /// own: one refused (a move without homing) stops none of the next ones
    pub fn cancel_commands(&self) -> Vec<String> {
        std::iter::once("M410".to_string()).chain(self.off.iter().cloned()).chain(self.park.iter().cloned()).collect()
    }
}

/// The file name of the G-code of the test
pub fn file_name() -> String {
    format!("printhor-test-{LASER_FOCUS_ID}.gcode")
}

/// The file name of the G-code of the laser power test
pub fn power_file_name() -> String {
    format!("printhor-test-{LASER_POWER_ID}.gcode")
}

/// Writes the G-code, keeping the position and the time
struct Burner<'a> {
    m: &'a LaserMachine,
    /// The speed of the burned lines and of the rapids (mm/s)
    speed: f64,
    travel: f64,
    gcode: String,
    commands: usize,
    pos: [f64; 3],
    feed: f64,
    time_s: f64,
}

impl Burner<'_> {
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

    /// To Z (mm)
    fn z(&mut self, z: f64) {
        if (z - self.pos[2]).abs() < 1e-9 {
            return;
        }
        let f = self.f(Z_SPEED);
        self.cmd(format!("G0 Z{}{f}", gcode_number(z)));
        self.time_s += (z - self.pos[2]).abs() / Z_SPEED;
        self.pos[2] = z;
    }

    /// A rapid to X, Y (the laser never fires along it)
    fn travel(&mut self, x: f64, y: f64) {
        let d = (x - self.pos[0]).hypot(y - self.pos[1]);
        if d < 1e-6 {
            return;
        }
        let f = self.f(self.travel);
        self.cmd(format!("G0 X{} Y{}{f}", gcode_number(x), gcode_number(y)));
        self.time_s += self.move_time(d, self.travel);
        self.pos[0] = x;
        self.pos[1] = y;
    }

    /// Over X, Y with the focus at `z`: up first, down last
    fn at(&mut self, x: f64, y: f64, z: f64) {
        if z > self.pos[2] {
            self.z(z);
        }
        self.travel(x, y);
        self.z(z);
    }

    /// Burned lines through the points, from where the head is: the dynamic power on (`M4`, its
    /// `S` word), off after them (`M5`)
    fn burn(&mut self, points: &[[f64; 2]], s: f64) {
        self.cmd(format!("M4 S{}", gcode_number(s)));
        for [x, y] in points {
            let d = (x - self.pos[0]).hypot(y - self.pos[1]);
            let f = self.f(self.speed);
            self.cmd(format!("G1 X{} Y{}{f}", gcode_number(*x), gcode_number(*y)));
            self.time_s += self.move_time(d, self.speed);
            self.pos[0] = *x;
            self.pos[1] = *y;
        }
        self.cmd("M5");
    }
}

/// Where a block of cuts of `size` goes in a zone (its front left corner), within the reach of the
/// laser (`lo`, `hi`) when `checked`
fn place(m: &LaserMachine, zone: LaserZone, size: [f64; 2], lo: [f64; 3], hi: [f64; 3], checked: bool) -> Result<[f64; 2], String> {
    let corner = match zone {
        LaserZone::Origin => [ORIGIN_MARGIN, ORIGIN_MARGIN],
        LaserZone::Center => {
            // The center of the bed within the travel (the end-stops are often off the bed)
            let (a, b) = m.reachable();
            [(a[0] + b[0] - size[0]) / 2.0, (a[1] + b[1] - size[1]) / 2.0]
        }
    };
    let far = [corner[0] + size[0], corner[1] + size[1]];
    if checked && (corner[0] < lo[0] - 1e-9 || corner[1] < lo[1] - 1e-9 || far[0] > hi[0] + 1e-9 || far[1] > hi[1] + 1e-9) {
        return Err(crate::t!(
            "The laser reaches X{x0} to X{x1} and Y{y0} to Y{y1} over the bed: the cuts ({zone}) take X{a0} to X{a1} and Y{b0} to Y{b1}. Take the other zone, or fewer or shorter cuts.",
            x0 = gcode_number(lo[0]),
            x1 = gcode_number(hi[0]),
            y0 = gcode_number(lo[1]),
            y1 = gcode_number(hi[1]),
            zone = zone.label(),
            a0 = gcode_number(corner[0]),
            a1 = gcode_number(far[0]),
            b0 = gcode_number(corner[1]),
            b1 = gcode_number(far[1])
        ));
    }
    Ok(corner)
}

/// The focus from Z`low` to Z`high` within the reach of the laser (`lo`, `hi`): what is wrong, if
/// anything
fn check_focus(low: f64, high: f64, lo: [f64; 3], hi: [f64; 3]) -> Result<(), String> {
    if low < lo[2] - 1e-9 || high > hi[2] + 1e-9 {
        return Err(crate::t!(
            "The focus would go from Z{low} to Z{high}, and the laser reaches Z{min} to Z{max}: check the thickness of the material and the offsets.",
            low = gcode_number(low),
            high = gcode_number(high),
            min = gcode_number(lo[2]),
            max = gcode_number(hi[2])
        ));
    }
    Ok(())
}

/// Where the nozzle of an FDM machine goes down to with the focus at Z`low`, when it is less than
/// its clearance above the surface at Z`surface`
pub(crate) fn nozzle_too_low(m: &LaserMachine, offsets: &LaserOffsets, low: f64, surface: f64) -> Option<f64> {
    m.tool?;
    let nozzle = low - m.frame_shift(offsets)[2];
    (nozzle < surface + NOZZLE_CLEARANCE - 1e-9).then_some((nozzle * 100.0).round() / 100.0)
}

/// The start: the laser off, the machine homed, the laser of an FDM machine selected (the positions
/// are those of its tip from then on), and up to Z`up`
fn begin(w: &mut Burner, lo: [f64; 3], up: f64) {
    let n = gcode_number;
    w.cmd("M5");
    w.cmd("G90");
    w.cmd("G28");
    if let Some(tool) = w.m.tool {
        w.cmd(format!("T{tool}"));
    }
    // Where the homing left it is not known: up first, above every cut
    w.pos = [lo[0], lo[1], f64::NAN];
    w.cmd(format!("G0 Z{} F{}", n(up), n(Z_SPEED * 60.0)));
    w.pos[2] = up;
    w.feed = Z_SPEED;
}

/// The end: up from the highest cut (at Z`high`), the bed presented, the nozzle of an FDM machine
/// selected again. What turns the laser off, and what a cancel does after it
fn finish(w: &mut Burner, lo: [f64; 3], hi: [f64; 3], high: f64) -> (Vec<String>, Vec<String>) {
    let n = gcode_number;
    w.comment("end");
    w.z((high + LIFT).min(hi[2]));
    let park_xy = [(lo[0] + PARK_MARGIN).min(hi[0]), (hi[1] - PARK_MARGIN).max(lo[1])];
    w.travel(park_xy[0], park_xy[1]);
    let tool_back: Vec<String> = w.m.tool.map(|_| "T0".to_string()).into_iter().collect();
    for command in &tool_back {
        w.cmd(command);
    }
    w.cmd("M84");
    let off = vec!["M5".to_string()];
    let lift = (hi[2] - high).clamp(0.0, LIFT);
    let mut park = Vec::new();
    if lift > 0.0 {
        park.extend(["G91".to_string(), format!("G0 Z{} F{}", n(lift), n(Z_SPEED * 60.0)), "G90".to_string()]);
    }
    park.push(format!("G0 X{} Y{} F{}", n(park_xy[0]), n(park_xy[1]), n(w.travel * 60.0)));
    park.extend(tool_back);
    (off, park)
}

/// The sheet of material under a block of cuts (from, to), `thickness` thick, within the bed
fn sheet(m: &LaserMachine, from: [f64; 2], to: [f64; 2], thickness: f64) -> Part {
    let lo = [(from[0] - SHEET_MARGIN).max(m.bed_min[0]), (from[1] - SHEET_MARGIN).max(m.bed_min[1]), 0.0];
    let hi = [(to[0] + SHEET_MARGIN).min(m.bed_max[0]), (to[1] + SHEET_MARGIN).min(m.bed_max[1]), thickness];
    Part::Sheet { min: lo, max: hi }
}

/// A closed square (or rectangle) from its corner `a` to `b`, at Z`z`: the points of its outline
fn square_points(a: [f64; 2], b: [f64; 2], z: f64) -> Vec<[f64; 3]> {
    vec![[a[0], a[1], z], [b[0], a[1], z], [b[0], b[1], z], [a[0], b[1], z], [a[0], a[1], z]]
}

/// Generates the test for the machine, with its offsets (the board's, or the build defaults): the
/// frame of the laser of an FDM machine, the nozzle above the material
pub fn plan(m: &LaserMachine, setup: &LaserSetup, offsets: &LaserOffsets) -> Result<LaserPlan, String> {
    focus(m, setup, offsets, true)
}

/// What the focus test burns, to draw it, even when it cannot be burned (out of the reach of the
/// laser, the nozzle too low): an error only for settings that make no sense
pub fn preview(m: &LaserMachine, setup: &LaserSetup, offsets: &LaserOffsets) -> Result<LaserPlan, String> {
    focus(m, setup, offsets, false)
}

/// The focus test (`checked`: to burn it; else only to draw it)
fn focus(m: &LaserMachine, setup: &LaserSetup, offsets: &LaserOffsets, checked: bool) -> Result<LaserPlan, String> {
    setup.check()?;
    let values = setup.series.values();
    let (lo, hi) = m.reach(offsets);
    // The block: the cuts along Y from the front, side by side along X; the square of the first one
    // in front of it, the dash of the one at the current height beyond it
    let zero = values.iter().position(|v| v.abs() < 1e-9);
    let half = MARK / 2.0;
    let front = MARK + MARK_GAP;
    let back = if zero.is_some() { DASH_GAP + DASH } else { 0.0 };
    let size = [(values.len() - 1) as f64 * setup.spacing + MARK, front + setup.length + back];
    let corner = place(m, setup.zone, size, lo, hi, checked)?;
    // The heights of the focus: the surface plus each offset
    let zs: Vec<f64> = values.iter().map(|dz| setup.thickness + dz).collect();
    let low = zs.iter().copied().fold(f64::INFINITY, f64::min);
    let high = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if checked {
        check_focus(low, high, lo, hi)?;
    }
    // The nozzle of an FDM machine above the material, at the lowest cut
    if let Some(nozzle) = nozzle_too_low(m, offsets, low, setup.thickness).filter(|_| checked) {
        return Err(crate::t!(
            "The nozzle would go down to Z{nozzle}, less than {clearance} mm above the surface of the material (Z{surface}): the focus of the laser is not that far below the nozzle (its offset, M218 Z). Raise the lowest offset.",
            nozzle = gcode_number(nozzle),
            clearance = gcode_number(NOZZLE_CLEARANCE),
            surface = gcode_number(setup.thickness)
        ));
    }
    let n = gcode_number;
    let s = setup.s_word();
    let mut w = Burner { m, speed: setup.speed, travel: setup.travel, gcode: String::new(), commands: 0, pos: [lo[0], lo[1], hi[2]], feed: 0.0, time_s: 0.0 };
    w.comment(format!("Printhor Studio calibration test: {} ({})", crate::t!("Laser focus height"), crate::t!("Z offset")));
    w.comment(format!("{}: {} mm", crate::t!("Z offset"), values.iter().map(|v| n(*v)).collect::<Vec<_>>().join(", ")));
    w.comment(format!(
        "{}: Z{}; {}% (M4 S{}), {} mm/s; {}",
        crate::t!("Surface of the material"),
        n(setup.thickness),
        n(setup.power),
        n(setup.s_word()),
        n(setup.speed),
        setup.zone.label()
    ));
    begin(&mut w, lo, (high + APPROACH).min(hi[2]));
    let x0 = corner[0] + half;
    let (y0, y1) = (corner[1] + front, corner[1] + front + setup.length);
    let mut results = Vec::new();
    let marker = [[x0 - half, corner[1]], [x0 + half, corner[1] + MARK]];
    let mut dash = None;
    for (i, (dz, z)) in values.iter().zip(&zs).enumerate() {
        let x = x0 + i as f64 * setup.spacing;
        w.comment(format!("cut {}: Z offset {} (Z{})", i + 1, n(*dz), n(*z)));
        if i == 0 {
            // The square in front of the first cut, at its height
            let [a, b] = marker;
            w.at(a[0], a[1], *z);
            w.burn(&[[b[0], a[1]], [b[0], b[1]], [a[0], b[1]], [a[0], a[1]]], s);
        }
        w.at(x, y0, *z);
        w.burn(&[[x, y1]], s);
        if Some(i) == zero {
            // The dash beyond the cut at the current height
            let (d0, d1) = (y1 + DASH_GAP, y1 + DASH_GAP + DASH);
            w.at(x, d0, *z);
            w.burn(&[[x, d1]], s);
            dash = Some([[x, d0], [x, d1]]);
        }
        results.push(TestResult { index: i, value: *dz, min: [x, y0], max: [x, y1], z: None });
    }
    // Up, the bed presented; the nozzle selected again
    let (off, park) = finish(&mut w, lo, hi, high);
    // What it burns, on the surface of the sheet
    let t = setup.thickness;
    let mut parts = vec![sheet(m, corner, [corner[0] + size[0], corner[1] + size[1]], t), Part::Cut { points: square_points(marker[0], marker[1], t), result: None }];
    for r in &results {
        parts.push(Part::Cut { points: vec![[r.min[0], r.min[1], t], [r.max[0], r.max[1], t]], result: Some(r.index) });
    }
    if let (Some([a, b]), Some(i)) = (dash, zero) {
        parts.push(Part::Cut { points: vec![[a[0], a[1], t], [b[0], b[1], t]], result: Some(i) });
    }
    Ok(LaserPlan {
        gcode: w.gcode,
        commands: w.commands,
        time_s: w.time_s,
        results,
        marker,
        dash,
        reach: [[lo[0], lo[1]], [hi[0], hi[1]]],
        z: [low, high],
        off,
        park,
        parts,
    })
}

/// Generates the laser power test for the machine, with its offsets (the board's, or the build
/// defaults): a row of squares with the focus on the surface, each at a power, the first one
/// marked with a small square in front of it (burned at the highest power)
pub fn power_plan(m: &LaserMachine, setup: &LaserPowerSetup, offsets: &LaserOffsets) -> Result<LaserPlan, String> {
    power(m, setup, offsets, true)
}

/// What the laser power test burns, to draw it, even when it cannot be burned (see [preview])
pub fn power_preview(m: &LaserMachine, setup: &LaserPowerSetup, offsets: &LaserOffsets) -> Result<LaserPlan, String> {
    power(m, setup, offsets, false)
}

/// The laser power test (`checked`: to burn it; else only to draw it)
fn power(m: &LaserMachine, setup: &LaserPowerSetup, offsets: &LaserOffsets, checked: bool) -> Result<LaserPlan, String> {
    setup.check()?;
    let values = setup.series.values();
    let (lo, hi) = m.reach(offsets);
    let count = values.len() as f64;
    let front = MARK + MARK_GAP;
    let size = [count * setup.size + (count - 1.0) * setup.spacing, front + setup.size];
    let corner = place(m, setup.zone, size, lo, hi, checked)?;
    // The focus on the surface
    let z = setup.thickness;
    if checked {
        check_focus(z, z, lo, hi)?;
    }
    if let Some(nozzle) = nozzle_too_low(m, offsets, z, z).filter(|_| checked) {
        return Err(crate::t!(
            "The nozzle would go down to Z{nozzle}, less than {clearance} mm above the surface of the material (Z{surface}): the focus of the laser is not that far below the nozzle (its offset, M218 Z).",
            nozzle = gcode_number(nozzle),
            clearance = gcode_number(NOZZLE_CLEARANCE),
            surface = gcode_number(z)
        ));
    }
    let n = gcode_number;
    let mut w = Burner { m, speed: setup.speed, travel: setup.travel, gcode: String::new(), commands: 0, pos: [lo[0], lo[1], hi[2]], feed: 0.0, time_s: 0.0 };
    w.comment(format!("Printhor Studio calibration test: {} ({})", crate::t!("Laser power"), crate::t!("Power")));
    w.comment(format!("{}: {} %", crate::t!("Power"), values.iter().map(|v| n(*v)).collect::<Vec<_>>().join(", ")));
    w.comment(format!("{}: Z{}; {} mm/s; {}", crate::t!("Surface of the material"), n(z), n(setup.speed), setup.zone.label()));
    begin(&mut w, lo, (z + APPROACH).min(hi[2]));
    let marker = [corner, [corner[0] + MARK, corner[1] + MARK]];
    let strongest = values.iter().copied().fold(0.0, f64::max);
    let y0 = corner[1] + front;
    let mut results = Vec::new();
    for (i, power) in values.iter().enumerate() {
        let x = corner[0] + i as f64 * (setup.size + setup.spacing);
        w.comment(format!("square {}: {}%", i + 1, n(*power)));
        if i == 0 {
            // The square in front of the first one
            let [a, b] = marker;
            w.at(a[0], a[1], z);
            w.burn(&[[b[0], a[1]], [b[0], b[1]], [a[0], b[1]], [a[0], a[1]]], s_word(strongest));
        }
        let (a, b) = ([x, y0], [x + setup.size, y0 + setup.size]);
        w.at(a[0], a[1], z);
        w.burn(&[[b[0], a[1]], [b[0], b[1]], [a[0], b[1]], [a[0], a[1]]], s_word(*power));
        results.push(TestResult { index: i, value: *power, min: a, max: b, z: None });
    }
    let (off, park) = finish(&mut w, lo, hi, z);
    let mut parts = vec![sheet(m, corner, [corner[0] + size[0], corner[1] + size[1]], z), Part::Cut { points: square_points(marker[0], marker[1], z), result: None }];
    parts.extend(results.iter().map(|r| Part::Cut { points: square_points(r.min, r.max, z), result: Some(r.index) }));
    Ok(LaserPlan {
        gcode: w.gcode,
        commands: w.commands,
        time_s: w.time_s,
        results,
        marker,
        dash: None,
        reach: [[lo[0], lo[1]], [hi[0], hi[1]]],
        z: [z, z],
        off,
        park,
        parts,
    })
}

/// What the best square says: its power at the speed of the test, for the CAM (no setting of the
/// firmware)
pub fn power_outcome(setup: &LaserPowerSetup, value: f64) -> Outcome {
    Outcome {
        commands: Vec::new(),
        config: None,
        slicer: crate::t!(
            "{power}% at {speed} mm/s on this material: the power and speed of the CAM (LightBurn, LaserGRBL...). To cut through, the first square that falls out; to engrave, the one with the mark wanted.",
            power = gcode_number(value),
            speed = gcode_number(setup.speed)
        ),
    }
}

/// What the best cut says: the offset of the height corrected (on the board, `M500`, and in the
/// configuration), so that the focus is at the G-code Z. `value`: the offset of the best cut (the
/// focus was there, from the surface, when the G-code put it on the surface)
pub fn outcome(m: &LaserMachine, setup: &LaserSetup, value: f64, offsets: &LaserOffsets) -> Outcome {
    let surface = gcode_number(setup.thickness);
    if value.abs() < 1e-9 {
        return Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("The focus is already on the surface at Z{surface}: nothing to change.", surface = surface),
        };
    }
    let round = |v: f64| (v * 1e4).round() / 1e4 + 0.0;
    let which = m.height_offset();
    let current = offsets.height(which).unwrap_or(0.0);
    let z = round(match which {
        // The tip of the laser is `value` lower than the offset says (a cut at +1 mm was the best:
        // the G-code had to put it 1 mm higher)
        HeightOffset::Tool => current - value,
        // The probe is `value` higher above the focus than its offset says
        HeightOffset::Probe => crate::verify::probe_z_after_paper(current, value),
        // logical = native + offset: the focus on the surface at the G-code Z
        HeightOffset::Home => current - value,
    });
    let command = match (which, m.tool) {
        (HeightOffset::Tool, Some(tool)) => format!("M218 T{tool} Z{}", gcode_number(z)),
        _ => format!("{} Z{}", which.code(), gcode_number(z)),
    };
    Outcome {
        commands: vec![command, "M500".to_string()],
        config: Some(ConfigChange::Axis(which.param(), "z", z)),
        slicer: crate::t!(
            "Then Z{surface} puts the focus on the surface of this material. Print the test again to check it: the best cut is then the one at 0, with the dash beyond it.",
            surface = surface
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A laser engraver of 220 × 220 × 100 mm, without a probe
    fn engraver() -> LaserMachine {
        LaserMachine {
            bed_min: [0.0; 3],
            bed_max: [220.0, 220.0, 100.0],
            travel_min: [0.0; 3],
            travel_max: [220.0, 220.0, 100.0],
            accel: 1500.0,
            tool: None,
            probe: false,
        }
    }

    /// An FDM printer with the laser as `T1`, a probe: the laser 30 mm right of the probe, its
    /// focus 2 mm below it; the probe 1.5 mm below the nozzle
    fn printer() -> (LaserMachine, LaserOffsets) {
        let m = LaserMachine { tool: Some(1), probe: true, travel_max: [220.0, 220.0, 220.0], bed_max: [220.0, 220.0, 220.0], ..engraver() };
        let offsets = LaserOffsets { tool: Some([30.0, 0.0, -2.0]), probe: Some([0.0, 0.0, -1.5]), home_z: Some(0.0) };
        (m, offsets)
    }

    /// The moves of a G-code: (X, Y, Z) after each command that moves, and whether it burns (a
    /// `G1` between `M4` and `M5`)
    fn moves(gcode: &str) -> Vec<([f64; 3], bool)> {
        let mut p = [0.0; 3];
        let mut on = false;
        let mut out = Vec::new();
        for line in command_lines(gcode) {
            match line.split_whitespace().next() {
                Some("M4") => on = true,
                Some("M5") => on = false,
                Some("G0") | Some("G1") => {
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
                    assert!(!(line.starts_with("G0") && on), "a rapid with the laser on: {line}");
                    out.push((p, line.starts_with("G1") && on));
                }
                _ => {}
            }
        }
        out
    }

    /// A cut per offset, at the surface plus the offset, within the bed; the laser on only along
    /// the cuts, off at the end; nothing heats, nothing extrudes
    #[test]
    fn each_cut_burns_at_its_height() {
        let (m, setup) = (engraver(), LaserSetup::default());
        let p = plan(&m, &setup, &LaserOffsets::default()).unwrap();
        assert_eq!(p.results.len(), 9);
        let commands = p.commands();
        assert_eq!(&commands[..4], ["M5", "G90", "G28", "G0 Z10 F600"]);
        assert!(!commands.iter().any(|l| l.starts_with("M104") || l.starts_with("M140") || l.starts_with('T') || l.contains(" E")), "{commands:?}");
        // 60 % of 255; an M5 after each M4
        assert!(commands.contains(&"M4 S153".to_string()));
        let fires = commands.iter().filter(|l| l.starts_with("M4")).count();
        assert_eq!(fires, commands.iter().filter(|l| *l == "M5").count() - 1);
        // The square of the first, the 9 cuts and the dash of the one at 0
        assert_eq!(fires, 11);
        assert!(p.gcode.ends_with("M84\n"));
        // Each cut along Y at its height, 20 mm long, 5 mm apart
        let burned: Vec<[f64; 3]> = moves(&p.gcode).into_iter().filter(|(_, b)| *b).map(|(p, _)| p).collect();
        for (i, (r, dz)) in p.results.iter().zip(setup.series.values()).enumerate() {
            let z = 3.0 + dz;
            assert_eq!(r.max[1] - r.min[1], 20.0);
            assert!((r.min[0] - (p.results[0].min[0] + 5.0 * i as f64)).abs() < 1e-9);
            assert!(burned.iter().any(|q| q[0] == r.max[0] && q[1] == r.max[1] && (q[2] - z).abs() < 1e-9), "cut {i}: {burned:?}");
            assert!(p.gcode.contains(&format!("G0 Z{}", gcode_number(z))), "Z{z}");
        }
        for ([x, y, z], _) in moves(&p.gcode) {
            assert!((0.0..=220.0).contains(&x) && (0.0..=220.0).contains(&y) && (0.0..=100.0).contains(&z), "X{x} Y{y} Z{z}");
        }
        assert_eq!(p.z, [1.0, 5.0]);
        assert!(p.dash.is_some_and(|[a, b]| a[0] == p.results[4].min[0] && a[1] == p.results[4].max[1] + DASH_GAP && b[1] - a[1] == DASH));
        // A few seconds
        assert!((10.0..120.0).contains(&p.time_s), "{} s", p.time_s);
        // The cancel: stopped, off, up, away
        assert_eq!(p.cancel_commands(), ["M410", "M5", "G91", "G0 Z10 F600", "G90", "G0 X10 Y210 F6000"]);
    }

    /// At the origin: from X5 Y5 (the square of the first cut there); at the center: centered on
    /// the bed within the travel
    #[test]
    fn the_cuts_go_at_the_origin_or_at_the_center() {
        let m = engraver();
        let setup = LaserSetup::default();
        let p = plan(&m, &setup, &LaserOffsets::default()).unwrap();
        assert_eq!(p.marker, [[5.0, 5.0], [8.0, 8.0]]);
        assert_eq!((p.results[0].min, p.results[0].max), ([6.5, 10.0], [6.5, 30.0]));
        let center = LaserSetup { zone: LaserZone::Center, ..setup.clone() };
        let p = plan(&m, &center, &LaserOffsets::default()).unwrap();
        // 43 × 29 mm around X110 Y110
        let (x0, x1) = (p.marker[0][0], p.results[8].max[0] + MARK / 2.0);
        let (y0, y1) = (p.marker[0][1], p.dash.unwrap()[1][1]);
        assert!(((x0 + x1) / 2.0 - 110.0).abs() < 1e-9 && ((y0 + y1) / 2.0 - 110.0).abs() < 1e-9, "{x0} {x1} {y0} {y1}");
        // End-stops off the bed (the travel from X-18.2 Y-21): the center of the bed within it
        let off_bed = LaserMachine { travel_min: [-18.2, -21.0, 0.0], travel_max: [201.8, 199.0, 100.0], ..m.clone() };
        let p = plan(&off_bed, &center, &LaserOffsets::default()).unwrap();
        let (x0, x1) = (p.marker[0][0], p.results[8].max[0] + MARK / 2.0);
        assert!(((x0 + x1) / 2.0 - 100.9).abs() < 1e-9, "{x0} {x1}");
        // No cut at the current height: no dash
        let shifted = LaserSetup { series: Series { start: -1.75, step: 0.5, count: 8 }, ..setup.clone() };
        assert!(plan(&m, &shifted, &LaserOffsets::default()).unwrap().dash.is_none());
        // Too many, too long for a small bed
        let small = LaserMachine { bed_max: [40.0, 40.0, 50.0], travel_max: [40.0, 40.0, 50.0], ..m };
        let e = plan(&small, &setup, &LaserOffsets::default()).unwrap_err();
        assert!(e.contains("X0 to X40"), "{e}");
    }

    /// The laser of an FDM printer: selected after the homing (its frame), the nozzle again at the
    /// end and on a cancel; where its offset lets it reach; the nozzle above the material
    #[test]
    fn the_laser_of_an_fdm_printer() {
        let (m, offsets) = printer();
        let center = LaserSetup { zone: LaserZone::Center, ..LaserSetup::default() };
        let p = plan(&m, &center, &offsets).unwrap();
        let commands = p.commands();
        assert_eq!(&commands[..4], ["M5", "G90", "G28", "T1"]);
        assert_eq!(&commands[commands.len() - 2..], ["T0", "M84"]);
        assert_eq!(p.cancel_commands().last().map(String::as_str), Some("T0"));
        // The tip 30 mm right of the nozzle (the probe at it): from X30 over the bed
        assert_eq!(p.reach, [[30.0, 0.0], [220.0, 220.0]]);
        // The origin is out of its reach
        let e = plan(&m, &LaserSetup::default(), &offsets).unwrap_err();
        assert!(e.contains("X30 to X220"), "{e}");
        // The focus 3.5 mm below the nozzle: the nozzle 1.5 mm above the sheet at the lowest cut
        // (2 mm below the surface); 2.5 mm below, 1 mm: still; 3 mm below, 0.5 mm: refused
        for (start, ok) in [(-2.5, true), (-3.0, false)] {
            let setup = LaserSetup { series: Series { start, step: 0.5, count: 9 }, ..center.clone() };
            assert_eq!(plan(&m, &setup, &offsets).is_ok(), ok, "{start}");
        }
        let e = plan(&m, &LaserSetup { series: Series { start: -3.0, step: 0.5, count: 9 }, ..center.clone() }, &offsets).unwrap_err();
        assert!(e.contains("Z3.5") && e.contains("M218"), "{e}");
        // The focus above the nozzle: refused, whatever the cut
        let above = LaserOffsets { tool: Some([30.0, 0.0, 3.0]), ..offsets.clone() };
        assert!(plan(&m, &center, &above).is_err());
    }

    /// What a laser test burns is drawn even when it cannot be burned (out of the reach of the
    /// laser, the nozzle too low): the same parts the burn would make; settings that make no
    /// sense are still refused
    #[test]
    fn the_preview_draws_what_cannot_be_burned() {
        let (m, offsets) = printer();
        let center = LaserSetup { zone: LaserZone::Center, ..LaserSetup::default() };
        // Out of the reach of the laser (the origin), and the focus above the nozzle
        let above = LaserOffsets { tool: Some([30.0, 0.0, 3.0]), ..offsets.clone() };
        for (setup, offsets) in [(&LaserSetup::default(), &offsets), (&center, &above)] {
            assert!(plan(&m, setup, offsets).is_err());
            let p = preview(&m, setup, offsets).unwrap();
            assert_eq!(p.results.len(), setup.series.count);
            assert!(p.parts.iter().filter(|q| q.result().is_some()).count() >= setup.series.count);
        }
        let power = LaserPowerSetup::default();
        assert!(power_plan(&m, &power, &offsets).is_err());
        assert_eq!(power_preview(&m, &power, &offsets).unwrap().results.len(), 9);
        // Where it can be burned, the preview is the plan
        let ok = plan(&m, &center, &offsets).unwrap();
        assert_eq!(preview(&m, &center, &offsets).unwrap().parts, ok.parts);
        // Nonsense is not drawn
        let bad = LaserSetup { series: Series { start: 0.0, step: 0.5, count: 1 }, ..center };
        assert!(preview(&m, &bad, &offsets).is_err());
    }

    /// The focus within the reach of Z: the surface above the travel is refused
    #[test]
    fn the_focus_stays_within_the_travel_of_z() {
        let m = engraver();
        let deep = LaserSetup { thickness: 1.0, ..LaserSetup::default() };
        let e = plan(&m, &deep, &LaserOffsets::default()).unwrap_err();
        assert!(e.contains("Z-1 to Z3"), "{e}");
        let tall = LaserSetup { thickness: 99.0, ..LaserSetup::default() };
        assert!(plan(&m, &tall, &LaserOffsets::default()).is_err());
        // The end and the cancel go up only what is left
        let high = LaserSetup { thickness: 95.0, ..LaserSetup::default() };
        let p = plan(&m, &high, &LaserOffsets::default()).unwrap();
        assert!(p.gcode.contains("G0 Z100 F600\n") && p.cancel_commands()[2..4] == ["G91".to_string(), "G0 Z3 F600".to_string()], "{:?}", p.cancel_commands());
        // Out of range
        for bad in [
            LaserSetup { power: 0.0, ..LaserSetup::default() },
            LaserSetup { speed: 0.0, ..LaserSetup::default() },
            LaserSetup { length: 1.0, ..LaserSetup::default() },
            LaserSetup { series: Series { start: -12.0, step: 1.0, count: 5 }, ..LaserSetup::default() },
            LaserSetup { series: Series { start: 0.0, step: 1.0, count: 1 }, ..LaserSetup::default() },
        ] {
            assert!(plan(&m, &bad, &LaserOffsets::default()).is_err(), "{bad:?}");
        }
    }

    /// The best cut corrects the offset of the height: the tool offset of the laser of an FDM
    /// machine, the probe offset, or the home offset; nothing at 0
    #[test]
    fn the_best_cut_corrects_the_height_of_the_tool() {
        let setup = LaserSetup::default();
        let (m, offsets) = printer();
        // The best at +0.5 mm: the focus is 0.5 mm lower than the offset says
        let o = outcome(&m, &setup, 0.5, &offsets);
        assert_eq!(o.commands, ["M218 T1 Z-2.5", "M500"]);
        assert_eq!(o.config, Some(ConfigChange::Axis("DEFAULT_LASER_SPINDLE_OFFSET_FU", "z", -2.5)));
        // A laser engraver with a probe: the probe 0.5 mm higher above the focus
        let probed = LaserMachine { probe: true, ..engraver() };
        let o = outcome(&probed, &setup, 0.5, &LaserOffsets { probe: Some([0.0, 0.0, -1.2]), ..Default::default() });
        assert_eq!(o.commands, ["M851 Z-0.7", "M500"]);
        assert_eq!(o.config, Some(ConfigChange::Axis("DEFAULT_PROBE_OFFSET_FU", "z", -0.7)));
        // Without it: the home offset, the surface at the G-code Z
        let o = outcome(&engraver(), &setup, -1.5, &LaserOffsets { home_z: Some(0.25), ..Default::default() });
        assert_eq!(o.commands, ["M206 Z1.75", "M500"]);
        assert_eq!(o.config, Some(ConfigChange::Axis("DEFAULT_HOME_OFFSET_FU", "z", 1.75)));
        // Already right
        let o = outcome(&m, &setup, 0.0, &offsets);
        assert!(o.commands.is_empty() && o.config.is_none(), "{o:?}");
    }

    /// The offsets of the board's report; the board must have the laser tool and the probe the
    /// configuration has
    #[test]
    fn the_offsets_of_the_board() {
        let report = crate::console::parse_report(&[
            "echo:  M218 T1 X20.00 Y-10.00 Z-2.00",
            "echo:  M851 X0.0 Y0.0 Z-1.2",
            "echo:  M206 X0.00 Y0.00 Z0.50",
        ]);
        let o = LaserOffsets::board(&report);
        assert_eq!((o.tool, o.probe, o.home_z), (Some([20.0, -10.0, -2.0]), Some([0.0, 0.0, -1.2]), Some(0.5)));
        assert_eq!(o.height(HeightOffset::Tool), Some(-2.0));
        // Over the build defaults: what the board does not report stays
        let defaults = LaserOffsets { tool: Some([1.0, 2.0, 3.0]), probe: None, home_z: Some(0.0) };
        let partial = crate::console::parse_report(&["echo:  M218 T1 Z-4.00"]);
        assert_eq!(defaults.with_report(&partial).tool, Some([1.0, 2.0, -4.0]));
        let (m, _) = printer();
        assert!(check_board(&m, &report).is_ok());
        let e = check_board(&m, &crate::console::parse_report(&["echo:  M851 X0.0 Y0.0 Z-1.2"])).unwrap_err();
        assert!(e.contains("M218"), "{e}");
        assert!(check_board(&engraver(), &Report::new()).is_ok());
    }

    /// The laser power test: a square per power with the focus on the surface, the first one marked
    /// (at the highest power); what it burns drawn on the sheet
    #[test]
    fn each_square_burns_at_its_power() {
        let (m, setup) = (engraver(), LaserPowerSetup::default());
        let p = power_plan(&m, &setup, &LaserOffsets::default()).unwrap();
        assert_eq!(p.results.len(), 9);
        let commands = p.commands();
        assert_eq!(&commands[..4], ["M5", "G90", "G28", "G0 Z8 F600"]);
        // 10 % to 90 %: S26 to S230; the mark at 90 % too
        assert_eq!(commands.iter().filter(|l| *l == "M4 S26").count(), 1);
        assert_eq!(commands.iter().filter(|l| *l == "M4 S230").count(), 2);
        assert_eq!(commands.iter().filter(|l| l.starts_with("M4")).count(), 10);
        // Every burn at the surface, 3 mm; the squares 10 mm, 4 mm apart, from X5
        assert!(moves(&p.gcode).iter().filter(|(_, b)| *b).all(|(q, _)| (q[2] - 3.0).abs() < 1e-9));
        assert_eq!((p.results[0].min, p.results[0].max), ([5.0, 10.0], [15.0, 20.0]));
        assert_eq!(p.results[1].min[0], 19.0);
        assert_eq!((p.marker, p.dash, p.z), ([[5.0, 5.0], [8.0, 8.0]], None, [3.0, 3.0]));
        assert_eq!(p.cancel_commands(), ["M410", "M5", "G91", "G0 Z10 F600", "G90", "G0 X10 Y210 F6000"]);
        // The sheet, the mark and the squares, closed, on the surface
        assert!(matches!(p.parts[0], Part::Sheet { min: [0.0, 0.0, 0.0], max: [_, _, 3.0] }));
        let squares: Vec<&Part> = p.parts.iter().filter(|q| q.result().is_some()).collect();
        assert_eq!(squares.len(), 9);
        for part in squares {
            let Part::Cut { points, .. } = part else { panic!("{part:?}") };
            assert_eq!((points.len(), points.first(), points.iter().all(|q| q[2] == 3.0)), (5, points.last(), true));
        }
        // No outcome in the firmware: the power for the CAM
        let o = power_outcome(&setup, 60.0);
        assert!(o.commands.is_empty() && o.config.is_none() && o.slicer.contains("60%"), "{o:?}");
        // Out of range
        for bad in [
            LaserPowerSetup { series: Series { start: 50.0, step: 10.0, count: 7 }, ..setup.clone() },
            LaserPowerSetup { size: 1.0, ..setup.clone() },
            LaserPowerSetup { speed: 0.0, ..setup.clone() },
        ] {
            assert!(power_plan(&m, &bad, &LaserOffsets::default()).is_err(), "{bad:?}");
        }
        // The focus test draws its cuts on the surface, the dash at 0 with its cut
        let p = plan(&m, &LaserSetup::default(), &LaserOffsets::default()).unwrap();
        assert_eq!(p.parts.iter().filter(|q| q.result() == Some(4)).count(), 2);
        assert!(p.parts.iter().all(|q| match q {
            Part::Cut { points, .. } => points.iter().all(|q| q[2] == 3.0),
            _ => true,
        }));
    }

    /// The machine of a configuration: a laser engraver (no extruder: the laser is its tool), an
    /// FDM printer with a laser (`T1`), none without the laser
    #[test]
    fn the_machine_of_the_configuration() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        let catalog = crate::Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog");
        let mut spec = crate::spec::BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        assert!(LaserMachine::of(&spec.resolve(&catalog).unwrap()).is_none());
        spec.extra_features.push("with-laser-or-spindle".into());
        let r = spec.resolve(&catalog).unwrap();
        let m = LaserMachine::of(&r).expect("a laser");
        assert_eq!((m.tool, m.height_offset()), (Some(1), HeightOffset::Tool));
        assert!(LaserOffsets::of(&r).tool.is_some());
        spec.set_purpose(&catalog, crate::machine::Purpose::Laser);
        let r = spec.resolve(&catalog).unwrap();
        let m = LaserMachine::of(&r).expect("a laser");
        assert_eq!(m.tool, None);
        assert_eq!(m.height_offset(), if m.probe { HeightOffset::Probe } else { HeightOffset::Home });
        assert!(LaserOffsets::of(&r).tool.is_none());
        assert!(plan(&m, &LaserSetup::default(), &LaserOffsets::of(&r)).is_ok());
    }
}
