//! The laser cut test on a print (an FDM printer with a laser, `with-laser-or-spindle` on a build
//! with an extruder): rectangles printed a few layers high, solid (zig-zag lines, the direction
//! alternating from a layer to the next: not concentric), then the laser (`T1` with one extruder)
//! burns on each a circle with two orthogonal diameters, its focus on the top of the print, each
//! rectangle at a power. How deep each cut goes, how many layers it cuts through, shows the power
//! that cuts only the layers wanted: one, or several. The rectangles are counted from the front
//! left one (a tab in front of it).
//!
//! The print starts as the other calibration prints ([crate::print_tests]: heated, homed, purged,
//! the features of the test profile); the hot-end and the layer fan are turned off before the laser
//! cuts (nothing else is printed: no ooze over the rectangles), the bed stays hot until the end. The
//! single result (the validation) prints one rectangle and cuts it at the power picked.

use serde::{Deserialize, Serialize};

use crate::laser_tests::{APPROACH, LIFT, LaserMachine, LaserOffsets, NOZZLE_CLEARANCE, Z_SPEED, nozzle_too_low, s_word};
use crate::print_tests::{
    BED_RATE, CHAMBER_RATE, Common, Feature, HOT_END_RATE, Machine, Outcome, Part, Plan, Restore, Series, Writer, end, grid, off_commands,
    park_commands, results, start, tab,
};
use crate::settings::gcode_number;

/// The id of the test (its section, its mark of done) and the tag of its print on the console
pub const PRINT_CUT_ID: &str = "print-cut";

/// A rectangle (mm, X × Y) and the distance between them
const RECT: [f64; 2] = [30.0, 20.0];
const GAP: [f64; 2] = [6.0, 6.0];
/// The circle cut on each rectangle (mm), centered on it, and its segments
const CIRCLE: f64 = 14.0;
const SEGMENTS: usize = 64;

/// The settings of the test
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CutSetup {
    /// The powers of the cuts (%), a rectangle each
    pub series: Series,
    /// The layers of each rectangle
    pub layers: usize,
    /// The power of the single result (%): the one picked
    pub power: f64,
    /// The speed of the cuts (mm/s)
    pub speed: f64,
}

/// Rectangles of 3 layers, cut from 10 to 60 %, every 10 %, at 10 mm/s
impl Default for CutSetup {
    fn default() -> Self {
        CutSetup { series: Series { start: 10.0, step: 10.0, count: 6 }, layers: 3, power: 30.0, speed: 10.0 }
    }
}

impl CutSetup {
    /// What does not make sense, if anything (`single`: the single result, at [Self::power])
    pub fn check(&self, single: bool) -> Result<(), String> {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        let powers = match single {
            true => vec![self.power],
            false => {
                if self.series.count < 2 || self.series.count > 15 {
                    return Err(crate::t!("From 2 to 15 results."));
                }
                self.series.values()
            }
        };
        if powers.iter().any(|v| !ok(*v, 1.0 - 1e-9, 100.0 + 1e-9)) {
            return Err(crate::t!("Every value must be between {lo} and {hi} {unit}.", lo = 1, hi = 100, unit = "%"));
        }
        if self.layers < 1 || self.layers > 60 {
            return Err(crate::t!("From 1 to 60 layers."));
        }
        if !ok(self.speed, 1.0, 300.0) {
            return Err(crate::t!("A speed is out of range."));
        }
        Ok(())
    }

    /// The powers it cuts at: the series, or the power picked (`single`)
    pub fn values(&self, single: bool) -> Vec<f64> {
        match single {
            true => vec![self.power],
            false => self.series.values(),
        }
    }
}

/// The file name of the G-code of the test (`single`: of its single result)
pub fn file_name(single: bool) -> String {
    match single {
        true => format!("printhor-validation-{PRINT_CUT_ID}.gcode"),
        false => format!("printhor-test-{PRINT_CUT_ID}.gcode"),
    }
}

/// The circle and its two diameters on a rectangle from `lo`: what the laser burns, as the lines it
/// goes along (the circle from its right end and the diameter along X, then the one along Y)
fn figure(lo: [f64; 2]) -> [Vec<[f64; 2]>; 2] {
    let (cx, cy, r) = (lo[0] + RECT[0] / 2.0, lo[1] + RECT[1] / 2.0, CIRCLE / 2.0);
    let mut circle: Vec<[f64; 2]> = (0..=SEGMENTS)
        .map(|i| {
            let a = i as f64 / SEGMENTS as f64 * std::f64::consts::TAU;
            let round = |v: f64| (v * 1e3).round() / 1e3 + 0.0;
            [round(cx + r * a.cos()), round(cy + r * a.sin())]
        })
        .collect();
    // Back at its right end: the diameter along X from there
    circle.push([cx - r, cy]);
    [circle, vec![[cx, cy - r], [cx, cy + r]]]
}

/// Generates the test (`single`: its single result, at the power picked) for the printer (`m`, `c`)
/// and its laser (`lm`, with its offsets: the board's, or the build defaults)
pub fn plan(
    m: &Machine,
    c: &Common,
    lm: &LaserMachine,
    offsets: &LaserOffsets,
    setup: &CutSetup,
    restore: &Restore,
    single: bool,
) -> Result<Plan, String> {
    build(m, c, lm, offsets, setup, restore, single, true)
}

/// What the test makes, to draw it, even when it cannot be printed (out of the reach of the laser,
/// the nozzle too low over the print, a temperature out of range): an error only when it cannot be
/// laid out (settings that make no sense, rectangles that do not fit on the bed)
pub fn preview(
    m: &Machine,
    c: &Common,
    lm: &LaserMachine,
    offsets: &LaserOffsets,
    setup: &CutSetup,
    restore: &Restore,
    single: bool,
) -> Result<Plan, String> {
    build(m, c, lm, offsets, setup, restore, single, false)
}

/// The test (`checked`: to print it; else only to draw it)
#[allow(clippy::too_many_arguments)]
fn build(
    m: &Machine,
    c: &Common,
    lm: &LaserMachine,
    offsets: &LaserOffsets,
    setup: &CutSetup,
    restore: &Restore,
    single: bool,
    checked: bool,
) -> Result<Plan, String> {
    match checked {
        true => c.check(&m.limits)?,
        false => c.check_lines()?,
    }
    setup.check(single)?;
    let tool = match lm.tool {
        Some(tool) => tool,
        None if !checked => m.extruders.max(1),
        None => return Err(crate::t!("This test needs the laser of a 3D printer: with-laser-or-spindle on a build with an extruder.")),
    };
    if checked && c.extruder >= m.extruders.max(1) {
        return Err(crate::t!("This build has no extruder T{n}.", n = c.extruder));
    }
    let values = setup.values(single);
    let corners = grid(m, values.len(), RECT, GAP)?;
    let top = c.layer * setup.layers as f64;
    // The laser reaches the figures, its focus on the top of the print, the nozzle above it
    let (lo, hi) = lm.reach(offsets);
    let r = CIRCLE / 2.0;
    let (first, last) = (corners[0], corners[corners.len() - 1]);
    let (a, b) = (
        [corners.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min) + RECT[0] / 2.0 - r, first[1] + RECT[1] / 2.0 - r],
        [corners.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max) + RECT[0] / 2.0 + r, last[1] + RECT[1] / 2.0 + r],
    );
    if checked && (a[0] < lo[0] - 1e-9 || a[1] < lo[1] - 1e-9 || b[0] > hi[0] + 1e-9 || b[1] > hi[1] + 1e-9) {
        return Err(crate::t!(
            "The laser reaches X{x0} to X{x1} and Y{y0} to Y{y1} over the bed: the cuts on the rectangles take X{a0} to X{a1} and Y{b0} to Y{b1}. Fewer results.",
            x0 = gcode_number(lo[0]),
            x1 = gcode_number(hi[0]),
            y0 = gcode_number(lo[1]),
            y1 = gcode_number(hi[1]),
            a0 = gcode_number(a[0]),
            a1 = gcode_number(b[0]),
            b0 = gcode_number(a[1]),
            b1 = gcode_number(b[1])
        ));
    }
    if checked && (top < lo[2] - 1e-9 || top > hi[2] + 1e-9) {
        return Err(crate::t!(
            "The focus would go from Z{low} to Z{high}, and the laser reaches Z{min} to Z{max}: check the thickness of the material and the offsets.",
            low = gcode_number(top),
            high = gcode_number(top),
            min = gcode_number(lo[2]),
            max = gcode_number(hi[2])
        ));
    }
    if let Some(nozzle) = nozzle_too_low(lm, offsets, top, top).filter(|_| checked) {
        return Err(crate::t!(
            "The nozzle would go down to Z{nozzle}, less than {clearance} mm above the print (Z{top}): the focus of the laser is not that far below the nozzle (its offset, M218 Z).",
            nozzle = gcode_number(nozzle),
            clearance = gcode_number(NOZZLE_CLEARANCE),
            top = gcode_number(top)
        ));
    }
    // The retraction of the E moves (the test settings), or the firmware's (the time estimate)
    let retracts = match m.uses(Feature::FirmwareRetraction, &c.profile) {
        true => restore.retract.map_or([c.retract, c.retract_speed], |[s, f, _]| [s, f]),
        false => [c.retract, c.retract_speed],
    };
    let n = gcode_number;
    let mut w = Writer::new(m, c, retracts);
    match single {
        true => w.comment(format!("Printhor Studio validation: {} ({})", crate::t!("Laser cut on a print"), crate::t!("Power"))),
        false => w.comment(format!("Printhor Studio calibration test: {} ({})", crate::t!("Laser cut on a print"), crate::t!("Power"))),
    }
    w.comment(format!("{}: {} %, {} mm/s", crate::t!("Power"), values.iter().map(|v| n(*v)).collect::<Vec<_>>().join(", "), n(setup.speed)));
    w.comment(format!(
        "{} {}/{} \u{b0}C, {} layers of {} mm, line {} mm",
        c.material.label(),
        n(c.hot_end),
        n(c.bed),
        setup.layers,
        n(c.layer),
        n(c.width)
    ));
    let prime = start(&mut w, c.hot_end, false);
    // The rectangles: solid layers, zig-zag along X then along Y
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(&mut w, corners[0]);
        }
        let speed = if layer == 0 { c.first_layer_speed } else { c.speed };
        for (i, lo) in corners.iter().enumerate() {
            w.comment(format!("rectangle {}", i + 1));
            w.solid(*lo, [lo[0] + RECT[0], lo[1] + RECT[1]], layer % 2 == 0, c.width, c.layer, speed);
        }
    }
    let height = w.top;
    // The laser: the hot-end and the fan off (nothing else is printed), the laser selected (the
    // positions are those of its tip from then on), its focus on the top of the print
    w.comment("laser");
    w.retract();
    w.z(top + APPROACH);
    w.cmd(off_commands(m, c)[0].clone());
    w.fan(0.0);
    w.cmd(format!("T{tool}"));
    w.cmd(format!("G0 Z{} F{}", n(top + APPROACH), n(Z_SPEED * 60.0)));
    w.pos[2] = top + APPROACH;
    w.feed = Z_SPEED;
    let mut parts = Vec::new();
    for (i, (lo, power)) in corners.iter().zip(&values).enumerate() {
        w.comment(format!("cut {}: {}%", i + 1, n(*power)));
        for (k, path) in figure(*lo).into_iter().enumerate() {
            w.travel(path[0][0], path[0][1]);
            if k == 0 {
                w.z(top);
            }
            w.cmd(format!("M4 S{}", n(s_word(*power))));
            for p in &path[1..] {
                let d = (p[0] - w.pos[0]).hypot(p[1] - w.pos[1]);
                let f = w.f(setup.speed);
                w.cmd(format!("G1 X{} Y{}{f}", n(p[0]), n(p[1])));
                w.time_s += w.move_time(d, setup.speed);
                w.pos[0] = p[0];
                w.pos[1] = p[1];
            }
            w.cmd("M5");
            parts.push(Part::Cut { points: path.iter().map(|p| [p[0], p[1], top]).collect(), result: Some(i) });
        }
    }
    // The nozzle selected again, above the print
    w.z(top + LIFT);
    w.cmd(format!("T{}", c.extruder));
    w.cmd(format!("G0 Z{} F{}", n(top + LIFT), n(Z_SPEED * 60.0)));
    w.feed = Z_SPEED;
    // The laser off with the heaters; a cancel selects the nozzle again before the head goes away
    let mut off = off_commands(m, c);
    off.push("M5".to_string());
    let mut park = park_commands(m, c, height.max(top));
    park.insert(park.len() - 1, format!("T{}", c.extruder));
    end(&mut w, None, restore, &off);
    let bed = if m.hot_bed { (c.bed - 25.0).max(0.0) / BED_RATE } else { 0.0 };
    let chamber = if m.chamber { (c.chamber - 25.0).max(0.0) / CHAMBER_RATE } else { 0.0 };
    let heat_s = w.heat_s + bed.max(chamber) + (c.hot_end - 150.0).max(0.0) / HOT_END_RATE;
    // What it makes: the purge, the tab and the rectangles, then the cuts on them
    let mut drawn = std::mem::take(&mut w.parts);
    drawn.extend(corners.iter().enumerate().map(|(i, lo)| Part::Block { min: [lo[0], lo[1], 0.0], max: [lo[0] + RECT[0], lo[1] + RECT[1], top], result: Some(i) }));
    drawn.extend(parts);
    Ok(Plan {
        gcode: w.gcode,
        commands: w.commands,
        print_s: w.time_s,
        heat_s,
        filament_mm: w.filament,
        height: top,
        results: results(&values, &corners, RECT),
        prime,
        off,
        park,
        parts: drawn,
    })
}

/// What the best result says: the power and speed that cut what it cut, for the CAM (no setting of
/// the firmware)
pub fn outcome(c: &Common, setup: &CutSetup, value: f64) -> Outcome {
    Outcome {
        commands: Vec::new(),
        config: None,
        slicer: crate::t!(
            "The laser at {power}% and {speed} mm/s cuts what this result cut, on layers of {layer} mm of {material}: the power and speed of the CAM for the cuts that go that deep. Print the single result at that power to check it.",
            power = gcode_number(value),
            speed = gcode_number(setup.speed),
            layer = gcode_number(c.layer),
            material = c.material.label()
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::print_tests::command_lines;

    /// A printer of 220 × 220 × 220 mm with the laser as `T1`: its focus 30 mm right of the nozzle
    /// and 3 mm below it, a probe at the nozzle
    fn printer() -> (Machine, LaserMachine, LaserOffsets) {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../catalog/catalog.json");
        let catalog = crate::Catalog::from_json(&std::fs::read_to_string(path).expect("catalog.json")).expect("a valid catalog");
        let mut spec = crate::spec::BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        spec.extra_features.push("with-laser-or-spindle".into());
        let r = spec.resolve(&catalog).unwrap();
        let m = Machine::of(&r);
        let lm = LaserMachine::of(&r).expect("a laser");
        let mut offsets = LaserOffsets::of(&r);
        offsets.tool = Some([30.0, 0.0, -3.0]);
        offsets.probe = offsets.probe.map(|_| [0.0, 0.0, 0.0]);
        (m, lm, offsets)
    }

    /// The rectangles printed, then the laser selected cuts a circle and two diameters on each, at
    /// its power, with the focus on the top of the print; the nozzle again at the end
    #[test]
    fn prints_the_rectangles_then_cuts_them() {
        let (m, lm, offsets) = printer();
        let (c, setup) = (Common::default(), CutSetup::default());
        let p = plan(&m, &c, &lm, &offsets, &setup, &Restore::default(), false).unwrap();
        assert_eq!(p.results.len(), 6);
        let commands = command_lines(&p.gcode);
        let laser = commands.iter().position(|l| l == "T1").expect("the laser selected");
        // Printed before it, nothing extruded after it
        assert!(commands[..laser].iter().any(|l| l.starts_with("G1") && l.contains(" E")));
        assert!(!commands[laser..].iter().any(|l| l.contains(" E")), "{:?}", &commands[laser..]);
        // The hot-end and the fan off before the laser, the bed hot until the end
        assert!(commands[..laser].ends_with(&["M104 S0".to_string(), "M107".to_string()]), "{:?}", &commands[laser - 3..laser]);
        let bed_off = commands.iter().position(|l| l == "M140 S0").unwrap();
        assert!(bed_off > laser);
        // A power per rectangle, two burns each (the circle and the X diameter, then the Y one)
        for power in setup.series.values() {
            let s = format!("M4 S{}", gcode_number(s_word(power)));
            assert_eq!(commands.iter().filter(|l| **l == s).count(), 2, "{s}");
        }
        // The focus on the top of the print (3 layers of 0.2 mm), the nozzle 3 mm above it
        assert!(commands[laser..].contains(&"G0 Z0.6 F600".to_string()), "{:?}", &commands[laser..laser + 6]);
        let back = commands.iter().position(|l| l == "T0").unwrap();
        assert!(back > laser && commands[back + 1] == "G0 Z10.6 F600");
        // The cancel: the nozzle selected again before the head goes away; the laser off
        let cancel = p.cancel_commands();
        let t0 = cancel.iter().position(|l| l == "T0").unwrap();
        assert!(cancel[t0 + 1].starts_with("G0 X"), "{cancel:?}");
        assert!(cancel.contains(&"M5".to_string()));
        // What it makes: the purge, the tab, the rectangles and two cuts on each
        let blocks = p.parts.iter().filter(|p| matches!(p, Part::Block { result: Some(_), .. })).count();
        let cuts = p.parts.iter().filter(|p| matches!(p, Part::Cut { .. })).count();
        assert_eq!((blocks, cuts), (6, 12));
        for part in &p.parts {
            if let Part::Cut { points, .. } = part {
                assert!(points.iter().all(|q| (q[2] - 0.6).abs() < 1e-9));
            }
        }
        // The circle closed, its diameters across it
        let [circle, across] = figure([0.0, 0.0]);
        assert_eq!(circle[0], circle[SEGMENTS]);
        assert_eq!((circle.last().copied(), across), (Some([8.0, 10.0]), vec![[15.0, 3.0], [15.0, 17.0]]));
    }

    /// The single result: one rectangle at the power picked
    #[test]
    fn the_single_result() {
        let (m, lm, offsets) = printer();
        let p = plan(&m, &Common::default(), &lm, &offsets, &CutSetup::default(), &Restore::default(), true).unwrap();
        assert_eq!(p.results.len(), 1);
        assert_eq!(p.results[0].value, 30.0);
        assert!(p.gcode.starts_with("; Printhor Studio validation"));
    }

    /// The nozzle stays above the print, the laser reaches the cuts, the settings make sense
    /// What the test makes is drawn even when it cannot be printed: out of the reach of the
    /// laser, the nozzle too low, without the laser of a printer
    #[test]
    fn the_preview_draws_what_cannot_be_printed() {
        let (m, lm, offsets) = printer();
        let c = Common::default();
        let setup = CutSetup::default();
        let ok = plan(&m, &c, &lm, &offsets, &setup, &Restore::default(), false).unwrap();
        assert_eq!(preview(&m, &c, &lm, &offsets, &setup, &Restore::default(), false).unwrap().parts, ok.parts);
        let shallow = LaserOffsets { tool: Some([30.0, 0.0, -0.5]), ..offsets.clone() };
        let far = LaserOffsets { tool: Some([150.0, 0.0, -3.0]), ..offsets.clone() };
        let engraver = LaserMachine { tool: None, ..lm.clone() };
        for (lm, offsets) in [(&lm, &shallow), (&lm, &far), (&engraver, &offsets)] {
            assert!(plan(&m, &c, lm, offsets, &setup, &Restore::default(), false).is_err());
            for single in [false, true] {
                let p = preview(&m, &c, lm, offsets, &setup, &Restore::default(), single).unwrap();
                assert_eq!(p.results.len(), if single { 1 } else { 6 });
            }
        }
        // Nonsense is not drawn
        let bad = CutSetup { layers: 0, ..CutSetup::default() };
        assert!(preview(&m, &c, &lm, &offsets, &bad, &Restore::default(), false).is_err());
    }

    #[test]
    fn what_it_refuses() {
        let (m, lm, offsets) = printer();
        let c = Common::default();
        // The focus 0.5 mm below the nozzle: less than its clearance
        let shallow = LaserOffsets { tool: Some([30.0, 0.0, -0.5]), ..offsets.clone() };
        let e = plan(&m, &c, &lm, &shallow, &CutSetup::default(), &Restore::default(), false).unwrap_err();
        assert!(e.contains("M218"), "{e}");
        // The laser far to the right: out of its reach
        let far = LaserOffsets { tool: Some([150.0, 0.0, -3.0]), ..offsets.clone() };
        assert!(plan(&m, &c, &lm, &far, &CutSetup::default(), &Restore::default(), false).is_err());
        for bad in [
            CutSetup { layers: 0, ..CutSetup::default() },
            CutSetup { speed: 0.0, ..CutSetup::default() },
            CutSetup { series: Series { start: 50.0, step: 30.0, count: 3 }, ..CutSetup::default() },
        ] {
            assert!(plan(&m, &c, &lm, &offsets, &bad, &Restore::default(), false).is_err(), "{bad:?}");
        }
        // Without the laser of a printer
        let engraver = LaserMachine { tool: None, ..lm };
        assert!(plan(&m, &c, &engraver, &offsets, &CutSetup::default(), &Restore::default(), false).is_err());
    }
}
