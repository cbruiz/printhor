//! The 3D schematic of the machine in the header: the working volume with its dimensions, the
//! world origin and axes, the center, the end-stops (min or max), the probe offset, the frame of
//! the kinematics and the tool of the purpose. It follows the configuration live, every part links
//! to the input that sets it, and it rotates with a drag.
//!
//! Plain SVG with an orthographic projection computed here: no WebGL, nothing to download, crisp
//! at any size, and it works offline like the rest of the PWA.

use leptos::prelude::*;
use studio_core::geometry;
use studio_core::machine::{Kinematics, MachineGeometry, Purpose, targets};
use wasm_bindgen::JsCast;

use crate::app::use_studio;
use crate::glue;
use crate::route::{Route, Step};

type P3 = [f64; 3];

/// A drawing primitive, in world coordinates (mm)
#[derive(Clone, Debug)]
enum Shape {
    Line { a: P3, b: P3, dashed: bool },
    /// A line with an arrow head at `b`
    Arrow { a: P3, b: P3 },
    Poly { points: Vec<P3>, class: &'static str },
    /// A dot; the radius is in units of the font size
    Dot { at: P3, radius: f64 },
    Text { at: P3, text: String, anchor: &'static str, dy: f64 },
}

/// Where a part of the drawing takes you
#[derive(Clone, Debug)]
struct Target {
    route: Route,
    /// The parameter it shows (highlighted with it)
    param: Option<String>,
}

impl Target {
    fn param(name: &str, axis: Option<&str>) -> Target {
        Target { route: Route::param(name, axis), param: Some(name.to_string()) }
    }

    fn route(route: Route) -> Target {
        Target { route, param: None }
    }
}

/// A part of the drawing: shapes, a class, a tooltip and a link
#[derive(Clone, Debug)]
struct Item {
    class: &'static str,
    title: String,
    shapes: Vec<Shape>,
    target: Option<Target>,
    /// Shown from this zoom on (details that only fit when zoomed in)
    min_zoom: f64,
    /// Hidden from this zoom on (a summary the details replace)
    max_zoom: f64,
}

impl Item {
    fn new(class: &'static str, title: impl Into<String>, target: Option<Target>) -> Item {
        Item { class, title: title.into(), shapes: Vec::new(), target, min_zoom: 0.0, max_zoom: f64::INFINITY }
    }

    fn hidden_from_zoom(mut self, zoom: f64) -> Item {
        self.max_zoom = zoom;
        self
    }

    fn shown_from_zoom(mut self, zoom: f64) -> Item {
        self.min_zoom = zoom;
        self
    }

    fn with(mut self, shapes: impl IntoIterator<Item = Shape>) -> Item {
        self.shapes.extend(shapes);
        self
    }
}

fn add(a: P3, b: P3) -> P3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn line(a: P3, b: P3) -> Shape {
    Shape::Line { a, b, dashed: false }
}

fn dashed(a: P3, b: P3) -> Shape {
    Shape::Line { a, b, dashed: true }
}

fn text(at: P3, text: impl Into<String>, anchor: &'static str) -> Shape {
    Shape::Text { at, text: text.into(), anchor, dy: 0.35 }
}

/// The 12 edges of a box, split: the 9 on a face of the minimum side (x, y or z at the minimum),
/// and the 3 that meet at the maximum corner
fn box_edges_split(min: P3, max: P3, is_dashed: bool) -> (Vec<Shape>, Vec<Shape>) {
    let c = |i: usize| [if i & 1 == 0 { min[0] } else { max[0] }, if i & 2 == 0 { min[1] } else { max[1] }, if i & 4 == 0 { min[2] } else { max[2] }];
    let pairs = [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)];
    let (mut lo, mut hi) = (Vec::new(), Vec::new());
    for (a, b) in pairs {
        // The axes the edge does not run along, and whether it sits at their maximum
        let fixed = !(a ^ b) & 7;
        let edge = Shape::Line { a: c(a), b: c(b), dashed: is_dashed };
        if a & fixed == fixed { hi.push(edge) } else { lo.push(edge) }
    }
    (lo, hi)
}

/// The 12 edges of a box
fn box_edges(min: P3, max: P3, is_dashed: bool) -> Vec<Shape> {
    let c = |i: usize| [if i & 1 == 0 { min[0] } else { max[0] }, if i & 2 == 0 { min[1] } else { max[1] }, if i & 4 == 0 { min[2] } else { max[2] }];
    let pairs = [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)];
    pairs.iter().map(|(a, b)| Shape::Line { a: c(*a), b: c(*b), dashed: is_dashed }).collect()
}

/// The 6 faces of a solid box (sorted by depth when drawn)
fn cuboid(min: P3, max: P3, class: &'static str) -> Vec<Shape> {
    let c = |x: usize, y: usize, z: usize| [[min[0], max[0]][x], [min[1], max[1]][y], [min[2], max[2]][z]];
    let faces = [
        [c(0, 0, 0), c(1, 0, 0), c(1, 1, 0), c(0, 1, 0)],
        [c(0, 0, 1), c(1, 0, 1), c(1, 1, 1), c(0, 1, 1)],
        [c(0, 0, 0), c(1, 0, 0), c(1, 0, 1), c(0, 0, 1)],
        [c(0, 1, 0), c(1, 1, 0), c(1, 1, 1), c(0, 1, 1)],
        [c(0, 0, 0), c(0, 1, 0), c(0, 1, 1), c(0, 0, 1)],
        [c(1, 0, 0), c(1, 1, 0), c(1, 1, 1), c(1, 0, 1)],
    ];
    faces.into_iter().map(|f| Shape::Poly { points: f.to_vec(), class }).collect()
}

fn centered_cuboid(center: P3, half: P3, class: &'static str) -> Vec<Shape> {
    cuboid(
        [center[0] - half[0], center[1] - half[1], center[2] - half[2]],
        [center[0] + half[0], center[1] + half[1], center[2] + half[2]],
        class,
    )
}

fn circle_points(center: P3, radius: f64, n: usize) -> Vec<P3> {
    (0..n)
        .map(|i| {
            let a = i as f64 / n as f64 * std::f64::consts::TAU;
            [center[0] + radius * a.cos(), center[1] + radius * a.sin(), center[2]]
        })
        .collect()
}

/// A round step for the bed grid: 10, 20, 25, 50, 100 mm...
fn grid_step(extent: f64) -> f64 {
    let raw = extent / 6.0;
    let magnitude = 10f64.powf(raw.max(1.0).log10().floor());
    [1.0, 2.0, 2.5, 5.0, 10.0].iter().map(|m| m * magnitude).find(|s| *s >= raw).unwrap_or(10.0 * magnitude)
}

fn fmt_mm(v: f64) -> String {
    if (v - v.round()).abs() < 0.05 { format!("{v:.0}") } else { format!("{v:.1}") }
}

const XYZ: [&str; 3] = ["x", "y", "z"];

/// The closest zoom on the tool
const MAX_ZOOM: f64 = 16.0;

/// The size of the texts of the drawing on screen (CSS pixels), whatever the size of the schematic
/// (its slider) and the zoom
const TEXT_PX: f64 = 10.5;

/// The drawing of a machine: its parts, and the point the zoom closes in on (the tool tip, the
/// body of a robot)
struct Scene {
    items: Vec<Item>,
    tool: P3,
}

/// Every part of the drawing of a machine
fn scene(g: &MachineGeometry) -> Scene {
    let mut items = Vec::new();
    let size = g.size;
    // World coordinates: the world origin, (0, 0, 0) in world units, where the offset to origin
    // starts (towards the end-stops). The world size box (the operating area) is drawn from it, the homing point (the
    // end-stops at the minimum) is at the offset to origin, and the logical origin (X0 Y0 Z0 of the
    // G-code, the origin of every Frame Units value) at the home offset
    let world_origin: P3 = [0.0; 3];
    let logical_origin = g.home_offset;
    let fu = |p: P3| -> P3 { std::array::from_fn(|i| logical_origin[i] + p[i]) };
    let min = world_origin;
    let max = g.max();
    let homing: P3 = std::array::from_fn(|i| world_origin[i] + g.min[i]);
    let endstop = |axis: usize| g.endstop(axis);
    let robot = g.kinematics == Kinematics::Anthropomorphic;
    let purpose = g.purpose.unwrap_or(Purpose::Fdm);
    let l = size[0].max(size[1]).max(size[2]).max(1.0);
    let m = 0.06 * l;
    let d = 0.08 * l;
    let height = if g.axes[2] && size[2] > 0.0 { size[2] } else { 0.3 * l };
    let mid = [min[0] + size[0] / 2.0, min[1] + size[1] / 2.0];
    let delta = g.kinematics == Kinematics::Delta;
    let bed_r = size[0].min(size[1]) / 2.0;
    // A link to the input of a parameter if this build compiles it, else to where it would be
    let param_or = |name: &str, axis: Option<&str>, fallback: Route| {
        if g.has_param(name) { Target::param(name, axis) } else { Target::route(fallback) }
    };
    let offsets_panel = || Route::section(Step::Parameters, "offsets");
    let geometry_panel = || Route::section(Step::Parameters, "geometry");
    // The operating area is the world size box, from the world origin, of a machine with a known
    // size (a robot works in joint space): the bed, a solid frame, and the margins after it (the
    // soft bounds)
    let layout = g.layout;
    let show_layout = !robot && !delta && (0..3).all(|i| !g.axes[i] || g.size_known[i]);
    let (pmin, pmax) = (min, max);
    let pmid = [(pmin[0] + pmax[0]) / 2.0, (pmin[1] + pmax[1]) / 2.0];
    let printable_target = || Some(Target::param(targets::WORLD_SIZE, None));

    // --- The bed (or the ground of a robot), with its grid
    let size_target = Some(Target::param(targets::WORLD_SIZE, None));
    let (bed_class, bed_title) = match (robot, purpose) {
        (true, _) => ("sx-ground", t!("Ground: the walking area")),
        (_, Purpose::Fdm) => ("sx-bed sx-bed-heated", t!("Heated bed: the operating area (world size X × Y)")),
        (_, Purpose::Cnc) => ("sx-bed sx-bed-spoil", t!("Work table: the machinable area (world size X × Y)")),
        (_, Purpose::Laser) => ("sx-bed sx-bed-honeycomb", t!("Honeycomb bed: the engraving area (world size X × Y)")),
        (_, Purpose::Robot) => ("sx-ground", t!("Ground")),
        (false, Purpose::RobotArm) => ("sx-bed sx-bed-spoil", t!("Work table: the reach of the arm (world size X × Y)")),
    };
    let mut bed = Item::new(bed_class, bed_title, if robot { size_target.clone() } else { printable_target() });
    if delta {
        bed.shapes.push(Shape::Poly { points: circle_points([mid[0], mid[1], min[2]], bed_r, 48), class: "sx-fill" });
    } else {
        let (lo, hi) = (pmin, pmax);
        bed.shapes.push(Shape::Poly {
            points: vec![[lo[0], lo[1], lo[2]], [hi[0], lo[1], lo[2]], [hi[0], hi[1], lo[2]], [lo[0], hi[1], lo[2]]],
            class: "sx-fill",
        });
        // The grid of the plate starts at the world origin (the home offset): its lines are at
        // whole steps of world coordinates, whatever the home offset
        let step = grid_step((hi[0] - lo[0]).max(hi[1] - lo[1]));
        let grid_origin = logical_origin;
        let mut x = grid_origin[0] + ((lo[0] - grid_origin[0]) / step).ceil() * step;
        while x < hi[0] - 1e-6 {
            if x > lo[0] + 1e-6 {
                bed.shapes.push(Shape::Line { a: [x, lo[1], lo[2]], b: [x, hi[1], lo[2]], dashed: false });
            }
            x += step;
        }
        let mut y = grid_origin[1] + ((lo[1] - grid_origin[1]) / step).ceil() * step;
        while y < hi[1] - 1e-6 {
            if y > lo[1] + 1e-6 {
                bed.shapes.push(Shape::Line { a: [lo[0], y, lo[2]], b: [hi[0], y, lo[2]], dashed: false });
            }
            y += step;
        }
    }
    items.push(bed);

    // --- The navigable world: the operating area plus the margins, from the homing point (the
    // minimum of x, y, z) to the world size plus the margin after the area. Dashed; its edges on
    // the minimum side lead to the offset to origin, the others to the margin after the area
    let soft_max: P3 = if show_layout { std::array::from_fn(|i| max[i] + layout.margin_max[i].max(0.0)) } else { max };
    let travel_min: P3 = std::array::from_fn(|i| homing[i].min(min[i]));
    let mut volume = Item::new(
        "sx-volume",
        t!("Navigable world, from the homing point: the world size {x} × {y} × {z} mm (the operating area) plus the margins. This side: the offset to origin", x = fmt_mm(size[0]), y = fmt_mm(size[1]), z = fmt_mm(size[2])),
        Some(param_or(targets::HOMING_POINT, None, geometry_panel())),
    );
    let mut volume_max = Item::new(
        "sx-volume",
        t!("Navigable world, up to the world size plus the margin after the area (soft bounds). This side: the margin after the area"),
        Some(Target::param(geometry::MARGIN_MAX, None)),
    );
    if delta {
        let top = circle_points([mid[0], mid[1], max[2]], bed_r, 48);
        for i in 0..top.len() {
            volume.shapes.push(dashed(top[i], top[(i + 1) % top.len()]));
        }
        for k in 0..4 {
            let a = k as f64 * std::f64::consts::FRAC_PI_2 + 0.4;
            let p = [mid[0] + bed_r * a.cos(), mid[1] + bed_r * a.sin()];
            volume.shapes.push(dashed([p[0], p[1], min[2]], [p[0], p[1], max[2]]));
        }
    } else if g.axes[2] && size[2] > 0.0 {
        let (lo, hi) = box_edges_split(travel_min, soft_max, true);
        volume.shapes.extend(lo);
        volume_max.shapes.extend(hi);
    }
    items.push(volume);
    items.push(volume_max);

    if show_layout {
        // --- The operating area (the travel): a solid frame
        let p = size;
        let mut frame = Item::new(
            "sx-printable",
            t!("Operating area: {x} × {y} × {z} mm", x = fmt_mm(p[0]), y = fmt_mm(p[1]), z = fmt_mm(p[2])),
            printable_target(),
        );
        if g.axes[2] && p[2] > 0.0 {
            frame.shapes.extend(box_edges(pmin, pmax, false));
        } else {
            frame.shapes.extend(box_edges(pmin, [pmax[0], pmax[1], pmin[2]], false).into_iter().take(4));
        }
        items.push(frame);

        // --- The margins after the area (soft bounds): an arrow from the operating area to the end
        // of the soft travel, away from the origin, the axes, the end-stops and the dimensions: X
        // across the back face at mid height, Y along the top right edge, Z on the back right post
        let sides_max = [t!("right"), t!("back"), t!("top")];
        for axis in (0..3).filter(|i| g.axes[*i]) {
            let value = layout.margin_max[axis];
            if value <= 1e-9 {
                continue;
            }
            let mut at = match axis {
                0 => [pmin[0], pmax[1], (pmin[2] + pmax[2]) / 2.0],
                1 => [pmax[0], pmin[1], pmax[2]],
                _ => [pmax[0], pmax[1], pmin[2]],
            };
            let mut from = at;
            from[axis] = pmax[axis];
            at[axis] = pmax[axis] + value;
            let side = sides_max[axis].clone();
            let title = t!("{axis} margin after the area ({side}): {value} mm beyond the world size (soft bounds, not used by the firmware yet)", axis = XYZ[axis].to_uppercase(), side = side.clone(), value = fmt_mm(value));
            let label_at = [(from[0] + at[0]) / 2.0, (from[1] + at[1]) / 2.0, (from[2] + at[2]) / 2.0 + 0.025 * l];
            items.push(
                Item::new("sx-margin", title, Some(Target::param(geometry::MARGIN_MAX, Some(XYZ[axis]))))
                    .with([Shape::Arrow { a: from, b: at }, text(label_at, format!("{side} {}", fmt_mm(value)), "middle")]),
            );
        }
    }

    // --- The frame of the kinematics
    let head_h = 0.12 * l;
    let tip = [mid[0], mid[1], min[2] + if purpose == Purpose::Laser { 0.55 } else { 0.32 } * height];
    let gantry_z = tip[2] + head_h;
    let kin_target = Some(Target::route(Route::step(Step::Kinematics)));
    let mut frame = Item::new("sx-frame", t!("{kinematics} kinematics: change it in the Kinematics step", kinematics = g.kinematics.label()), kin_target.clone());
    let (x0, x1, y0, y1) = (min[0] - m, max[0] + m, min[1] - m, max[1] + m);
    match g.kinematics {
        Kinematics::Cartesian => match purpose {
            Purpose::Laser => {
                frame.shapes.extend([
                    line([x0, y0, gantry_z], [x0, y1, gantry_z]),
                    line([x1, y0, gantry_z], [x1, y1, gantry_z]),
                    line([x0, mid[1], gantry_z], [x1, mid[1], gantry_z]),
                ]);
            }
            Purpose::Cnc => {
                frame.shapes.extend([
                    line([x0, y0, min[2]], [x0, y1, min[2]]),
                    line([x1, y0, min[2]], [x1, y1, min[2]]),
                    line([x0, mid[1], min[2]], [x0, mid[1], gantry_z + m]),
                    line([x1, mid[1], min[2]], [x1, mid[1], gantry_z + m]),
                    line([x0, mid[1], gantry_z + m], [x1, mid[1], gantry_z + m]),
                    line([x0, mid[1], gantry_z], [x1, mid[1], gantry_z]),
                ]);
            }
            _ => {
                let top = max[2].max(gantry_z) + m;
                frame.shapes.extend([
                    line([x0, mid[1], min[2] - m], [x0, mid[1], top]),
                    line([x1, mid[1], min[2] - m], [x1, mid[1], top]),
                    line([x0, mid[1], top], [x1, mid[1], top]),
                    line([x0, mid[1], gantry_z], [x1, mid[1], gantry_z]),
                    line([mid[0], y0, min[2] - m], [mid[0], y1, min[2] - m]),
                ]);
            }
        },
        Kinematics::CoreXy => {
            let top = max[2].max(gantry_z) + m;
            for (x, y) in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)] {
                frame.shapes.push(line([x, y, min[2] - m], [x, y, top]));
            }
            frame.shapes.extend(box_edges([x0, y0, top], [x1, y1, top], false).into_iter().take(4));
            frame.shapes.extend([
                line([x0, y0, gantry_z], [x0, y1, gantry_z]),
                line([x1, y0, gantry_z], [x1, y1, gantry_z]),
                line([x0, tip[1], gantry_z], [x1, tip[1], gantry_z]),
            ]);
            // The two motors at the back
            frame.shapes.extend(centered_cuboid([x0, y1, gantry_z], [0.025 * l; 3], "sx-solid"));
            frame.shapes.extend(centered_cuboid([x1, y1, gantry_z], [0.025 * l; 3], "sx-solid"));
        }
        Kinematics::Delta => {
            let radius = 0.62 * size[0].max(size[1]);
            let top = max[2] + 0.35 * l;
            let towers: Vec<P3> = (0..3)
                .map(|k| {
                    let a = std::f64::consts::FRAC_PI_2 + k as f64 * std::f64::consts::TAU / 3.0 + std::f64::consts::PI;
                    [mid[0] + radius * a.cos(), mid[1] + radius * a.sin(), 0.0]
                })
                .collect();
            for (i, t) in towers.iter().enumerate() {
                let n = towers[(i + 1) % 3];
                frame.shapes.push(line([t[0], t[1], min[2] - m], [t[0], t[1], top]));
                frame.shapes.push(line([t[0], t[1], top], [n[0], n[1], top]));
                frame.shapes.push(line([t[0], t[1], min[2] - m], [n[0], n[1], min[2] - m]));
                // Carriage and arm to the effector
                let carriage = [t[0], t[1], tip[2] + 0.45 * l];
                frame.shapes.extend(centered_cuboid(carriage, [0.02 * l, 0.02 * l, 0.03 * l], "sx-solid"));
                frame.shapes.push(line(carriage, [tip[0] + (t[0] - tip[0]) * 0.06, tip[1] + (t[1] - tip[1]) * 0.06, gantry_z - 0.04 * l]));
            }
        }
        Kinematics::Anthropomorphic => {}
    }
    items.push(frame);

    // --- An articulated arm (incomplete): a base, the shoulder, the elbow and the wrist
    if robot && purpose == Purpose::RobotArm {
        let base = [mid[0], mid[1], min[2]];
        let shoulder = [mid[0], mid[1], min[2] + 0.3 * height];
        let elbow = [mid[0] + 0.25 * size[0].max(1.0), mid[1], min[2] + 0.75 * height];
        let wrist = [mid[0] + 0.45 * size[0].max(1.0), mid[1], min[2] + 0.45 * height];
        let mut arm = Item::new(
            "sx-legs",
            t!("Articulated arm: base, shoulder, elbow and wrist joints (incomplete in printhor)"),
            kin_target.clone(),
        )
        .with(centered_cuboid(base, [0.08 * l, 0.08 * l, 0.02 * l], "sx-solid"));
        arm.shapes.extend([line(base, shoulder), line(shoulder, elbow), line(elbow, wrist)]);
        arm.shapes.extend([
            Shape::Dot { at: shoulder, radius: 0.3 },
            Shape::Dot { at: elbow, radius: 0.3 },
            Shape::Dot { at: wrist, radius: 0.25 },
        ]);
        items.push(arm);
    }

    // --- A robot: body and legs
    if robot && purpose != Purpose::RobotArm {
        let body_z = min[2] + 0.45 * height;
        let half = [0.22 * size[0].max(1.0), 0.16 * size[1].max(1.0), 0.05 * l];
        items.push(
            Item::new("sx-robot", t!("Robot body: anthropomorphic kinematics"), kin_target.clone())
                .with(centered_cuboid([mid[0], mid[1], body_z], half, "sx-solid")),
        );
        let mut legs = Item::new("sx-legs", t!("Legs: hip, thigh and knee joints (servo directions in Stepper drivers)"), Some(param_or("SERVO_DIRECTION", None, Route::section(Step::Parameters, "drivers"))));
        for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let hip = [mid[0] + sx * half[0], mid[1] + sy * half[1], body_z];
            let knee = [hip[0] + sx * 0.16 * l, hip[1] + sy * 0.1 * l, body_z + 0.1 * l];
            let foot = [knee[0] + sx * 0.05 * l, knee[1] + sy * 0.03 * l, min[2]];
            legs.shapes.extend([line(hip, knee), line(knee, foot)]);
            legs.shapes.extend([Shape::Dot { at: hip, radius: 0.28 }, Shape::Dot { at: knee, radius: 0.28 }, Shape::Dot { at: foot, radius: 0.2 }]);
        }
        items.push(legs);
    }

    // --- The tool
    if !robot {
        let s = l;
        match purpose {
            Purpose::Fdm => {
                let block_z = tip[2] + 0.03 * s;
                let mut hotend = Item::new(
                    "sx-hotend",
                    t!("Hot-end: heater block and thermistor (Heaters and thermistors)"),
                    Some(Target::route(Route::section(Step::Parameters, "heaters"))),
                );
                hotend.shapes.extend(cuboid([tip[0] - 0.03 * s, tip[1] - 0.025 * s, block_z], [tip[0] + 0.03 * s, tip[1] + 0.025 * s, block_z + 0.035 * s], "sx-solid sx-heater"));
                hotend.shapes.extend(cuboid([tip[0] - 0.02 * s, tip[1] - 0.02 * s, block_z + 0.035 * s], [tip[0] + 0.02 * s, tip[1] + 0.02 * s, gantry_z], "sx-solid"));
                items.push(hotend);
                let tool_tip_target = param_or(targets::PROBE_OFFSET, None, offsets_panel());
                let r = 0.012 * s;
                let ring = [[tip[0] - r, tip[1] - r, block_z], [tip[0] + r, tip[1] - r, block_z], [tip[0] + r, tip[1] + r, block_z], [tip[0] - r, tip[1] + r, block_z]];
                let mut nozzle = Item::new("sx-nozzle", t!("Nozzle: the tool tip, origin of the tool to probe offset"), Some(tool_tip_target));
                for i in 0..4 {
                    nozzle.shapes.push(Shape::Poly { points: vec![ring[i], ring[(i + 1) % 4], tip], class: "sx-solid sx-brass" });
                }
                items.push(nozzle);
                if g.has_e {
                    items.push(
                        Item::new("sx-filament", t!("Extruder (E axis): steps per mm of the filament"), Some(param_or("DEFAULT_UNITS_PER_WU", Some("e"), Route::section(Step::Parameters, "steps"))))
                            .with([
                                dashed([tip[0], tip[1], gantry_z], [tip[0], tip[1], gantry_z + 0.12 * s]),
                                text([tip[0], tip[1], gantry_z + 0.15 * s], "E", "middle"),
                            ]),
                    );
                }
            }
            Purpose::Cnc => {
                let tool_target = Some(Target::route(Route::section(Step::Features, "tools")));
                let mut spindle = Item::new("sx-spindle", t!("Spindle: the tool output (M3/M4 S…, M5)"), tool_target.clone());
                spindle.shapes.extend(cuboid([tip[0] - 0.035 * s, tip[1] - 0.035 * s, tip[2] + 0.06 * s], [tip[0] + 0.035 * s, tip[1] + 0.035 * s, gantry_z + 0.08 * s], "sx-solid"));
                spindle.shapes.extend(cuboid([tip[0] - 0.015 * s, tip[1] - 0.015 * s, tip[2] + 0.035 * s], [tip[0] + 0.015 * s, tip[1] + 0.015 * s, tip[2] + 0.06 * s], "sx-solid sx-brass"));
                spindle.shapes.extend(cuboid([tip[0] - 0.005 * s, tip[1] - 0.005 * s, tip[2]], [tip[0] + 0.005 * s, tip[1] + 0.005 * s, tip[2] + 0.035 * s], "sx-solid sx-steel"));
                items.push(spindle);
            }
            Purpose::Laser | Purpose::Robot | Purpose::RobotArm => {
                let tool_target = Some(Target::route(Route::section(Step::Features, "tools")));
                let mut laser = Item::new("sx-laser", t!("Laser module: the tool output (M3 constant, M4 dynamic power)"), tool_target);
                laser.shapes.extend(cuboid([tip[0] - 0.035 * s, tip[1] - 0.03 * s, tip[2]], [tip[0] + 0.035 * s, tip[1] + 0.03 * s, gantry_z], "sx-solid"));
                items.push(laser);
                items.push(
                    Item::new("sx-beam", t!("Laser beam"), None).with([
                        Shape::Line { a: tip, b: [tip[0], tip[1], min[2]], dashed: true },
                        Shape::Dot { at: [tip[0], tip[1], min[2]], radius: 0.35 },
                    ]),
                );
            }
        }
    }

    // --- The probe and its offset from the tool tip (the tool to probe offset)
    if let (Some(o), false) = (g.probe_offset, robot) {
        let p = add(tip, o);
        let s = l;
        // The offsets first: the probe drawn over them takes the clicks on its body
        let corner_x = [p[0], tip[1], tip[2]];
        let corner_y = [p[0], p[1], tip[2]];
        for (axis, a, b, value) in [(0, tip, corner_x, o[0]), (1, corner_x, corner_y, o[1]), (2, corner_y, p, o[2])] {
            if value.abs() < 1e-9 {
                continue;
            }
            let title = t!("Tool to probe offset {axis}: {value} mm", axis = XYZ[axis].to_uppercase(), value = fmt_mm(value));
            let target = Some(param_or(targets::PROBE_OFFSET, Some(XYZ[axis]), offsets_panel()));
            items.push(Item::new("sx-offset", title.clone(), target.clone()).with([dashed(a, b)]));
            // Its value, once zoomed in enough to read it
            let label_at = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0, (a[2] + b[2]) / 2.0];
            items.push(
                Item::new("sx-offset", title, target)
                    .with([text(label_at, format!("\u{394}{} {}", XYZ[axis], fmt_mm(value)), "start")])
                    .shown_from_zoom(2.0),
            );
        }
        items.push(
            Item::new(
                "sx-probe",
                if g.has_param(targets::PROBE_OFFSET) {
                    t!("Probe: X {x} Y {y} Z {z} mm from the tool tip (tool to probe offset, M851)", x = fmt_mm(o[0]), y = fmt_mm(o[1]), z = fmt_mm(o[2]))
                } else {
                    t!("Probe: at the tool tip by default. This board has no build-time tool to probe offset for this kinematics: set it at runtime with M851 (and M500)")
                },
                Some(param_or(targets::PROBE_OFFSET, None, offsets_panel())),
            )
                .with(cuboid([p[0] - 0.012 * s, p[1] - 0.012 * s, p[2] + 0.02 * s], [p[0] + 0.012 * s, p[1] + 0.012 * s, p[2] + 0.07 * s], "sx-solid"))
                .with([line(p, [p[0], p[1], p[2] + 0.02 * s]), Shape::Dot { at: p, radius: 0.2 }]),
        );
        // The offsets in one label; zoomed in, the per-axis labels replace it
        items.push(
            Item::new("sx-probe", t!("Tool to probe offset (X / Y / Z, mm)"), Some(param_or(targets::PROBE_OFFSET, None, offsets_panel())))
                .with([text([p[0] + 0.03 * s, p[1], p[2] + 0.05 * s], t!("probe {x} / {y} / {z}", x = fmt_mm(o[0]), y = fmt_mm(o[1]), z = fmt_mm(o[2])), "start")])
                .hidden_from_zoom(2.0),
        );
    }

    // --- The laser/spindle of an FDM machine and its offset (M218): the tool selected with T1
    // (one extruder), whose tip the G-code positions are then. From the probe (where it triggers),
    // or from the nozzle tip without a probe
    if let (Some(o), Some(Purpose::Fdm) | None) = (g.laser_spindle_offset, g.purpose) {
        let probe = g.probe_offset.filter(|_| !robot);
        let from = probe.map_or(tip, |po| add(tip, po));
        let p = add(from, o);
        let s = l;
        let target = |axis: Option<&str>| Some(param_or(targets::LASER_SPINDLE_OFFSET, axis, offsets_panel()));
        let corner_x = [p[0], from[1], from[2]];
        let corner_y = [p[0], p[1], from[2]];
        for (axis, a, b, value) in [(0, from, corner_x, o[0]), (1, corner_x, corner_y, o[1]), (2, corner_y, p, o[2])] {
            if value.abs() < 1e-9 {
                continue;
            }
            let title = t!("Laser/spindle tool offset {axis}: {value} mm", axis = XYZ[axis].to_uppercase(), value = fmt_mm(value));
            items.push(Item::new("sx-offset", title.clone(), target(Some(XYZ[axis]))).with([dashed(a, b)]));
            let label_at = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0, (a[2] + b[2]) / 2.0];
            items.push(
                Item::new("sx-offset", title, target(Some(XYZ[axis])))
                    .with([text(label_at, format!("\u{394}{} {}", XYZ[axis], fmt_mm(value)), "start")])
                    .shown_from_zoom(2.0),
            );
        }
        // The module, up to the carriage, and its tip (the focus of the laser, the end of the bit)
        let top = gantry_z.max(p[2] + 0.1 * s);
        items.push(
            Item::new(
                "sx-laser",
                match probe {
                    Some(_) => t!("Laser/spindle: its tip X {x} Y {y} Z {z} mm from the probe (laser/spindle tool offset, M218). Selected with T1, the G-code positions are those of its tip", x = fmt_mm(o[0]), y = fmt_mm(o[1]), z = fmt_mm(o[2])),
                    None => t!("Laser/spindle: its tip X {x} Y {y} Z {z} mm from the nozzle tip (laser/spindle tool offset, M218). Selected with T1, the G-code positions are those of its tip", x = fmt_mm(o[0]), y = fmt_mm(o[1]), z = fmt_mm(o[2])),
                },
                target(None),
            )
            .with(cuboid([p[0] - 0.025 * s, p[1] - 0.02 * s, p[2] + 0.03 * s], [p[0] + 0.025 * s, p[1] + 0.02 * s, top], "sx-solid"))
            .with([line(p, [p[0], p[1], p[2] + 0.03 * s]), Shape::Dot { at: p, radius: 0.25 }]),
        );
        items.push(
            Item::new("sx-laser", t!("Laser/spindle tool offset (X / Y / Z, mm)"), target(None))
                .with([text([p[0] + 0.03 * s, p[1], p[2] + 0.05 * s], t!("laser/spindle {x} / {y} / {z}", x = fmt_mm(o[0]), y = fmt_mm(o[1]), z = fmt_mm(o[2])), "start")])
                .hidden_from_zoom(2.0),
        );
    }

    // --- The Z probe point: where the probe touches the bed to home Z
    if let (Some(zp), false) = (g.z_probe_point, robot) {
        let at = fu([zp[0], zp[1], pmin[2] - logical_origin[2]]);
        let r = 0.03 * l;
        items.push(
            Item::new(
                "sx-probe-point",
                t!("Z probe point: X {x} Y {y} (where the probe homes Z)", x = fmt_mm(zp[0]), y = fmt_mm(zp[1])),
                Some(Target::param(geometry::Z_PROBE_POINT, None)),
            )
            .with([
                Shape::Poly { points: circle_points(at, r, 20), class: "sx-ring" },
                line(add(at, [-1.6 * r, 0.0, 0.0]), add(at, [1.6 * r, 0.0, 0.0])),
                line(add(at, [0.0, -1.6 * r, 0.0]), add(at, [0.0, 1.6 * r, 0.0])),
                Shape::Dot { at, radius: 0.18 },
            ]),
        );
    }

    // --- End-stops (min or max): X on the top back edge, Y on the top left edge, Z at the bottom of
    // the back left post, away from the origin, the dimensions and the tool
    if !robot {
        let e = 0.03 * l;
        let top = if g.axes[2] && size[2] > 0.0 { max[2] } else { min[2] };
        let out = |is_max: bool| if is_max { e * 0.6 } else { -e * 0.6 };
        if g.axes[0] {
            let at = [endstop(0) + out(g.endstop_max[0]), max[1], top];
            let word = if g.endstop_max[0] { "max" } else { "min" };
            items.push(
                Item::new("sx-endstop", if g.endstop_max[0] { t!("X end-stop at the maximum (click to switch)") } else { t!("X end-stop at the minimum (click to switch)") }, Some(param_or(targets::X_HOME_TO_MAX, Some("x"), Route::section(Step::Parameters, "homing"))))
                    .with(centered_cuboid(at, [e * 0.6; 3], "sx-solid"))
                    .with([text(add(at, [0.0, e * 1.5, e * 1.4]), format!("X {word}"), "middle")]),
            );
        }
        if g.axes[1] {
            let at = [min[0], endstop(1) + out(g.endstop_max[1]), top];
            let word = if g.endstop_max[1] { "max" } else { "min" };
            items.push(
                Item::new("sx-endstop", if g.endstop_max[1] { t!("Y end-stop at the maximum: the nozzle over the back edge of the bed, a moving bed at the front (click to switch)") } else { t!("Y end-stop at the minimum: the nozzle over the front edge of the bed, a moving bed at the back (click to switch)") }, Some(param_or(targets::Y_HOME_TO_MAX, Some("y"), Route::section(Step::Parameters, "homing"))))
                    .with(centered_cuboid(at, [e * 0.6; 3], "sx-solid"))
                    .with([text(add(at, [-e * 1.4, 0.0, e * 1.2]), format!("Y {word}"), "end")]),
            );
        }
        if g.axes[2] {
            let at = [min[0] - e * 0.6, max[1] + e * 0.6, homing[2] + e * 0.6];
            let title = if g.probe_offset.is_some() {
                t!("Z end-stop: the probe, at the minimum (homing and probing)")
            } else {
                t!("Z end-stop at the minimum (homing)")
            };
            items.push(
                Item::new("sx-endstop", title, Some(Target::route(Route::section(Step::Parameters, "homing"))))
                    .with(centered_cuboid(at, [e * 0.6; 3], "sx-solid"))
                    .with([text(add(at, [-e * 1.4, 0.0, e * 0.4]), "Z min", "end")]),
            );
        }
    }

    // --- The logical origin (X0 Y0 Z0 of the G-code): a locator x, y, z at the home offset, from
    // the world origin (on it when the home offset is 0)
    let origin = world_origin;
    let home_offset = g.home_offset;
    {
        let len = 0.12 * l;
        let mut locator = Item::new(
            "sx-logical-origin",
            t!("Logical origin (X0 Y0 Z0 of the G-code, the origin of the Frame Units values), placed by the home offset from the world origin: X {x} Y {y} Z {z}", x = fmt_mm(home_offset[0]), y = fmt_mm(home_offset[1]), z = fmt_mm(home_offset[2])),
            Some(param_or(targets::HOME_OFFSET, None, geometry_panel())),
        );
        for i in (0..3).filter(|i| g.axes[*i]) {
            let mut tip = logical_origin;
            tip[i] += len;
            locator.shapes.push(Shape::Arrow { a: logical_origin, b: tip });
            let mut label = logical_origin;
            label[i] += len * 1.25;
            locator.shapes.push(text(label, format!("{}'", XYZ[i]), "middle"));
        }
        locator.shapes.push(Shape::Dot { at: logical_origin, radius: 0.26 });
        if home_offset.iter().any(|v| v.abs() > 1e-9) {
            locator.shapes.push(dashed(origin, logical_origin));
        }
        items.push(locator);
    }

    // --- The offset to origin: a vector from the world origin (the corner of the operating area) to
    // the homing point (the end-stops)
    if g.min.iter().any(|v| v.abs() > 1e-9) {
        items.push(
            Item::new(
                "sx-homing",
                t!("Offset to origin, from the world origin (the corner of the operating area) to the homing point (where the end-stops at the minimum are): X {x} Y {y} Z {z}", x = fmt_mm(g.min[0]), y = fmt_mm(g.min[1]), z = fmt_mm(g.min[2])),
                Some(param_or(targets::HOMING_POINT, None, geometry_panel())),
            )
            .with([Shape::Arrow { a: world_origin, b: homing }, Shape::Dot { at: homing, radius: 0.25 }]),
        );
    }

    // --- The world center: a frame coordinate (by convention, the center of the world size box);
    // an axis the build does not have, at the middle of the box
    // (computed on a machine with a operating area: the center of the world size box)
    let center_fu: P3 = if show_layout { layout.box_center() } else { g.center };
    let center: P3 = std::array::from_fn(|i| if g.axes[i] { logical_origin[i] + center_fu[i] } else { min[i] + size[i] / 2.0 });
    let c = 0.035 * l;
    items.push(
        Item::new(
            "sx-center",
            t!("World center: X {x} Y {y} Z {z}", x = fmt_mm(center_fu[0]), y = fmt_mm(center_fu[1]), z = fmt_mm(center_fu[2])),
            Some(param_or(targets::WORLD_CENTER, None, geometry_panel())),
        )
        .with([
            line(add(center, [-c, 0.0, 0.0]), add(center, [c, 0.0, 0.0])),
            line(add(center, [0.0, -c, 0.0]), add(center, [0.0, c, 0.0])),
            line(add(center, [0.0, 0.0, -c]), add(center, [0.0, 0.0, c])),
            Shape::Dot { at: center, radius: 0.18 },
        ]),
    );

    // --- Dimensions
    if !robot {
        // The operating area (the travel of a machine without one)
        let (lo, hi) = (pmin, pmax);
        let dim = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
        let dims: [(usize, P3, P3, P3, &str); 3] = [
            (0, [lo[0], min[1] - d, lo[2]], [hi[0], min[1] - d, lo[2]], [pmid[0], min[1] - 1.9 * d, lo[2]], "middle"),
            (1, [max[0] + d, lo[1], lo[2]], [max[0] + d, hi[1], lo[2]], [max[0] + 1.6 * d, pmid[1], lo[2]], "start"),
            (2, [max[0] + d, lo[1], lo[2]], [max[0] + d, lo[1], hi[2]], [max[0] + 1.6 * d, lo[1], lo[2] + dim[2] / 2.0], "start"),
        ];
        for (axis, a, b, label_at, anchor) in dims {
            if !g.axes[axis] || (axis == 2 && size[2] <= 0.0) || (delta && axis < 2) {
                continue;
            }
            let value = if g.size_known[axis] { format!("{} mm", fmt_mm(dim[axis])) } else { "? mm".into() };
            let tick = |p: P3| {
                let mut q = p;
                q[if axis == 2 { 0 } else { 2 }] += 0.02 * l;
                line(p, q)
            };
            items.push(
                Item::new(
                    "sx-dimension",
                    if show_layout {
                        t!("{axis} operating area: {value}", axis = XYZ[axis].to_uppercase(), value = value)
                    } else {
                        t!("{axis} travel (world size): {value}", axis = XYZ[axis].to_uppercase(), value = value)
                    },
                    Some(Target::param(targets::WORLD_SIZE, Some(XYZ[axis]))),
                )
                .with([line(a, b), tick(a), tick(b), text(label_at, format!("{} {value}", XYZ[axis].to_uppercase()), anchor)]),
            );
        }
        if delta {
            items.push(
                Item::new("sx-dimension", t!("Bed diameter: {d} mm", d = fmt_mm(2.0 * bed_r)), Some(Target::param(targets::WORLD_SIZE, Some("x"))))
                    .with([text([mid[0], min[1] - 1.4 * d, min[2]], format!("\u{2300} {} mm", fmt_mm(2.0 * bed_r)), "middle")]),
            );
        }
    }

    // --- The origin and the axes
    let axis_len = 0.2 * l;
    for (i, name) in XYZ.iter().enumerate() {
        if !g.axes[i] {
            continue;
        }
        let mut tip_at = origin;
        tip_at[i] = axis_len;
        let mut label_at = origin;
        label_at[i] = axis_len * 1.22;
        let class = ["sx-axis sx-axis-x", "sx-axis sx-axis-y", "sx-axis sx-axis-z"][i];
        let inverted = if g.inverted[i] { t!("inverted") } else { t!("normal") };
        let target = targets::INVERT_DIR
            .iter()
            .find(|(a, _)| a == name)
            .map(|(_, p)| param_or(p, None, Route::section(Step::Parameters, "drivers")));
        let title = match i {
            1 => t!("Y axis, positive direction: the nozzle towards the back of the bed (a moving bed comes towards you). Motor direction: {direction} (Stepper drivers)", direction = inverted),
            _ => t!("{axis} axis, positive direction. Motor direction: {direction} (Stepper drivers)", axis = name.to_uppercase(), direction = inverted),
        };
        items.push(
            Item::new(class, title, target)
                .with([Shape::Arrow { a: origin, b: tip_at }, text(label_at, name.to_uppercase(), "middle")]),
        );
    }
    items.push(
        Item::new(
            "sx-origin",
            t!("World origin (0, 0, 0 in world units), where the offset to origin starts (towards the end-stops). ENU, seen from the front: X+ right, Y+ the nozzle towards the back of the bed, Z+ up"),
            Some(param_or(targets::HOMING_POINT, None, geometry_panel())),
        )
            .with([Shape::Dot { at: origin, radius: 0.32 }, Shape::Text { at: origin, text: "0".into(), anchor: "end", dy: 1.3 }]),
    );
    let tool = if robot { [mid[0], mid[1], min[2] + 0.45 * height] } else { tip };
    Scene { items, tool }
}

/// The camera: orthographic, turned `yaw` around Z and tilted `pitch` down (degrees)
#[derive(Clone, Copy, Debug, PartialEq)]
struct Camera {
    yaw: f64,
    pitch: f64,
}

impl Camera {
    const ISO: Camera = Camera { yaw: -32.0, pitch: 26.0 };

    /// (screen x, screen y downwards, depth away from the viewer)
    fn project(&self, p: P3, center: P3) -> (f64, f64, f64) {
        let (x, y, z) = (p[0] - center[0], p[1] - center[1], p[2] - center[2]);
        let (sy, cy) = self.yaw.to_radians().sin_cos();
        let (sp, cp) = self.pitch.to_radians().sin_cos();
        let xr = x * cy - y * sy;
        let yr = x * sy + y * cy;
        (xr, -(z * cp + yr * sp), yr * cp - z * sp)
    }
}

fn shape_points(shape: &Shape) -> Vec<P3> {
    match shape {
        Shape::Line { a, b, .. } | Shape::Arrow { a, b } => vec![*a, *b],
        Shape::Poly { points, .. } => points.clone(),
        Shape::Dot { at, .. } | Shape::Text { at, .. } => vec![*at],
    }
}

/// The center of a scene (the rotation pivot)
fn center_of_items(items: &[&Item]) -> P3 {
    let mut lo = [f64::MAX; 3];
    let mut hi = [f64::MIN; 3];
    for p in items.iter().flat_map(|i| i.shapes.iter().flat_map(shape_points)) {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    if lo[0] > hi[0] {
        return [0.0; 3];
    }
    [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0]
}

fn render_shape(shape: &Shape, cam: Camera, center: P3, fs: f64) -> (f64, AnyView) {
    let pr = |p: P3| cam.project(p, center);
    match shape {
        Shape::Line { a, b, dashed } => {
            let (ax, ay, ad) = pr(*a);
            let (bx, by, bd) = pr(*b);
            let (x1, y1, x2, y2) = (format!("{ax:.2}"), format!("{ay:.2}"), format!("{bx:.2}"), format!("{by:.2}"));
            let view = view! {
                <line class="hit" x1=x1.clone() y1=y1.clone() x2=x2.clone() y2=y2.clone() />
                <line x1=x1 y1=y1 x2=x2 y2=y2 class:dashed=*dashed />
            }
            .into_any();
            ((ad + bd) / 2.0, view)
        }
        Shape::Arrow { a, b } => {
            let (ax, ay, ad) = pr(*a);
            let (bx, by, bd) = pr(*b);
            let (dx, dy) = (bx - ax, by - ay);
            let len = (dx * dx + dy * dy).sqrt().max(1e-9);
            let (ux, uy) = (dx / len, dy / len);
            let (h, w) = (fs * 0.85, fs * 0.38);
            let base = (bx - ux * h, by - uy * h);
            let points = format!(
                "{:.2},{:.2} {:.2},{:.2} {:.2},{:.2}",
                bx,
                by,
                base.0 - uy * w,
                base.1 + ux * w,
                base.0 + uy * w,
                base.1 - ux * w
            );
            let view = view! {
                <line x1=format!("{ax:.2}") y1=format!("{ay:.2}") x2=format!("{:.2}", base.0) y2=format!("{:.2}", base.1) />
                <polygon class="sx-head" points=points />
            }
            .into_any();
            ((ad + bd) / 2.0, view)
        }
        Shape::Poly { points, class } => {
            let projected: Vec<(f64, f64, f64)> = points.iter().map(|p| pr(*p)).collect();
            let depth = projected.iter().map(|p| p.2).sum::<f64>() / projected.len().max(1) as f64;
            let text = projected.iter().map(|(x, y, _)| format!("{x:.2},{y:.2}")).collect::<Vec<_>>().join(" ");
            (depth, view! { <polygon class=*class points=text /> }.into_any())
        }
        Shape::Dot { at, radius } => {
            let (x, y, d) = pr(*at);
            (d, view! { <circle cx=format!("{x:.2}") cy=format!("{y:.2}") r=format!("{:.2}", radius * fs) /> }.into_any())
        }
        Shape::Text { at, text, anchor, dy } => {
            let (x, y, d) = pr(*at);
            // An invisible box over the label: easy to point at (glyph gaps do not count as text)
            let width = text.chars().count() as f64 * 0.62 * fs + 0.4 * fs;
            let left = match *anchor {
                "middle" => x - width / 2.0,
                "end" => x - width + 0.2 * fs,
                _ => x - 0.2 * fs,
            };
            let view = view! {
                <rect
                    class="hit"
                    x=format!("{left:.2}")
                    y=format!("{:.2}", y + (dy - 0.95) * fs)
                    width=format!("{width:.2}")
                    height=format!("{:.2}", 1.3 * fs)
                />
                <text x=format!("{x:.2}") y=format!("{:.2}", y + dy * fs) text-anchor=*anchor font-size=format!("{fs:.2}")>
                    {text.clone()}
                </text>
            }
            .into_any();
            (d - 1e9, view)
        }
    }
}

#[component]
pub fn Schematic() -> impl IntoView {
    let studio = use_studio();
    let geometry = Memo::new(move |_| {
        studio
            .with_resolved(|r| r.spec.effective_purpose(r.catalog).map(|_| MachineGeometry::from_resolved(r)))
            .flatten()
    });
    let camera = RwSignal::new(Camera::ISO);
    // 1: the whole machine; more: closer to the tool, which moves to the center
    let zoom = RwSignal::new(1.0f64);
    // The size of the schematic on screen (CSS pixels): the scale of its texts
    let box_px = RwSignal::new((0.0f64, 0.0f64));
    let set_zoom = move |z: f64| zoom.set(z.clamp(1.0, MAX_ZOOM));
    // Starting over: the default view again
    Effect::new(move |_| {
        if studio.spec.with(|s| s.is_none()) {
            camera.set(Camera::ISO);
            zoom.set(1.0);
        }
    });
    // Drag state: start point and camera, whether it moved (then the click is not a link)
    let drag = StoredValue::new(None::<(f64, f64, Camera)>);
    let dragged = StoredValue::new(false);
    // Touch: the pointers down, and a pinch (distance and zoom at its start)
    let pointers = StoredValue::new(Vec::<(i32, f64, f64)>::new());
    let pinch = StoredValue::new(None::<(f64, f64)>);
    let spread = |p: &[(i32, f64, f64)]| (p[0].1 - p[1].1).hypot(p[0].2 - p[1].2).max(1.0);

    let on_down = move |ev: leptos::ev::PointerEvent| {
        if ev.button() != 0 {
            return;
        }
        pointers.update_value(|p| {
            p.retain(|(id, _, _)| *id != ev.pointer_id());
            p.push((ev.pointer_id(), ev.client_x() as f64, ev.client_y() as f64));
        });
        if pointers.with_value(|p| p.len()) == 2 {
            pinch.set_value(Some((pointers.with_value(|p| spread(p)), zoom.get_untracked())));
            drag.set_value(None);
            dragged.set_value(true);
            return;
        }
        drag.set_value(Some((ev.client_x() as f64, ev.client_y() as f64, camera.get_untracked())));
        dragged.set_value(false);
    };
    let on_move = move |ev: leptos::ev::PointerEvent| {
        pointers.update_value(|p| {
            if let Some(entry) = p.iter_mut().find(|(id, _, _)| *id == ev.pointer_id()) {
                (entry.1, entry.2) = (ev.client_x() as f64, ev.client_y() as f64);
            }
        });
        if let Some((d0, z0)) = pinch.get_value() {
            if pointers.with_value(|p| p.len()) >= 2 {
                set_zoom(z0 * pointers.with_value(|p| spread(p)) / d0);
            }
            return;
        }
        let Some((x0, y0, start)) = drag.get_value() else { return };
        if ev.buttons() & 1 == 0 {
            drag.set_value(None);
            return;
        }
        let (dx, dy) = (ev.client_x() as f64 - x0, ev.client_y() as f64 - y0);
        if !dragged.get_value() && dx.hypot(dy) < 4.0 {
            return;
        }
        if !dragged.get_value() {
            dragged.set_value(true);
            if let Some(el) = ev.current_target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()) {
                glue::capture_pointer(&el, ev.pointer_id());
            }
        }
        camera.set(Camera { yaw: start.yaw - dx * 0.45, pitch: (start.pitch + dy * 0.35).clamp(-5.0, 89.0) });
    };
    let on_up = move |ev: leptos::ev::PointerEvent| {
        drag.set_value(None);
        pointers.update_value(|p| p.retain(|(id, _, _)| *id != ev.pointer_id()));
        if pointers.with_value(|p| p.len()) < 2 {
            pinch.set_value(None);
        }
    };
    // The wheel (and a trackpad pinch, which comes as a wheel with Ctrl) zooms
    let container = NodeRef::<leptos::html::Div>::new();
    Effect::new(move |done: Option<bool>| {
        if done == Some(true) {
            return true;
        }
        let Some(element) = container.get() else { return false };
        glue::on_resize(&element, move |w, h| box_px.set((w, h)));
        glue::on_wheel(&element, move |delta, pinching| {
            let rate = if pinching { 0.01 } else { 0.0015 };
            set_zoom(zoom.get_untracked() * (-delta * rate).exp());
        });
        true
    });

    let drawing = move || {
        let g = geometry.get()?;
        let Scene { items, tool } = scene(&g);
        let z = zoom.get();
        let base: Vec<&Item> = items.iter().filter(|i| i.min_zoom == 0.0 && i.max_zoom.is_infinite()).collect();
        let center = center_of_items(&base);
        let cam = camera.get();
        // Fit the projected drawing (the zoom follows the rotation a little; the labels get room)
        let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
        for p in base.iter().flat_map(|i| i.shapes.iter().flat_map(shape_points)) {
            let (x, y, _) = cam.project(p, center);
            (x0, x1, y0, y1) = (x0.min(x), x1.max(x), y0.min(y), y1.max(y));
        }
        let (w, h) = ((x1 - x0).max(1.0), (y1 - y0).max(1.0));
        // The texts keep TEXT_PX on screen: their size in drawing units follows the scale of the
        // drawing (its box on screen), and so does the room the labels get around it. Without the
        // size of the box yet: a fraction of the drawing
        let (bw, bh) = box_px.get();
        let fit_fs = if bw > 0.0 && bh > 0.0 {
            // Twice: the room for the labels changes the scale a little
            let mut fs = h.max(w / 2.6) * 0.068;
            for _ in 0..2 {
                let (vw, vh) = (w + 9.2 * fs, h + 2.8 * fs);
                let px_per_unit = (bw / vw).min(bh / vh);
                fs = TEXT_PX / px_per_unit;
            }
            fs
        } else {
            h.max(w / 2.6) * 0.068
        };
        let (pad_x, pad_y) = (4.6 * fit_fs, 1.4 * fit_fs);
        // Zoomed in: a smaller window, moving from the center of the drawing to the tool; the text
        // and the marks keep their size on screen
        let (fx, fy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
        let (tx, ty, _) = cam.project(tool, center);
        let pull = 1.0 - 1.0 / (z * z);
        let (vx, vy) = (fx + (tx - fx) * pull, fy + (ty - fy) * pull);
        let (vw, vh) = ((w + 2.0 * pad_x) / z, (h + 2.0 * pad_y) / z);
        let fs = fit_fs / z;
        let view_box = format!("{:.2} {:.2} {:.2} {:.2}", vx - vw / 2.0, vy - vh / 2.0, vw, vh);
        let hot = studio.hot.get();
        let focused = studio.route.with(|r| if r.step == Step::Parameters { r.item.clone() } else { None });
        let parts = items
            .into_iter()
            .filter(|item| item.min_zoom <= z && z < item.max_zoom)
            .map(|item| {
                let mut shapes: Vec<(f64, AnyView)> = item.shapes.iter().map(|s| render_shape(s, cam, center, fs)).collect();
                shapes.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
                let param = item.target.as_ref().and_then(|t| t.param.clone());
                let is_hot = param.is_some() && (param == hot || param == focused);
                let edited = param.as_ref().is_some_and(|p| g.overridden.contains(p));
                let target = item.target.clone().map(|t| t.route);
                let linked = target.is_some();
                let go = {
                    let target = target.clone();
                    move || {
                        if let Some(route) = target.clone() {
                            studio.navigate(route);
                        }
                    }
                };
                let go_key = go.clone();
                view! {
                    <g
                        class=format!(
                            "sx-item {}{}{}{}",
                            item.class,
                            if linked { " link" } else { "" },
                            if is_hot { " hot" } else { "" },
                            if edited { " edited" } else { "" }
                        )
                        tabindex=if linked { "0" } else { "-1" }
                        role=if linked { "link" } else { "presentation" }
                        aria-label=item.title.clone()
                        on:click=move |_| {
                            if !dragged.get_value() {
                                go();
                            }
                        }
                        on:keydown=move |ev| {
                            if ev.key() == "Enter" || ev.key() == " " {
                                ev.prevent_default();
                                go_key();
                            }
                        }
                    >
                        <title>{item.title.clone()}</title>
                        {shapes.into_iter().map(|(_, v)| v).collect_view()}
                    </g>
                }
            })
            .collect_view();
        Some(view! {
            <svg
                class="schematic-svg"
                viewBox=view_box
                preserveAspectRatio="xMidYMid meet"
                role="group"
                aria-label=t!("Machine schematic: drag to rotate, select a part to edit it")
                on:pointerdown=on_down
                on:pointermove=on_move
                on:pointerup=on_up
                on:pointercancel=on_up
            >
                {parts}
            </svg>
        })
    };

    let preset = move |cam: Camera| camera.set(cam);
    // The caption: the machine (`3D printer · Cartesian`); the zoom and the hints after a hover of
    // two seconds on it
    let caption = move || {
        geometry.get().map(|g| {
            let purpose = g.purpose.map(|p| p.label()).unwrap_or_default();
            format!("{purpose} \u{b7} {}", g.kinematics.label())
        })
    };
    let zoom_text = move || {
        let z = zoom.get();
        if z > 1.01 { format!(" \u{b7} \u{d7}{z:.1}") } else { String::new() }
    };
    let caption_open = RwSignal::new(false);
    let caption_timer = StoredValue::new(None::<TimeoutHandle>);
    let caption_enter = move |_| {
        caption_timer.update_value(|t| {
            if let Some(t) = t.take() {
                t.clear();
            }
            *t = set_timeout_with_handle(move || caption_open.set(true), std::time::Duration::from_secs(2)).ok();
        });
    };
    let caption_leave = move |_| {
        caption_timer.update_value(|t| {
            if let Some(t) = t.take() {
                t.clear();
            }
        });
        caption_open.set(false);
    };

    view! {
        <div class="schematic" node_ref=container>
            <Show
                when=move || geometry.with(|g| g.is_some())
                fallback=move || {
                    let message = if studio.spec.with(|s| s.is_none()) {
                        {t!("Pick a board, then the purpose of the machine: its 3D schematic appears here.")}
                    } else {
                        {t!("Choose the purpose of the machine to see its 3D schematic here.")}
                    };
                    view! {
                        <div class="schematic-empty">
                            <svg viewBox="0 0 120 80" class="schematic-ghost" aria-hidden="true">
                                <path d="M20 60 L60 72 L100 60 L60 48 Z M20 60 V24 L60 12 L100 24 V60 M60 48 V12 M20 24 L60 36 L100 24 M60 36 V72" />
                            </svg>
                            <p>{message}</p>
                        </div>
                    }
                }
            >
                {drawing}
                <div class="schematic-caption" class:open=move || caption_open.get() on:mouseenter=caption_enter on:mouseleave=caption_leave>
                    <span>{caption}</span>
                    <span class="schematic-caption-more">
                        {zoom_text}
                        <span class="muted">" \u{b7} " {t!("drag to rotate, wheel or pinch to zoom on the tool \u{b7} click a part to edit it")}</span>
                    </span>
                </div>
                // The controls: a narrow column at the left, the same size at any zoom
                <div class="schematic-tools" role="group" aria-label=t!("Views")>
                    <div class="schematic-zoom" role="group" aria-label=t!("Zoom")>
                        <button class="btn btn-tiny" title=t!("Zoom in on the tool") on:click=move |_| set_zoom(zoom.get_untracked() * 1.5)>
                            "+"
                        </button>
                        <button
                            class="btn btn-tiny"
                            title=t!("Zoom out (double click: the whole machine)")
                            prop:disabled=move || zoom.get() <= 1.0
                            on:click=move |_| set_zoom(zoom.get_untracked() / 1.5)
                            on:dblclick=move |_| set_zoom(1.0)
                        >
                            "\u{2212}"
                        </button>
                    </div>
                    <button class="btn btn-tiny" on:click=move |_| preset(Camera::ISO)>"3D"</button>
                    <button class="btn btn-tiny" on:click=move |_| preset(Camera { yaw: 0.0, pitch: 4.0 })>{t!("Front")}</button>
                    <button class="btn btn-tiny" on:click=move |_| preset(Camera { yaw: -90.0, pitch: 4.0 })>{t!("Side")}</button>
                    <button class="btn btn-tiny" on:click=move |_| preset(Camera { yaw: 0.0, pitch: 89.0 })>{t!("Top")}</button>
                </div>
            </Show>
            // The size of the schematic (the header grows with it)
            <label class="schematic-size" title=t!("Size of the 3D schematic (double click: the default)")>
                <span aria-hidden="true">"\u{2195}"</span>
                <input
                    type="range"
                    class="size-3d"
                    // The default size is the smallest
                    min=move || glue::root_px("--schematic-h").to_string()
                    max="700"
                    step="10"
                    aria-label=t!("Size of the 3D schematic")
                    prop:value=move || studio.schematic_h.get().unwrap_or_else(|| glue::root_px("--schematic-h")).to_string()
                    on:input=move |ev| {
                        if let Ok(h) = event_target_value(&ev).parse::<f64>() {
                            studio.schematic_h.set(Some(h));
                        }
                    }
                    on:dblclick=move |_| studio.schematic_h.set(None)
                />
            </label>
        </div>
    }
}
