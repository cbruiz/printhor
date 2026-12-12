//! The 3D schematic of the machine in the header: two boxes, the world (from its corner 0, 0, 0:
//! left, front, bottom) and the operating area inside it (the printable area of a printer) at the
//! offset to origin, the axes, the end-stops (min or max), the probe offset, the frame of the
//! kinematics and the tool of the purpose. It follows the configuration live, every part links to
//! the input that sets it. A drag rotates it, a drag with Shift moves the camera (as in a CAD);
//! the arrow keys and a pad of buttons do the same without dragging, and a panel shows the
//! coordinates under the pointer (of the G-code: from the logical origin).
//!
//! Over the machine, what the calibration tests shown make ([TestPreview], the eyes beside their
//! titles): the blocks they print, the lines the laser burns and the sheet under them.
//!
//! Plain SVG with the projection computed here (a perspective in the free 3D view, orthographic in
//! the front, side and top views): no WebGL, nothing to download, crisp at any size, and it works
//! offline like the rest of the PWA.

use leptos::prelude::*;
use studio_core::geometry;
use studio_core::machine::{Kinematics, MachineGeometry, Purpose, targets};
use studio_core::print_tests::Part;
use wasm_bindgen::JsCast;

use crate::app::use_studio;
use crate::glue;
use crate::route::{Route, Step};

type P3 = [f64; 3];

/// What a print of a calibration test makes, drawn over the machine: one per eye pressed beside the
/// titles of the tests (its single result or its row of results)
#[derive(Clone, Debug, PartialEq)]
pub struct TestPreview {
    /// Which print of which test (its eye)
    pub key: String,
    /// The section of the test, where its parts link to
    pub section: &'static str,
    /// Its name, drawn beside it
    pub title: String,
    /// The value of each result (with its unit), for the tooltips
    pub results: Vec<String>,
    /// What it makes (G-code coordinates)
    pub parts: Vec<Part>,
}

/// A drawing primitive, in world coordinates (mm)
#[derive(Clone, Debug)]
enum Shape {
    Line { a: P3, b: P3, dashed: bool },
    /// A line with an arrow head at `b`
    Arrow { a: P3, b: P3 },
    Poly { points: Vec<P3>, class: &'static str },
    /// A dot; the radius is in units of the font size
    Dot { at: P3, radius: f64 },
    /// A text; `dx` and `dy` move it on screen, in units of the font size
    Text { at: P3, text: String, anchor: &'static str, dx: f64, dy: f64 },
    /// The label of a mark at `at`, placed when drawn: on the side of the mark that `out` (a
    /// direction in the world) points to on screen, or the nearest side clear of the other texts
    /// and marks (see `place_labels`)
    Label { at: P3, out: P3, text: String },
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
    /// A link for the pointer only, out of the tab order and hidden from screen readers (a link
    /// with a label goes to the same place)
    pointer_only: bool,
}

impl Item {
    fn new(class: &'static str, title: impl Into<String>, target: Option<Target>) -> Item {
        Item { class, title: title.into(), shapes: Vec::new(), target, min_zoom: 0.0, max_zoom: f64::INFINITY, pointer_only: false }
    }

    fn pointer_only(mut self) -> Item {
        self.pointer_only = true;
        self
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
    Shape::Text { at, text: text.into(), anchor, dx: 0.0, dy: 0.35 }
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

/// How near a marked point the pointer snaps to it (CSS pixels)
const SNAP_PX: f64 = 8.0;

/// The drawing of a machine: its parts, the point the zoom closes in on (the tool tip, the body of
/// a robot), the logical origin (X0 Y0 Z0 of the G-code), where the coordinates under the pointer
/// are taken from, and the marked points the pointer snaps to
struct Scene {
    items: Vec<Item>,
    tool: P3,
    logical: P3,
    snaps: Vec<P3>,
}

/// Every part of the drawing of a machine, and what the calibration tests shown make
fn scene(g: &MachineGeometry, previews: &[TestPreview]) -> Scene {
    let mut items = Vec::new();
    let size = g.size;
    // Built in the world coordinates of the firmware: the world origin (0, 0, 0 in world units) is
    // the corner of the operating area, the travel starts at the offset to origin, and the logical
    // origin (X0 Y0 Z0 of the G-code, the origin of every Frame Units value) is at the home offset.
    // Drawn from the corner of the world instead (see `corner`, at the end)
    let world_origin: P3 = [0.0; 3];
    let logical_origin = g.home_offset;
    let fu = |p: P3| -> P3 { std::array::from_fn(|i| logical_origin[i] + p[i]) };
    let min = world_origin;
    let max = g.max();
    let travel_start: P3 = std::array::from_fn(|i| world_origin[i] + g.min[i]);
    let robot = g.kinematics == Kinematics::Anthropomorphic;
    let purpose = g.purpose.unwrap_or(Purpose::Fdm);
    let l = size[0].max(size[1]).max(size[2]).max(1.0);
    let m = 0.06 * l;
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
    // size (a robot works in joint space): the bed and a solid frame
    let layout = g.layout;
    let show_layout = !robot && !delta && (0..3).all(|i| !g.axes[i] || g.size_known[i]);
    let (pmin, pmax) = (min, max);
    let printable_target = || Some(Target::param(targets::WORLD_SIZE, None));

    // The world: it always contains the operating area and the travel. From the offset to origin
    // (the start of the travel), or the corner of the operating area if it is further, to the end of
    // the travel or of the operating area, whichever is further, plus the margin after the area
    // (it grows with it). The end of the travel is the world size, or on an axis homed towards its
    // maximum the offset to origin plus the world size: where the firmware takes its end-stop
    let travel_end: P3 = std::array::from_fn(|i| if g.endstop_max[i] { g.endstop(i) } else { max[i] });
    let soft_max: P3 = std::array::from_fn(|i| travel_end[i].max(max[i]) + if show_layout { layout.margin_max[i].max(0.0) } else { 0.0 });
    let travel_min: P3 = std::array::from_fn(|i| travel_start[i].min(min[i]));
    let volume_drawn = !delta && g.axes[2] && size[2] > 0.0;
    // The corner of the world: the drawing is moved so that it is (0, 0, 0), the origin of its axes:
    // its minimum, left, front (ENU: Y+ towards the back) and bottom. The operating area starts at
    // the offset to origin from it
    let corner = travel_min;
    let world_target = || Some(Target::route(geometry_panel()));
    // The labels of the boxes and of the end-stops, drawn last: beside their marks, clear of the
    // rest
    let mut labels = Vec::new();
    // The marked points the coordinates under the pointer snap to: the corners of the two boxes
    let mut snaps = vec![corner, world_origin];

    // --- The bed (or the ground of a robot): the operating area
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
    }
    items.push(bed);

    // --- The floor grid: a plane through the offset to origin (the corner 0, 0, 0 of the world),
    // not on the operating area: its lines at whole steps from it, over the floor of the world. Its
    // edges are the world box's when it is drawn. Only a drawing: the pointer goes through it to
    // the bed
    if !delta {
        let z = travel_start[2];
        let (lo, hi) = (travel_min, soft_max);
        let step = grid_step((hi[0] - lo[0]).max(hi[1] - lo[1]));
        let edges = !volume_drawn;
        let mut grid = Item::new(
            if robot { "sx-grid sx-grid-ground" } else { "sx-grid" },
            t!("Floor grid, from the offset to origin: a line every {step} mm", step = fmt_mm(step)),
            None,
        )
        .pointer_only();
        let mut x = travel_start[0] + ((lo[0] - travel_start[0]) / step).ceil() * step;
        while x < hi[0] + 1e-6 {
            if edges || (x > lo[0] + 1e-6 && x < hi[0] - 1e-6) {
                grid.shapes.push(Shape::Line { a: [x, lo[1], z], b: [x, hi[1], z], dashed: false });
            }
            x += step;
        }
        let mut y = travel_start[1] + ((lo[1] - travel_start[1]) / step).ceil() * step;
        while y < hi[1] + 1e-6 {
            if edges || (y > lo[1] + 1e-6 && y < hi[1] - 1e-6) {
                grid.shapes.push(Shape::Line { a: [lo[0], y, z], b: [hi[0], y, z], dashed: false });
            }
            y += step;
        }
        items.push(grid);
    }

    // --- The world (above), a box; its edges on the minimum side lead to the offset to origin, the
    // others to the margin after the area
    let extent: P3 = std::array::from_fn(|i| soft_max[i] - travel_min[i]);
    let world_title = t!("World: {x} × {y} × {z} mm, from its corner 0, 0, 0 (left, front, bottom): the operating area at the offset to origin, plus the margins after it", x = fmt_mm(extent[0]), y = fmt_mm(extent[1]), z = fmt_mm(extent[2]));
    let mut volume = Item::new(
        "sx-world",
        t!("{world}. This side: the offset to origin", world = world_title.clone()),
        Some(param_or(targets::HOMING_POINT, None, geometry_panel())),
    );
    let mut volume_max = Item::new(
        "sx-world",
        t!("{world}. This side: the margin after the area (soft bounds)", world = world_title.clone()),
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
    } else if volume_drawn {
        let (lo, hi) = box_edges_split(travel_min, soft_max, false);
        volume.shapes.extend(lo);
        volume_max.shapes.extend(hi);
        // Its name on its top edge, at the back on the left
        labels.push(Item::new("sx-world", world_title, world_target()).with([Shape::Label {
            at: [travel_min[0], soft_max[1], soft_max[2]],
            out: [-1.0, 1.0, 1.0],
            text: t!("World"),
        }]));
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
        // Its name on its top edge, at the front on the right
        let name = match purpose {
            Purpose::Fdm => t!("Printable area"),
            Purpose::Cnc => t!("Machinable area"),
            Purpose::Laser => t!("Engraving area"),
            Purpose::Robot | Purpose::RobotArm => t!("Operating area"),
        };
        labels.push(
            Item::new("sx-printable", t!("Operating area: {x} × {y} × {z} mm", x = fmt_mm(p[0]), y = fmt_mm(p[1]), z = fmt_mm(p[2])), printable_target())
                .with([Shape::Label { at: [pmax[0], pmin[1], if g.axes[2] { pmax[2] } else { pmin[2] }], out: [1.0, -1.0, 1.0], text: name }]),
        );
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

    // --- End-stops (min or max), on the faces of the world box, lined up with the Z probe point
    // (without one, the center of the operating area): X on its left face (min) or its right face
    // (max), at the Y of the probe point and the Z 0 of the world; Y on its back face (min) or its
    // front face (max), at the X of the probe point and the Z 0 of the world: the side of the switch
    // of a moving bed, which goes backwards towards the lowest Y; Z on its floor, at the X 0 of the
    // world and the Y of the probe point. Each one out of its face; the homing point at the corner
    // where their faces meet (on a bed slinger: left, back, bottom). Drawn before the tool (in front of them in most views); their labels are drawn last, beside
    // them where they cover nothing else
    if !robot {
        let e = 0.03 * l;
        let (lo, hi) = (travel_min, soft_max);
        let probe_xy = g.z_probe_point.map_or(mid, |zp| [logical_origin[0] + zp[0], logical_origin[1] + zp[1]]);
        let word = |is_max: bool| if is_max { "max" } else { "min" };
        // The face of each end-stop on its axis, and the way out of the frame there
        let (x_face, x_out) = if g.endstop_max[0] { (hi[0], 1.0) } else { (lo[0], -1.0) };
        let (y_face, y_out) = if g.endstop_max[1] { (lo[1], -1.0) } else { (hi[1], 1.0) };
        let homing_point = [x_face, y_face, lo[2]];
        snaps.push(homing_point);
        let homing_target = || Some(Target::route(Route::section(Step::Parameters, "homing")));
        // A mark (for the pointer) and its label (a link for everyone), to the same place
        let mut endstop = |at: P3, out: P3, label: String, title: String, target: Option<Target>| {
            items.push(Item::new("sx-endstop", title.clone(), target.clone()).pointer_only().with(centered_cuboid(at, [e * 0.6; 3], "sx-solid")));
            labels.push(Item::new("sx-endstop", title, target).with([Shape::Label { at, out, text: label }]));
        };
        if g.axes[0] {
            endstop(
                [x_face + x_out * e * 0.6, probe_xy[1], lo[2]],
                [x_out, 0.0, 0.0],
                format!("X {}", word(g.endstop_max[0])),
                if g.endstop_max[0] { t!("X end-stop at the maximum (click to switch)") } else { t!("X end-stop at the minimum (click to switch)") },
                Some(param_or(targets::X_HOME_TO_MAX, Some("x"), Route::section(Step::Parameters, "homing"))),
            );
        }
        if g.axes[1] {
            endstop(
                [probe_xy[0], y_face + y_out * e * 0.6, lo[2]],
                [0.0, y_out, 0.0],
                format!("Y {}", word(g.endstop_max[1])),
                if g.endstop_max[1] { t!("Y end-stop at the maximum: at the front, where a moving bed goes towards the highest Y (the nozzle over the back edge of the bed) (click to switch)") } else { t!("Y end-stop at the minimum: at the back, where a moving bed goes towards the lowest Y (the nozzle over the front edge of the bed) (click to switch)") },
                Some(param_or(targets::Y_HOME_TO_MAX, Some("y"), Route::section(Step::Parameters, "homing"))),
            );
        }
        if g.axes[2] {
            let title = if g.probe_offset.is_some() {
                t!("Z end-stop: the probe, at the minimum (homing and probing)")
            } else {
                t!("Z end-stop at the minimum (homing)")
            };
            endstop([lo[0], probe_xy[1], lo[2] - e * 0.6], [0.0, 0.0, -1.0], "Z min".into(), title, homing_target());
        }
        // The homing point: the corner of the world where the end-stops are
        let title = t!("Homing point: the corner of the world where the end-stops are (X {x}, Y {y}, Z min). Y min is at the back, where a moving bed goes towards the lowest Y", x = word(g.endstop_max[0]), y = word(g.endstop_max[1]));
        items.push(
            Item::new("sx-homing-point", title.clone(), homing_target())
                .pointer_only()
                .with([Shape::Poly { points: circle_points(homing_point, 0.03 * l, 20), class: "sx-ring" }, Shape::Dot { at: homing_point, radius: 0.3 }]),
        );
        labels.push(Item::new("sx-homing-point", title, homing_target()).with([Shape::Label { at: homing_point, out: [x_out, 0.0, -1.0], text: "home".into() }]));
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
        snaps.push(at);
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

    // --- The offset to origin: from the corner of the operating area (the world origin of the
    // firmware) to the corner 0, 0, 0 of the world
    if corner.iter().any(|v| v.abs() > 1e-9) {
        items.push(
            Item::new(
                "sx-homing",
                t!("Offset to origin: X {x} Y {y} Z {z}, from the corner of the operating area to the corner 0, 0, 0 of the world", x = fmt_mm(g.min[0]), y = fmt_mm(g.min[1]), z = fmt_mm(g.min[2])),
                Some(param_or(targets::HOMING_POINT, None, geometry_panel())),
            )
            .with([Shape::Arrow { a: world_origin, b: corner }]),
        );
    }

    // --- The logical origin (X0 Y0 Z0 of the G-code), where the coordinates under the pointer
    // start: the corner of the operating area moved by the home offset (dashed, when it is not 0).
    // The mark for the pointer, its label for everyone
    {
        let ho = g.home_offset;
        let title = t!("Logical origin (X0 Y0 Z0 of the G-code), where the coordinates under the pointer start: the corner of the operating area moved by the home offset X {x} Y {y} Z {z}", x = fmt_mm(ho[0]), y = fmt_mm(ho[1]), z = fmt_mm(ho[2]));
        let target = Some(param_or(targets::HOME_OFFSET, None, geometry_panel()));
        let mut mark = Item::new("sx-logical-origin", title.clone(), target.clone()).pointer_only();
        if ho.iter().any(|v| v.abs() > 1e-9) {
            mark.shapes.push(dashed(world_origin, logical_origin));
        }
        mark.shapes.push(Shape::Poly { points: circle_points(logical_origin, 0.025 * l, 20), class: "sx-ring" });
        mark.shapes.push(Shape::Dot { at: logical_origin, radius: 0.3 });
        items.push(mark);
        labels.push(Item::new("sx-logical-origin", title, target).with([Shape::Label { at: logical_origin, out: [1.0, -1.0, 1.0], text: "X0 Y0 Z0".into() }]));
        snaps.push(logical_origin);
    }

    // --- The origin and the axes, at the corner of the world
    let origin = corner;
    let axis_len = 0.2 * l;
    for (i, name) in XYZ.iter().enumerate() {
        if !g.axes[i] {
            continue;
        }
        let mut tip_at = origin;
        tip_at[i] += axis_len;
        let mut label_at = origin;
        label_at[i] += axis_len * 1.22;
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
            t!("Origin of the world (0, 0, 0): its corner at the left, the front and the bottom, the operating area at the offset to origin from it. ENU, seen from the front: X+ right, Y+ the nozzle towards the back of the bed, Z+ up"),
            Some(param_or(targets::HOMING_POINT, None, geometry_panel())),
        )
            .with([Shape::Dot { at: origin, radius: 0.32 }, Shape::Text { at: origin, text: "0".into(), anchor: "end", dx: 0.0, dy: 1.3 }]),
    );
    // --- What the calibration tests shown make (the eyes beside their titles), from the logical
    // origin (G-code coordinates): the sheets of material first, then the printed blocks and walls,
    // the cuts of the laser on them last. A mark for the pointer each, the name of the test a link
    // for everyone (to its section)
    for p in previews {
        let target = || Some(Target::route(Route::section(Step::Tests, p.section)));
        let title = |result: Option<usize>| match result.and_then(|i| p.results.get(i).map(|v| (i, v))) {
            Some((i, value)) => t!("{test}, result {n}: {value}", test = p.title.clone(), n = i + 1, value = value.clone()),
            None => p.title.clone(),
        };
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        let mut grow = |q: P3| {
            for k in 0..3 {
                lo[k] = lo[k].min(q[k]);
                hi[k] = hi[k].max(q[k]);
            }
        };
        let mut layers: [Vec<Item>; 3] = Default::default();
        for part in &p.parts {
            match part {
                Part::Sheet { min, max } => {
                    let (a, b) = (fu(*min), fu(*max));
                    layers[0].push(Item::new("sx-test-sheet", t!("{test}: the sheet of material, {thickness} mm", test = p.title.clone(), thickness = fmt_mm(max[2] - min[2])), target()).pointer_only().with(cuboid(a, b, "sx-test-face")));
                }
                Part::Block { min, max, result } => {
                    let (a, b) = (fu(*min), fu(*max));
                    grow(a);
                    grow(b);
                    layers[1].push(Item::new("sx-test", title(*result), target()).pointer_only().with(cuboid(a, b, "sx-test-face")));
                }
                Part::Wall { points, z, result } => {
                    let at = |q: &[f64; 2], h: f64| fu([q[0], q[1], h]);
                    let faces = points.windows(2).map(|w| Shape::Poly { points: vec![at(&w[0], z[0]), at(&w[1], z[0]), at(&w[1], z[1]), at(&w[0], z[1])], class: "sx-test-face" });
                    points.iter().for_each(|q| {
                        grow(at(q, z[0]));
                        grow(at(q, z[1]));
                    });
                    layers[1].push(Item::new("sx-test", title(*result), target()).pointer_only().with(faces));
                }
                Part::Cut { points, result } => {
                    let lines = points.windows(2).map(|w| line(fu(w[0]), fu(w[1])));
                    points.iter().for_each(|q| grow(fu(*q)));
                    layers[2].push(Item::new("sx-test-cut", title(*result), target()).pointer_only().with(lines));
                }
            }
        }
        items.extend(layers.into_iter().flatten());
        if lo[0] <= hi[0] {
            labels.push(
                Item::new("sx-test-label", t!("What the calibration test makes, drawn: its section in Calibration tests"), target())
                    .with([Shape::Label { at: [lo[0], lo[1], hi[2]], out: [-1.0, -1.0, 1.0], text: p.title.clone() }]),
            );
        }
    }

    // The labels, over everything
    items.extend(labels);
    let tool = if robot { [mid[0], mid[1], min[2] + 0.45 * height] } else { tip };
    // From the corner of the world
    let by = scale(corner, -1.0);
    for item in &mut items {
        for shape in &mut item.shapes {
            match shape {
                Shape::Line { a, b, .. } | Shape::Arrow { a, b } => (*a, *b) = (add(*a, by), add(*b, by)),
                Shape::Poly { points, .. } => points.iter_mut().for_each(|p| *p = add(*p, by)),
                Shape::Dot { at, .. } | Shape::Text { at, .. } | Shape::Label { at, .. } => *at = add(*at, by),
            }
        }
    }
    // The coordinates under the pointer are those of the G-code: from the logical origin, the
    // corner of the operating area moved by the home offset
    let snaps = snaps.into_iter().map(|p| add(p, by)).collect();
    Scene { items, tool: add(tool, by), logical: add(logical_origin, by), snaps }
}

/// How the schematic is seen: the free 3D view in perspective, or an orthographic view along an
/// axis
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ViewMode {
    Perspective,
    Front,
    Side,
    Top,
}

impl ViewMode {
    /// The camera of the view (the free view starts at the 3D one)
    fn camera(self) -> Camera {
        match self {
            ViewMode::Perspective => Camera::ISO,
            ViewMode::Front => Camera { yaw: 0.0, pitch: 0.0 },
            // From the right
            ViewMode::Side => Camera { yaw: -90.0, pitch: 0.0 },
            ViewMode::Top => Camera { yaw: 0.0, pitch: 90.0 },
        }
    }

    /// The axis an orthographic view looks along: left out of the coordinates under the pointer
    fn depth_axis(self) -> Option<usize> {
        match self {
            ViewMode::Perspective => None,
            ViewMode::Front => Some(1),
            ViewMode::Side => Some(0),
            ViewMode::Top => Some(2),
        }
    }
}

/// The camera: turned `yaw` around Z and tilted `pitch` down (degrees)
#[derive(Clone, Copy, Debug, PartialEq)]
struct Camera {
    yaw: f64,
    pitch: f64,
}

impl Camera {
    const ISO: Camera = Camera { yaw: -32.0, pitch: 26.0 };

    /// The axes of the screen in world coordinates (ENU: Y+ towards the back): right, up, and away
    /// from the viewer
    fn axes(&self) -> [P3; 3] {
        let (sy, cy) = self.yaw.to_radians().sin_cos();
        let (sp, cp) = self.pitch.to_radians().sin_cos();
        [[cy, -sy, 0.0], [sy * sp, cy * sp, cp], [sy * cp, cy * cp, -sp]]
    }
}

fn sub(a: P3, b: P3) -> P3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: P3, k: f64) -> P3 {
    [a[0] * k, a[1] * k, a[2] * k]
}

fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// The camera placed on the drawing: where a point of the world lands on the screen
#[derive(Clone, Copy, Debug)]
struct Projection {
    /// Right, up and away from the viewer
    axes: [P3; 3],
    /// The point looked at, which the camera turns around: (0, 0) on the screen
    pivot: P3,
    /// In perspective, how far the eye is from the pivot; orthographic without
    eye: Option<f64>,
}

impl Projection {
    /// (screen x, screen y downwards, depth away from the viewer), in mm at the depth of the pivot
    fn project(&self, p: P3) -> (f64, f64, f64) {
        let q = sub(p, self.pivot);
        let [right, up, ahead] = self.axes;
        let (x, y, depth) = (dot(q, right), -dot(q, up), dot(q, ahead));
        match self.eye {
            // Never through the eye (moving the camera can bring a part next to it)
            Some(eye) => {
                let k = eye / (eye + depth).max(0.05 * eye);
                (x * k, y * k, depth)
            }
            None => (x, y, depth),
        }
    }

    /// A screen point on the plane of the pivot (facing the viewer), and the line of sight through
    /// it: from the eye in perspective, along the view when orthographic
    fn sight(&self, sx: f64, sy: f64) -> (P3, P3) {
        let [right, up, ahead] = self.axes;
        let on_plane = add(self.pivot, add(scale(right, sx), scale(up, -sy)));
        match self.eye {
            Some(eye) => (on_plane, sub(on_plane, sub(self.pivot, scale(ahead, eye)))),
            None => (on_plane, ahead),
        }
    }

    /// The point of the drawing under a screen point, as 3D programs pick it. Orthographic: on the
    /// plane of the pivot (its depth is the axis the view looks along, left out). In perspective:
    /// on the nearest face the line of sight goes through, else on the floor (of the world, Z 0)
    /// near the machine, else on the plane of the pivot
    fn pick(&self, sx: f64, sy: f64, faces: &[Vec<P3>], reach: f64) -> P3 {
        let (on_plane, sight) = self.sight(sx, sy);
        if self.eye.is_none() {
            return on_plane;
        }
        // From the eye: eye + t × sight (the plane of the pivot at t = 1)
        let eye = sub(on_plane, sight);
        let at = |t: f64| add(eye, scale(sight, t));
        let nearest = faces
            .iter()
            .filter_map(|face| {
                let normal = face_normal(face);
                let along = dot(normal, sight);
                if along.abs() < 1e-12 {
                    return None;
                }
                let t = dot(normal, sub(face[0], eye)) / along;
                (t > 1e-9 && face_contains(face, normal, at(t))).then_some(t)
            })
            .min_by(f64::total_cmp);
        if let Some(t) = nearest {
            return at(t);
        }
        if sight[2].abs() > 1e-12 {
            let t = -eye[2] / sight[2];
            let floor = at(t);
            let from_pivot = sub(floor, self.pivot);
            if t > 0.0 && dot(from_pivot, from_pivot).sqrt() <= reach {
                return floor;
            }
        }
        on_plane
    }
}

/// The normal of a flat polygon (Newell's method: any winding, any number of points)
fn face_normal(points: &[P3]) -> P3 {
    let mut n = [0.0; 3];
    for (i, a) in points.iter().enumerate() {
        let b = points[(i + 1) % points.len()];
        n[0] += (a[1] - b[1]) * (a[2] + b[2]);
        n[1] += (a[2] - b[2]) * (a[0] + b[0]);
        n[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    n
}

/// Whether a point of the plane of a polygon is inside it (crossings, on the two axes the plane
/// faces the most)
fn face_contains(points: &[P3], normal: P3, p: P3) -> bool {
    let (i, j) = match (0..3).max_by(|a, b| normal[*a].abs().total_cmp(&normal[*b].abs())) {
        Some(0) => (1, 2),
        Some(1) => (0, 2),
        _ => (0, 1),
    };
    let mut inside = false;
    for (k, a) in points.iter().enumerate() {
        let b = points[(k + 1) % points.len()];
        if (a[j] > p[j]) != (b[j] > p[j]) && p[i] < a[i] + (p[j] - a[j]) / (b[j] - a[j]) * (b[i] - a[i]) {
            inside = !inside;
        }
    }
    inside
}

fn shape_points(shape: &Shape) -> Vec<P3> {
    match shape {
        Shape::Line { a, b, .. } | Shape::Arrow { a, b } => vec![*a, *b],
        Shape::Poly { points, .. } => points.clone(),
        Shape::Dot { at, .. } | Shape::Text { at, .. } | Shape::Label { at, .. } => vec![*at],
    }
}

/// The center of a scene (the rotation pivot), and the radius of the sphere around it
fn bounds_of_items(items: &[&Item]) -> (P3, f64) {
    let mut lo = [f64::MAX; 3];
    let mut hi = [f64::MIN; 3];
    for p in items.iter().flat_map(|i| i.shapes.iter().flat_map(shape_points)) {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    if lo[0] > hi[0] {
        return ([0.0; 3], 1.0);
    }
    let center = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0];
    let half = scale(sub(hi, lo), 0.5);
    (center, dot(half, half).sqrt().max(1.0))
}

fn render_shape(shape: &Shape, projection: &Projection, fs: f64) -> (f64, AnyView) {
    let pr = |p: P3| projection.project(p);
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
            let len = (dx * dx + dy * dy).sqrt();
            // Seen end-on (an axis along an orthographic view): nothing to draw
            if len < 0.05 * fs {
                return ((ad + bd) / 2.0, ().into_any());
            }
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
        // Placed before it is drawn (`place_labels`): else centered on its mark
        Shape::Label { at, text, .. } => {
            render_shape(&Shape::Text { at: *at, text: text.clone(), anchor: "middle", dx: 0.0, dy: 0.35 }, projection, fs)
        }
        Shape::Dot { at, radius } => {
            let (x, y, d) = pr(*at);
            (d, view! { <circle cx=format!("{x:.2}") cy=format!("{y:.2}") r=format!("{:.2}", radius * fs) /> }.into_any())
        }
        Shape::Text { at, text, anchor, dx, dy } => {
            let (x, y, d) = pr(*at);
            let x = x + dx * fs;
            // An invisible box over the label: easy to point at (glyph gaps do not count as text)
            let [left, top, right, bottom] = text_box(x, y, text, anchor, *dy, fs);
            let view = view! {
                <rect
                    class="hit"
                    x=format!("{left:.2}")
                    y=format!("{top:.2}")
                    width=format!("{:.2}", right - left)
                    height=format!("{:.2}", bottom - top)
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

/// The box of a text on screen (drawing units) from where it is drawn: its left, top, right and
/// bottom
fn text_box(x: f64, y: f64, text: &str, anchor: &str, dy: f64, fs: f64) -> [f64; 4] {
    let width = text.chars().count() as f64 * 0.62 * fs + 0.4 * fs;
    let left = match anchor {
        "middle" => x - width / 2.0,
        "end" => x - width + 0.2 * fs,
        _ => x - 0.2 * fs,
    };
    let top = y + (dy - 0.95) * fs;
    [left, top, left + width, top + 1.3 * fs]
}

/// Places the labels (`Shape::Label`) of the items drawn, turning them into texts: around its mark,
/// from the side its `out` direction points to on screen and on to the nearest sides, then farther
/// from the mark, the first box that covers no text, no small part (a mark, the probe, the nozzle:
/// a click there must still reach it) and no label placed before, inside the view. With none clear,
/// the box that covers the least
fn place_labels(items: &mut [Item], projection: &Projection, fs: f64, view_box: [f64; 4]) {
    let overlap = |a: &[f64; 4], b: &[f64; 4]| (a[2].min(b[2]) - a[0].max(b[0])).max(0.0) * (a[3].min(b[3]) - a[1].max(b[1])).max(0.0);
    let mut taken: Vec<[f64; 4]> = Vec::new();
    for shape in items.iter().flat_map(|i| i.shapes.iter()) {
        match shape {
            Shape::Text { at, text, anchor, dx, dy } => {
                let (x, y, _) = projection.project(*at);
                taken.push(text_box(x + dx * fs, y, text, anchor, *dy, fs));
            }
            Shape::Poly { points, .. } => {
                let (mut x0, mut y0, mut x1, mut y1) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
                for p in points {
                    let (x, y, _) = projection.project(*p);
                    (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
                }
                if x1 - x0 < 2.5 * fs && y1 - y0 < 2.5 * fs {
                    taken.push([x0, y0, x1, y1]);
                }
            }
            _ => {}
        }
    }
    let [vx, vy, vw, vh] = view_box;
    for shape in items.iter_mut().flat_map(|i| i.shapes.iter_mut()) {
        let Shape::Label { at, out, text } = shape else { continue };
        let (x, y, _) = projection.project(*at);
        let (ox, oy, _) = projection.project(add(*at, *out));
        // On screen y grows downwards: the side of `out`, counterclockwise from the right
        let first = ((y - oy).atan2(ox - x) / std::f64::consts::FRAC_PI_4).round().rem_euclid(8.0) as usize;
        // The size of its box, in font sizes (as `text_box`)
        let half_w = (text.chars().count() as f64 * 0.62 + 0.4) / 2.0;
        let half_h = 0.65;
        // Where the center of the box goes, in font sizes from the mark, and what it covers
        let candidate = |side: usize, gap: f64| {
            let angle = side as f64 * std::f64::consts::FRAC_PI_4;
            let (cx, cy) = (angle.cos() * (half_w + gap), -angle.sin() * (half_h + gap));
            let b = [x + (cx - half_w) * fs, y + (cy - half_h) * fs, x + (cx + half_w) * fs, y + (cy + half_h) * fs];
            let outside = b[0] < vx || b[1] < vy || b[2] > vx + vw || b[3] > vy + vh;
            let covered: f64 = taken.iter().map(|t| overlap(t, &b)).sum::<f64>() + if outside { 1e3 * fs * fs } else { 0.0 };
            (covered, cx, cy, b)
        };
        let mut best = candidate(first, 0.6);
        'search: for gap in [0.6, 1.4, 2.4] {
            for side in [0, 1, 7, 2, 6, 3, 5, 4].map(|k| (first + k) % 8) {
                let c = candidate(side, gap);
                if c.0 < best.0 {
                    best = c;
                }
                if best.0 <= 0.0 {
                    break 'search;
                }
            }
        }
        let (_, cx, cy, b) = best;
        taken.push(b);
        // Centered on its box (the baseline a little under the middle)
        *shape = Shape::Text { at: *at, text: std::mem::take(text), anchor: "middle", dx: cx, dy: cy + 0.3 };
    }
}

/// What the pointer needs of the drawing on screen
#[derive(Clone, Debug)]
struct Drawn {
    /// The view box: x, y, width, height
    view_box: [f64; 4],
    projection: Projection,
    /// The faces shown, to pick the point under the pointer
    faces: Vec<Vec<P3>>,
    /// How far from the pivot the floor is picked
    reach: f64,
    /// How far the zoom on the tool moved the center of the view (screen units): what the camera
    /// takes over when it is moved
    pull: (f64, f64),
    /// The logical origin (X0 Y0 Z0 of the G-code), where the coordinates under the pointer start
    logical: P3,
    /// The marked points the pointer snaps to
    snaps: Vec<P3>,
}

impl Drawn {
    /// The screen point (view box units) of a pointer at a place of the window, and the view box
    /// units per pixel, given the box of the drawing in the window
    fn screen_point(&self, rect: &web_sys::DomRect, client_x: f64, client_y: f64) -> Option<(f64, f64, f64)> {
        let [x0, y0, vw, vh] = self.view_box;
        // `preserveAspectRatio="xMidYMid meet"`
        let s = (rect.width() / vw).min(rect.height() / vh);
        if !s.is_finite() || s <= 0.0 {
            return None;
        }
        let left = rect.left() + (rect.width() - vw * s) / 2.0;
        let top = rect.top() + (rect.height() - vh * s) / 2.0;
        Some((x0 + (client_x - left) / s, y0 + (client_y - top) / s, 1.0 / s))
    }
}

/// Where a drag started: the pointer, the camera, and when it moves the camera (with Shift), its
/// pivot from the center of the machine (else it rotates)
#[derive(Clone, Copy, Debug)]
struct DragStart {
    x: f64,
    y: f64,
    camera: Camera,
    pan: Option<P3>,
}

/// What a drag on the schematic is doing (the cursor follows it)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Gesture {
    Idle,
    Rotating,
    Panning,
}

#[component]
pub fn Schematic() -> impl IntoView {
    let studio = use_studio();
    let geometry = Memo::new(move |_| {
        studio
            .with_resolved(|r| r.spec.effective_purpose(r.catalog).map(|_| MachineGeometry::from_resolved(r)))
            .flatten()
    });
    let mode = RwSignal::new(ViewMode::Perspective);
    let camera = RwSignal::new(Camera::ISO);
    // The camera moved (a drag with Shift): its pivot from the center of the machine. Then the zoom
    // closes in on the center of the view instead of the tool
    let pan = RwSignal::new(None::<P3>);
    // 1: the whole machine; more: closer to the tool, which moves to the center
    let zoom = RwSignal::new(1.0f64);
    // The size of the schematic on screen (CSS pixels): the scale of its texts
    let box_px = RwSignal::new((0.0f64, 0.0f64));
    let set_zoom = move |z: f64| zoom.set(z.clamp(1.0, MAX_ZOOM));
    // A view of the buttons: its camera, on the center of the machine
    let view_as = move |m: ViewMode| {
        mode.set(m);
        camera.set(m.camera());
        pan.set(None);
    };
    // Starting over: the default view again
    Effect::new(move |_| {
        if studio.spec.with(|s| s.is_none()) {
            view_as(ViewMode::Perspective);
            zoom.set(1.0);
        }
    });
    // Drag state: where it started, whether it moved (then the click is not a link), what it does
    let drag = StoredValue::new(None::<DragStart>);
    let dragged = StoredValue::new(false);
    let gesture = RwSignal::new(Gesture::Idle);
    // Shift held over the drawing: a drag moves the camera (the cursor says so)
    let shift = RwSignal::new(false);
    let drawn = StoredValue::new(None::<Drawn>);
    // The room the controls take over the drawing, in px (as style.css sizes .schematic-tools and
    // .schematic-nav): the width and the height of the tools column (at the top left, without the
    // coordinates under the pointer), and the width and the height of the pad (at the bottom right)
    let controls_px: [f64; 4] = if glue::is_phone() { [80.0, 216.0, 128.0, 160.0] } else { [62.0, 138.0, 94.0, 118.0] };
    // The pointer in the schematic, and the point of the drawing under it
    let inside = RwSignal::new(false);
    let hover = RwSignal::new(None::<P3>);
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
        let start = camera.get_untracked();
        // With Shift: moving the camera, from where the view is (the zoom on the tool included)
        let pan_from = ev.shift_key().then(|| {
            pan.get_untracked().unwrap_or_else(|| {
                let (px, py) = drawn.with_value(|d| d.as_ref().map(|d| d.pull)).unwrap_or_default();
                let [right, up, _] = start.axes();
                add(scale(right, px), scale(up, -py))
            })
        });
        drag.set_value(Some(DragStart { x: ev.client_x() as f64, y: ev.client_y() as f64, camera: start, pan: pan_from }));
        dragged.set_value(false);
    };
    let on_move = move |ev: leptos::ev::PointerEvent| {
        if shift.get_untracked() != ev.shift_key() {
            shift.set(ev.shift_key());
        }
        // The point under the pointer (and the scale of the view, to move the camera)
        let (x, y) = (ev.client_x() as f64, ev.client_y() as f64);
        let rect = ev.current_target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()).map(|el| el.get_bounding_client_rect());
        let under = rect.and_then(|rect| {
            drawn.with_value(|d| {
                let d = d.as_ref()?;
                let (sx, sy, units_per_px) = d.screen_point(&rect, x, y)?;
                // On a marked point when the pointer is near it (as a CAD snaps), else the point of
                // the drawing under it. In G-code coordinates: from the logical origin
                let snapped = d
                    .snaps
                    .iter()
                    .map(|p| {
                        let (px, py, _) = d.projection.project(*p);
                        ((px - sx).hypot(py - sy) / units_per_px, *p)
                    })
                    .filter(|(px, _)| *px <= SNAP_PX)
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .map(|(_, p)| p);
                let at = snapped.unwrap_or_else(|| d.projection.pick(sx, sy, &d.faces, d.reach));
                Some((sub(at, d.logical), units_per_px))
            })
        });
        hover.set(under.map(|(p, _)| p));
        pointers.update_value(|p| {
            if let Some(entry) = p.iter_mut().find(|(id, _, _)| *id == ev.pointer_id()) {
                (entry.1, entry.2) = (x, y);
            }
        });
        if let Some((d0, z0)) = pinch.get_value() {
            if pointers.with_value(|p| p.len()) >= 2 {
                set_zoom(z0 * pointers.with_value(|p| spread(p)) / d0);
            }
            return;
        }
        let Some(start) = drag.get_value() else { return };
        if ev.buttons() & 1 == 0 {
            drag.set_value(None);
            gesture.set(Gesture::Idle);
            return;
        }
        let (dx, dy) = (x - start.x, y - start.y);
        if !dragged.get_value() && dx.hypot(dy) < 4.0 {
            return;
        }
        if !dragged.get_value() {
            dragged.set_value(true);
            gesture.set(if start.pan.is_some() { Gesture::Panning } else { Gesture::Rotating });
            if let Some(el) = ev.current_target().and_then(|t| t.dyn_into::<web_sys::Element>().ok()) {
                glue::capture_pointer(&el, ev.pointer_id());
            }
        }
        match start.pan {
            // The drawing follows the pointer: the pivot moves the other way, on the plane of the screen
            Some(from) => {
                let Some((_, units_per_px)) = under else { return };
                let [right, up, _] = start.camera.axes();
                pan.set(Some(add(from, add(scale(right, -dx * units_per_px), scale(up, dy * units_per_px)))));
            }
            // Rotating: the free 3D view
            None => {
                if mode.get_untracked() != ViewMode::Perspective {
                    mode.set(ViewMode::Perspective);
                }
                camera.set(Camera { yaw: start.camera.yaw - dx * 0.45, pitch: (start.camera.pitch + dy * 0.35).clamp(-5.0, 89.0) });
            }
        }
    };
    // A step of the view without dragging (the arrow keys, the buttons): rotating, as a drag that
    // way; moving, the camera that way (the drawing the other way, as on a map). `big`: the
    // buttons, which do not repeat as a held key
    let nudge = move |step: (f64, f64), moving: bool, big: bool| {
        let cam = camera.get_untracked();
        if moving {
            let Some((width, pull)) = drawn.with_value(|d| d.as_ref().map(|d| (d.view_box[2], d.pull))) else { return };
            let [right, up, _] = cam.axes();
            let from = pan.get_untracked().unwrap_or_else(|| add(scale(right, pull.0), scale(up, -pull.1)));
            let d = width / if big { 8.0 } else { 20.0 };
            pan.set(Some(add(from, add(scale(right, step.0 * d), scale(up, -step.1 * d)))));
        } else {
            if mode.get_untracked() != ViewMode::Perspective {
                mode.set(ViewMode::Perspective);
            }
            let deg = if big { 15.0 } else { 5.0 };
            camera.set(Camera { yaw: cam.yaw - step.0 * deg, pitch: (cam.pitch + step.1 * deg).clamp(-5.0, 89.0) });
        }
    };
    // The view of the start: 3D, the whole machine
    let reset_view = move || {
        view_as(ViewMode::Perspective);
        zoom.set(1.0);
    };
    // The keyboard does all a drag does: the arrows rotate, with Shift they move the camera; + and
    // - zoom, 0 goes back to the 3D view of the whole machine
    let on_key = move |ev: leptos::ev::KeyboardEvent| {
        let step: (f64, f64) = match ev.key().as_str() {
            "ArrowLeft" => (-1.0, 0.0),
            "ArrowRight" => (1.0, 0.0),
            "ArrowUp" => (0.0, -1.0),
            "ArrowDown" => (0.0, 1.0),
            "+" | "=" => {
                ev.prevent_default();
                set_zoom(zoom.get_untracked() * 1.25);
                return;
            }
            "-" | "_" => {
                ev.prevent_default();
                set_zoom(zoom.get_untracked() / 1.25);
                return;
            }
            "0" => {
                ev.prevent_default();
                reset_view();
                return;
            }
            _ => return,
        };
        ev.prevent_default();
        nudge(step, ev.shift_key(), false);
    };
    let on_up = move |ev: leptos::ev::PointerEvent| {
        drag.set_value(None);
        gesture.set(Gesture::Idle);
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
        let Scene { items, tool, logical, snaps } = studio.previews.with(|previews| scene(&g, previews));
        let z = zoom.get();
        let view_mode = mode.get();
        let base: Vec<&Item> = items.iter().filter(|i| i.min_zoom == 0.0 && i.max_zoom.is_infinite()).collect();
        let (center, radius) = bounds_of_items(&base);
        // The free view in perspective, the eye three radii away from the center of the machine;
        // the views along an axis orthographic. Fitted on the center of the machine
        let fit = Projection {
            axes: camera.get().axes(),
            pivot: center,
            eye: (view_mode == ViewMode::Perspective).then_some(3.0 * radius),
        };
        // Fit the projected drawing (the zoom follows the rotation a little; the labels get room)
        let (mut x0, mut x1, mut y0, mut y1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
        for p in base.iter().flat_map(|i| i.shapes.iter().flat_map(shape_points)) {
            let (x, y, _) = fit.project(p);
            (x0, x1, y0, y1) = (x0.min(x), x1.max(x), y0.min(y), y1.max(y));
        }
        let (w, h) = ((x1 - x0).max(1.0), (y1 - y0).max(1.0));
        // The texts keep TEXT_PX on screen: their size in drawing units follows the scale of the
        // drawing (its box on screen), and so does the room the labels get around it. Without the
        // size of the box yet: a fraction of the drawing
        let (bw, bh) = box_px.get();
        // The drawing goes clear of the controls: in a wide box between the tools on the left and
        // the pad on the right; in a tall one (the tab of a phone) over the pad, and right of the
        // tools or under them, where it is drawn the largest. The free room, and how far (px) its
        // center is from the center of the box
        let [tools_w, tools_h, pad_w, pad_h] = controls_px;
        let rooms = if bw >= 1.3 * bh {
            vec![((bw - tools_w - pad_w).max(bw * 0.5), bh, (tools_w - pad_w) / 2.0, 0.0)]
        } else {
            vec![
                ((bw - tools_w).max(bw * 0.6), (bh - pad_h).max(bh * 0.5), tools_w / 2.0, -pad_h / 2.0),
                (bw, (bh - tools_h - pad_h).max(bh * 0.3), 0.0, (tools_h - pad_h) / 2.0),
            ]
        };
        // The size of the texts in drawing units in a room, and the scale (px per unit) there
        let fit_in = |free_w: f64, free_h: f64| {
            // Twice: the room for the labels changes the scale a little
            let mut fs = h.max(w / 2.6) * 0.068;
            let mut px_per_unit = 1.0;
            for _ in 0..2 {
                let (vw, vh) = (w + 9.2 * fs, h + 2.8 * fs);
                px_per_unit = (free_w / vw).min(free_h / vh);
                fs = TEXT_PX / px_per_unit;
            }
            (fs, px_per_unit)
        };
        let (free_w, free_h, off_x, off_y) = rooms
            .iter()
            .copied()
            .max_by(|a, b| fit_in(a.0, a.1).1.total_cmp(&fit_in(b.0, b.1).1))
            .unwrap_or((bw, bh, 0.0, 0.0));
        let fit_fs = if bw > 0.0 && bh > 0.0 { fit_in(free_w, free_h).0 } else { h.max(w / 2.6) * 0.068 };
        let (pad_x, pad_y) = (4.6 * fit_fs, 1.4 * fit_fs);
        // Zoomed in: a smaller window, moving from the center of the drawing to the tool (on the
        // center of the view once the camera was moved); the text and the marks keep their size
        // on screen
        let moved = pan.get();
        let (fx, fy) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
        let (tx, ty, _) = fit.project(tool);
        let pull = if moved.is_some() { 0.0 } else { 1.0 - 1.0 / (z * z) };
        let (vx, vy) = (fx + (tx - fx) * pull, fy + (ty - fy) * pull);
        let (dw, dh) = (w + 2.0 * pad_x, h + 2.0 * pad_y);
        let fs = fit_fs / z;
        let view_box = if bw > 0.0 && bh > 0.0 {
            // The box of the SVG, its scale fitting the drawing in the free room, centered there
            let px_per_unit = (free_w / dw).min(free_h / dh) * z;
            let (vw, vh) = (bw / px_per_unit, bh / px_per_unit);
            [vx - off_x / px_per_unit - vw / 2.0, vy - off_y / px_per_unit - vh / 2.0, vw, vh]
        } else {
            let (vw, vh) = (dw / z, dh / z);
            [vx - vw / 2.0, vy - vh / 2.0, vw, vh]
        };
        // The camera moved: the drawing around its pivot
        let projection = Projection { pivot: add(center, moved.unwrap_or([0.0; 3])), ..fit };
        let visible = |item: &Item| item.min_zoom <= z && z < item.max_zoom;
        let mut items: Vec<Item> = items.into_iter().filter(|i| visible(i)).collect();
        place_labels(&mut items, &projection, fs, view_box);
        let faces = items
            .iter()
            .flat_map(|i| i.shapes.iter())
            .filter_map(|s| match s {
                Shape::Poly { points, .. } if points.len() >= 3 => Some(points.clone()),
                _ => None,
            })
            .collect();
        drawn.set_value(Some(Drawn { view_box, projection, faces, reach: 3.0 * radius, pull: ((tx - fx) * pull, (ty - fy) * pull), logical, snaps }));
        let hot = studio.hot.get();
        let focused = studio.route.with(|r| if r.step == Step::Parameters { r.item.clone() } else { None });
        let parts = items
            .into_iter()
            .map(|item| {
                // Far to near (the texts last), with the shape each view draws
                let mut shapes: Vec<(f64, AnyView, &Shape)> = item
                    .shapes
                    .iter()
                    .map(|s| {
                        let (depth, view) = render_shape(s, &projection, fs);
                        (depth, view, s)
                    })
                    .collect();
                shapes.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
                // Its name: the texts it shows, in the order drawn, then what it is (the name of a
                // link starts with its visible label, WCAG 2.5.3)
                let shown = shapes
                    .iter()
                    .filter_map(|(_, _, s)| if let Shape::Text { text, .. } = s { Some(text.as_str()) } else { None })
                    .collect::<Vec<_>>()
                    .join(" ");
                let name = if shown.is_empty() { item.title.clone() } else { format!("{shown}: {}", item.title) };
                let param = item.target.as_ref().and_then(|t| t.param.clone());
                let is_hot = param.is_some() && (param == hot || param == focused);
                let edited = param.as_ref().is_some_and(|p| g.overridden.contains(p));
                let target = item.target.clone().map(|t| t.route);
                let linked = target.is_some();
                let pointer_only = item.pointer_only;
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
                        // A mark for the pointer only: its label is the link for the keyboard and
                        // the screen readers
                        tabindex=if linked && !pointer_only { "0" } else { "-1" }
                        role=if pointer_only { None } else if linked { Some("link") } else { Some("presentation") }
                        aria-label=(!pointer_only).then_some(name)
                        aria-hidden=pointer_only.then_some("true")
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
                        {shapes.into_iter().map(|(_, v, _)| v).collect_view()}
                    </g>
                }
            })
            .collect_view();
        Some(view! {
            <svg
                class="schematic-svg"
                class:shift=move || shift.get()
                class:rotating=move || gesture.get() == Gesture::Rotating
                class:panning=move || gesture.get() == Gesture::Panning
                viewBox=format!("{:.2} {:.2} {:.2} {:.2}", view_box[0], view_box[1], view_box[2], view_box[3])
                preserveAspectRatio="xMidYMid meet"
                role="group"
                tabindex="0"
                aria-label=t!("Machine schematic: drag or the arrow keys rotate it, Shift with them moves the camera, + and - zoom, 0 resets the view; select a part to edit it")
                on:keydown=on_key
                on:pointerdown=on_down
                on:pointermove=on_move
                on:pointerup=on_up
                on:pointercancel=on_up
            >
                {parts}
            </svg>
        })
    };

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
    let view_button = move |m: ViewMode, label: String, title: String| {
        view! {
            <button
                class="btn btn-tiny"
                class:active=move || mode.get() == m
                aria-pressed=move || (mode.get() == m).to_string()
                title=title
                on:click=move |_| view_as(m)
            >
                {label}
            </button>
        }
    };
    // The pad at the bottom right: what a drag does, without dragging (WCAG 2.5.7). Its arrows
    // rotate the view, or move the camera
    let moving = RwSignal::new(false);
    let nav_mode_button = move |pans: bool, label: String, title: String, icon: &'static str| {
        view! {
            <button
                type="button"
                class="btn btn-tiny"
                class:active=move || moving.get() == pans
                aria-pressed=move || (moving.get() == pans).to_string()
                aria-label=label
                title=title
                on:click=move |_| moving.set(pans)
            >
                <svg class="schematic-nav-icon" viewBox="0 0 16 16" aria-hidden="true">
                    <path d=icon />
                </svg>
            </button>
        }
    };
    let arrow = move |step: (f64, f64), glyph: &'static str, rotate: String, move_camera: String, area: &'static str| {
        let text = move || if moving.get() { move_camera.clone() } else { rotate.clone() };
        let text2 = text.clone();
        view! {
            <button
                type="button"
                class=format!("btn btn-tiny schematic-nav-{area}")
                aria-label=text
                title=text2
                on:click=move |_| nudge(step, moving.get_untracked(), true)
            >
                {glyph}
            </button>
        }
    };
    let nav_pad = move || {
        view! {
            <div class="schematic-nav" role="group" aria-label=t!("Rotate or move the view")>
                <div class="schematic-nav-modes">
                    {nav_mode_button(
                        false,
                        t!("Rotate"),
                        t!("The arrows rotate the view (as a drag)"),
                        "M13 8.5a5 5 0 1 1-1.6-4.2M11.8 1.6v3h-3",
                    )}
                    {nav_mode_button(
                        true,
                        t!("Move"),
                        t!("The arrows move the camera (as Shift and a drag)"),
                        "M8 1.5v13M1.5 8h13M6 3.5l2-2 2 2M6 12.5l2 2 2-2M3.5 6l-2 2 2 2M12.5 6l2 2-2 2",
                    )}
                </div>
                <div class="schematic-nav-pad">
                    {arrow((0.0, -1.0), "\u{2191}", t!("Rotate up"), t!("Move the camera up"), "up")}
                    {arrow((-1.0, 0.0), "\u{2190}", t!("Rotate left"), t!("Move the camera left"), "left")}
                    <button
                        type="button"
                        class="btn btn-tiny schematic-nav-reset"
                        aria-label=t!("Reset the view: 3D, the whole machine")
                        title=t!("Reset the view: 3D, the whole machine")
                        on:click=move |_| reset_view()
                    >
                        "\u{2302}"
                    </button>
                    {arrow((1.0, 0.0), "\u{2192}", t!("Rotate right"), t!("Move the camera right"), "right")}
                    {arrow((0.0, 1.0), "\u{2193}", t!("Rotate down"), t!("Move the camera down"), "down")}
                </div>
            </div>
        }
    };
    // The coordinates under the pointer (of the G-code, from the logical origin): X Y Z in the 3D
    // view, without the axis an orthographic view looks along
    let coordinates = move || {
        let skip = mode.get().depth_axis();
        let at = hover.get();
        (0..3)
            .filter(|i| Some(*i) != skip)
            .map(|i| {
                let value = at.map_or_else(|| "\u{2013}".to_string(), |p| format!("{:.1}", if p[i].abs() < 0.05 { 0.0 } else { p[i] }));
                view! {
                    <span class=format!("schematic-coord schematic-coord-{}", XYZ[i])>
                        <b>{XYZ[i].to_uppercase()}</b>
                        <span>{value}</span>
                    </span>
                }
            })
            .collect_view()
    };

    view! {
        <div
            class="schematic"
            node_ref=container
            on:pointerenter=move |_| inside.set(true)
            on:pointerleave=move |_| {
                inside.set(false);
                hover.set(None);
            }
        >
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
                        <span class="muted">" \u{b7} " {t!("drag to rotate, Shift and drag to move the camera, wheel or pinch to zoom \u{b7} click a part to edit it")}</span>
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
                            title=move || {
                                crate::pages::tip(
                                    &t!("Zoom out (double click: the whole machine)"),
                                    (zoom.get() <= 1.0).then(|| t!("The whole machine is shown already.")),
                                )
                            }
                            prop:disabled=move || zoom.get() <= 1.0
                            on:click=move |_| set_zoom(zoom.get_untracked() / 1.5)
                            on:dblclick=move |_| set_zoom(1.0)
                        >
                            "\u{2212}"
                        </button>
                    </div>
                    {view_button(ViewMode::Perspective, "3D".to_string(), t!("Free view, in perspective (drag to rotate it)"))}
                    {view_button(ViewMode::Front, t!("Front"), t!("Orthographic view along {axis}", axis = "Y"))}
                    {view_button(ViewMode::Side, t!("Side"), t!("Orthographic view along {axis}", axis = "X"))}
                    {view_button(ViewMode::Top, t!("Top"), t!("Orthographic view along {axis}", axis = "Z"))}
                    <Show when=move || inside.get()>
                        <div class="schematic-coords" title=t!("G-code coordinates under the pointer (mm), from the logical origin: the corner of the operating area moved by the home offset") aria-hidden="true">
                            {coordinates}
                        </div>
                    </Show>
                </div>
                {nav_pad}
            </Show>
            // The size of the schematic (the header grows with it)
            <label class="schematic-size" title=t!("Size of the 3D schematic (double click: the default)")>
                <span aria-hidden="true">"\u{2195}"</span>
                <input
                    type="range"
                    class="size-3d"
                    name="schematic-size"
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
